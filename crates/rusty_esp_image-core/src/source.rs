//! The capture seam.
//!
//! An [`ImageSource`] writes one frame **into memory the caller owns** and
//! returns a validated view of it. A DVP engine, a MIPI-CSI engine, a file on
//! the host and the [`TestPattern`] below all fit the same two methods, so
//! everything downstream (encoders, packetizers, the mesh) is written once.

use rusty_esp_core::error::{Error, Result};
use rusty_esp_core::frame::{Frame, Geometry, PixelFormat};
use rusty_esp_core::time::Micros;

/// Something that produces frames.
pub trait ImageSource {
    /// The geometry every frame from this source has right now.
    fn geometry(&self) -> Geometry;

    /// Capture one frame into `out`. The returned view borrows `out`; for a
    /// JPEG source only the coded bytes are meaningful and `out` may be
    /// larger than the frame.
    fn grab<'b>(&mut self, out: &'b mut [u8]) -> Result<Frame<'b>>;
}

/// A deterministic synthetic source: SMPTE-style colour bars with a moving
/// marker, in Gray8, RGB565 or RGB888. It exists so a pipeline can be
/// exercised on the host, and so a firmware can prove its wiring before a
/// sensor is attached. Frame `n` is identical on every platform.
#[derive(Debug, Clone)]
pub struct TestPattern {
    geometry: Geometry,
    frame_micros: u64,
    sequence: u32,
    timestamp: Micros,
}

impl TestPattern {
    /// A pattern source at `fps` frames per second (the timestamps advance
    /// by `1_000_000 / fps` microseconds per frame). Only uncompressed packed
    /// formats are supported.
    pub fn new(geometry: Geometry, fps: u32) -> Result<Self> {
        if fps == 0 {
            return Err(Error::InvalidGeometry);
        }
        match geometry.format {
            PixelFormat::Gray8 | PixelFormat::Rgb565 | PixelFormat::Rgb888 => Ok(TestPattern {
                geometry,
                frame_micros: 1_000_000 / u64::from(fps),
                sequence: 0,
                timestamp: Micros::ZERO,
            }),
            _ => Err(Error::Unsupported),
        }
    }

    /// The seven bars, as RGB888.
    const BARS: [[u8; 3]; 7] = [
        [0xC0, 0xC0, 0xC0], // white
        [0xC0, 0xC0, 0x00], // yellow
        [0x00, 0xC0, 0xC0], // cyan
        [0x00, 0xC0, 0x00], // green
        [0xC0, 0x00, 0xC0], // magenta
        [0xC0, 0x00, 0x00], // red
        [0x00, 0x00, 0xC0], // blue
    ];

    // `colour_at(x, y)` lived here and was called once per pixel. It has no
    // caller now: it depended on `y` only through `y == marker_y`, so `grab`
    // builds the two distinct rows it could ever return and copies them. Its
    // two per-pixel 64-bit divisions -- `sequence % h` and `(x * 7) / w`, both
    // libcalls on a 32-bit core -- left the frame with it.
}

/// One pixel of `colour` into `dst`, in the packed format `bpp` names.
/// Lifted out of the pixel loop so the format is matched once per ROW kind
/// rather than once per pixel.
fn encode_pixel(colour: [u8; 3], bpp: usize, dst: &mut [u8; 3]) {
    let [r, g, b] = colour;
    match bpp {
        // BT.601 luma, integer.
        1 => dst[0] = ((77 * u32::from(r) + 150 * u32::from(g) + 29 * u32::from(b)) >> 8) as u8,
        2 => dst[..2].copy_from_slice(&crate::ops::pack_rgb565(r, g, b).to_le_bytes()),
        _ => *dst = colour,
    }
}

/// `run` filled with copies of one packed pixel.
fn fill_run<const N: usize>(run: &mut [u8], pixel: [u8; N]) {
    for px in run.chunks_exact_mut(N) {
        px.copy_from_slice(&pixel);
    }
}

impl ImageSource for TestPattern {
    fn geometry(&self) -> Geometry {
        self.geometry
    }

    fn grab<'b>(&mut self, out: &'b mut [u8]) -> Result<Frame<'b>> {
        let needed = self.geometry.byte_len().ok_or(Error::Unsupported)?;
        if out.len() < needed {
            return Err(Error::BufferTooSmall { needed });
        }
        let (w, h) = (self.geometry.width, self.geometry.height);
        // The format is a property of the SOURCE, not of a pixel, and the old
        // shape re-matched it -- including the unreachable `Unsupported` arm
        // that `new` has already rejected -- once per pixel.
        let bpp = match self.geometry.format {
            PixelFormat::Gray8 => 1usize,
            PixelFormat::Rgb565 => 2,
            PixelFormat::Rgb888 => 3,
            _ => return Err(Error::Unsupported),
        };
        let row = w as usize * bpp;
        if row != 0 && h != 0 {
            // `colour_at` depends on `y` ONLY through `y == marker_y`, so the
            // whole frame is TWO distinct rows: the bars, and a solid marker.
            // The old shape rebuilt both from scratch for every pixel of every
            // row -- and `colour_at` carried `sequence % h` and `(x * 7) / w`,
            // two 64-bit divisions, which are LIBCALLS on a 32-bit core. Both
            // are now hoisted out of the frame entirely.
            let marker_y = (self.sequence % h) as usize;
            let buf = &mut out[..row * h as usize];

            // White is all ones in every format this source has, so the
            // marker row is a fill.
            buf[marker_y * row..(marker_y + 1) * row].fill(0xFF);

            // One bars row, built where a bars row belongs, then copied. The
            // bar index is `floor(x * 7 / w)`, so bar `b` starts at
            // `ceil(b * w / 7)`: seven solid runs, each with its colour
            // encoded once.
            let bars_at = if marker_y != 0 {
                0
            } else if h > 1 {
                1
            } else {
                usize::MAX
            };
            if bars_at != usize::MAX {
                let mut rest = &mut buf[bars_at * row..(bars_at + 1) * row];
                let mut from = 0;
                for (b, &colour) in (1..).zip(&Self::BARS) {
                    // ceil(b * w / 7), without the product overflowing
                    let to = b * (w / 7) + (b * (w % 7)).div_ceil(7);
                    let len = (to - from) as usize * bpp;
                    let (run, tail) = core::mem::take(&mut rest).split_at_mut(len);
                    (rest, from) = (tail, to);
                    let mut p = [0u8; 3];
                    encode_pixel(colour, bpp, &mut p);
                    match bpp {
                        1 => run.fill(p[0]),
                        2 => fill_run(run, [p[0], p[1]]),
                        _ => fill_run(run, p),
                    }
                }
                for y in 0..h as usize {
                    if y != marker_y && y != bars_at {
                        buf.copy_within(bars_at * row..(bars_at + 1) * row, y * row);
                    }
                }
            }
        }
        let frame = Frame::packed(self.geometry, self.timestamp, self.sequence, &out[..needed])?;
        self.sequence = self.sequence.wrapping_add(1);
        self.timestamp = self.timestamp.add_micros(self.frame_micros);
        Ok(frame)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pattern_is_deterministic_and_advances() {
        let g = Geometry::new(14, 4, PixelFormat::Rgb888).unwrap();
        let mut a = TestPattern::new(g, 10).unwrap();
        let mut b = TestPattern::new(g, 10).unwrap();
        let mut ba = [0u8; 14 * 4 * 3];
        let mut bb = [0u8; 14 * 4 * 3];
        let fa = a.grab(&mut ba).unwrap();
        assert_eq!(fa.sequence, 0);
        assert_eq!(fa.timestamp, Micros::ZERO);
        let fb = b.grab(&mut bb).unwrap();
        assert_eq!(fa.byte_len(), fb.byte_len());
        assert_eq!(ba, bb);
        // second frame: marker moved, timestamp advanced by 100 ms
        let f2 = a.grab(&mut ba).unwrap();
        assert_eq!(f2.sequence, 1);
        assert_eq!(f2.timestamp.as_millis(), 100);
        assert_ne!(ba, bb);
        // frame 0 (still in `bb`): row 0 is the marker, row 1 starts with bar 0 (0xC0)
        let row1 = 14 * 3;
        assert_eq!(&bb[row1..row1 + 3], &[0xC0, 0xC0, 0xC0]);
        assert_eq!(&bb[..3], &[0xFF, 0xFF, 0xFF], "marker row of frame 0");
        // frame 1 (in `ba`): the marker moved to row 1
        assert_eq!(&ba[row1..row1 + 3], &[0xFF, 0xFF, 0xFF]);
    }

    /// The definition, a pixel at a time: the marker row white, else bar
    /// `floor(x * 7 / w)`.
    fn per_pixel(g: Geometry, sequence: u32, buf: &mut [u8]) {
        let bpp = g.byte_len().unwrap() / (g.width * g.height) as usize;
        for (i, px) in buf.chunks_exact_mut(bpp).enumerate() {
            let (x, y) = (i as u32 % g.width, i as u32 / g.width);
            let colour = if y == sequence % g.height {
                [0xFF; 3]
            } else {
                TestPattern::BARS[(u64::from(x) * 7 / u64::from(g.width)) as usize]
            };
            let mut p = [0u8; 3];
            encode_pixel(colour, bpp, &mut p);
            px.copy_from_slice(&p[..bpp]);
        }
    }

    #[test]
    fn the_frame_is_its_definition_at_every_width_and_height() {
        let (mut got, mut want) = ([0u8; 6000], [0u8; 6000]);
        for format in [PixelFormat::Gray8, PixelFormat::Rgb565, PixelFormat::Rgb888] {
            for (w, h) in (1..=80).flat_map(|w| [(w, 1), (w, 2), (w, 5)]).chain([
                (1, 40),
                (3, 33),
                (6, 64),
                (320, 4),
                (641, 3),
            ]) {
                let g = Geometry::new(w, h, format).unwrap();
                let n = g.byte_len().unwrap();
                let mut source = TestPattern::new(g, 30).unwrap();
                for sequence in 0..=h.min(6) {
                    got.fill(0x5A);
                    want.fill(0x5A);
                    source.grab(&mut got).unwrap();
                    per_pixel(g, sequence, &mut want[..n]);
                    // the bytes past the frame stay the caller's
                    assert_eq!(got, want, "{format:?} {w}x{h} frame {sequence}");
                }
            }
        }
    }

    #[test]
    fn rejects_unsupported_and_small_buffers() {
        let g = Geometry::new(8, 8, PixelFormat::Jpeg).unwrap();
        assert_eq!(TestPattern::new(g, 10).err(), Some(Error::Unsupported));
        let g = Geometry::new(8, 8, PixelFormat::Gray8).unwrap();
        assert_eq!(TestPattern::new(g, 0).err(), Some(Error::InvalidGeometry));
        let mut p = TestPattern::new(g, 30).unwrap();
        let mut small = [0u8; 10];
        assert_eq!(
            p.grab(&mut small).err(),
            Some(Error::BufferTooSmall { needed: 64 })
        );
    }
}
