//! The rows `jpeg::encode` hands the encoder, for the formats whose rows can
//! be had for less than `rusty_jpeg`'s own `ImageBuffer`s spend on them. The
//! values are the same, sample for sample.

use alloc::vec::Vec;

use rusty_jpeg::encode::{ImageBuffer, JpegColorType};

/// A Gray8 image: every row is luma already and is appended whole.
pub(crate) struct GrayRows<'a> {
    pub data: &'a [u8],
    pub width: u16,
    pub height: u16,
}

impl ImageBuffer for GrayRows<'_> {
    fn get_jpeg_color_type(&self) -> JpegColorType {
        JpegColorType::Luma
    }
    fn width(&self) -> u16 {
        self.width
    }
    fn height(&self) -> u16 {
        self.height
    }
    fn fill_buffers(&self, y: u16, buffers: &mut [Vec<u8>; 4]) {
        let w = usize::from(self.width);
        let start = usize::from(y) * w;
        buffers[0].extend_from_slice(&self.data[start..start + w]);
    }
}

/// An interleaved RGB image, `N` bytes a pixel with red at `RED` and blue at
/// `2 - RED`.
pub(crate) struct RgbRows<'a, const N: usize, const RED: usize> {
    pub data: &'a [u8],
    pub width: u16,
    pub height: u16,
}

/// Y'CbCr of one pixel, equal to `rusty_jpeg::encode::rgb_to_ycbcr` for every
/// input.
///
/// Each row of the matrix sums to 1 or to 0 (in units of 2^16), so each
/// output is the green sample or the mid level plus multiples of `r - g` and
/// `b - g`: the nine products become four and two shifts.
///
/// ```text
/// 19595 r + 38470 g +  7471 b = 65536 g + 19595 (r - g) + 7471 (b - g)
/// -11059 r - 21709 g + 32768 b = 32768 (b - g) - 11059 (r - g)
/// 32768 r - 27439 g -  5329 b = 32768 (r - g) -  5329 (b - g)
/// ```
#[inline(always)]
fn ycbcr(r: u8, g: u8, b: u8) -> (u8, u8, u8) {
    const HALF: i32 = 0x7FFF;
    let g = i32::from(g);
    let (r, b) = (i32::from(r) - g, i32::from(b) - g);
    let y = g + ((19595 * r + 7471 * b + HALF) >> 16);
    let cb = ((b << 15) - 11059 * r + (128 << 16) + HALF) >> 16;
    let cr = ((r << 15) - 5329 * b + (128 << 16) + HALF) >> 16;
    (y as u8, cb as u8, cr as u8)
}

impl<const N: usize, const RED: usize> ImageBuffer for RgbRows<'_, N, RED> {
    fn get_jpeg_color_type(&self) -> JpegColorType {
        JpegColorType::Ycbcr
    }
    fn width(&self) -> u16 {
        self.width
    }
    fn height(&self) -> u16 {
        self.height
    }
    fn fill_buffers(&self, y: u16, buffers: &mut [Vec<u8>; 4]) {
        let w = usize::from(self.width);
        let start = usize::from(y) * w * N;
        let row = &self.data[start..start + w * N];
        // each plane sized once and filled in place, as the encoder does for
        // its YUYV rows: an append per pixel, or per small run of them,
        // costs more than the conversion
        let [ys, cbs, crs, _] = buffers;
        let grown = |plane: &mut Vec<u8>| {
            let at = plane.len();
            plane.resize(at + w, 0);
            at
        };
        let (y0, cb0, cr0) = (grown(ys), grown(cbs), grown(crs));
        let (ys, cbs, crs) = (
            &mut ys[y0..][..w],
            &mut cbs[cb0..][..w],
            &mut crs[cr0..][..w],
        );
        for (x, px) in row.chunks_exact(N).enumerate() {
            (ys[x], cbs[x], crs[x]) = ycbcr(px[RED], px[1], px[2 - RED]);
        }
    }
}

#[cfg(all(test, feature = "std"))]
mod tests {
    use super::*;
    use rusty_jpeg::encode::{ColorType, Encoder, rgb_to_ycbcr};
    use std::vec;

    #[test]
    fn the_factored_matrix_is_the_matrix_for_every_colour() {
        for rgb in 0..1u32 << 24 {
            let [r, g, b, _] = rgb.to_le_bytes();
            assert_eq!(ycbcr(r, g, b), rgb_to_ycbcr(r, g, b));
        }
    }

    /// The encoder's own route for the same bytes: the oracle.
    fn theirs(data: &[u8], w: u16, h: u16, c: ColorType, q: u8) -> Vec<u8> {
        let mut out = Vec::new();
        Encoder::new(&mut out, q).encode(data, w, h, c).unwrap();
        out
    }

    fn ours(image: impl ImageBuffer, q: u8) -> Vec<u8> {
        let mut out = Vec::new();
        Encoder::new(&mut out, q).encode_image(image).unwrap();
        out
    }

    #[test]
    fn the_coded_bytes_are_the_encoders_own() {
        let mut s = 5u32;
        for (width, height) in [(1, 1), (7, 3), (16, 16), (33, 17), (64, 9), (161, 40)] {
            for q in [1, 40, 80, 89, 90, 100] {
                let mut data = vec![0u8; usize::from(width) * usize::from(height) * 4];
                for (i, b) in data.iter_mut().enumerate() {
                    s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                    *b = ((i / 3) as u8).wrapping_add((s >> 27) as u8);
                }
                let n = usize::from(width) * usize::from(height);
                let (g, c3, c4) = (&data[..n], &data[..n * 3], &data[..]);
                assert_eq!(
                    ours(
                        GrayRows {
                            data: g,
                            width,
                            height
                        },
                        q
                    ),
                    theirs(g, width, height, ColorType::Luma, q)
                );
                assert_eq!(
                    ours(
                        RgbRows::<3, 0> {
                            data: c3,
                            width,
                            height
                        },
                        q
                    ),
                    theirs(c3, width, height, ColorType::Rgb, q)
                );
                assert_eq!(
                    ours(
                        RgbRows::<3, 2> {
                            data: c3,
                            width,
                            height
                        },
                        q
                    ),
                    theirs(c3, width, height, ColorType::Bgr, q)
                );
                assert_eq!(
                    ours(
                        RgbRows::<4, 0> {
                            data: c4,
                            width,
                            height
                        },
                        q
                    ),
                    theirs(c4, width, height, ColorType::Rgba, q)
                );
            }
        }
    }
}
