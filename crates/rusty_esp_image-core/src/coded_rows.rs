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

#[cfg(all(test, feature = "std"))]
mod tests {
    use super::*;
    use rusty_jpeg::encode::{ColorType, Encoder};
    use std::vec;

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
                let g = &data[..n];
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
            }
        }
    }
}
