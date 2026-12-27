//! Looking for `FF` a word at a time.
//!
//! Everything that cuts or walks a JPEG byte stream spends its time stepping
//! over bytes that are not `FF`. A 32-bit core reads four of them in one
//! aligned load, and one subtraction tells whether any is `FF`; the byte that
//! is gets found by the last few steps. The aligned view comes from
//! `rusty_esp_core::pcm`, so there is no `unsafe` here.

use rusty_esp_core::pcm::as_i32;

/// Non-zero exactly when one of `w`'s four bytes is `FF`: the zero-byte test
/// on `!w`, with `!!w` written as `w`.
#[inline(always)]
const fn has_ff(w: i32) -> u32 {
    let w = w as u32;
    (!w).wrapping_sub(0x0101_0101) & w & 0x8080_8080
}

/// Bytes before the first 4-byte boundary of `b`, at most all of them.
#[inline(always)]
fn head_len(b: &[u8]) -> usize {
    b.as_ptr().align_offset(4).min(b.len())
}

/// The first index of `FF` in `b`, or its length.
pub(crate) fn find_ff(b: &[u8]) -> usize {
    let mut i = 0;
    let head = head_len(b);
    while i < head {
        if b[i] == 0xFF {
            return i;
        }
        i += 1;
    }
    let words = as_i32(&b[head..head + ((b.len() - head) & !3)]).unwrap_or(&[]);
    for pair in words.chunks_exact(2) {
        if has_ff(pair[0]) | has_ff(pair[1]) != 0 {
            break;
        }
        i += 8;
    }
    b[i..]
        .iter()
        .position(|&x| x == 0xFF)
        .map_or(b.len(), |k| i + k)
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::vec;

    #[test]
    fn a_word_holds_an_ff_exactly_when_a_byte_is_ff() {
        // every pair of adjacent byte values at every place in the word: the
        // borrow of the subtraction crosses one byte boundary at a time
        for a in 0..=255u8 {
            for b in 0..=255u8 {
                for (lo, hi) in [(0u8, 0u8), (0xFE, 0x7F), (0x80, 0xFE)] {
                    for w in [[a, b, lo, hi], [lo, a, b, hi], [lo, hi, a, b]] {
                        let says = has_ff(i32::from_ne_bytes(w)) != 0;
                        assert_eq!(says, w.contains(&0xFF), "{w:02x?}");
                    }
                }
            }
        }
    }

    #[test]
    fn the_scan_finds_what_the_byte_search_finds() {
        let mut s = 0x9E37_79B9u32;
        let mut buf = vec![0u8; 96];
        for round in 0..20_000usize {
            for b in &mut buf {
                s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let v = (s >> 24) as u8;
                // mostly near misses, an `FF` now and then
                *b = if (s >> 16) & 0x3F == 0 {
                    0xFF
                } else {
                    v & 0xFE
                };
            }
            let from = round % 9;
            let to = from + round % (buf.len() - from + 1);
            let b = &buf[from..to];
            let want = b.iter().position(|&x| x == 0xFF).unwrap_or(b.len());
            assert_eq!(find_ff(b), want);
        }
    }
}
