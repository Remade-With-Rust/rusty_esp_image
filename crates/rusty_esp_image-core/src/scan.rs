//! Looking for `FF` a word at a time.
//!
//! Everything that cuts or walks a JPEG byte stream spends its time stepping
//! over bytes that are not `FF`. A 32-bit core reads four of them in one
//! aligned load, and one subtraction tells whether any is `FF`; the byte that
//! is gets found by the last few steps. The aligned view comes from
//! `rusty_esp_core::pcm`, so there is no `unsafe` here.

use rusty_esp_core::pcm::{as_i32, as_i32_mut};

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
    let mut words = as_i32(&b[head..head + ((b.len() - head) & !3)]).unwrap_or(&[]);
    // what this mostly looks through is the padding between two pictures,
    // which is zeros: no top bit in sixteen bytes, no `FF` among them. A
    // picture's own bytes fail this at once and get the exact test
    while let [a, b, c, d, rest @ ..] = words {
        if (a | b | c | d) as u32 & 0x8080_8080 != 0 {
            break;
        }
        i += 16;
        words = rest;
    }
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

/// Whole words of `s` into `d`, up to the first that holds an `FF`; the words
/// copied. `d` is as long as `s`.
///
/// Out of line on purpose. This loop is nearly all of a picture; inside the
/// cutter it shares the registers with everything the cutter keeps and reads
/// some of it back from the stack on every trip. Here it has them to itself.
#[inline(never)]
fn copy_words(s: &[i32], d: &mut [i32]) -> usize {
    let mut i = 0;
    for (s, d) in s.chunks_exact(4).zip(d.chunks_exact_mut(4)) {
        let (a, b, c, e) = (s[0], s[1], s[2], s[3]);
        if has_ff(a) | has_ff(b) | has_ff(c) | has_ff(e) != 0 {
            break;
        }
        d[0] = a;
        d[1] = b;
        d[2] = c;
        d[3] = e;
        i += 4;
    }
    for (&s, d) in s[i..].iter().zip(&mut d[i..]) {
        if has_ff(s) != 0 {
            break;
        }
        *d = s;
        i += 1;
    }
    i
}

/// The same in two passes, for two sides that share no word: `dst` is as long
/// as `src`.
fn search_then_copy(src: &[u8], dst: &mut [u8]) -> usize {
    let k = find_ff(src);
    dst[..k].copy_from_slice(&src[..k]);
    k
}

/// Copy `src` into `dst` up to its first `FF` (not copied) or the shorter
/// length; the bytes copied. `dst` past them is untouched.
///
/// A camera's pictures start on a block boundary of the DMA ring and on the
/// first byte of the caller's slot, so the two sides share their alignment:
/// the words the scan has just loaded are stored as they are, and the run is
/// read once instead of once to find its end and once more to copy it.
pub(crate) fn copy_until_ff(src: &[u8], dst: &mut [u8]) -> usize {
    let m = src.len().min(dst.len());
    let (src, dst) = (&src[..m], &mut dst[..m]);
    // asked before a byte is touched: with the two sides out of step no word
    // of one is a word of the other, and a head copied here would be read
    // once more by the search
    if (src.as_ptr() as usize ^ dst.as_ptr() as usize) & 3 != 0 {
        return search_then_copy(src, dst);
    }
    let head = head_len(src);
    let end = head + ((m - head) & !3);
    // up to the word boundary: three bytes at most, not worth a block copy
    for (i, (d, &s)) in dst[..head].iter_mut().zip(&src[..head]).enumerate() {
        if s == 0xFF {
            return i;
        }
        *d = s;
    }
    let (Some(s), Some(d)) = (as_i32(&src[head..end]), as_i32_mut(&mut dst[head..end])) else {
        return search_then_copy(src, dst);
    };
    // what is left is the word that stopped it, or the last three bytes
    let mut i = head + 4 * copy_words(s, d);
    for (d, &s) in dst[i..].iter_mut().zip(&src[i..]) {
        if s == 0xFF {
            break;
        }
        *d = s;
        i += 1;
    }
    i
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

    #[test]
    fn the_copy_stops_where_the_scan_does_and_writes_nothing_past_it() {
        let mut s = 7u32;
        let mut src = vec![0u8; 120];
        for round in 0..20_000usize {
            for b in &mut src {
                s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                *b = if (s >> 16) & 0x3F == 0 {
                    0xFF
                } else {
                    (s >> 24) as u8 & 0xFE
                };
            }
            // every pair of alignments, and either side the shorter one
            let (sa, da) = (round % 4, round / 4 % 4);
            let (sl, dl) = (round % 97, round / 7 % 97);
            let mut dst = [0xA5u8; 120];
            let from = &src[sa..sa + sl];
            let k = copy_until_ff(from, &mut dst[da..da + dl]);
            let m = sl.min(dl);
            let want = from[..m].iter().position(|&x| x == 0xFF).unwrap_or(m);
            assert_eq!(k, want);
            assert_eq!(dst[da..da + k], from[..k]);
            assert!(dst[..da].iter().chain(&dst[da + k..]).all(|&b| b == 0xA5));
        }
    }
}
