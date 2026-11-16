//! A compressing PNG writer for 8-bit RGB: per-row adaptive filters, then
//! deflate with LZ77 (hash chains) and dynamic Huffman blocks.
//!
//! The renderer's `encode_png` stores its deflate blocks uncompressed,
//! which suits screenshots taken mid-run (fast) but makes a 2,400 px
//! comparison image some 13 MB; this one is a few times smaller. Tested
//! against `apex_render::decode_png`, a full independent inflate.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

/// Encode `rgb` (row-major, `width * height * 3` bytes, top row first) as a
/// PNG file.
pub fn encode_png_rgb(width: usize, height: usize, rgb: &[u8]) -> Vec<u8> {
    assert_eq!(rgb.len(), width * height * 3, "rgb is width * height * 3 bytes");
    let filtered = filter_rows(width, height, rgb);

    let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&(width as u32).to_be_bytes());
    ihdr.extend_from_slice(&(height as u32).to_be_bytes());
    ihdr.extend_from_slice(&[8, 2, 0, 0, 0]); // 8 bit, RGB, deflate, filters, not interlaced
    chunk(&mut out, b"IHDR", &ihdr);
    chunk(&mut out, b"IDAT", &zlib(&filtered));
    chunk(&mut out, b"IEND", &[]);
    out
}

/// Each row prefixed by the filter (0 to 4) whose output has the smallest
/// sum of magnitudes, the usual heuristic.
fn filter_rows(width: usize, height: usize, rgb: &[u8]) -> Vec<u8> {
    const BPP: usize = 3;
    let stride = width * 3;
    let zero = vec![0u8; stride];
    let mut out = Vec::with_capacity((stride + 1) * height);
    let mut row_out = vec![vec![0u8; stride]; 5];
    for y in 0..height {
        let row = &rgb[y * stride..(y + 1) * stride];
        let up = if y == 0 { &zero[..] } else { &rgb[(y - 1) * stride..y * stride] };
        for i in 0..stride {
            let a = if i >= BPP { row[i - BPP] } else { 0 };
            let b = up[i];
            let c = if i >= BPP { up[i - BPP] } else { 0 };
            let x = row[i];
            row_out[0][i] = x;
            row_out[1][i] = x.wrapping_sub(a);
            row_out[2][i] = x.wrapping_sub(b);
            row_out[3][i] = x.wrapping_sub(((u16::from(a) + u16::from(b)) / 2) as u8);
            row_out[4][i] = x.wrapping_sub(paeth(a, b, c));
        }
        let cost = |r: &[u8]| r.iter().map(|&v| u64::from((v as i8).unsigned_abs())).sum::<u64>();
        let best = (0..5).min_by_key(|&f| cost(&row_out[f])).unwrap_or(0);
        out.push(best as u8);
        out.extend_from_slice(&row_out[best]);
    }
    out
}

fn paeth(a: u8, b: u8, c: u8) -> u8 {
    let p = i16::from(a) + i16::from(b) - i16::from(c);
    let (pa, pb, pc) = ((p - i16::from(a)).abs(), (p - i16::from(b)).abs(), (p - i16::from(c)).abs());
    if pa <= pb && pa <= pc {
        a
    } else if pb <= pc {
        b
    } else {
        c
    }
}

fn chunk(out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    let start = out.len();
    out.extend_from_slice(kind);
    out.extend_from_slice(data);
    let crc = crc32(&out[start..]);
    out.extend_from_slice(&crc.to_be_bytes());
}

fn crc32(data: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &byte in data {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            crc = if crc & 1 == 1 { 0xEDB8_8320 ^ (crc >> 1) } else { crc >> 1 };
        }
    }
    !crc
}

fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for block in data.chunks(5552) {
        for &byte in block {
            a += u32::from(byte);
            b += a;
        }
        a %= 65521;
        b %= 65521;
    }
    b << 16 | a
}

/// A zlib stream (RFC 1950) of `data`.
fn zlib(data: &[u8]) -> Vec<u8> {
    let mut w = BitWriter { out: vec![0x78, 0x9C], acc: 0, n: 0 };
    let tokens = lz77(data);
    // Blocks of up to 64 Ki tokens, each with its own codes.
    let blocks: Vec<&[Token]> = tokens.chunks(1 << 16).collect();
    for (i, block) in blocks.iter().enumerate() {
        write_block(&mut w, block, i + 1 == blocks.len());
    }
    if blocks.is_empty() {
        write_block(&mut w, &[], true);
    }
    w.flush();
    let mut out = w.out;
    out.extend_from_slice(&adler32(data).to_be_bytes());
    out
}

#[derive(Debug, Clone, Copy)]
enum Token {
    Literal(u8),
    /// Length 3 ..= 258, distance 1 ..= 32768.
    Match(u16, u16),
}

const WINDOW: usize = 32_768;
const MIN_MATCH: usize = 3;
const MAX_MATCH: usize = 258;
const HASH_BITS: u32 = 15;
const MAX_CHAIN: usize = 48;

/// Greedy LZ77 over hash chains of three-byte prefixes.
fn lz77(data: &[u8]) -> Vec<Token> {
    let hash = |i: usize| -> usize {
        let v = u32::from(data[i]) << 16 | u32::from(data[i + 1]) << 8 | u32::from(data[i + 2]);
        (v.wrapping_mul(0x9E37_79B1) >> (32 - HASH_BITS)) as usize
    };
    let mut head = vec![usize::MAX; 1 << HASH_BITS];
    let mut prev = vec![usize::MAX; WINDOW];
    let insert = |i: usize, head: &mut [usize], prev: &mut [usize]| {
        if i + MIN_MATCH <= data.len() {
            let h = hash(i);
            prev[i % WINDOW] = head[h];
            head[h] = i;
        }
    };
    let mut tokens = Vec::new();
    let mut i = 0;
    while i < data.len() {
        let (mut best_len, mut best_dist) = (0, 0);
        if i + MIN_MATCH <= data.len() {
            let max_len = (data.len() - i).min(MAX_MATCH);
            let mut cand = head[hash(i)];
            let mut steps = 0;
            while cand != usize::MAX && cand < i && i - cand <= WINDOW && steps < MAX_CHAIN {
                if data[cand + best_len.min(max_len - 1)] == data[i + best_len.min(max_len - 1)] {
                    let len = (0..max_len).take_while(|&k| data[cand + k] == data[i + k]).count();
                    if len > best_len {
                        best_len = len;
                        best_dist = i - cand;
                        if len == max_len {
                            break;
                        }
                    }
                }
                let next = prev[cand % WINDOW];
                if next == usize::MAX || next >= cand {
                    break;
                }
                cand = next;
                steps += 1;
            }
        }
        if best_len >= MIN_MATCH {
            tokens.push(Token::Match(best_len as u16, best_dist as u16));
            for k in i..i + best_len {
                insert(k, &mut head, &mut prev);
            }
            i += best_len;
        } else {
            tokens.push(Token::Literal(data[i]));
            insert(i, &mut head, &mut prev);
            i += 1;
        }
    }
    tokens
}

const LEN_BASE: [u16; 29] =
    [3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258];
const LEN_EXTRA: [u8; 29] = [0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0];
const DIST_BASE: [u16; 30] = [
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145,
    8193, 12289, 16385, 24577,
];
const DIST_EXTRA: [u8; 30] = [0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13];
/// Order the code-length code's lengths are sent in.
const CL_ORDER: [usize; 19] = [16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15];

/// Index of the last base not above `v`.
fn code_of(bases: &[u16], v: u16) -> usize {
    bases.iter().rposition(|&b| b <= v).unwrap_or(0)
}

fn write_block(w: &mut BitWriter, tokens: &[Token], last: bool) {
    let mut lit_freq = [0u32; 286];
    let mut dist_freq = [0u32; 30];
    for t in tokens {
        match *t {
            Token::Literal(b) => lit_freq[usize::from(b)] += 1,
            Token::Match(len, dist) => {
                lit_freq[257 + code_of(&LEN_BASE, len)] += 1;
                dist_freq[code_of(&DIST_BASE, dist)] += 1;
            }
        }
    }
    lit_freq[256] = 1;
    let lit_len = code_lengths(&lit_freq, 15);
    let dist_len = code_lengths(&dist_freq, 15);
    let n_lit = 257.max(lit_len.iter().rposition(|&l| l > 0).map_or(0, |p| p + 1));
    let n_dist = 1.max(dist_len.iter().rposition(|&l| l > 0).map_or(0, |p| p + 1));

    // The two code-length lists, run-length coded: (symbol, extra bits, count).
    let all: Vec<u8> = lit_len[..n_lit].iter().chain(&dist_len[..n_dist]).copied().collect();
    let mut runs: Vec<(u8, u8, u8)> = Vec::new();
    let mut i = 0;
    while i < all.len() {
        let v = all[i];
        let run = all[i..].iter().take_while(|&&x| x == v).count();
        if v == 0 && run >= 11 {
            let n = run.min(138);
            runs.push((18, (n - 11) as u8, 7));
            i += n;
        } else if v == 0 && run >= 3 {
            runs.push((17, (run - 3) as u8, 3));
            i += run;
        } else if v != 0 && run >= 4 {
            runs.push((v, 0, 0));
            let n = (run - 1).min(6);
            runs.push((16, (n - 3) as u8, 2));
            i += 1 + n;
        } else {
            runs.push((v, 0, 0));
            i += 1;
        }
    }
    let mut cl_freq = [0u32; 19];
    for &(s, _, _) in &runs {
        cl_freq[usize::from(s)] += 1;
    }
    let cl_len = code_lengths(&cl_freq, 7);
    let n_cl = 4.max(CL_ORDER.iter().rposition(|&s| cl_len[s] > 0).map_or(0, |p| p + 1));

    w.bits(u32::from(last), 1);
    w.bits(2, 2); // dynamic Huffman
    w.bits((n_lit - 257) as u32, 5);
    w.bits((n_dist - 1) as u32, 5);
    w.bits((n_cl - 4) as u32, 4);
    for &s in &CL_ORDER[..n_cl] {
        w.bits(u32::from(cl_len[s]), 3);
    }
    let cl_code = canonical(&cl_len);
    for &(s, extra, n) in &runs {
        w.code(cl_code[usize::from(s)], cl_len[usize::from(s)]);
        w.bits(u32::from(extra), u32::from(n));
    }

    let lit_code = canonical(&lit_len);
    let dist_code = canonical(&dist_len);
    for t in tokens {
        match *t {
            Token::Literal(b) => w.code(lit_code[usize::from(b)], lit_len[usize::from(b)]),
            Token::Match(len, dist) => {
                let lc = code_of(&LEN_BASE, len);
                w.code(lit_code[257 + lc], lit_len[257 + lc]);
                w.bits(u32::from(len - LEN_BASE[lc]), u32::from(LEN_EXTRA[lc]));
                let dc = code_of(&DIST_BASE, dist);
                w.code(dist_code[dc], dist_len[dc]);
                w.bits(u32::from(dist - DIST_BASE[dc]), u32::from(DIST_EXTRA[dc]));
            }
        }
    }
    w.code(lit_code[256], lit_len[256]);
}

/// Huffman code lengths for `freq`, none longer than `limit`. At least two
/// symbols get a code (a lone symbol gets a partner), so every code is a
/// complete prefix code that any inflater accepts.
fn code_lengths(freq: &[u32], limit: u8) -> Vec<u8> {
    let mut f = freq.to_vec();
    for s in 0..f.len() {
        if f.iter().filter(|&&x| x > 0).count() >= 2 {
            break;
        }
        if f[s] == 0 {
            f[s] = 1;
        }
    }
    loop {
        let lengths = huffman(&f);
        if lengths.iter().all(|&l| l <= limit) {
            return lengths;
        }
        // Flatten the distribution and try again.
        for x in f.iter_mut().filter(|x| **x > 0) {
            *x = x.div_ceil(2);
        }
    }
}

fn huffman(freq: &[u32]) -> Vec<u8> {
    // Nodes: leaves 0 .. n, then internal ones; parent links give depths.
    let n = freq.len();
    let mut parent = vec![usize::MAX; n];
    let mut heap: BinaryHeap<Reverse<(u64, usize)>> =
        (0..n).filter(|&s| freq[s] > 0).map(|s| Reverse((u64::from(freq[s]), s))).collect();
    while heap.len() > 1 {
        let Some(Reverse((fa, a))) = heap.pop() else { break };
        let Some(Reverse((fb, b))) = heap.pop() else { break };
        let id = parent.len();
        parent.push(usize::MAX);
        parent[a] = id;
        parent[b] = id;
        heap.push(Reverse((fa + fb, id)));
    }
    (0..n)
        .map(|s| {
            if freq[s] == 0 {
                return 0;
            }
            let (mut depth, mut node) = (0u8, s);
            while parent[node] != usize::MAX {
                node = parent[node];
                depth += 1;
            }
            depth
        })
        .collect()
}

/// Canonical codes (RFC 1951 3.2.2) for `lengths`, bit-reversed so they go
/// out least significant bit first.
fn canonical(lengths: &[u8]) -> Vec<u32> {
    let mut count = [0u32; 16];
    for &l in lengths {
        count[usize::from(l)] += 1;
    }
    count[0] = 0;
    let mut next = [0u32; 16];
    let mut code = 0;
    for bits in 1..16 {
        code = (code + count[bits - 1]) << 1;
        next[bits] = code;
    }
    lengths
        .iter()
        .map(|&l| {
            if l == 0 {
                return 0;
            }
            let c = next[usize::from(l)];
            next[usize::from(l)] += 1;
            c.reverse_bits() >> (32 - u32::from(l))
        })
        .collect()
}

struct BitWriter {
    out: Vec<u8>,
    acc: u64,
    n: u32,
}

impl BitWriter {
    fn bits(&mut self, v: u32, n: u32) {
        self.acc |= u64::from(v) << self.n;
        self.n += n;
        while self.n >= 8 {
            self.out.push(self.acc as u8);
            self.acc >>= 8;
            self.n -= 8;
        }
    }

    fn code(&mut self, code: u32, len: u8) {
        self.bits(code, u32::from(len));
    }

    fn flush(&mut self) {
        if self.n > 0 {
            self.out.push(self.acc as u8);
        }
        self.acc = 0;
        self.n = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn round_trip(width: usize, height: usize, rgb: &[u8]) -> usize {
        let file = encode_png_rgb(width, height, rgb);
        let img = apex_render::decode_png(&file).expect("decodes");
        assert_eq!((img.width, img.height, img.channels), (width, height, 3));
        let back: Vec<u8> = img.samples.iter().map(|&s| (s / 257) as u8).collect();
        assert_eq!(back, rgb);
        file.len()
    }

    #[test]
    fn round_trips_noise_gradients_and_flat() {
        // Noise (mostly literals), a gradient (filters), flat (long matches).
        let (w, h) = (97, 61);
        let mut seed = 12345u32;
        let noise: Vec<u8> = (0..w * h * 3)
            .map(|_| {
                seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (seed >> 24) as u8
            })
            .collect();
        round_trip(w, h, &noise);
        let gradient: Vec<u8> = (0..w * h).flat_map(|i| [(i % w) as u8, (i / w) as u8, 128]).collect();
        round_trip(w, h, &gradient);
        let flat = vec![40u8; 640 * 480 * 3];
        let size = round_trip(640, 480, &flat);
        assert!(size < 4000, "a flat 640x480 image should compress to a few kB, got {size}");
        round_trip(1, 1, &[1, 2, 3]);
    }

    #[test]
    fn lone_symbols_still_make_valid_codes() {
        assert_eq!(code_lengths(&[0, 5, 0], 15).iter().filter(|&&l| l > 0).count(), 2);
        assert_eq!(code_lengths(&[0, 0, 0], 15).iter().filter(|&&l| l > 0).count(), 2);
        // Skewed (Fibonacci) counts would need more than 15 bits unlimited.
        let mut fib = vec![1u32, 1];
        for i in 2..30 {
            fib.push(fib[i - 1] + fib[i - 2]);
        }
        assert!(code_lengths(&fib, 15).iter().all(|&l| (1..=15).contains(&l)));
    }
}
