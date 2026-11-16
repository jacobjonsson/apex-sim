//! A small inflate (RFC 1951) with the zlib wrapper (RFC 1950): what
//! GDAL writes into a GeoTIFF with `COMPRESS=DEFLATE` (TIFF compression 8),
//! as PDOK's AHN coverage service does (APE-312). Huffman codes are decoded
//! through a table indexed by the next bits of the stream, as long as the
//! longest code: fast enough for a few hundred megabytes of terrain.

/// Base lengths and extra bits of length codes 257-285.
const LEN_BASE: [u16; 29] = [3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258];
const LEN_EXTRA: [u8; 29] = [0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0];
/// Base distances and extra bits of distance codes 0-29.
const DIST_BASE: [u16; 30] =
    [1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577];
const DIST_EXTRA: [u8; 30] = [0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13];
/// The order the code length code lengths come in.
const CLEN_ORDER: [usize; 19] = [16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15];

/// Bits from the stream, least significant first.
struct Bits<'a> {
    data: &'a [u8],
    pos: usize,
    buf: u64,
    count: u32,
}

impl Bits<'_> {
    /// At least `n` bits in the buffer (zeros past the end; `take` checks).
    fn fill(&mut self, n: u32) {
        while self.count < n {
            let b = self.data.get(self.pos).copied().unwrap_or(0);
            self.pos += 1;
            self.buf |= u64::from(b) << self.count;
            self.count += 8;
        }
    }

    fn take(&mut self, n: u32) -> Result<u32, String> {
        if n == 0 {
            return Ok(0);
        }
        self.fill(n);
        let v = (self.buf & ((1u64 << n) - 1)) as u32;
        self.drop_bits(n)?;
        Ok(v)
    }

    fn drop_bits(&mut self, n: u32) -> Result<(), String> {
        self.buf >>= n;
        self.count -= n;
        if self.pos * 8 - self.count as usize > self.data.len() * 8 {
            return Err("inflate: the stream ends early".into());
        }
        Ok(())
    }

    /// Skip to the next byte boundary (a stored block).
    fn align(&mut self) {
        let r = self.count % 8;
        self.buf >>= r;
        self.count -= r;
    }
}

/// A canonical Huffman code as a table over the next `bits` bits:
/// symbol << 4 | length, or 0 for no code.
struct Huffman {
    table: Vec<u32>,
    bits: u32,
}

impl Huffman {
    fn new(lengths: &[u8]) -> Result<Self, String> {
        let bits = u32::from(lengths.iter().copied().max().unwrap_or(0));
        if bits > 15 {
            return Err("inflate: code longer than 15 bits".into());
        }
        let mut count = [0u32; 16];
        for &l in lengths {
            count[usize::from(l)] += 1;
        }
        count[0] = 0;
        // Over-subscribed sets are broken streams; incomplete ones are
        // allowed (a single distance code, for one).
        let mut left = 1i32;
        for c in &count[1..] {
            left = 2 * left - *c as i32;
            if left < 0 {
                return Err("inflate: over-subscribed code".into());
            }
        }
        let mut next = [0u32; 16];
        for l in 1..16 {
            next[l] = (next[l - 1] + count[l - 1]) << 1;
        }
        let mut table = vec![0u32; 1 << bits];
        for (sym, &l) in lengths.iter().enumerate() {
            if l == 0 {
                continue;
            }
            let l = u32::from(l);
            let code = next[l as usize];
            next[l as usize] += 1;
            let rev = code.reverse_bits() >> (32 - l);
            let mut k = rev as usize;
            while k < table.len() {
                table[k] = (sym as u32) << 4 | l;
                k += 1 << l;
            }
        }
        Ok(Self { table, bits })
    }

    fn decode(&self, b: &mut Bits) -> Result<u32, String> {
        b.fill(self.bits);
        let e = self.table[(b.buf & ((1u64 << self.bits) - 1)) as usize];
        if e == 0 {
            return Err("inflate: invalid Huffman code".into());
        }
        b.drop_bits(e & 15)?;
        Ok(e >> 4)
    }
}

/// The fixed codes of block type 1.
fn fixed() -> Result<(Huffman, Huffman), String> {
    let mut lit = [8u8; 288];
    lit[144..256].fill(9);
    lit[256..280].fill(7);
    Ok((Huffman::new(&lit)?, Huffman::new(&[5u8; 30])?))
}

/// The codes a dynamic block (type 2) starts with.
fn dynamic(b: &mut Bits) -> Result<(Huffman, Huffman), String> {
    let nlit = b.take(5)? as usize + 257;
    let ndist = b.take(5)? as usize + 1;
    let nclen = b.take(4)? as usize + 4;
    if nlit > 286 || ndist > 30 {
        return Err("inflate: too many codes".into());
    }
    let mut clen = [0u8; 19];
    for &i in &CLEN_ORDER[..nclen] {
        clen[i] = b.take(3)? as u8;
    }
    let clen = Huffman::new(&clen)?;
    let mut lengths = Vec::with_capacity(nlit + ndist);
    while lengths.len() < nlit + ndist {
        let sym = clen.decode(b)?;
        let (value, repeat) = match sym {
            0..=15 => (sym as u8, 1),
            16 => (*lengths.last().ok_or("inflate: repeat with no length before it")?, 3 + b.take(2)?),
            17 => (0, 3 + b.take(3)?),
            18 => (0, 11 + b.take(7)?),
            _ => return Err("inflate: bad code length code".into()),
        };
        for _ in 0..repeat {
            lengths.push(value);
        }
    }
    if lengths.len() != nlit + ndist {
        return Err("inflate: code lengths run past the table".into());
    }
    if lengths[256] == 0 {
        return Err("inflate: no end-of-block code".into());
    }
    Ok((Huffman::new(&lengths[..nlit])?, Huffman::new(&lengths[nlit..])?))
}

/// A raw deflate stream to its bytes (`size`: the expected length, a hint).
pub fn inflate(data: &[u8], size: usize) -> Result<Vec<u8>, String> {
    let mut out = Vec::with_capacity(size);
    let mut b = Bits { data, pos: 0, buf: 0, count: 0 };
    loop {
        let last = b.take(1)? == 1;
        match b.take(2)? {
            0 => {
                b.align();
                let len = b.take(16)?;
                let nlen = b.take(16)?;
                if len != !nlen & 0xffff {
                    return Err("inflate: stored block length check fails".into());
                }
                for _ in 0..len {
                    out.push(b.take(8)? as u8);
                }
            }
            kind @ (1 | 2) => {
                let (lit, dist) = if kind == 1 { fixed()? } else { dynamic(&mut b)? };
                loop {
                    let sym = lit.decode(&mut b)? as usize;
                    if sym < 256 {
                        out.push(sym as u8);
                        continue;
                    }
                    if sym == 256 {
                        break;
                    }
                    let i = sym - 257;
                    if i >= LEN_BASE.len() {
                        return Err("inflate: bad length code".into());
                    }
                    let len = usize::from(LEN_BASE[i]) + b.take(u32::from(LEN_EXTRA[i]))? as usize;
                    let d = dist.decode(&mut b)? as usize;
                    if d >= DIST_BASE.len() {
                        return Err("inflate: bad distance code".into());
                    }
                    let back = usize::from(DIST_BASE[d]) + b.take(u32::from(DIST_EXTRA[d]))? as usize;
                    if back > out.len() {
                        return Err("inflate: distance reaches before the start".into());
                    }
                    let from = out.len() - back;
                    if back >= len {
                        out.extend_from_within(from..from + len);
                    } else {
                        // Overlapping copy: a run.
                        for k in 0..len {
                            out.push(out[from + k]);
                        }
                    }
                }
            }
            _ => return Err("inflate: reserved block type".into()),
        }
        if last {
            return Ok(out);
        }
    }
}

/// A zlib stream (2-byte header, deflate, Adler-32) to its bytes, the
/// checksum checked.
pub fn zlib(data: &[u8], size: usize) -> Result<Vec<u8>, String> {
    let [cmf, flg] = *data.first_chunk::<2>().ok_or("zlib: no header")?;
    if cmf & 0x0f != 8 || (u16::from(cmf) << 8 | u16::from(flg)) % 31 != 0 {
        return Err("zlib: not a deflate stream".into());
    }
    if flg & 0x20 != 0 {
        return Err("zlib: preset dictionaries are not supported".into());
    }
    let out = inflate(&data[2..], size)?;
    // The checksum follows the deflate data, byte aligned; a stream cut
    // short of it fails here rather than passing unchecked.
    let tail = data.last_chunk::<4>().ok_or("zlib: no checksum")?;
    if u32::from_be_bytes(*tail) != adler32(&out) {
        return Err("zlib: checksum does not match".into());
    }
    Ok(out)
}

fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for chunk in data.chunks(5552) {
        for &x in chunk {
            a += u32::from(x);
            b += a;
        }
        a %= 65521;
        b %= 65521;
    }
    b << 16 | a
}

#[cfg(test)]
mod tests {
    use super::*;

    /// zlib.compress(b"hello hello hello hello", 9) (fixed codes, a
    /// back-reference that overlaps itself).
    #[test]
    fn fixed_block_with_overlapping_copy() {
        let z = [0x78, 0xda, 0xcb, 0x48, 0xcd, 0xc9, 0xc9, 0x57, 0xc8, 0x40, 0x27, 0x01, 0x68, 0x03, 0x08, 0xb1];
        assert_eq!(zlib(&z, 0).unwrap(), b"hello hello hello hello");
    }

    /// A stored block (compression level 0).
    #[test]
    fn stored_block() {
        let z = [0x78, 0x01, 0x01, 0x05, 0x00, 0xfa, 0xff, b'a', b'p', b'e', b'x', b'!', 0x05, 0xea, 0x01, 0xd0];
        assert_eq!(zlib(&z, 5).unwrap(), b"apex!");
    }

    #[test]
    fn rejects_broken_streams() {
        let mut z = vec![0x78, 0xda, 0xcb, 0x48, 0xcd, 0xc9, 0xc9, 0x57, 0xc8, 0x40, 0x27, 0x01, 0x68, 0x03, 0x08, 0xb1];
        // A wrong checksum.
        z[15] ^= 1;
        assert!(zlib(&z, 0).unwrap_err().contains("checksum"));
        // Cut short.
        assert!(zlib(&z[..8], 0).is_err());
        // Not zlib.
        assert!(zlib(b"II*\0", 0).is_err());
        assert_eq!(adler32(b"Wikipedia"), 0x11e6_0398);
    }
}
