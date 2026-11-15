//! Minimal PNG codec, no dependency.
//!
//! - Writer (screenshots, stand-in texture sets): 8-bit RGBA, stored
//!   (uncompressed) deflate blocks. Larger files than a real encoder.
//! - Reader (photo-scanned texture sets, `texture.rs`): every colour type
//!   at every bit depth (grey, grey + alpha, RGB, RGBA, palette with its
//!   transparency), all five row filters, with a full inflate (stored,
//!   fixed and dynamic Huffman blocks). Interlaced files are refused:
//!   texture sets are not published that way. Samples come out as 16 bits
//!   (8-bit values scaled by 257), so 8- and 16-bit maps read the same.

/// Encode `rgba` (row-major, `width * height * 4` bytes, top row first) as
/// a PNG file.
pub fn encode_png(width: u32, height: u32, rgba: &[u8]) -> Vec<u8> {
    assert_eq!(rgba.len(), width as usize * height as usize * 4, "pixel buffer size");
    // Raw scanlines: filter byte 0 (none) then the row.
    let row = width as usize * 4;
    let mut raw = Vec::with_capacity((row + 1) * height as usize);
    for line in rgba.chunks_exact(row.max(1)).take(height as usize) {
        raw.push(0);
        raw.extend_from_slice(line);
    }

    // zlib stream of stored blocks (at most 65535 bytes each).
    let mut z = vec![0x78, 0x01];
    let blocks: Vec<&[u8]> = if raw.is_empty() { vec![&[]] } else { raw.chunks(65_535).collect() };
    for (i, block) in blocks.iter().enumerate() {
        z.push(u8::from(i + 1 == blocks.len()));
        let len = block.len() as u16;
        z.extend_from_slice(&len.to_le_bytes());
        z.extend_from_slice(&(!len).to_le_bytes());
        z.extend_from_slice(block);
    }
    z.extend_from_slice(&adler32(&raw).to_be_bytes());

    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&width.to_be_bytes());
    ihdr.extend_from_slice(&height.to_be_bytes());
    ihdr.extend_from_slice(&[8, 6, 0, 0, 0]); // 8 bit, RGBA, deflate, no filter set, no interlace

    let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
    chunk(&mut out, b"IHDR", &ihdr);
    // sRGB chunk: the pixels are sRGB-encoded (rendering intent: perceptual).
    chunk(&mut out, b"sRGB", &[0]);
    chunk(&mut out, b"IDAT", &z);
    chunk(&mut out, b"IEND", &[]);
    out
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
    let mut c = !0u32;
    for &b in data {
        c ^= u32::from(b);
        for _ in 0..8 {
            c = if c & 1 == 1 { 0xEDB8_8320 ^ (c >> 1) } else { c >> 1 };
        }
    }
    !c
}

fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for &x in data {
        a = (a + u32::from(x)) % 65_521;
        b = (b + a) % 65_521;
    }
    (b << 16) | a
}

/// A decoded image: `channels` samples per pixel (1 grey, 2 grey + alpha,
/// 3 RGB, 4 RGBA), row by row from the top, each 0 ..= 65535 as stored
/// (no colour conversion: an sRGB file's samples are still sRGB-encoded).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Image {
    pub width: usize,
    pub height: usize,
    pub channels: usize,
    pub samples: Vec<u16>,
}

impl Image {
    /// Sample `c` of pixel (x, y), 0 .. 1.
    pub fn at(&self, x: usize, y: usize, c: usize) -> f32 {
        f32::from(self.samples[(y * self.width + x) * self.channels + c]) / 65535.0
    }
}

/// Largest side a decoded image may have (a 16K texture is beyond any set).
const MAX_SIDE: u32 = 16_384;

/// Decode a PNG file (see the module docs for what is read).
pub fn decode_png(file: &[u8]) -> Result<Image, String> {
    if !file.starts_with(b"\x89PNG\r\n\x1a\n") {
        return Err("not a PNG file".into());
    }
    let mut at = 8;
    let mut header = None;
    let mut palette: Vec<[u16; 4]> = Vec::new();
    let mut transparency: Vec<u8> = Vec::new();
    let mut z = Vec::new();
    loop {
        let len = file.get(at..at + 4).ok_or("PNG: truncated")?;
        let len = u32::from_be_bytes(len.try_into().expect("4 bytes")) as usize;
        let body = file.get(at + 4..at + 8 + len).ok_or("PNG: truncated chunk")?;
        let crc = file.get(at + 8 + len..at + 12 + len).ok_or("PNG: truncated chunk")?;
        if crc32(body) != u32::from_be_bytes(crc.try_into().expect("4 bytes")) {
            return Err(format!("PNG: bad CRC in {} chunk", String::from_utf8_lossy(&body[..4])));
        }
        let (kind, data) = body.split_at(4);
        match kind {
            b"IHDR" if data.len() == 13 => header = Some(Header::parse(data)?),
            b"PLTE" => palette = data.as_chunks::<3>().0.iter().map(|c| [c[0], c[1], c[2], 255].map(|v| u16::from(v) * 257)).collect(),
            b"tRNS" => transparency = data.to_vec(),
            b"IDAT" => z.extend_from_slice(data),
            b"IEND" => break,
            _ if kind[0].is_ascii_uppercase() && kind != b"IHDR" => {
                return Err(format!("PNG: unknown critical chunk {}", String::from_utf8_lossy(kind)));
            }
            b"IHDR" => return Err("PNG: bad IHDR".into()),
            _ => {}
        }
        at += 12 + len;
    }
    let h = header.ok_or("PNG: no IHDR")?;
    let raw = inflate_zlib(&z)?;
    let rows = h.unfilter(&raw)?;
    let (w, ht) = (h.width as usize, h.height as usize);
    let depth = u32::from(h.depth);
    let max = (1u32 << depth) - 1;
    // Sample k of a row, at the file's depth.
    let sample = |row: &[u8], k: usize| -> u32 {
        match depth {
            16 => u32::from(u16::from_be_bytes([row[2 * k], row[2 * k + 1]])),
            8 => u32::from(row[k]),
            d => {
                let bit = k * d as usize;
                (u32::from(row[bit / 8]) >> (8 - d as usize - bit % 8)) & max
            }
        }
    };
    let scale = |v: u32| (v * 65535 / max) as u16;
    if h.colour == 3 {
        if palette.is_empty() {
            return Err("PNG: palette image without PLTE".into());
        }
        for (entry, &a) in palette.iter_mut().zip(&transparency) {
            entry[3] = u16::from(a) * 257;
        }
        let channels = if transparency.is_empty() { 3 } else { 4 };
        let mut samples = Vec::with_capacity(w * ht * channels);
        for row in &rows {
            for x in 0..w {
                let entry = palette.get(sample(row, x) as usize).ok_or("PNG: palette index out of range")?;
                samples.extend_from_slice(&entry[..channels]);
            }
        }
        return Ok(Image { width: w, height: ht, channels, samples });
    }
    let channels = h.channels();
    let mut samples = Vec::with_capacity(w * ht * channels);
    for row in &rows {
        samples.extend((0..w * channels).map(|k| scale(sample(row, k))));
    }
    Ok(Image { width: w, height: ht, channels, samples })
}

/// What IHDR says.
struct Header {
    width: u32,
    height: u32,
    depth: u8,
    colour: u8,
}

impl Header {
    fn parse(d: &[u8]) -> Result<Self, String> {
        let width = u32::from_be_bytes(d[0..4].try_into().expect("4 bytes"));
        let height = u32::from_be_bytes(d[4..8].try_into().expect("4 bytes"));
        let h = Self { width, height, depth: d[8], colour: d[9] };
        let depth_ok = match h.colour {
            0 => matches!(h.depth, 1 | 2 | 4 | 8 | 16),
            3 => matches!(h.depth, 1 | 2 | 4 | 8),
            2 | 4 | 6 => matches!(h.depth, 8 | 16),
            _ => false,
        };
        if !depth_ok {
            return Err(format!("PNG: colour type {} at {} bits is not valid", h.colour, h.depth));
        }
        if d[10] != 0 || d[11] != 0 {
            return Err("PNG: unknown compression or filter method".into());
        }
        if d[12] != 0 {
            return Err("PNG: interlaced files are not supported (save it without interlacing)".into());
        }
        if !(1..=MAX_SIDE).contains(&width) || !(1..=MAX_SIDE).contains(&height) {
            return Err(format!("PNG: {width} x {height} is outside 1 .. {MAX_SIDE} per side"));
        }
        Ok(h)
    }

    fn channels(&self) -> usize {
        match self.colour {
            0 | 3 => 1,
            4 => 2,
            2 => 3,
            _ => 4,
        }
    }

    /// The scanlines with their filters undone.
    fn unfilter(&self, raw: &[u8]) -> Result<Vec<Vec<u8>>, String> {
        let bits = self.channels() * usize::from(self.depth);
        let stride = (self.width as usize * bits).div_ceil(8);
        // Bytes back to the same sample of the previous pixel (at least 1).
        let bpp = bits.div_ceil(8);
        let height = self.height as usize;
        if raw.len() != (stride + 1) * height {
            return Err(format!("PNG: image data is {} bytes, expected {}", raw.len(), (stride + 1) * height));
        }
        let mut rows: Vec<Vec<u8>> = Vec::with_capacity(height);
        let zero = vec![0u8; stride];
        for (y, line) in raw.chunks_exact(stride + 1).enumerate() {
            let (filter, data) = (line[0], &line[1..]);
            let prior = if y == 0 { &zero } else { &rows[y - 1] };
            let mut row = data.to_vec();
            for i in 0..stride {
                let a = if i >= bpp { row[i - bpp] } else { 0 };
                let b = prior[i];
                let c = if i >= bpp { prior[i - bpp] } else { 0 };
                let predict = match filter {
                    0 => 0,
                    1 => a,
                    2 => b,
                    3 => ((u16::from(a) + u16::from(b)) / 2) as u8,
                    4 => paeth(a, b, c),
                    f => return Err(format!("PNG: unknown filter type {f} on row {y}")),
                };
                row[i] = row[i].wrapping_add(predict);
            }
            rows.push(row);
        }
        Ok(rows)
    }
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

/// Inflate a zlib stream (RFC 1950/1951), checking its Adler-32.
pub fn inflate_zlib(z: &[u8]) -> Result<Vec<u8>, String> {
    if z.len() < 6 || (u16::from(z[0]) << 8 | u16::from(z[1])) % 31 != 0 || z[0] & 0x0f != 8 {
        return Err("zlib: bad header".into());
    }
    if z[1] & 0x20 != 0 {
        return Err("zlib: preset dictionary not supported".into());
    }
    let (out, used) = inflate(&z[2..])?;
    let tail = z.get(2 + used..2 + used + 4).ok_or("zlib: missing checksum")?;
    if adler32(&out) != u32::from_be_bytes(tail.try_into().expect("4 bytes")) {
        return Err("zlib: checksum mismatch".into());
    }
    Ok(out)
}

/// Bits least significant first, as deflate packs them. Past the end it
/// reads zeros; [`Bits::used`] tells whether that happened.
struct Bits<'a> {
    src: &'a [u8],
    pos: usize,
    buf: u64,
    count: u32,
}

impl Bits<'_> {
    fn refill(&mut self) {
        while self.count <= 56 {
            let byte = self.src.get(self.pos).copied().unwrap_or(0);
            self.buf |= u64::from(byte) << self.count;
            self.pos += 1;
            self.count += 8;
        }
    }

    fn bits(&mut self, n: u32) -> u32 {
        if self.count < n {
            self.refill();
        }
        let v = (self.buf & ((1u64 << n) - 1)) as u32;
        self.buf >>= n;
        self.count -= n;
        v
    }

    /// Whole bytes consumed so far, or an error past the end of the data.
    fn used(&self) -> Result<usize, String> {
        let bytes = (self.pos * 8 - self.count as usize).div_ceil(8);
        if bytes > self.src.len() { Err("deflate: data ends early".into()) } else { Ok(bytes) }
    }

    fn decode(&mut self, h: &Huffman) -> Result<usize, String> {
        if self.count < 15 {
            self.refill();
        }
        let e = h.table[(self.buf & 0x7fff) as usize];
        if e == 0 {
            return Err("deflate: invalid Huffman code".into());
        }
        let len = u32::from(e & 15);
        self.buf >>= len;
        self.count -= len;
        Ok(usize::from(e >> 4))
    }
}

/// A canonical Huffman code as a table on the next 15 bits: entry =
/// symbol << 4 | code length, 0 where no code matches.
struct Huffman {
    table: Vec<u16>,
}

impl Huffman {
    fn new(lengths: &[u8]) -> Result<Self, String> {
        let mut count = [0u16; 16];
        for &l in lengths {
            count[usize::from(l)] += 1;
        }
        count[0] = 0;
        let mut next = [0u32; 16];
        let mut code = 0u32;
        for len in 1..16 {
            code = (code + u32::from(count[len - 1])) << 1;
            next[len] = code;
            if code + u32::from(count[len]) > 1 << len {
                return Err("deflate: over-subscribed Huffman code".into());
            }
        }
        let mut table = vec![0u16; 1 << 15];
        for (sym, &len) in lengths.iter().enumerate() {
            if len == 0 {
                continue;
            }
            let len = usize::from(len);
            let c = next[len];
            next[len] += 1;
            let rev = (c.reverse_bits() >> (32 - len)) as usize;
            let entry = (sym as u16) << 4 | len as u16;
            for i in (rev..1 << 15).step_by(1 << len) {
                table[i] = entry;
            }
        }
        Ok(Self { table })
    }
}

const LENGTH_BASE: [u16; 29] = [3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258];
const LENGTH_EXTRA: [u8; 29] = [0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0];
const DIST_BASE: [u16; 30] =
    [1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577];
const DIST_EXTRA: [u8; 30] = [0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13];

/// Inflate raw deflate data: the output and the bytes it took.
fn inflate(src: &[u8]) -> Result<(Vec<u8>, usize), String> {
    let mut b = Bits { src, pos: 0, buf: 0, count: 0 };
    let mut out: Vec<u8> = Vec::with_capacity(src.len() * 3);
    loop {
        let last = b.bits(1) == 1;
        match b.bits(2) {
            0 => {
                // Stored: to the byte boundary, then LEN, NLEN and the bytes.
                let skip = b.count % 8;
                b.bits(skip);
                let (len, nlen) = (b.bits(16), b.bits(16));
                if len != !nlen & 0xffff {
                    return Err("deflate: stored block length check failed".into());
                }
                for _ in 0..len {
                    out.push(b.bits(8) as u8);
                }
            }
            1 => {
                let mut lengths = [0u8; 288];
                lengths[..144].fill(8);
                lengths[144..256].fill(9);
                lengths[256..280].fill(7);
                lengths[280..].fill(8);
                let lit = Huffman::new(&lengths)?;
                let dist = Huffman::new(&[5u8; 30])?;
                block(&mut b, &mut out, &lit, &dist)?;
            }
            2 => {
                let (lit, dist) = dynamic_codes(&mut b)?;
                block(&mut b, &mut out, &lit, &dist)?;
            }
            _ => return Err("deflate: invalid block type".into()),
        }
        b.used()?;
        if last {
            return Ok((out, b.used()?));
        }
    }
}

fn dynamic_codes(b: &mut Bits) -> Result<(Huffman, Huffman), String> {
    const ORDER: [usize; 19] = [16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15];
    let hlit = b.bits(5) as usize + 257;
    let hdist = b.bits(5) as usize + 1;
    let hclen = b.bits(4) as usize + 4;
    let mut cl = [0u8; 19];
    for &k in &ORDER[..hclen] {
        cl[k] = b.bits(3) as u8;
    }
    let cl = Huffman::new(&cl)?;
    let mut lengths = vec![0u8; hlit + hdist];
    let mut i = 0;
    while i < lengths.len() {
        let (value, repeat) = match b.decode(&cl)? {
            s @ 0..=15 => (s as u8, 1),
            16 => (*lengths[..i].last().ok_or("deflate: repeat with no previous length")?, 3 + b.bits(2) as usize),
            17 => (0, 3 + b.bits(3) as usize),
            _ => (0, 11 + b.bits(7) as usize),
        };
        if i + repeat > lengths.len() {
            return Err("deflate: code lengths overrun".into());
        }
        lengths[i..i + repeat].fill(value);
        i += repeat;
    }
    if lengths[256] == 0 {
        return Err("deflate: no end-of-block code".into());
    }
    Ok((Huffman::new(&lengths[..hlit])?, Huffman::new(&lengths[hlit..])?))
}

fn block(b: &mut Bits, out: &mut Vec<u8>, lit: &Huffman, dist: &Huffman) -> Result<(), String> {
    loop {
        match b.decode(lit)? {
            s @ 0..=255 => out.push(s as u8),
            256 => return Ok(()),
            s @ 257..=285 => {
                let k = s - 257;
                let len = usize::from(LENGTH_BASE[k]) + b.bits(u32::from(LENGTH_EXTRA[k])) as usize;
                let d = b.decode(dist)?;
                if d >= 30 {
                    return Err("deflate: invalid distance code".into());
                }
                let back = usize::from(DIST_BASE[d]) + b.bits(u32::from(DIST_EXTRA[d])) as usize;
                if back > out.len() {
                    return Err("deflate: distance before the start".into());
                }
                let from = out.len() - back;
                if back >= len {
                    out.extend_from_within(from..from + len);
                } else {
                    for j in 0..len {
                        out.push(out[from + j]);
                    }
                }
            }
            _ => return Err("deflate: invalid length code".into()),
        }
        if b.pos > b.src.len() + 16 {
            return Err("deflate: data ends early".into());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn checksums_match_reference_values() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32(b"IEND"), 0xAE42_6082);
        assert_eq!(adler32(b"Wikipedia"), 0x11E6_0398);
    }

    #[test]
    fn png_layout_and_stored_blocks() {
        // 200 x 100 RGBA: 80100 raw bytes, so two stored blocks.
        let (w, h) = (200u32, 100u32);
        let px: Vec<u8> = (0..w * h * 4).map(|i| (i % 251) as u8).collect();
        let png = encode_png(w, h, &px);
        assert_eq!(&png[..8], b"\x89PNG\r\n\x1a\n");
        assert_eq!(&png[12..16], b"IHDR");
        assert_eq!(u32::from_be_bytes(png[16..20].try_into().unwrap()), w);
        assert_eq!(u32::from_be_bytes(png[20..24].try_into().unwrap()), h);
        assert_eq!(&png[png.len() - 12..], b"\0\0\0\0IEND\xAE\x42\x60\x82");
        // Walk the chunks, checking each CRC, and inflate the stored blocks.
        let mut i = 8;
        let mut z = Vec::new();
        while i < png.len() {
            let len = u32::from_be_bytes(png[i..i + 4].try_into().unwrap()) as usize;
            let body = &png[i + 4..i + 8 + len];
            assert_eq!(crc32(body), u32::from_be_bytes(png[i + 8 + len..i + 12 + len].try_into().unwrap()));
            if &body[..4] == b"IDAT" {
                z.extend_from_slice(&body[4..]);
            }
            i += 12 + len;
        }
        let mut raw = Vec::new();
        let mut j = 2;
        loop {
            let last = z[j] == 1;
            let len = u16::from_le_bytes([z[j + 1], z[j + 2]]) as usize;
            assert_eq!(u16::from_le_bytes([z[j + 3], z[j + 4]]), !(len as u16));
            raw.extend_from_slice(&z[j + 5..j + 5 + len]);
            j += 5 + len;
            if last {
                break;
            }
        }
        assert_eq!(raw.len(), (w as usize * 4 + 1) * h as usize);
        assert_eq!(adler32(&raw).to_be_bytes(), z[j..j + 4]);
        let row = w as usize * 4;
        assert_eq!(raw[0], 0);
        assert_eq!(&raw[1 + row + 1..][..row], &px[row..2 * row]);
    }

    #[test]
    fn reads_back_what_it_writes() {
        let (w, h) = (300u32, 230u32);
        let px: Vec<u8> = (0..w * h * 4).map(|i| (i * 7 % 253) as u8).collect();
        let img = decode_png(&encode_png(w, h, &px)).unwrap();
        assert_eq!((img.width, img.height, img.channels), (300, 230, 4));
        assert!(img.samples.iter().zip(&px).all(|(&s, &p)| s == u16::from(p) * 257));
    }

    /// Files from zlib (Python's), one per colour type and depth, through
    /// stored, fixed and dynamic blocks and every row filter (row y uses
    /// filter y % 5), split over two IDAT chunks. Their samples follow a
    /// formula (see `testdata/`'s generator, described here):
    /// (x 37 + y 91 + c 53 + 11) mod 2^d, at 16 bits
    /// ((x 37 + y 91 + c 53) 251 + 7) mod 65536; palette images index
    /// (x + 2y) mod 16 into (16i, 255 - 8i, 3i), alpha 60i for the first 4.
    #[test]
    fn reads_every_colour_type_depth_and_filter() {
        let files: [(&str, &[u8], usize, u32); 8] = [
            ("grey1", include_bytes!("testdata/grey1.png"), 1, 1),
            ("grey4", include_bytes!("testdata/grey4.png"), 1, 4),
            ("grey16", include_bytes!("testdata/grey16.png"), 1, 16),
            ("grey_alpha8", include_bytes!("testdata/grey_alpha8.png"), 2, 8),
            ("rgb8", include_bytes!("testdata/rgb8.png"), 3, 8),
            ("rgb16", include_bytes!("testdata/rgb16.png"), 3, 16),
            ("rgba8", include_bytes!("testdata/rgba8.png"), 4, 8),
            ("rgba16", include_bytes!("testdata/rgba16.png"), 4, 16),
        ];
        for (name, file, channels, depth) in files {
            let img = decode_png(file).unwrap_or_else(|e| panic!("{name}: {e}"));
            assert_eq!((img.width, img.height, img.channels), (7, 5, channels), "{name}");
            for y in 0..5 {
                for x in 0..7 {
                    for c in 0..channels {
                        let v = (x * 37 + y * 91 + c * 53) as u32;
                        let want = if depth == 16 { ((v * 251 + 7) % 65536) as u16 } else { ((v + 11) % (1 << depth) * 65535 / ((1 << depth) - 1)) as u16 };
                        assert_eq!(img.samples[(y * 7 + x) * channels + c], want, "{name} ({x}, {y}) channel {c}");
                    }
                }
            }
        }
        let img = decode_png(include_bytes!("testdata/palette4.png")).unwrap();
        assert_eq!(img.channels, 4);
        for y in 0..5 {
            for x in 0..7 {
                let i = (x + 2 * y) % 16;
                let alpha = if i < 4 { 60 * i } else { 255 };
                let want = [16 * i, 255 - 8 * i, 3 * i, alpha].map(|v| v as u16 * 257);
                assert_eq!(img.samples[(y * 7 + x) * 4..][..4], want, "palette ({x}, {y})");
            }
        }
    }

    /// Long back-references (matches overlapping their own output) through
    /// dynamic Huffman codes.
    #[test]
    fn inflates_long_matches() {
        let out = inflate_zlib(include_bytes!("testdata/repeats.zlib")).unwrap();
        assert_eq!(out.len(), 200_000);
        assert!(out.iter().enumerate().all(|(i, &b)| b == (i * 7 / 300 % 256) as u8));
    }

    #[test]
    fn refuses_broken_files() {
        let good = encode_png(4, 4, &[9; 64]);
        assert!(decode_png(&good[1..]).is_err());
        let mut bad_crc = good.clone();
        bad_crc[20] ^= 1;
        assert!(decode_png(&bad_crc).unwrap_err().contains("CRC"));
        assert!(decode_png(&good[..good.len() - 20]).is_err());
        let mut z = include_bytes!("testdata/repeats.zlib").to_vec();
        z.truncate(z.len() / 2);
        assert!(inflate_zlib(&z).is_err());
        let mut z = include_bytes!("testdata/repeats.zlib").to_vec();
        let n = z.len();
        z[n - 1] ^= 1;
        assert!(inflate_zlib(&z).unwrap_err().contains("checksum"));
    }
}
