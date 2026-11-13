//! Minimal PNG writer for screenshots: 8-bit RGBA, stored (uncompressed)
//! deflate blocks. Larger files than a real encoder, but no dependency.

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
}
