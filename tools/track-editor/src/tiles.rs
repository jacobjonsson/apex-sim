//! Map tiles in the track frame, cut from the raw rasters on the source
//! grid (the frame is the grid shifted, so no reprojection).
//!
//! Tile scheme: level `z` has `2^-z` metres a pixel (z = 0: 1 m, z = 2:
//! 0.25 m, z = -3: 8 m); a tile is [`TILE`] pixels square, and tile (tx,
//! ty) covers x in [tx, tx + 1) * TILE * res and y in [ty, ty + 1) * TILE *
//! res, its first image row at the north (largest y).

use apex_track_import::geotiff::Photo;

/// Pixels a tile side.
pub const TILE: usize = 256;

/// Metres a pixel at level `z`.
pub fn resolution(z: i32) -> f64 {
    2f64.powi(-z)
}

/// The grid position of a tile pixel's centre: tile (tx, ty) at level z,
/// pixel (col, row), the frame's origin on the grid.
pub fn pixel_centre(z: i32, tx: i64, ty: i64, col: usize, row: usize, origin: [f64; 2]) -> [f64; 2] {
    let res = resolution(z);
    let x = (tx as f64 * TILE as f64 + col as f64 + 0.5) * res;
    let y = ((ty + 1) as f64 * TILE as f64 - row as f64 - 0.5) * res;
    [origin[0] + x, origin[1] + y]
}

/// An RGBA tile of the photo (transparent outside it), bilinear between
/// its pixels, averaged over the tile pixel's footprint when that is
/// larger than a photo pixel.
pub fn photo_tile(photo: &Photo, z: i32, tx: i64, ty: i64, origin: [f64; 2]) -> Vec<u8> {
    let res = resolution(z);
    // Samples per tile pixel side when zoomed out past the photo's pixels.
    let k = ((res / photo.pixel).round() as usize).clamp(1, 8);
    let mut rgba = vec![0u8; TILE * TILE * 4];
    for row in 0..TILE {
        for col in 0..TILE {
            let [e, n] = pixel_centre(z, tx, ty, col, row, origin);
            let (mut acc, mut count) = ([0u32; 3], 0u32);
            for a in 0..k {
                for b in 0..k {
                    let de = ((a as f64 + 0.5) / k as f64 - 0.5) * res;
                    let dn = ((b as f64 + 0.5) / k as f64 - 0.5) * res;
                    if let Some(p) = bilinear(photo, e + de, n + dn) {
                        for c in 0..3 {
                            acc[c] += u32::from(p[c]);
                        }
                        count += 1;
                    }
                }
            }
            let o = 4 * (row * TILE + col);
            for c in 0..3 {
                if let Some(v) = acc[c].checked_div(count) {
                    rgba[o + c] = v as u8;
                    rgba[o + 3] = 255;
                }
            }
        }
    }
    rgba
}

/// The photo's colour at a grid position, bilinear between pixel centres.
fn bilinear(p: &Photo, e: f64, n: f64) -> Option<[u8; 3]> {
    let fc = (e - p.origin.0) / p.pixel - 0.5;
    let fr = (p.origin.1 - n) / p.pixel - 0.5;
    if fc < -0.5 || fr < -0.5 || fc > p.cols as f64 - 0.5 || fr > p.rows as f64 - 0.5 {
        return None;
    }
    let (c0, r0) = (fc.floor().max(0.0) as usize, fr.floor().max(0.0) as usize);
    let (c1, r1) = ((c0 + 1).min(p.cols - 1), (r0 + 1).min(p.rows - 1));
    let (tc, tr) = ((fc - c0 as f64).clamp(0.0, 1.0), (fr - r0 as f64).clamp(0.0, 1.0));
    let px = |c: usize, r: usize, k: usize| f64::from(p.rgb[3 * (r * p.cols + c) + k]);
    let mut out = [0u8; 3];
    for (k, o) in out.iter_mut().enumerate() {
        let top = px(c0, r0, k) * (1.0 - tc) + px(c1, r0, k) * tc;
        let bottom = px(c0, r1, k) * (1.0 - tc) + px(c1, r1, k) * tc;
        *o = (top * (1.0 - tr) + bottom * tr).round() as u8;
    }
    Some(out)
}

/// An 8-bit RGBA PNG (stored deflate blocks: fast, not small).
pub fn png_rgba(w: usize, h: usize, rgba: &[u8]) -> Vec<u8> {
    let mut raw = Vec::with_capacity(h * (4 * w + 1));
    for row in rgba.chunks(4 * w) {
        raw.push(0);
        raw.extend_from_slice(row);
    }
    let mut z = vec![0x78, 0x01];
    let blocks: Vec<&[u8]> = raw.chunks(65_535).collect();
    for (k, block) in blocks.iter().enumerate() {
        z.push(u8::from(k + 1 == blocks.len()));
        let len = block.len() as u16;
        z.extend(len.to_le_bytes());
        z.extend((!len).to_le_bytes());
        z.extend_from_slice(block);
    }
    z.extend(adler32(&raw).to_be_bytes());
    let mut out = vec![0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A];
    let mut chunk = |kind: &[u8; 4], data: &[u8]| {
        out.extend((data.len() as u32).to_be_bytes());
        let mut body = kind.to_vec();
        body.extend_from_slice(data);
        out.extend_from_slice(&body);
        out.extend(crc32(&body).to_be_bytes());
    };
    let mut ihdr = Vec::new();
    ihdr.extend((w as u32).to_be_bytes());
    ihdr.extend((h as u32).to_be_bytes());
    ihdr.extend([8, 6, 0, 0, 0]);
    chunk(b"IHDR", &ihdr);
    chunk(b"IDAT", &z);
    chunk(b"IEND", &[]);
    out
}

fn adler32(bytes: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for chunk in bytes.chunks(5552) {
        for &x in chunk {
            a += u32::from(x);
            b += a;
        }
        a %= 65521;
        b %= 65521;
    }
    (b << 16) | a
}

fn crc32(bytes: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &b in bytes {
        c ^= u32::from(b);
        for _ in 0..8 {
            c = if c & 1 != 0 { 0xEDB8_8320 ^ (c >> 1) } else { c >> 1 };
        }
    }
    !c
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Tile (0, 0) at level 0 starts at the frame's origin, rows from the north.
    #[test]
    fn tile_pixels_sit_on_the_frame() {
        assert_eq!(pixel_centre(0, 0, 0, 0, 255, [100.0, 200.0]), [100.5, 200.5]);
        assert_eq!(pixel_centre(0, 0, 0, 0, 0, [0.0, 0.0]), [0.5, 255.5]);
        assert_eq!(pixel_centre(1, -1, 0, 0, 0, [0.0, 0.0]), [-127.75, 127.75]);
    }

    /// A photo pixel's colour comes back at its centre; outside is clear.
    #[test]
    fn photo_tiles_sample_the_photo() {
        let mut p = Photo::blank(4, 4, (0.0, 4.0), 1.0, None);
        for v in p.rgb.chunks_mut(3) {
            v.copy_from_slice(&[10, 20, 30]);
        }
        let t = photo_tile(&p, 0, 0, 0, [0.0, 0.0]);
        // Rows 252..256 cover y 4..0 on the grid.
        let o = 4 * (253 * TILE + 1);
        assert_eq!(&t[o..o + 4], &[10, 20, 30, 255]);
        assert_eq!(t[3], 0);
        let png = png_rgba(TILE, TILE, &t);
        assert_eq!(&png[1..4], b"PNG");
    }
}
