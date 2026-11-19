//! Pictures made from other pictures: the importer's straightened kerb and
//! run-off strips (`kerbs.png`, `runoff.png`) cropped to a stretch of the
//! lap (`track-editor kerbs --from --to`), and the preview's per-edit
//! pictures laid on one contact sheet (`edits/all.png`).
//!
//! The straightened strips (`apex_track_import::kerbs::straightened`,
//! `runoff::straightened`) lay the lap in rows of [`ROW_M`] metres,
//! [`PX_ALONG`] metres a pixel along: lap distance s is on row
//! `floor(s / 500)`, column `(s - 500 * row) / 0.5`. Each row is a band of
//! the image's height over the row count: the left side above (outside at
//! the top), the right below, ticks every 50 m at the band's foot.

use crate::draw::{Canvas, Rgba};
use std::path::Path;

/// Metres of lap a row of a straightened strip holds.
pub const ROW_M: f64 = 500.0;
/// Metres along the lap a pixel of a straightened strip.
pub const PX_ALONG: f64 = 0.5;
/// Pixels between pieces of a crop.
const GAP: usize = 6;
/// The label strip over each piece [px, before zoom].
const LABEL: usize = 12;
const BACKGROUND: Rgba = [16, 16, 18, 255];
const INK: Rgba = [235, 235, 235, 255];

/// An 8-bit RGB or RGBA PNG (as `diagnostics::png` and `tiles::png_rgba`
/// write them; any filter), as RGBA.
pub fn read_png(bytes: &[u8]) -> Result<Canvas, String> {
    if bytes.len() < 8 || bytes[..8] != [0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A] {
        return Err("not a PNG".into());
    }
    let (mut w, mut h, mut channels) = (0usize, 0usize, 0usize);
    let mut z = Vec::new();
    let mut at = 8;
    while at + 8 <= bytes.len() {
        let len = u32::from_be_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]]) as usize;
        let kind = &bytes[at + 4..at + 8];
        let data = bytes.get(at + 8..at + 8 + len).ok_or("a PNG chunk runs past the end")?;
        match kind {
            b"IHDR" => {
                w = u32::from_be_bytes([data[0], data[1], data[2], data[3]]) as usize;
                h = u32::from_be_bytes([data[4], data[5], data[6], data[7]]) as usize;
                channels = match (data[8], data[9], data[12]) {
                    (8, 2, 0) => 3,
                    (8, 6, 0) => 4,
                    (d, c, i) => return Err(format!("PNG bit depth {d}, colour type {c}, interlace {i}: only 8-bit RGB or RGBA, not interlaced")),
                };
            }
            b"IDAT" => z.extend_from_slice(data),
            b"IEND" => break,
            _ => {}
        }
        at += 12 + len;
    }
    if w == 0 || h == 0 {
        return Err("a PNG without its header".into());
    }
    let stride = w * channels;
    let raw = apex_track_import::inflate::zlib(&z, h * (stride + 1))?;
    if raw.len() < h * (stride + 1) {
        return Err("a PNG shorter than its header says".into());
    }
    let mut px = vec![0u8; h * stride];
    for y in 0..h {
        let filter = raw[y * (stride + 1)];
        let line = &raw[y * (stride + 1) + 1..(y + 1) * (stride + 1)];
        for x in 0..stride {
            let a = if x >= channels { px[y * stride + x - channels] } else { 0 };
            let b = if y > 0 { px[(y - 1) * stride + x] } else { 0 };
            let c = if x >= channels && y > 0 { px[(y - 1) * stride + x - channels] } else { 0 };
            let pred = match filter {
                0 => 0,
                1 => a,
                2 => b,
                3 => ((u16::from(a) + u16::from(b)) / 2) as u8,
                4 => {
                    let p = i16::from(a) + i16::from(b) - i16::from(c);
                    let (pa, pb, pc) = ((p - i16::from(a)).abs(), (p - i16::from(b)).abs(), (p - i16::from(c)).abs());
                    if pa <= pb && pa <= pc { a } else if pb <= pc { b } else { c }
                }
                f => return Err(format!("PNG filter {f}")),
            };
            px[y * stride + x] = line[x].wrapping_add(pred);
        }
    }
    let mut out = Canvas::new(w, h, [0, 0, 0, 255]);
    for (k, p) in px.chunks(channels).enumerate() {
        out.rgba[4 * k..4 * k + 3].copy_from_slice(&p[..3]);
        out.rgba[4 * k + 3] = if channels == 4 { p[3] } else { 255 };
    }
    Ok(out)
}

/// The pieces of a straightened strip that hold lap distances `from` to
/// `to` (`to` below `from`: across the start line) on a lap of `length`:
/// (row, first column, columns, s at the first column) each.
pub fn pieces(length: f64, from: f64, to: f64) -> Vec<(usize, usize, usize, f64)> {
    let per_row = (ROW_M / PX_ALONG).round() as usize;
    let (a, b) = (from.rem_euclid(length), to.rem_euclid(length));
    let spans = if b >= a { vec![(a, b)] } else { vec![(a, length), (0.0, b)] };
    let mut out = Vec::new();
    for (a, b) in spans {
        let mut s = a;
        while s < b - 1e-9 {
            let row = (s / ROW_M).floor() as usize;
            let end = b.min((row + 1) as f64 * ROW_M);
            let c0 = ((s - row as f64 * ROW_M) / PX_ALONG).floor() as usize;
            let c1 = (((end - row as f64 * ROW_M) / PX_ALONG).ceil() as usize).clamp(c0 + 1, per_row);
            out.push((row, c0, c1 - c0, row as f64 * ROW_M + c0 as f64 * PX_ALONG));
            s = end;
        }
    }
    out
}

/// A stretch of a straightened strip (`img`, of a lap of `length`): its
/// pieces one under another, each with a label strip over it marking s
/// every 50 m, zoomed (nearest pixel, 4x at most) to fit `max` px either
/// way, or shrunk to fit. An error if the image is not laid out as a strip
/// of this lap.
pub fn crop(img: &Canvas, length: f64, from: f64, to: f64, max: usize) -> Result<Canvas, String> {
    let rows = (length / ROW_M).ceil() as usize;
    let per_row = (ROW_M / PX_ALONG).round() as usize;
    if img.w != per_row || rows == 0 || !img.h.is_multiple_of(rows) {
        return Err(format!("{} x {} px is not a strip of {rows} rows of {per_row} px (a lap of {length:.1} m)", img.w, img.h));
    }
    let band = img.h / rows;
    let ps = pieces(length, from, to);
    let widest = ps.iter().map(|p| p.2).max().unwrap_or(1);
    let tall = ps.len() * (LABEL + band + GAP) + GAP;
    let zoom = (max / widest).min(max / tall).clamp(1, 4);
    let w = widest * zoom;
    let h = ps.len() * ((LABEL + band) * zoom + GAP) + GAP;
    let mut c = Canvas::new(w, h, BACKGROUND);
    let mut y = GAP;
    for &(row, c0, n, s0) in &ps {
        // s every 50 m over the piece, where the strip's ticks are.
        let first = (s0 / 50.0).ceil() * 50.0;
        let mut s = first;
        while s < s0 + n as f64 * PX_ALONG {
            let x = ((s - s0) / PX_ALONG) * zoom as f64;
            c.rect(x, y as f64, 1.0, (LABEL * zoom) as f64, INK);
            c.text(x + 3.0, y as f64 + 2.0, zoom as f64, &format!("S {s:.0}"), INK, None);
            s += 50.0;
        }
        let top = y + LABEL * zoom;
        for yy in 0..band * zoom {
            let src_y = row * band + yy / zoom;
            for xx in 0..n * zoom {
                let src = 4 * (src_y * img.w + c0 + xx / zoom);
                let dst = 4 * ((top + yy) * w + xx);
                c.rgba[dst..dst + 4].copy_from_slice(&img.rgba[src..src + 4]);
            }
        }
        y = top + band * zoom + GAP;
    }
    let over = c.w.max(c.h).div_ceil(max);
    Ok(if over > 1 { shrink(&c, over) } else { c })
}

/// A picture scaled down by a whole factor (box filter).
pub fn shrink(img: &Canvas, factor: usize) -> Canvas {
    let f = factor.max(1);
    let (w, h) = (img.w / f, img.h / f);
    let mut c = Canvas::new(w.max(1), h.max(1), BACKGROUND);
    for y in 0..h {
        for x in 0..w {
            let mut sum = [0u32; 4];
            for dy in 0..f {
                for dx in 0..f {
                    let o = 4 * ((y * f + dy) * img.w + x * f + dx);
                    for k in 0..4 {
                        sum[k] += u32::from(img.rgba[o + k]);
                    }
                }
            }
            let d = 4 * (y * w + x);
            for k in 0..4 {
                c.rgba[d + k] = (sum[k] / (f * f) as u32) as u8;
            }
        }
    }
    c
}

/// Pictures (with a label each) laid in a grid on one sheet of at most
/// `max` px a side, each shrunk by the same whole factor so they fit.
pub fn contact_sheet(tiles: &[(String, Canvas)], max: usize) -> Canvas {
    let n = tiles.len().max(1);
    let cols = (n as f64).sqrt().ceil() as usize;
    let rows = n.div_ceil(cols);
    let side = tiles.iter().map(|(_, t)| t.w.max(t.h)).max().unwrap_or(1);
    let room = (max - GAP * (cols.max(rows) + 1)) / cols.max(rows);
    let factor = side.div_ceil(room.max(1)).max(1);
    let cell = side / factor;
    let label = 14;
    let mut c = Canvas::new(GAP + cols * (cell + GAP), GAP + rows * (cell + label + GAP), BACKGROUND);
    for (i, (name, t)) in tiles.iter().enumerate() {
        let (col, row) = (i % cols, i / cols);
        let (x, y) = (GAP + col * (cell + GAP), GAP + row * (cell + label + GAP));
        c.text(x as f64, y as f64 + 2.0, 1.0, &name.to_uppercase(), INK, None);
        let small = shrink(t, factor);
        for yy in 0..small.h.min(cell) {
            let src = &small.rgba[4 * yy * small.w..4 * (yy * small.w + small.w.min(cell))];
            let d = 4 * ((y + label + yy) * c.w + x);
            c.rgba[d..d + src.len()].copy_from_slice(src);
        }
    }
    c
}

pub fn write_png(path: &Path, c: &Canvas) -> Result<(), String> {
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    std::fs::write(path, crate::tiles::png_rgba(c.w, c.h, &c.rgba)).map_err(|e| format!("{}: {e}", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What the PNG writers write reads back (RGB from the importer, RGBA
    /// from the editor).
    #[test]
    fn pngs_read_back() {
        let rgb: Vec<u8> = (0..3 * 7 * 5).map(|k| (k * 13 % 251) as u8).collect();
        let c = read_png(&apex_track_import::diagnostics::png(7, 5, &rgb)).unwrap();
        assert_eq!((c.w, c.h), (7, 5));
        assert_eq!(&c.rgba[4 * 8..4 * 8 + 4], &[rgb[24], rgb[25], rgb[26], 255]);
        let mut a = Canvas::new(3, 2, [1, 2, 3, 4]);
        a.rgba[4] = 200;
        let back = read_png(&crate::tiles::png_rgba(3, 2, &a.rgba)).unwrap();
        assert_eq!(back.rgba, a.rgba);
    }

    /// A stretch maps to its rows and columns: 0.5 m a pixel, 500 m a row,
    /// split at a row's end and across the start line.
    #[test]
    fn stretches_of_a_strip() {
        assert_eq!(pieces(4446.0, 1300.0, 1700.0), vec![(2, 600, 400, 1300.0), (3, 0, 400, 1500.0)]);
        assert_eq!(pieces(4446.0, 4400.0, 100.0), vec![(8, 800, 92, 4400.0), (0, 0, 200, 0.0)]);
        assert_eq!(pieces(4446.0, 10.2, 10.4), vec![(0, 20, 1, 10.0)]);
        // A strip of a 1200 m lap (3 rows of 20 px): the crop's pixels are
        // the strip's.
        let mut img = Canvas::new(1000, 60, [0, 0, 0, 255]);
        for y in 0..60 {
            for x in 0..1000 {
                img.rgba[4 * (y * 1000 + x)] = (x % 256) as u8;
                img.rgba[4 * (y * 1000 + x) + 1] = y as u8;
            }
        }
        let c = crop(&img, 1200.0, 1100.0, 1150.0, 1000).unwrap();
        // 100 px zoomed 4x; the first strip row is row 2's (y 40).
        assert_eq!(c.w, 400);
        let at = |x: usize, y: usize| [c.rgba[4 * (y * c.w + x)], c.rgba[4 * (y * c.w + x) + 1]];
        assert_eq!(at(0, GAP + 4 * LABEL), [200, 40]);
        assert_eq!(at(7, GAP + 4 * LABEL + 9), [201, 42]);
        assert!(crop(&img, 4446.0, 0.0, 10.0, 1000).is_err());
    }

    #[test]
    fn sheets_fit() {
        let tiles: Vec<(String, Canvas)> = (0..23).map(|k| (format!("k{k}"), Canvas::new(800, 800, [9, 9, 9, 255]))).collect();
        let c = contact_sheet(&tiles, 2000);
        assert!(c.w <= 2000 && c.h <= 2000, "{} x {}", c.w, c.h);
        assert_eq!(shrink(&Canvas::new(10, 6, [100, 0, 0, 255]), 2).rgba[0..4], [100, 0, 0, 255]);
    }
}
