//! Map layers in the track frame, cut from the raw rasters on the source
//! grid (the frame is the grid shifted, so no reprojection), as tiles for
//! the browser or one view for `track-editor render`.
//!
//! Tile scheme: level `z` has `2^-z` metres a pixel (z = 0: 1 m, z = 2:
//! 0.25 m, z = -3: 8 m); a tile is [`TILE`] pixels square, and tile (tx,
//! ty) covers x in [tx, tx + 1) * TILE * res and y in [ty, ty + 1) * TILE *
//! res, its first image row at the north (largest y).
//!
//! Every layer samples one level of its raster's mip pyramid (`rasters`):
//! the coarsest whose pixels are no larger than the view's. Opaque tiles
//! go out as JPEG (`jpeg_enc`), tiles with transparency as PNG.

use crate::rasters::{Pyramid, RgbPyramid};
use std::sync::Arc;

/// Pixels a tile side.
pub const TILE: usize = 256;

/// Lowest and highest tile level.
pub const LEVELS: std::ops::RangeInclusive<i32> = -6..=4;

/// Metres a pixel at level `z`.
pub fn resolution(z: i32) -> f64 {
    2f64.powi(-z)
}

/// A map layer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Layer {
    /// The aerial photo.
    Photo,
    /// The ground model lit from the north-west, heights x2.
    Hillshade,
    /// Surface minus ground (trees, buildings, barriers): 0.5 .. 25 m.
    Height,
    /// The photo's asphalt-ness band the edges are measured in.
    Asphalt,
    /// The ground model's slope, 0 .. 15 degrees.
    Slope,
    /// The built track's own heightmap, lit like `Hillshade`.
    Heightmap,
}

impl Layer {
    pub const ALL: [Self; 6] = [Self::Photo, Self::Hillshade, Self::Height, Self::Asphalt, Self::Slope, Self::Heightmap];

    pub fn parse(s: &str) -> Result<Self, String> {
        Self::ALL.into_iter().find(|l| l.name() == s).ok_or_else(|| format!("no layer {s:?} (photo, hillshade, height, asphalt, slope, heightmap)"))
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Photo => "photo",
            Self::Hillshade => "hillshade",
            Self::Height => "height",
            Self::Asphalt => "asphalt",
            Self::Slope => "slope",
            Self::Heightmap => "heightmap",
        }
    }
}

/// The rasters the layers are drawn from (those a track has), all on the
/// source grid.
#[derive(Debug, Clone, Default)]
pub struct Sources {
    pub photo: Option<Arc<RgbPyramid>>,
    pub dtm: Option<Arc<Pyramid>>,
    pub dsm: Option<Arc<Pyramid>>,
    /// The built track's heightmap, moved onto the grid.
    pub heightmap: Option<Arc<Pyramid>>,
    /// The photo's asphalt-ness band (its service's: PDOK's or IGN's).
    pub band: Option<fn([u8; 3]) -> f32>,
}

/// A north-up view: `w` x `h` pixels of `res` metres, its top-left corner
/// at track frame (x0, y1), the frame's origin at `origin` on the grid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct View {
    pub origin: [f64; 2],
    pub x0: f64,
    pub y1: f64,
    pub res: f64,
    pub w: usize,
    pub h: usize,
}

impl View {
    /// Tile (tx, ty) at level z.
    pub fn tile(z: i32, tx: i64, ty: i64, origin: [f64; 2]) -> Self {
        let res = resolution(z);
        let side = TILE as f64 * res;
        Self { origin, x0: tx as f64 * side, y1: (ty + 1) as f64 * side, res, w: TILE, h: TILE }
    }

    /// The grid position of pixel (col, row)'s centre.
    pub fn grid_at(&self, col: usize, row: usize) -> [f64; 2] {
        [self.origin[0] + self.x0 + (col as f64 + 0.5) * self.res, self.origin[1] + self.y1 - (row as f64 + 0.5) * self.res]
    }

    /// The pixel position (fractional, from the top-left corner) of a
    /// track frame point.
    pub fn px(self, x: f64, y: f64) -> [f64; 2] {
        [(x - self.x0) / self.res, (self.y1 - y) / self.res]
    }
}

/// A layer over a view as RGBA, transparent where it has no data; None
/// when the track has no raster for it.
pub fn render(layer: Layer, src: &Sources, v: &View) -> Option<Vec<u8>> {
    let mut rgba = vec![0u8; v.w * v.h * 4];
    let mut put = |f: &dyn Fn([f64; 2]) -> Option<[u8; 4]>| {
        for row in 0..v.h {
            for col in 0..v.w {
                if let Some(p) = f(v.grid_at(col, row)) {
                    let o = 4 * (row * v.w + col);
                    rgba[o..o + 4].copy_from_slice(&p);
                }
            }
        }
    };
    match layer {
        Layer::Photo => {
            let l = src.photo.as_ref()?.level(v.res);
            put(&|[e, n]| l.sample(e, n).map(|c| [c[0].round() as u8, c[1].round() as u8, c[2].round() as u8, 255]));
        }
        Layer::Asphalt => {
            let l = src.photo.as_ref()?.level(v.res);
            let white = apex_track_import::photo::BAND_WHITE as f32;
            let band = src.band.unwrap_or(apex_track_import::photo::asphaltness);
            put(&|[e, n]| {
                let c = l.sample(e, n)?;
                let band = band([c[0].round() as u8, c[1].round() as u8, c[2].round() as u8]);
                let g = (255.0 * (band / white).clamp(0.0, 1.0)).round() as u8;
                Some([g, g, g, 255])
            });
        }
        Layer::Hillshade | Layer::Heightmap | Layer::Slope => {
            let p = if layer == Layer::Heightmap { src.heightmap.as_ref()? } else { src.dtm.as_ref()? };
            let l = p.level(v.res);
            let d = v.res.max(l.pixel);
            put(&|[e, n]| {
                let gx = (f64::from(l.sample(e + d, n)?) - f64::from(l.sample(e - d, n)?)) / (2.0 * d);
                let gy = (f64::from(l.sample(e, n + d)?) - f64::from(l.sample(e, n - d)?)) / (2.0 * d);
                Some(if layer == Layer::Slope { slope_colour(gx.hypot(gy).atan().to_degrees()) } else { shade(gx, gy) })
            });
        }
        Layer::Height => {
            let (dtm, dsm) = (src.dtm.as_ref()?.level(v.res), src.dsm.as_ref()?.level(v.res));
            put(&|[e, n]| height_colour(f64::from(dsm.sample(e, n)? - dtm.sample(e, n)?)));
        }
    }
    Some(rgba)
}

/// Heights are drawn this many times steeper in the hillshade.
const EXAGGERATION: f64 = 2.0;

/// Grey for a gradient lit from the north-west, 45 degrees up.
fn shade(gx: f64, gy: f64) -> [u8; 4] {
    let (nx, ny, nz) = (-gx * EXAGGERATION, -gy * EXAGGERATION, 1.0);
    let norm = (nx * nx + ny * ny + nz * nz).sqrt();
    let h = std::f64::consts::FRAC_1_SQRT_2;
    // Towards the light: west and north, up.
    let (lx, ly, lz) = (-h * h, h * h, h);
    let lit = ((nx * lx + ny * ly + nz * lz) / norm).max(0.0);
    let g = (30.0 + 225.0 * lit).round().clamp(0.0, 255.0) as u8;
    [g, g, g, 255]
}

/// Linear between colour stops (value, rgb).
fn ramp(stops: &[(f64, [f64; 3])], v: f64) -> [u8; 3] {
    let k = stops.iter().position(|s| s.0 >= v).unwrap_or(stops.len() - 1);
    let (a, b) = if k == 0 { (stops[0], stops[0]) } else { (stops[k - 1], stops[k]) };
    let t = if b.0 > a.0 { ((v - a.0) / (b.0 - a.0)).clamp(0.0, 1.0) } else { 0.0 };
    let mut out = [0u8; 3];
    for (c, o) in out.iter_mut().enumerate() {
        *o = (a.1[c] + (b.1[c] - a.1[c]) * t).round() as u8;
    }
    out
}

/// Objects' height above the ground: clear below 0.5 m, then purple to
/// yellow up to 25 m.
pub const HEIGHT_FROM: f64 = 0.5;
fn height_colour(dh: f64) -> Option<[u8; 4]> {
    if dh.is_nan() || dh < HEIGHT_FROM {
        return None;
    }
    let c = ramp(&[(0.5, [68.0, 1.0, 84.0]), (3.0, [59.0, 82.0, 139.0]), (8.0, [33.0, 145.0, 140.0]), (15.0, [94.0, 201.0, 98.0]), (25.0, [253.0, 231.0, 37.0])], dh);
    Some([c[0], c[1], c[2], 220])
}

/// Slope [deg]: white when flat, through yellow and orange to dark red
/// at 15 degrees and over.
fn slope_colour(deg: f64) -> [u8; 4] {
    let c = ramp(&[(0.0, [250.0, 250.0, 250.0]), (2.0, [255.0, 232.0, 150.0]), (5.0, [245.0, 160.0, 60.0]), (9.0, [205.0, 55.0, 40.0]), (15.0, [100.0, 0.0, 30.0])], deg);
    [c[0], c[1], c[2], 255]
}

/// Whether every pixel is clear.
pub fn is_empty(rgba: &[u8]) -> bool {
    rgba.as_chunks::<4>().0.iter().all(|p| p[3] == 0)
}

/// A tile's bytes and content type: JPEG when it is opaque all over, PNG
/// when it has transparency.
pub fn encode(w: usize, h: usize, rgba: &[u8]) -> (&'static str, Vec<u8>) {
    if rgba.as_chunks::<4>().0.iter().all(|p| p[3] == 255) {
        ("image/jpeg", crate::jpeg_enc::encode_rgba(w, h, rgba, JPEG_QUALITY))
    } else {
        ("image/png", png_rgba(w, h, rgba))
    }
}

/// The quality the opaque tiles are coded at.
pub const JPEG_QUALITY: u8 = 85;

/// An 8-bit RGBA PNG, deflated with the fixed codes and runs of repeated
/// pixels (clear areas shrink to nearly nothing).
pub fn png_rgba(w: usize, h: usize, rgba: &[u8]) -> Vec<u8> {
    let mut raw = Vec::with_capacity(h * (4 * w + 1));
    for row in rgba.chunks(4 * w) {
        raw.push(0);
        raw.extend_from_slice(row);
    }
    let mut z = vec![0x78, 0x01];
    z.extend(deflate_fixed(&raw));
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

/// Deflate bits, LSB first.
#[derive(Default)]
struct BitsOut {
    out: Vec<u8>,
    acc: u64,
    n: u32,
}

impl BitsOut {
    /// `n` bits of `v`, LSB first (header fields, extra bits).
    fn bits(&mut self, v: u32, n: u32) {
        self.acc |= u64::from(v) << self.n;
        self.n += n;
        while self.n >= 8 {
            self.out.push(self.acc as u8);
            self.acc >>= 8;
            self.n -= 8;
        }
    }

    /// A Huffman code (its bits MSB first).
    fn code(&mut self, code: u32, len: u32) {
        let rev = code.reverse_bits() >> (32 - len);
        self.bits(rev, len);
    }

    fn finish(mut self) -> Vec<u8> {
        if self.n > 0 {
            self.out.push(self.acc as u8);
        }
        self.out
    }
}

/// The fixed literal/length code of a symbol (RFC 1951, 3.2.6).
fn fixed_code(sym: u32) -> (u32, u32) {
    match sym {
        0..=143 => (0x30 + sym, 8),
        144..=255 => (0x190 + sym - 144, 9),
        256..=279 => (sym - 256, 7),
        _ => (0xC0 + sym - 280, 8),
    }
}

const LEN_BASE: [u32; 29] = [3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258];
const LEN_EXTRA: [u32; 29] = [0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0];

/// One fixed-code block: literals, and runs repeating the pixel before
/// (distance 4).
fn deflate_fixed(data: &[u8]) -> Vec<u8> {
    let mut w = BitsOut::default();
    w.bits(1, 1);
    w.bits(1, 2);
    let mut i = 0;
    while i < data.len() {
        let mut n = 0;
        if i >= 4 {
            while i + n < data.len() && n < 258 && data[i + n] == data[i + n - 4] {
                n += 1;
            }
        }
        if n >= 3 {
            let k = LEN_BASE.iter().rposition(|&b| b <= n as u32).unwrap_or(0);
            let (c, l) = fixed_code(257 + k as u32);
            w.code(c, l);
            w.bits(n as u32 - LEN_BASE[k], LEN_EXTRA[k]);
            // Distance 4: code 3, five bits.
            w.code(3, 5);
            i += n;
        } else {
            let (c, l) = fixed_code(u32::from(data[i]));
            w.code(c, l);
            i += 1;
        }
    }
    let (c, l) = fixed_code(256);
    w.code(c, l);
    w.finish()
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
    use crate::rasters::Level;

    /// Tile (0, 0) at level 0 starts at the frame's origin, rows from the
    /// north; a level-1 tile is half the size.
    #[test]
    fn tile_pixels_sit_on_the_frame() {
        assert_eq!(View::tile(0, 0, 0, [100.0, 200.0]).grid_at(0, 255), [100.5, 200.5]);
        assert_eq!(View::tile(0, 0, 0, [0.0, 0.0]).grid_at(0, 0), [0.5, 255.5]);
        assert_eq!(View::tile(1, -1, 0, [0.0, 0.0]).grid_at(0, 0), [-127.75, 127.75]);
        assert_eq!(View::tile(-2, 1, -1, [0.0, 0.0]).grid_at(0, 0), [1026.0, -2.0]);
        assert_eq!(View::tile(0, 0, 0, [0.0, 0.0]).px(0.0, 256.0), [0.0, 0.0]);
        assert_eq!(resolution(-3), 8.0);
    }

    /// A photo pixel's colour comes back at its centre; outside is clear;
    /// the asphalt band of a grey photo is black.
    #[test]
    fn layers_sample_their_rasters() {
        let mut p = apex_track_import::geotiff::Photo::blank(4, 4, (0.0, 4.0), 1.0, None);
        for v in p.rgb.chunks_mut(3) {
            v.copy_from_slice(&[10, 20, 30]);
        }
        let src = Sources { photo: Some(Arc::new(RgbPyramid::of_photo(&p))), ..Sources::default() };
        let v = View::tile(0, 0, 0, [0.0, 0.0]);
        let t = render(Layer::Photo, &src, &v).unwrap();
        // Rows 252..256 cover y 4..0 on the grid.
        let o = 4 * (253 * TILE + 1);
        assert_eq!(&t[o..o + 4], &[10, 20, 30, 255]);
        assert_eq!(t[3], 0);
        assert!(render(Layer::Hillshade, &src, &v).is_none());
        let a = render(Layer::Asphalt, &src, &v).unwrap();
        assert_eq!(&a[o..o + 4], &[0, 0, 0, 255]);
        // A slope of 1 in 10 rising east faces west, towards the light:
        // lit more than flat ground; 5.7 degrees.
        let data: Vec<f32> = (0..100).map(|k| (k % 10) as f32 * 0.1).collect();
        let dtm = Arc::new(Pyramid::from_level(Level { cols: 10, rows: 10, origin: [0.0, 10.0], pixel: 1.0, data }));
        let src = Sources { dtm: Some(dtm), ..Sources::default() };
        let v = View { origin: [0.0, 0.0], x0: 4.0, y1: 6.0, res: 1.0, w: 2, h: 2 };
        let h = render(Layer::Hillshade, &src, &v).unwrap();
        assert!(h[0] > shade(0.0, 0.0)[0] && h[3] == 255, "{h:?}");
        let s = render(Layer::Slope, &src, &v).unwrap();
        assert_eq!(&s[..4], &slope_colour(0.1f64.atan().to_degrees()));
    }

    /// Height: clear below 0.5 m, the ramp's ends at 0.5 and 25 m.
    #[test]
    fn height_ramp() {
        assert_eq!(height_colour(0.2), None);
        assert_eq!(height_colour(f64::NAN), None);
        assert_eq!(height_colour(0.5), Some([68, 1, 84, 220]));
        assert_eq!(height_colour(40.0), Some([253, 231, 37, 220]));
    }

    /// The PNG's deflate stream inflates back to the rows (with the
    /// importer's inflater), and a clear tile is small.
    #[test]
    fn pngs_inflate_back() {
        let mut rgba = vec![0u8; TILE * TILE * 4];
        for (k, v) in rgba.iter_mut().enumerate().take(5000) {
            *v = (k * 7 % 251) as u8;
        }
        let png = png_rgba(TILE, TILE, &rgba);
        assert_eq!(&png[1..4], b"PNG");
        // The IDAT chunk follows the 8-byte signature and the 25-byte IHDR.
        let len = u32::from_be_bytes(png[33..37].try_into().unwrap()) as usize;
        let raw = apex_track_import::inflate::zlib(&png[41..41 + len], TILE * (4 * TILE + 1)).unwrap();
        let rows: Vec<u8> = raw.chunks(4 * TILE + 1).flat_map(|r| r[1..].to_vec()).collect();
        assert_eq!(rows, rgba);
        let clear = png_rgba(TILE, TILE, &vec![0u8; TILE * TILE * 4]);
        assert!(clear.len() < 3000, "{}", clear.len());
        let (kind, _) = encode(2, 2, &[1, 2, 3, 255, 1, 2, 3, 255, 1, 2, 3, 255, 1, 2, 3, 255]);
        assert_eq!(kind, "image/jpeg");
    }
}
