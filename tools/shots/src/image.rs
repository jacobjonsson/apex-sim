//! 8-bit RGB images and what the commands do to them: crop, resize,
//! labelled grids, per-pixel differences.

use std::path::Path;

use crate::font;

/// An 8-bit RGB image, row-major from the top.
#[derive(Debug, Clone, PartialEq)]
pub struct Img {
    pub width: usize,
    pub height: usize,
    pub px: Vec<[u8; 3]>,
}

/// Canvas behind and between the tiles.
const BACKGROUND: [u8; 3] = [22, 22, 24];
/// Label bars above the tiles.
const LABEL_BG: [u8; 3] = [44, 44, 48];
const LABEL_TEXT: [u8; 3] = [222, 222, 222];
/// The box drawn around a diff's change.
const BBOX: [u8; 3] = [0, 190, 255];

impl Img {
    pub fn new(width: usize, height: usize, fill: [u8; 3]) -> Img {
        Img { width, height, px: vec![fill; width * height] }
    }

    #[cfg(test)]
    pub fn at(&self, x: usize, y: usize) -> [u8; 3] {
        self.px[y * self.width + x]
    }

    pub fn set(&mut self, x: usize, y: usize, c: [u8; 3]) {
        if x < self.width && y < self.height {
            self.px[y * self.width + x] = c;
        }
    }

    pub fn load(path: &Path) -> Result<Img, String> {
        let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let dec = apex_render::decode_png(&bytes).map_err(|e| format!("{}: {e}", path.display()))?;
        let to8 = |s: u16| ((u32::from(s) + 128) / 257) as u8;
        let px = dec
            .samples
            .chunks_exact(dec.channels)
            .map(|p| {
                let (rgb, alpha) = match dec.channels {
                    1 => ([p[0]; 3], 65535),
                    2 => ([p[0]; 3], p[1]),
                    3 => ([p[0], p[1], p[2]], 65535),
                    _ => ([p[0], p[1], p[2]], p[3]),
                };
                // Transparency goes over black.
                rgb.map(|s| to8(((u32::from(s) * u32::from(alpha)) / 65535) as u16))
            })
            .collect();
        Ok(Img { width: dec.width, height: dec.height, px })
    }

    pub fn save(&self, path: &Path) -> Result<(), String> {
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        }
        let rgb: Vec<u8> = self.px.iter().flatten().copied().collect();
        let file = crate::encode::encode_png_rgb(self.width, self.height, &rgb);
        std::fs::write(path, file).map_err(|e| format!("{}: {e}", path.display()))
    }

    pub fn crop(&self, r: Rect) -> Img {
        let mut px = Vec::with_capacity(r.w * r.h);
        for y in r.y..r.y + r.h {
            px.extend_from_slice(&self.px[y * self.width + r.x..y * self.width + r.x + r.w]);
        }
        Img { width: r.w, height: r.h, px }
    }

    /// Resize to `width` x `height`: each output pixel averages the source
    /// pixels it covers, so shrinking is a box filter and enlarging is
    /// nearest neighbour (crisp pixels for zoomed details).
    pub fn resize(&self, width: usize, height: usize) -> Img {
        if (width, height) == (self.width, self.height) {
            return self.clone();
        }
        let span = |d: usize, from: usize, to: usize| {
            let a = d * from / to;
            let b = ((d + 1) * from / to).max(a + 1).min(from);
            (a, b)
        };
        let mut out = Img::new(width.max(1), height.max(1), [0; 3]);
        for oy in 0..out.height {
            let (y0, y1) = span(oy, self.height, out.height);
            for ox in 0..out.width {
                let (x0, x1) = span(ox, self.width, out.width);
                let mut sum = [0u32; 3];
                for y in y0..y1 {
                    for p in &self.px[y * self.width + x0..y * self.width + x1] {
                        for c in 0..3 {
                            sum[c] += u32::from(p[c]);
                        }
                    }
                }
                let n = ((y1 - y0) * (x1 - x0)) as u32;
                out.px[oy * out.width + ox] = sum.map(|s| ((s + n / 2) / n) as u8);
            }
        }
        out
    }

    /// Scale by `factor` (sides rounded, at least 1 px).
    pub fn scale(&self, factor: f64) -> Img {
        let side = |s: usize| ((s as f64 * factor).round() as usize).max(1);
        self.resize(side(self.width), side(self.height))
    }

    /// Paste `src` with its top-left at (x, y), clipped.
    pub fn blit(&mut self, src: &Img, x: usize, y: usize) {
        for sy in 0..src.height.min(self.height.saturating_sub(y)) {
            let w = src.width.min(self.width.saturating_sub(x));
            let d = (y + sy) * self.width + x;
            self.px[d..d + w].copy_from_slice(&src.px[sy * src.width..sy * src.width + w]);
        }
    }

    pub fn fill(&mut self, r: Rect, c: [u8; 3]) {
        for y in r.y..(r.y + r.h).min(self.height) {
            for x in r.x..(r.x + r.w).min(self.width) {
                self.px[y * self.width + x] = c;
            }
        }
    }

    /// A rectangle's outline, `t` pixels thick, inside `r`.
    pub fn outline(&mut self, r: Rect, t: usize, c: [u8; 3]) {
        let t = t.min(r.w).min(r.h);
        self.fill(Rect { h: t, ..r }, c);
        self.fill(Rect { y: r.y + r.h - t, h: t, ..r }, c);
        self.fill(Rect { w: t, ..r }, c);
        self.fill(Rect { x: r.x + r.w - t, w: t, ..r }, c);
    }

    pub fn text(&mut self, text: &str, x: usize, y: usize, scale: usize, c: [u8; 3]) {
        font::draw(text, x, y, scale, |px, py| self.set(px, py, c));
    }
}

/// A pixel rectangle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rect {
    pub x: usize,
    pub y: usize,
    pub w: usize,
    pub h: usize,
}

impl std::fmt::Display for Rect {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{},{},{},{}", self.x, self.y, self.w, self.h)
    }
}

/// `--rect x,y,w,h` in pixels, or as fractions of the image's width and
/// height when any value has a decimal point (`0.4,0.3,0.2,0.2`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RectSpec {
    Pixels([usize; 4]),
    Fraction([f64; 4]),
}

impl RectSpec {
    pub fn parse(s: &str) -> Result<RectSpec, String> {
        let parts: Vec<&str> = s.split(',').map(str::trim).collect();
        let bad = || format!("--rect wants x,y,w,h (pixels, or fractions like 0.4,0.3,0.2,0.2), got {s:?}");
        if parts.len() != 4 {
            return Err(bad());
        }
        if parts.iter().any(|p| p.contains('.')) {
            let mut v = [0.0; 4];
            for (o, p) in v.iter_mut().zip(&parts) {
                *o = p.parse().map_err(|_| bad())?;
                if !(0.0..=1.0).contains(o) {
                    return Err(format!("--rect fractions are 0 to 1, got {s:?}"));
                }
            }
            Ok(RectSpec::Fraction(v))
        } else {
            let mut v = [0; 4];
            for (o, p) in v.iter_mut().zip(&parts) {
                *o = p.parse().map_err(|_| bad())?;
            }
            Ok(RectSpec::Pixels(v))
        }
    }

    /// The rectangle on a `width` x `height` image, clipped to it.
    pub fn resolve(&self, width: usize, height: usize) -> Result<Rect, String> {
        let [x, y, w, h] = match *self {
            RectSpec::Pixels(v) => v,
            RectSpec::Fraction([fx, fy, fw, fh]) => {
                let px = |f: f64, side: usize| (f * side as f64).round() as usize;
                [px(fx, width), px(fy, height), px(fw, width).max(1), px(fh, height).max(1)]
            }
        };
        if x >= width || y >= height || w == 0 || h == 0 {
            return Err(format!("--rect {x},{y},{w},{h} is outside the {width}x{height} image"));
        }
        Ok(Rect { x, y, w: w.min(width - x), h: h.min(height - y) })
    }
}

/// A grid of labelled tiles, `cols` across, each cell as big as the largest
/// tile. Tiles are scaled by `zoom` first, less if that would make the grid's
/// longest side exceed `max_side` (0: no limit); returns the image and the
/// factor used.
pub fn grid(tiles: &[(Img, String)], cols: usize, zoom: f64, max_side: usize) -> (Img, f64) {
    let cols = cols.clamp(1, tiles.len().max(1));
    let rows = tiles.len().div_ceil(cols);
    let max_w = tiles.iter().map(|t| t.0.width).max().unwrap_or(1);
    let max_h = tiles.iter().map(|t| t.0.height).max().unwrap_or(1);
    let gap = 4;
    let label_scale = |cell_w: usize| if cell_w >= 360 { 2 } else { 1 };
    let label_h = |cell_w: usize| 11 * label_scale(cell_w);

    // The grid's size with the tiles scaled by `f` (sides rounded as `scale`).
    let side = |s: usize, f: f64| ((s as f64 * f).round() as usize).max(1);
    let size = |f: f64| {
        let cw = tiles.iter().map(|t| side(t.0.width, f)).max().unwrap_or(1);
        let ch = tiles.iter().map(|t| side(t.0.height, f)).max().unwrap_or(1);
        (cols * cw + (cols + 1) * gap, rows * (label_h(cw) + ch) + (rows + 1) * gap)
    };
    let mut factor = zoom;
    if max_side > 0 {
        // Gaps and label bars stay the same size; fit the tiles in the rest.
        let fixed_w = (cols + 1) * gap;
        let fixed_h = (rows + 1) * gap + rows * label_h(side(max_w, zoom));
        let fit_w = max_side.saturating_sub(fixed_w) as f64 / (cols * max_w) as f64;
        let fit_h = max_side.saturating_sub(fixed_h) as f64 / (rows * max_h) as f64;
        factor = factor.min(fit_w).min(fit_h);
        // Rounding (and a label bar that changed size) can still overshoot.
        for _ in 0..100 {
            let (w, h) = size(factor);
            if w.max(h) <= max_side {
                break;
            }
            factor *= 0.995;
        }
    }
    let scaled: Vec<Img> = tiles.iter().map(|(img, _)| img.scale(factor)).collect();
    let cell_w = scaled.iter().map(|t| t.width).max().unwrap_or(1);
    let cell_h = scaled.iter().map(|t| t.height).max().unwrap_or(1);
    let (s, bar) = (label_scale(cell_w), label_h(cell_w));

    let mut out = Img::new(cols * cell_w + (cols + 1) * gap, rows * (bar + cell_h) + (rows + 1) * gap, BACKGROUND);
    for (i, (tile, (_, label))) in scaled.iter().zip(tiles).enumerate() {
        let x = gap + (i % cols) * (cell_w + gap);
        let y = gap + (i / cols) * (bar + cell_h + gap);
        out.fill(Rect { x, y, w: cell_w, h: bar }, LABEL_BG);
        let fits = (cell_w.saturating_sub(6 * s) / s + 1) / font::ADVANCE;
        out.text(&shorten(label, fits), x + 3 * s, y + 2 * s, s, LABEL_TEXT);
        out.blit(tile, x, y + bar);
    }
    (out, factor)
}

/// `text` cut to `chars`, keeping its end (where file names differ).
fn shorten(text: &str, chars: usize) -> String {
    let n = text.chars().count();
    if n <= chars {
        return text.to_string();
    }
    if chars <= 2 {
        return text.chars().skip(n - chars).collect();
    }
    let tail: String = text.chars().skip(n - (chars - 2)).collect();
    format!("..{tail}")
}

/// What `diff` measures.
#[derive(Debug, Clone, PartialEq)]
pub struct DiffStats {
    /// Mean absolute difference over all pixels and channels, 0 .. 255.
    pub mean: f64,
    /// Largest per-pixel difference (the largest channel's).
    pub max: u8,
    /// Pixels whose largest channel difference is above the threshold.
    pub changed: usize,
    pub total: usize,
    /// Bounding box of the changed pixels.
    pub bbox: Option<Rect>,
    /// The 99th percentile of the changed pixels' difference: the heat
    /// map's full scale.
    pub p99: u8,
}

/// Per-pixel difference (largest channel's absolute difference) and stats.
pub fn diff(a: &Img, b: &Img, threshold: u8) -> Result<(Vec<u8>, DiffStats), String> {
    if (a.width, a.height) != (b.width, b.height) {
        return Err(format!(
            "the images differ in size: {}x{} and {}x{} (crop both with --rect to compare a part)",
            a.width, a.height, b.width, b.height
        ));
    }
    let mut d = Vec::with_capacity(a.px.len());
    let mut sum = 0u64;
    let mut hist = [0usize; 256];
    let (mut x0, mut y0, mut x1, mut y1) = (usize::MAX, usize::MAX, 0, 0);
    for (i, (p, q)) in a.px.iter().zip(&b.px).enumerate() {
        let c = [0, 1, 2].map(|k| p[k].abs_diff(q[k]));
        sum += c.iter().map(|&v| u64::from(v)).sum::<u64>();
        let m = c[0].max(c[1]).max(c[2]);
        d.push(m);
        if m > threshold {
            hist[usize::from(m)] += 1;
            let (x, y) = (i % a.width, i / a.width);
            (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
        }
    }
    let changed: usize = hist.iter().sum();
    let mut p99 = 0;
    let mut seen = 0;
    for (v, &n) in hist.iter().enumerate() {
        seen += n;
        if changed > 0 && seen * 100 >= changed * 99 {
            p99 = v as u8;
            break;
        }
    }
    let stats = DiffStats {
        mean: sum as f64 / (a.px.len() * 3).max(1) as f64,
        max: d.iter().copied().max().unwrap_or(0),
        changed,
        total: a.px.len(),
        bbox: (changed > 0).then(|| Rect { x: x0, y: y0, w: x1 - x0 + 1, h: y1 - y0 + 1 }),
        p99,
    };
    Ok((d, stats))
}

/// The heat map: `under` dimmed to grey, changed pixels (above
/// `threshold`) coloured dark red, red, yellow, white up to `full`, the
/// change's bounding box outlined.
pub fn heat_map(under: &Img, d: &[u8], threshold: u8, full: u8, bbox: Option<Rect>) -> Img {
    let full = f64::from(full.max(threshold.saturating_add(1)));
    let px = under
        .px
        .iter()
        .zip(d)
        .map(|(p, &v)| {
            if v > threshold {
                ramp((f64::from(v) / full).min(1.0))
            } else {
                let luma = (0.2126 * f64::from(p[0]) + 0.7152 * f64::from(p[1]) + 0.0722 * f64::from(p[2])) * 0.3;
                [luma as u8; 3]
            }
        })
        .collect();
    let mut out = Img { width: under.width, height: under.height, px };
    if let Some(r) = bbox {
        let t = (under.width.max(under.height) / 600).max(1);
        // Around the change, not over it.
        let grow = |v: usize| v.saturating_sub(t);
        let (x, y) = (grow(r.x), grow(r.y));
        let r = Rect { x, y, w: (r.x + r.w + t).min(out.width) - x, h: (r.y + r.h + t).min(out.height) - y };
        out.outline(r, t, BBOX);
    }
    out
}

fn ramp(t: f64) -> [u8; 3] {
    const STOPS: [(f64, [f64; 3]); 4] =
        [(0.0, [110.0, 0.0, 0.0]), (0.35, [230.0, 30.0, 0.0]), (0.7, [255.0, 200.0, 0.0]), (1.0, [255.0, 255.0, 255.0])];
    let i = STOPS.iter().rposition(|s| s.0 <= t).unwrap_or(0).min(STOPS.len() - 2);
    let (t0, c0) = STOPS[i];
    let (t1, c1) = STOPS[i + 1];
    let f = ((t - t0) / (t1 - t0)).clamp(0.0, 1.0);
    [0, 1, 2].map(|k| (c0[k] + (c1[k] - c0[k]) * f).round() as u8)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A gradient so crops and shifts are recognisable.
    fn gradient(w: usize, h: usize) -> Img {
        let px = (0..w * h).map(|i| [(i % w) as u8, (i / w) as u8, 7]).collect();
        Img { width: w, height: h, px }
    }

    #[test]
    fn crop_takes_the_rect() {
        let img = gradient(40, 30);
        let r = RectSpec::parse("10,5,8,4").unwrap().resolve(40, 30).unwrap();
        let c = img.crop(r);
        assert_eq!((c.width, c.height), (8, 4));
        assert_eq!(c.at(0, 0), [10, 5, 7]);
        assert_eq!(c.at(7, 3), [17, 8, 7]);
    }

    #[test]
    fn rects_in_fractions_and_clipped() {
        let r = RectSpec::parse("0.25,0.5,0.5,0.25").unwrap().resolve(40, 20).unwrap();
        assert_eq!(r, Rect { x: 10, y: 10, w: 20, h: 5 });
        // Past the edge is clipped; wholly outside is an error.
        assert_eq!(RectSpec::parse("30,10,50,50").unwrap().resolve(40, 20).unwrap(), Rect { x: 30, y: 10, w: 10, h: 10 });
        assert!(RectSpec::parse("40,0,5,5").unwrap().resolve(40, 20).is_err());
        assert!(RectSpec::parse("1,2,3").is_err());
        assert!(RectSpec::parse("0.5,0.5,1.5,0.1").is_err());
    }

    #[test]
    fn zoom_is_nearest_and_shrink_averages() {
        let img = gradient(3, 2);
        let z = img.scale(4.0);
        assert_eq!((z.width, z.height), (12, 8));
        assert_eq!(z.at(0, 0), img.at(0, 0));
        assert_eq!(z.at(3, 3), img.at(0, 0));
        assert_eq!(z.at(4, 4), img.at(1, 1));
        assert_eq!(z.at(11, 7), img.at(2, 1));
        let checker = Img { width: 2, height: 2, px: vec![[0; 3], [200; 3], [200; 3], [0; 3]] };
        assert_eq!(checker.resize(1, 1).px, vec![[100; 3]]);
    }

    #[test]
    fn diff_of_identical_images_is_zero() {
        let img = gradient(50, 40);
        let (d, s) = diff(&img, &img, 0).unwrap();
        assert!(d.iter().all(|&v| v == 0));
        assert_eq!((s.mean, s.max, s.changed, s.bbox), (0.0, 0, 0, None));
    }

    #[test]
    fn diff_finds_a_changed_square() {
        let a = gradient(100, 50);
        let mut b = a.clone();
        b.fill(Rect { x: 20, y: 10, w: 10, h: 10 }, [255, 255, 255]);
        // One pixel changed by less than the threshold doesn't count.
        b.px[0][2] += 3;
        let (_, s) = diff(&a, &b, 8).unwrap();
        assert_eq!(s.changed, 100);
        assert_eq!(s.total, 5000);
        assert_eq!(s.bbox, Some(Rect { x: 20, y: 10, w: 10, h: 10 }));
        assert_eq!(s.max, 255 - 7);
        assert!(s.mean > 0.0);
        // Different sizes are refused.
        assert!(diff(&a, &gradient(100, 49), 8).is_err());
        // The heat map marks the square, not the rest.
        let (d, s) = diff(&a, &b, 8).unwrap();
        let h = heat_map(&a, &d, 8, s.p99, None);
        assert_eq!(h.at(25, 15), [255, 255, 255]);
        assert_eq!(h.at(60, 30)[0], h.at(60, 30)[2]);
    }

    #[test]
    fn grid_lays_out_labelled_tiles_side_by_side() {
        let a = Img::new(30, 20, [255, 0, 0]);
        let b = Img::new(30, 20, [0, 0, 255]);
        let (g, f) = grid(&[(a, "a".into()), (b, "b".into())], 2, 1.0, 0);
        assert_eq!(f, 1.0);
        // Two cells, three gaps across; a gap, an 11 px label bar, the tile, a gap down.
        assert_eq!((g.width, g.height), (2 * 30 + 3 * 4, 4 + 11 + 20 + 4));
        assert_eq!(g.at(4, 4 + 11), [255, 0, 0]);
        assert_eq!(g.at(4 + 30 + 4, 4 + 11), [0, 0, 255]);
        assert_eq!(g.at(4, 4 + 10), LABEL_BG);
        // Something of the label is drawn.
        assert!((0..30).any(|x| g.at(4 + x, 4 + 4) == LABEL_TEXT));

        // Zoomed, and held to a size cap.
        let big = Img::new(1000, 500, [9; 3]);
        let tiles = vec![(big.clone(), "x".into()), (big, "y".into())];
        let (g, f) = grid(&tiles, 2, 3.0, 1200);
        assert!(g.width <= 1200 && g.height <= 1200, "{}x{}", g.width, g.height);
        assert!(f < 1.0);
        // Many small tiles whose rounding used to overshoot the cap.
        let t = Img::new(160, 90, [5; 3]);
        let many: Vec<_> = (0..29).map(|i| (t.clone(), i.to_string())).collect();
        let (g, _) = grid(&many, 4, 1.0, 240);
        assert!(g.width <= 240 && g.height <= 240, "{}x{}", g.width, g.height);
        // A grid of three with two columns wraps.
        let t = Img::new(10, 10, [1; 3]);
        let (g, _) = grid(&[(t.clone(), String::new()), (t.clone(), String::new()), (t, String::new())], 2, 1.0, 0);
        assert_eq!(g.height, 2 * (11 + 10) + 3 * 4);
    }

    #[test]
    fn long_labels_keep_their_end() {
        assert_eq!(shorten("preview_cockpit_left.png", 10), "..left.png");
        assert_eq!(shorten("short", 10), "short");
    }
}
