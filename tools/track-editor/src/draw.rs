//! A small antialiased rasterizer for `track-editor render`: lines as
//! capsules (exact distance to the segment), polygons by signed-area
//! accumulation (exact coverage, as font rasterizers do it), and a 5 x 7
//! bitmap font for labels. Pixel (col, row) covers [col, col + 1) x [row,
//! row + 1); coordinates are in pixels from the top-left corner.

/// An RGBA picture.
#[derive(Debug, Clone)]
pub struct Canvas {
    pub w: usize,
    pub h: usize,
    pub rgba: Vec<u8>,
    /// Coverage of the stroke being drawn (max over its segments), and the
    /// box it touched.
    mask: Vec<f32>,
    dirty: Option<[usize; 4]>,
}

/// A colour, not premultiplied.
pub type Rgba = [u8; 4];

impl Canvas {
    pub fn new(w: usize, h: usize, background: Rgba) -> Self {
        let mut rgba = vec![0u8; w * h * 4];
        for p in rgba.as_chunks_mut::<4>().0 {
            p.copy_from_slice(&background);
        }
        Self { w, h, rgba, mask: vec![0.0; w * h], dirty: None }
    }

    /// Lay an RGBA picture of the same size over this one.
    pub fn over(&mut self, top: &[u8]) {
        for (k, p) in top.as_chunks::<4>().0.iter().enumerate() {
            if p[3] > 0 {
                self.blend(k % self.w, k / self.w, [p[0], p[1], p[2], p[3]], 1.0);
            }
        }
    }

    /// Blend a colour into one pixel with a coverage 0 .. 1.
    pub fn blend(&mut self, x: usize, y: usize, c: Rgba, coverage: f32) {
        let a = coverage.clamp(0.0, 1.0) * f32::from(c[3]) / 255.0;
        if a <= 0.0 || x >= self.w || y >= self.h {
            return;
        }
        let o = 4 * (y * self.w + x);
        for k in 0..3 {
            let d = f32::from(self.rgba[o + k]);
            self.rgba[o + k] = (d + (f32::from(c[k]) - d) * a).round() as u8;
        }
        let da = f32::from(self.rgba[o + 3]) / 255.0;
        self.rgba[o + 3] = (255.0 * (a + da * (1.0 - a))).round() as u8;
    }

    /// A filled rectangle (whole pixels).
    pub fn rect(&mut self, x: f64, y: f64, w: f64, h: f64, c: Rgba) {
        let (x0, y0) = (x.round().max(0.0) as usize, y.round().max(0.0) as usize);
        let (x1, y1) = (((x + w).round().max(0.0) as usize).min(self.w), ((y + h).round().max(0.0) as usize).min(self.h));
        for yy in y0..y1 {
            for xx in x0..x1 {
                self.blend(xx, yy, c, 1.0);
            }
        }
    }

    /// Mark one segment's capsule (half width `hw`) in the stroke mask.
    fn capsule(&mut self, a: [f64; 2], b: [f64; 2], hw: f64) {
        let pad = hw + 1.0;
        let (lo_x, hi_x) = (a[0].min(b[0]) - pad, a[0].max(b[0]) + pad);
        let (lo_y, hi_y) = (a[1].min(b[1]) - pad, a[1].max(b[1]) + pad);
        if hi_x < 0.0 || hi_y < 0.0 || lo_x >= self.w as f64 || lo_y >= self.h as f64 {
            return;
        }
        let (x0, y0) = (lo_x.floor().max(0.0) as usize, lo_y.floor().max(0.0) as usize);
        let (x1, y1) = ((hi_x.ceil() as usize).min(self.w), (hi_y.ceil() as usize).min(self.h));
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let len2 = dx * dx + dy * dy;
        for y in y0..y1 {
            for x in x0..x1 {
                let (px, py) = (x as f64 + 0.5 - a[0], y as f64 + 0.5 - a[1]);
                let t = if len2 > 0.0 { ((px * dx + py * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
                let d = (px - t * dx).hypot(py - t * dy);
                let cov = (hw + 0.5 - d).clamp(0.0, 1.0) as f32;
                if cov > 0.0 {
                    let m = &mut self.mask[y * self.w + x];
                    *m = m.max(cov);
                }
            }
        }
        self.dirty = Some(match self.dirty {
            None => [x0, y0, x1, y1],
            Some(d) => [d[0].min(x0), d[1].min(y0), d[2].max(x1), d[3].max(y1)],
        });
    }

    /// Blend the stroke mask in one colour and clear it.
    fn flush(&mut self, c: Rgba) {
        let Some([x0, y0, x1, y1]) = self.dirty.take() else { return };
        for y in y0..y1 {
            for x in x0..x1 {
                let k = y * self.w + x;
                let m = std::mem::take(&mut self.mask[k]);
                if m > 0.0 {
                    self.blend(x, y, c, m);
                }
            }
        }
    }

    /// A polyline `width` pixels wide with round joins and caps.
    pub fn polyline(&mut self, pts: &[[f64; 2]], width: f64, c: Rgba) {
        let hw = 0.5 * width;
        if pts.len() == 1 {
            self.capsule(pts[0], pts[0], hw);
        }
        for s in pts.windows(2) {
            self.capsule(s[0], s[1], hw);
        }
        self.flush(c);
    }

    /// A dashed polyline: `on` pixels drawn, `off` left, along its length.
    ///
    /// Each segment is clipped to the canvas (plus the pen): the pattern
    /// runs on over the parts outside by arithmetic, so the work is bounded
    /// by what is on the canvas, whatever the line's length; a segment that
    /// is not finite is skipped, and dashes shorter than half a pixel are
    /// drawn half a pixel long.
    pub fn dashed(&mut self, pts: &[[f64; 2]], width: f64, on: f64, off: f64, c: Rgba) {
        let hw = 0.5 * width;
        let (on, off) = (on.max(0.5), off.max(0.5));
        let period = on + off;
        // Where in the pattern the line is: [0, on) a dash, [on, period) a gap.
        let mut phase = 0.0f64;
        let pad = hw + 1.0;
        let rect = [-pad, -pad, self.w as f64 + pad, self.h as f64 + pad];
        for s in pts.windows(2) {
            let (a, b) = (s[0], s[1]);
            let len = (b[0] - a[0]).hypot(b[1] - a[1]);
            if !len.is_finite() || !a.iter().chain(&b).all(|v| v.is_finite()) {
                continue;
            }
            if len <= 0.0 {
                continue;
            }
            let p = |u: f64| [a[0] + (b[0] - a[0]) * u / len, a[1] + (b[1] - a[1]) * u / len];
            let Some((u0, u1)) = clip(a, b, rect) else {
                phase = (phase + len).rem_euclid(period);
                continue;
            };
            let (t0, t1) = (u0 * len, u1 * len);
            phase = (phase + t0).rem_euclid(period);
            let mut t = t0;
            // At most two pieces a period, and the visible stretch is at
            // most the canvas's diagonal (the bound also stops a loop that
            // rounding could keep from ending).
            let most = 2 * ((t1 - t0) / period).ceil() as usize + 4;
            for _ in 0..most {
                if t1 - t <= 1e-9 {
                    break;
                }
                let (dash, left) = if phase < on { (true, on - phase) } else { (false, period - phase) };
                let step = left.min(t1 - t).max(1e-9);
                if dash {
                    self.capsule(p(t), p(t + step), hw);
                }
                t += step;
                phase += step;
                if phase >= period - 1e-9 {
                    phase = 0.0;
                } else if (phase - on).abs() < 1e-9 {
                    phase = on;
                }
            }
            phase = (phase + (len - t1).max(0.0)).rem_euclid(period);
        }
        self.flush(c);
    }

    /// A disc.
    pub fn disc(&mut self, at: [f64; 2], r: f64, c: Rgba) {
        self.capsule(at, at, r);
        self.flush(c);
    }

    /// A filled polygon (closed implicitly), antialiased, non-zero winding
    /// for simple shapes.
    pub fn polygon(&mut self, pts: &[[f64; 2]], c: Rgba) {
        if pts.len() < 3 {
            return;
        }
        let lo_x = pts.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min).floor().max(0.0);
        let hi_x = pts.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max).ceil().min(self.w as f64);
        let lo_y = pts.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min).floor().max(0.0);
        let hi_y = pts.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max).ceil().min(self.h as f64);
        if hi_x <= lo_x || hi_y <= lo_y {
            return;
        }
        let (bw, bh) = ((hi_x - lo_x) as usize, (hi_y - lo_y) as usize);
        let local: Vec<[f32; 2]> = pts.iter().map(|p| [(p[0] - lo_x) as f32, (p[1] - lo_y) as f32]).collect();
        let cov = coverage(&local, bw, bh);
        for y in 0..bh {
            for x in 0..bw {
                let v = cov[y * bw + x];
                if v > 0.0 {
                    self.blend(lo_x as usize + x, lo_y as usize + y, c, v);
                }
            }
        }
    }

    /// Text in the 5 x 7 font, `scale` pixels a font pixel, its top-left
    /// at (x, y), with a one-pixel halo for reading over the photo.
    /// Returns its width.
    pub fn text(&mut self, x: f64, y: f64, scale: f64, text: &str, c: Rgba, halo: Option<Rgba>) -> f64 {
        if let Some(h) = halo {
            for (dx, dy) in [(-1.0, -1.0), (0.0, -1.0), (1.0, -1.0), (-1.0, 0.0), (1.0, 0.0), (-1.0, 1.0), (0.0, 1.0), (1.0, 1.0)] {
                self.glyphs(x + dx, y + dy, scale, text, h);
            }
        }
        self.glyphs(x, y, scale, text, c)
    }

    fn glyphs(&mut self, x: f64, y: f64, scale: f64, text: &str, c: Rgba) -> f64 {
        let mut cx = x;
        for ch in text.chars() {
            let g = glyph(ch);
            for (r, bits) in g.iter().enumerate() {
                for col in 0..5 {
                    if bits & (0x10 >> col) != 0 {
                        self.rect(cx + col as f64 * scale, y + r as f64 * scale, scale, scale, c);
                    }
                }
            }
            cx += 6.0 * scale;
        }
        cx - x
    }
}

/// The width of a text in the 5 x 7 font [px].
pub fn text_width(text: &str, scale: f64) -> f64 {
    text.chars().count() as f64 * 6.0 * scale
}

/// Coverage of a polygon on a `w` x `h` grid: each edge adds its signed
/// area to the cells it crosses, a running sum along each row gives the
/// coverage (Raph Levien's font-rs accumulation).
pub fn coverage(pts: &[[f32; 2]], w: usize, h: usize) -> Vec<f32> {
    let mut acc = vec![0.0f32; w * h + w + 2];
    for k in 0..pts.len() {
        let (p0, p1) = (pts[k], pts[(k + 1) % pts.len()]);
        edge(&mut acc, w, h, p0, p1);
    }
    let mut out = vec![0.0f32; w * h];
    let mut sum = 0.0f32;
    for (o, &a) in out.iter_mut().zip(&acc) {
        sum += a;
        *o = sum.abs().min(1.0);
    }
    out
}

fn edge(acc: &mut [f32], w: usize, h: usize, p0: [f32; 2], p1: [f32; 2]) {
    if (p0[1] - p1[1]).abs() <= f32::EPSILON {
        return;
    }
    let (dir, p0, p1) = if p0[1] < p1[1] { (1.0, p0, p1) } else { (-1.0, p1, p0) };
    let dxdy = (p1[0] - p0[0]) / (p1[1] - p0[1]);
    let mut x = p0[0];
    let y_start = p0[1].max(0.0);
    if p0[1] < 0.0 {
        x -= p0[1] * dxdy;
    }
    let wmax = w as f32;
    let y_end = (p1[1].ceil().max(0.0) as usize).min(h);
    for y in (y_start as usize)..y_end {
        let line = y * w;
        let dy = ((y + 1) as f32).min(p1[1]) - (y as f32).max(p0[1]);
        let xnext = x + dxdy * dy;
        let d = dy * dir;
        let (xa, xb) = (x.clamp(0.0, wmax), xnext.clamp(0.0, wmax));
        let (x0, x1) = if xa < xb { (xa, xb) } else { (xb, xa) };
        let x0f = x0.floor();
        let x0i = x0f as usize;
        let x1c = x1.ceil();
        let x1i = x1c as usize;
        if x1i <= x0i + 1 {
            let xm = 0.5 * (xa + xb) - x0f;
            acc[line + x0i] += d - d * xm;
            acc[line + x0i + 1] += d * xm;
        } else {
            let s = (x1 - x0).recip();
            let x0r = x0 - x0f;
            let a0 = 0.5 * s * (1.0 - x0r) * (1.0 - x0r);
            let x1r = x1 - x1c + 1.0;
            let am = 0.5 * s * x1r * x1r;
            acc[line + x0i] += d * a0;
            if x1i == x0i + 2 {
                acc[line + x0i + 1] += d * (1.0 - a0 - am);
            } else {
                let a1 = s * (1.5 - x0r);
                acc[line + x0i + 1] += d * (a1 - a0);
                for xi in x0i + 2..x1i - 1 {
                    acc[line + xi] += d * s;
                }
                let a2 = a1 + (x1i - x0i - 3) as f32 * s;
                acc[line + x1i - 1] += d * (1.0 - a2 - am);
            }
            acc[line + x1i] += d * am;
        }
        x = xnext;
    }
}

/// The 5 x 7 glyph of a character (rows top down, 5 bits, MSB left);
/// lower case is drawn as upper case.
fn glyph(c: char) -> [u8; 7] {
    match c.to_ascii_uppercase() {
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F],
        '3' => [0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '6' => [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        'A' => [0x0E, 0x11, 0x11, 0x11, 0x1F, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' => [0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x11, 0x19, 0x15, 0x13, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0A],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x11, 0x0A, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        ' ' => [0; 7],
        '.' => [0, 0, 0, 0, 0, 0x0C, 0x0C],
        ',' => [0, 0, 0, 0, 0x0C, 0x04, 0x08],
        '-' => [0, 0, 0, 0x1F, 0, 0, 0],
        ':' => [0, 0x0C, 0x0C, 0, 0x0C, 0x0C, 0],
        '/' => [0, 0x01, 0x02, 0x04, 0x08, 0x10, 0],
        '+' => [0, 0x04, 0x04, 0x1F, 0x04, 0x04, 0],
        '(' => [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02],
        ')' => [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
        '%' => [0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03],
        '=' => [0, 0, 0x1F, 0, 0x1F, 0, 0],
        '_' => [0, 0, 0, 0, 0, 0, 0x1F],
        '>' => [0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08],
        '<' => [0x02, 0x04, 0x08, 0x10, 0x08, 0x04, 0x02],
        '#' => [0x0A, 0x0A, 0x1F, 0x0A, 0x1F, 0x0A, 0x0A],
        _ => [0x0E, 0x11, 0x01, 0x02, 0x04, 0, 0x04],
    }
}

/// The part of segment a-b inside `rect` ([x0, y0, x1, y1]) as fractions
/// of its length (Liang-Barsky), or None when it misses.
fn clip(a: [f64; 2], b: [f64; 2], rect: [f64; 4]) -> Option<(f64, f64)> {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let (mut u0, mut u1) = (0.0f64, 1.0f64);
    for (p, q) in [(-dx, a[0] - rect[0]), (dx, rect[2] - a[0]), (-dy, a[1] - rect[1]), (dy, rect[3] - a[1])] {
        if p == 0.0 {
            if q < 0.0 {
                return None;
            }
        } else {
            let r = q / p;
            if p < 0.0 {
                u0 = u0.max(r);
            } else {
                u1 = u1.min(r);
            }
        }
    }
    (u0 < u1).then_some((u0, u1))
}

#[cfg(test)]
mod tests {
    use super::*;

    const RED: Rgba = [255, 0, 0, 255];

    fn red_at(c: &Canvas, x: usize, y: usize) -> u8 {
        c.rgba[4 * (y * c.w + x)]
    }

    /// A horizontal line 2 px wide along y = 5 covers rows 4 and 5 fully
    /// between its ends, nothing two rows off, and half a pixel past each
    /// end (round caps).
    #[test]
    fn a_lines_pixels() {
        let mut c = Canvas::new(12, 10, [0, 0, 0, 255]);
        c.polyline(&[[2.0, 5.0], [9.0, 5.0]], 2.0, RED);
        for x in 2..9 {
            assert_eq!(red_at(&c, x, 4), 255, "x {x}");
            assert_eq!(red_at(&c, x, 5), 255, "x {x}");
            assert_eq!(red_at(&c, x, 3), 0, "x {x}");
            assert_eq!(red_at(&c, x, 6), 0, "x {x}");
        }
        assert_eq!(red_at(&c, 0, 5), 0);
        assert!(red_at(&c, 1, 5) > 0 && red_at(&c, 1, 5) < 255);
        // A diagonal: symmetric about it.
        let mut d = Canvas::new(10, 10, [0, 0, 0, 255]);
        d.polyline(&[[0.0, 0.0], [10.0, 10.0]], 1.0, RED);
        assert_eq!(red_at(&d, 4, 4), 255);
        assert_eq!(red_at(&d, 5, 4), red_at(&d, 4, 5));
        assert_eq!(red_at(&d, 7, 2), 0);
        // Dashes: on, off, on.
        let mut e = Canvas::new(30, 4, [0, 0, 0, 255]);
        e.dashed(&[[0.0, 2.0], [30.0, 2.0]], 2.0, 6.0, 4.0, RED);
        assert_eq!(red_at(&e, 3, 1), 255);
        assert_eq!(red_at(&e, 8, 1), 0);
        assert_eq!(red_at(&e, 13, 1), 255);
    }

    /// The dashed line's former endless loop: lines far longer than the
    /// canvas (a whole lap at a close zoom, or a stray point at 1e15),
    /// zero-length dashes, points that are not finite, and a pattern
    /// whose remainder rounding cannot use up all end, quickly; the
    /// pattern runs on unbroken across a stretch off the canvas.
    #[test]
    fn dashed_lines_always_end() {
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let mut c = Canvas::new(64, 64, [0, 0, 0, 255]);
            c.dashed(&[[-1e15, 32.0], [1e15, 32.0]], 2.0, 6.0, 4.0, RED);
            c.dashed(&[[0.0, 10.0], [64.0, 10.0]], 2.0, 0.0, 0.0, RED);
            c.dashed(&[[0.0, 20.0], [f64::NAN, 20.0], [64.0, 20.0], [f64::INFINITY, 1.0]], 2.0, 6.0, 4.0, RED);
            c.dashed(&[[0.1, 40.0], [63.9, 40.0]], 2.0, 0.1 + 1e-12, 0.2 - 1e-13, RED);
            let mut many = Vec::new();
            for k in 0..20_000 {
                many.push([1e7 + k as f64 * 1e-3, 50.0]);
            }
            c.dashed(&many, 2.0, 6.0, 4.0, RED);
            let _ = tx.send(c);
        });
        let c = rx.recv_timeout(std::time::Duration::from_secs(10)).expect("dashed() did not end in 10 s");
        // The long line is dashed where it crosses the canvas.
        let lit = (0..64).filter(|&x| red_at(&c, x, 32) == 255).count();
        assert!((20..=50).contains(&lit), "{lit} of 64 lit");
        // One line, or the same line through a point far off the canvas:
        // the same pixels (the pattern counted along the part outside).
        let mut a = Canvas::new(40, 8, [0, 0, 0, 255]);
        a.dashed(&[[0.0, 4.0], [40.0, 4.0]], 2.0, 6.0, 4.0, RED);
        let mut b = Canvas::new(40, 8, [0, 0, 0, 255]);
        b.dashed(&[[0.0, 4.0], [20.0, 4.0], [20.0, 504.0], [20.0, 4.0], [40.0, 4.0]], 2.0, 6.0, 4.0, RED);
        let mut d = Canvas::new(40, 8, [0, 0, 0, 255]);
        d.dashed(&[[-1000.0, 4.0], [0.0, 4.0], [40.0, 4.0]], 2.0, 6.0, 4.0, RED);
        // 1000 px before: 100 whole periods, so the canvas starts on a dash.
        assert_eq!(a.rgba, d.rgba);
        // 1000 px off and back: also 100 periods, the dashes line up again.
        let row = |c: &Canvas| (0..40).map(|x| red_at(c, x, 3)).collect::<Vec<_>>();
        assert_eq!(row(&a)[..19], row(&b)[..19]);
        assert_eq!(row(&a)[21..], row(&b)[21..]);
    }

    /// A square on half pixels covers its inside fully and its border
    /// pixels by half (a quarter at the corners); a triangle covers half.
    #[test]
    fn polygon_coverage_is_exact() {
        let cov = coverage(&[[1.5, 1.5], [4.5, 1.5], [4.5, 4.5], [1.5, 4.5]], 6, 6);
        let at = |x: usize, y: usize| cov[y * 6 + x];
        assert!((at(2, 2) - 1.0).abs() < 1e-5);
        assert!((at(1, 2) - 0.5).abs() < 1e-5 && (at(4, 3) - 0.5).abs() < 1e-5);
        assert!((at(1, 1) - 0.25).abs() < 1e-5);
        assert_eq!(at(0, 0), 0.0);
        assert_eq!(at(5, 3), 0.0);
        let tri = coverage(&[[0.0, 0.0], [4.0, 0.0], [0.0, 4.0]], 4, 4);
        assert!((tri.iter().sum::<f32>() - 8.0).abs() < 1e-4);
        // Off the canvas to the left and right: clipped, rows still sum right.
        let wide = coverage(&[[-5.0, 1.0], [9.0, 1.0], [9.0, 2.0], [-5.0, 2.0]], 4, 3);
        assert_eq!(&wide[4..8], &[1.0, 1.0, 1.0, 1.0]);
        assert_eq!(&wide[8..12], &[0.0, 0.0, 0.0, 0.0]);
    }

    #[test]
    fn text_is_drawn() {
        let mut c = Canvas::new(20, 10, [0, 0, 0, 255]);
        let w = c.text(1.0, 1.0, 1.0, "1", RED, None);
        assert_eq!(w, 6.0);
        // '1': the stem is column 2 of the glyph.
        assert_eq!(red_at(&c, 3, 3), 255);
        assert_eq!(red_at(&c, 1, 3), 0);
        assert_eq!(text_width("abc", 2.0), 36.0);
    }
}
