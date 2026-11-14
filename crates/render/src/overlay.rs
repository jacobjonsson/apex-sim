//! 2D overlay for the HUD and the front end: solid rectangles in window
//! pixels, and text in a built-in 5 x 7 pixel font drawn as rectangles; and
//! shaped quads (rounded boxes, lines with round caps, arcs, gradients)
//! whose edges the pixel shader smooths from a signed distance, so the front
//! end's vector font and track maps are antialiased without a texture. No
//! textures, so it needs nothing beyond the renderer's one coloured-quad
//! pipeline.

/// An axis-aligned rectangle in window pixels (origin top left, y down).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OverlayRect {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
    /// Linear RGB and opacity (straight, not premultiplied, alpha).
    pub color: [f32; 4],
}

/// How the overlay's pixel shader shapes a quad (`ps_overlay`): each kind
/// is a signed distance [px] in the quad's own frame (`OverlayQuad::local`),
/// and the pixel's coverage is half a pixel either side of its zero.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum ShapeKind {
    /// The whole quad, sharp edged (gradients).
    Solid = 0,
    /// A box round the local origin: `params` = half width, half height,
    /// corner radius, and half the outline's width (0: filled).
    RoundBox = 1,
    /// A line from the local origin along +x: `params` = length, half
    /// width. Round caps, so polylines join smoothly.
    Capsule = 2,
    /// A circular arc round the local origin: `params` = radius, half the
    /// line's width, start angle and sweep [rad] (window frame, y down: a
    /// positive sweep turns clockwise on screen). Round caps.
    Arc = 3,
}

/// A shaped quad, in window pixels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OverlayQuad {
    /// Corners round the quad, drawn as the triangles 0 1 2 and 0 2 3.
    pub corners: [[f32; 2]; 4],
    /// Linear RGB and straight alpha at each corner, interpolated.
    pub colors: [[f32; 4]; 4],
    /// Each corner in the shape's own frame [px].
    pub local: [[f32; 2]; 4],
    pub params: [f32; 4],
    pub kind: ShapeKind,
    /// Drawn after this many of the overlay's rectangles: rectangles and
    /// quads keep the order they were added in.
    pub after: usize,
}

impl OverlayQuad {
    /// Signed distance [px] from the shape's edge at `p` (the shape's own
    /// frame; negative inside), as `ps_overlay` works it out: the shader's
    /// twin, for tests and anything that needs to know what is lit.
    pub fn distance(&self, p: [f32; 2]) -> f32 {
        let [a, b, c, d] = self.params;
        match self.kind {
            ShapeKind::Solid => f32::NEG_INFINITY,
            ShapeKind::RoundBox => {
                let (qx, qy) = (p[0].abs() - a + c, p[1].abs() - b + c);
                let dist = qx.max(0.0).hypot(qy.max(0.0)) + qx.max(qy).min(0.0) - c;
                if d > 0.0 { (dist + d).abs() - d } else { dist }
            }
            ShapeKind::Capsule => (p[0] - p[0].clamp(0.0, a)).hypot(p[1]) - b,
            ShapeKind::Arc => {
                let tau = std::f32::consts::TAU;
                let t = (p[1].atan2(p[0]) - c).rem_euclid(tau);
                if t <= d {
                    (p[0].hypot(p[1]) - a).abs() - b
                } else {
                    let end = |ang: f32| (p[0] - a * ang.cos()).hypot(p[1] - a * ang.sin());
                    end(c).min(end(c + d)) - b
                }
            }
        }
    }

    /// How much of a pixel centred at window point `at` the shape covers,
    /// 0..1 (the shader's antialiasing: half a pixel either side of the
    /// edge). `at` is mapped into the shape's frame through the quad's
    /// corners 0, 1 and 3.
    pub fn coverage(&self, at: [f32; 2]) -> f32 {
        let [p0, p1, _, p3] = self.corners;
        let (ux, uy) = (p1[0] - p0[0], p1[1] - p0[1]);
        let (vx, vy) = (p3[0] - p0[0], p3[1] - p0[1]);
        let det = ux * vy - uy * vx;
        if det.abs() < 1e-9 {
            return 0.0;
        }
        let (rx, ry) = (at[0] - p0[0], at[1] - p0[1]);
        let s = (rx * vy - ry * vx) / det;
        let t = (ux * ry - uy * rx) / det;
        if !((0.0..=1.0).contains(&s) && (0.0..=1.0).contains(&t)) {
            return 0.0;
        }
        let [l0, l1, _, l3] = self.local;
        let p = [l0[0] + s * (l1[0] - l0[0]) + t * (l3[0] - l0[0]), l0[1] + s * (l1[1] - l0[1]) + t * (l3[1] - l0[1])];
        (0.5 - self.distance(p)).clamp(0.0, 1.0)
    }
}

/// Rectangles and shaped quads, drawn in the order they were added over
/// the 3D view.
#[derive(Debug, Clone, Default)]
pub struct Overlay {
    rects: Vec<OverlayRect>,
    quads: Vec<OverlayQuad>,
}

/// Shaped quads reach this far [px] past their shape, for the smoothed
/// edge (half a pixel) to fade out inside them.
const FRINGE: f32 = 1.0;

/// Glyph cell width: 5 columns (of 7 rows) plus one column of spacing.
pub const GLYPH_COLUMNS: f32 = 6.0;

impl Overlay {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn clear(&mut self) {
        self.rects.clear();
        self.quads.clear();
    }

    pub fn rects(&self) -> &[OverlayRect] {
        &self.rects
    }

    pub fn quads(&self) -> &[OverlayQuad] {
        &self.quads
    }

    /// Rectangles and quads together: what the renderer's per-frame limit
    /// counts.
    pub fn primitives(&self) -> usize {
        self.rects.len() + self.quads.len()
    }

    fn quad(&mut self, corners: [[f32; 2]; 4], colors: [[f32; 4]; 4], local: [[f32; 2]; 4], params: [f32; 4], kind: ShapeKind) {
        let finite = corners.iter().chain(&local).flatten().chain(&params).all(|v| v.is_finite());
        if finite {
            self.quads.push(OverlayQuad { corners, colors, local, params, kind, after: self.rects.len() });
        }
    }

    /// A rectangle shaded between its corners' colours: top left, top
    /// right, bottom right, bottom left.
    pub fn gradient(&mut self, x: f32, y: f32, w: f32, h: f32, colors: [[f32; 4]; 4]) {
        if w > 0.0 && h > 0.0 {
            let corners = [[x, y], [x + w, y], [x + w, y + h], [x, y + h]];
            self.quad(corners, colors, [[0.0; 2]; 4], [0.0; 4], ShapeKind::Solid);
        }
    }

    /// A box with rounded corners (`radius` [px], at most half its
    /// shorter side), smooth edged.
    pub fn round_rect(&mut self, x: f32, y: f32, w: f32, h: f32, radius: f32, color: [f32; 4]) {
        self.round_box(x, y, w, h, radius, 0.0, color);
    }

    /// The outline of a rounded box, `width` [px] wide inside its edge.
    #[allow(clippy::too_many_arguments)]
    pub fn round_rect_outline(&mut self, x: f32, y: f32, w: f32, h: f32, radius: f32, width: f32, color: [f32; 4]) {
        if width > 0.0 {
            self.round_box(x, y, w, h, radius, 0.5 * width, color);
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn round_box(&mut self, x: f32, y: f32, w: f32, h: f32, radius: f32, outline: f32, color: [f32; 4]) {
        if !(w > 0.0 && h > 0.0) {
            return;
        }
        let (hw, hh) = (0.5 * w, 0.5 * h);
        let r = radius.clamp(0.0, hw.min(hh));
        let (ex, ey) = (hw + FRINGE, hh + FRINGE);
        let (cx, cy) = (x + hw, y + hh);
        let corners = [[cx - ex, cy - ey], [cx + ex, cy - ey], [cx + ex, cy + ey], [cx - ex, cy + ey]];
        let local = [[-ex, -ey], [ex, -ey], [ex, ey], [-ex, ey]];
        self.quad(corners, [color; 4], local, [hw, hh, r, outline], ShapeKind::RoundBox);
    }

    /// A filled circle.
    pub fn disc(&mut self, cx: f32, cy: f32, radius: f32, color: [f32; 4]) {
        self.round_rect(cx - radius, cy - radius, 2.0 * radius, 2.0 * radius, radius, color);
    }

    /// A line `width` [px] wide from (x0, y0) to (x1, y1), with round caps
    /// (a zero-length line is a dot).
    pub fn line(&mut self, x0: f32, y0: f32, x1: f32, y1: f32, width: f32, color: [f32; 4]) {
        // NaN too.
        if width.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
            return;
        }
        let (dx, dy) = (x1 - x0, y1 - y0);
        let len = dx.hypot(dy);
        // Along and across the line; a dot faces anywhere.
        let (ux, uy) = if len > 1e-6 { (dx / len, dy / len) } else { (1.0, 0.0) };
        let (nx, ny) = (-uy, ux);
        let hw = 0.5 * width;
        let (a0, a1, c) = (-hw - FRINGE, len + hw + FRINGE, hw + FRINGE);
        let at = |a: f32, b: f32| [x0 + ux * a + nx * b, y0 + uy * a + ny * b];
        let corners = [at(a0, -c), at(a1, -c), at(a1, c), at(a0, c)];
        let local = [[a0, -c], [a1, -c], [a1, c], [a0, c]];
        self.quad(corners, [color; 4], local, [len, hw, 0.0, 0.0], ShapeKind::Capsule);
    }

    /// Lines through `points` in turn (closed: back to the first).
    pub fn polyline(&mut self, points: &[[f32; 2]], closed: bool, width: f32, color: [f32; 4]) {
        for w in points.windows(2) {
            self.line(w[0][0], w[0][1], w[1][0], w[1][1], width, color);
        }
        if let (true, [first, .., last]) = (closed, points) {
            self.line(last[0], last[1], first[0], first[1], width, color);
        }
    }

    /// An arc of the circle round (cx, cy), `width` [px] wide, from angle
    /// `start` through `sweep` [rad], in the window's frame (y down: a
    /// positive sweep turns clockwise on screen).
    #[allow(clippy::too_many_arguments)]
    pub fn arc(&mut self, cx: f32, cy: f32, radius: f32, start: f32, sweep: f32, width: f32, color: [f32; 4]) {
        if !(width > 0.0 && radius > 0.0) {
            return;
        }
        let (start, sweep) = if sweep < 0.0 { (start + sweep, -sweep) } else { (start, sweep) };
        let start = start.rem_euclid(std::f32::consts::TAU);
        let sweep = sweep.min(std::f32::consts::TAU);
        let e = radius + 0.5 * width + FRINGE;
        let corners = [[cx - e, cy - e], [cx + e, cy - e], [cx + e, cy + e], [cx - e, cy + e]];
        let local = [[-e, -e], [e, -e], [e, e], [-e, e]];
        self.quad(corners, [color; 4], local, [radius, 0.5 * width, start, sweep], ShapeKind::Arc);
    }

    pub fn rect(&mut self, x: f32, y: f32, w: f32, h: f32, color: [f32; 4]) {
        if w > 0.0 && h > 0.0 {
            self.rects.push(OverlayRect { x, y, w, h, color });
        }
    }

    /// Width of `text` at font pixel size `px` (no trailing spacing).
    pub fn text_width(text: &str, px: f32) -> f32 {
        let n = text.chars().count() as f32;
        if n == 0.0 { 0.0 } else { (n * GLYPH_COLUMNS - 1.0) * px }
    }

    /// Draw `text` with its top-left corner at (x, y); each font pixel is
    /// `px` window pixels square. Lower case is drawn as upper case;
    /// characters without a glyph as '?'. Returns the text's width.
    pub fn text(&mut self, x: f32, y: f32, px: f32, text: &str, color: [f32; 4]) -> f32 {
        for (i, ch) in text.chars().enumerate() {
            let gx = x + i as f32 * GLYPH_COLUMNS * px;
            for (row, bits) in glyph(ch).iter().enumerate() {
                // One rectangle per horizontal run of lit pixels.
                let mut col = 0;
                while col < 5 {
                    if bits >> (4 - col) & 1 == 0 {
                        col += 1;
                        continue;
                    }
                    let start = col;
                    while col < 5 && bits >> (4 - col) & 1 == 1 {
                        col += 1;
                    }
                    self.rect(gx + start as f32 * px, y + row as f32 * px, (col - start) as f32 * px, px, color);
                }
            }
        }
        Self::text_width(text, px)
    }
}

/// Rows top to bottom, bit 4 = leftmost column.
fn glyph(ch: char) -> [u8; 7] {
    match ch.to_ascii_uppercase() {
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
        ':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        '-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        '+' => [0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00],
        '/' => [0x00, 0x01, 0x02, 0x04, 0x08, 0x10, 0x00],
        '%' => [0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03],
        // For telemetry channel names and units (telemetry-plot).
        '_' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F],
        '[' => [0x0E, 0x08, 0x08, 0x08, 0x08, 0x08, 0x0E],
        ']' => [0x0E, 0x02, 0x02, 0x02, 0x02, 0x02, 0x0E],
        '(' => [0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02],
        ')' => [0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08],
        ',' => [0x00, 0x00, 0x00, 0x00, 0x0C, 0x04, 0x08],
        '=' => [0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00],
        _ => [0x0E, 0x11, 0x01, 0x02, 0x04, 0x00, 0x04],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Lit font pixels covered by the overlay's rectangles, as a set.
    fn coverage(o: &Overlay, px: f32) -> Vec<(i32, i32)> {
        let mut cells = Vec::new();
        for r in o.rects() {
            let (x0, y0) = ((r.x / px).round() as i32, (r.y / px).round() as i32);
            for dx in 0..(r.w / px).round() as i32 {
                for dy in 0..(r.h / px).round() as i32 {
                    cells.push((x0 + dx, y0 + dy));
                }
            }
        }
        cells.sort_unstable();
        cells
    }

    #[test]
    fn text_draws_each_lit_pixel_once_with_runs_merged() {
        let mut o = Overlay::new();
        let w = o.text(0.0, 0.0, 2.0, "1-", [1.0; 4]);
        assert_eq!(w, Overlay::text_width("1-", 2.0));
        assert_eq!(w, 22.0); // 2 glyphs x 6 columns - 1 spacing, at 2 px
        // '1' has 7 rows of runs (row 0 one pixel, row 6 three); '-' one run.
        assert_eq!(o.rects().len(), 8);
        let lit: usize = glyph('1').iter().chain(glyph('-').iter()).map(|b| b.count_ones() as usize).sum();
        let cells = coverage(&o, 2.0);
        assert_eq!(cells.len(), lit);
        let mut dedup = cells.clone();
        dedup.dedup();
        assert_eq!(dedup.len(), cells.len(), "no pixel drawn twice");
        // The dash sits in the second cell (x 6..11), middle row.
        assert!(cells.contains(&(6, 3)) && cells.contains(&(10, 3)) && !cells.contains(&(11, 3)));
    }

    fn covered(o: &Overlay, at: [f32; 2]) -> f32 {
        o.quads().iter().map(|q| q.coverage(at)).fold(0.0, f32::max)
    }

    #[test]
    fn shapes_cover_what_they_draw_with_smooth_edges() {
        let white = [1.0; 4];
        // A 4 px line from (10, 10) to (30, 10): round caps 2 px past its
        // ends, half covered on its edge.
        let mut o = Overlay::new();
        o.line(10.0, 10.0, 30.0, 10.0, 4.0, white);
        assert_eq!(covered(&o, [20.0, 10.0]), 1.0);
        assert_eq!(covered(&o, [8.5, 10.0]), 1.0);
        assert!((covered(&o, [20.0, 12.0]) - 0.5).abs() < 1e-4);
        assert_eq!(covered(&o, [20.0, 13.0]), 0.0);
        assert_eq!(covered(&o, [33.0, 10.0]), 0.0);
        // Diagonal: the same width across it.
        let mut o = Overlay::new();
        o.line(0.0, 0.0, 30.0, 30.0, 4.0, white);
        assert_eq!(covered(&o, [15.0, 15.0]), 1.0);
        let off = 2.0 / 2f32.sqrt();
        assert!((covered(&o, [15.0 + off, 15.0 - off]) - 0.5).abs() < 1e-3);

        // A rounded box 40 x 20 with 8 px corners: the corner is cut.
        let mut o = Overlay::new();
        o.round_rect(0.0, 0.0, 40.0, 20.0, 8.0, white);
        assert_eq!(covered(&o, [20.0, 10.0]), 1.0);
        assert_eq!(covered(&o, [1.0, 10.0]), 1.0);
        assert_eq!(covered(&o, [0.6, 0.6]), 0.0, "corner rounded off");
        // Its outline: lit at the edge, not in the middle.
        let mut o = Overlay::new();
        o.round_rect_outline(0.0, 0.0, 40.0, 20.0, 8.0, 2.0, white);
        assert_eq!(covered(&o, [20.0, 10.0]), 0.0);
        assert!(covered(&o, [20.0, 1.0]) > 0.99);

        // A quarter arc of radius 10 round (50, 50), 2 px wide, from 0
        // (east) clockwise on screen to south.
        let mut o = Overlay::new();
        o.arc(50.0, 50.0, 10.0, 0.0, std::f32::consts::FRAC_PI_2, 2.0, white);
        let r = 10.0 / 2f32.sqrt();
        assert_eq!(covered(&o, [50.0 + r, 50.0 + r]), 1.0, "south-east, on the arc");
        assert_eq!(covered(&o, [50.0 + r, 50.0 - r]), 0.0, "north-east: not swept");
        assert_eq!(covered(&o, [60.0, 49.5]), 1.0, "round cap at the start");
        // A negative sweep is the same arc drawn the other way.
        let mut back = Overlay::new();
        back.arc(50.0, 50.0, 10.0, std::f32::consts::FRAC_PI_2, -std::f32::consts::FRAC_PI_2, 2.0, white);
        assert_eq!(covered(&back, [50.0 + r, 50.0 + r]), 1.0);
        assert_eq!(covered(&back, [50.0 + r, 50.0 - r]), 0.0);
    }

    #[test]
    fn rectangles_and_quads_keep_their_order() {
        let mut o = Overlay::new();
        o.line(0.0, 0.0, 1.0, 1.0, 1.0, [1.0; 4]);
        o.rect(0.0, 0.0, 1.0, 1.0, [1.0; 4]);
        o.rect(0.0, 0.0, 1.0, 1.0, [1.0; 4]);
        o.disc(5.0, 5.0, 2.0, [1.0; 4]);
        o.gradient(0.0, 0.0, 10.0, 10.0, [[0.0; 4], [1.0; 4], [1.0; 4], [0.0; 4]]);
        let after: Vec<usize> = o.quads().iter().map(|q| q.after).collect();
        assert_eq!(after, [0, 2, 2]);
        assert_eq!(o.primitives(), 5);
        // Nothing for empty or broken shapes.
        o.line(0.0, 0.0, f32::NAN, 0.0, 1.0, [1.0; 4]);
        o.round_rect(0.0, 0.0, 0.0, 5.0, 1.0, [1.0; 4]);
        o.arc(0.0, 0.0, 0.0, 0.0, 1.0, 1.0, [1.0; 4]);
        assert_eq!(o.primitives(), 5);
        o.clear();
        assert_eq!(o.primitives(), 0);
    }

    #[test]
    fn every_hud_character_has_its_own_glyph() {
        let unknown = glyph('\u{1}');
        for ch in "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ:.-+/%_[](),=".chars() {
            assert_ne!(glyph(ch), unknown, "{ch}");
            assert!(glyph(ch).iter().all(|row| *row < 32), "{ch}: 5 columns");
        }
        assert_eq!(glyph('a'), glyph('A'));
        let mut o = Overlay::new();
        o.text(0.0, 0.0, 1.0, "  ", [1.0; 4]);
        assert!(o.rects().is_empty());
    }
}
