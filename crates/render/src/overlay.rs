//! 2D overlay for the HUD: solid rectangles in window pixels, and text in a
//! built-in 5 x 7 pixel font drawn as rectangles. No textures, so it needs
//! nothing beyond the renderer's one coloured-quad pipeline.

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

/// A list of rectangles, drawn in order over the 3D view.
#[derive(Debug, Clone, Default)]
pub struct Overlay {
    rects: Vec<OverlayRect>,
}

/// Glyph cell width: 5 columns (of 7 rows) plus one column of spacing.
pub const GLYPH_COLUMNS: f32 = 6.0;

impl Overlay {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn clear(&mut self) {
        self.rects.clear();
    }

    pub fn rects(&self) -> &[OverlayRect] {
        &self.rects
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
