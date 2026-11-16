//! A vector font for the front end, drawn through the overlay's shaped
//! quads: every glyph is a few strokes of one width (lines and circular
//! arcs, round capped), so it is smooth at any size and its weight is just
//! the stroke's width. The letters are squared-off rounds (straight sides
//! joined by quarter circles) in the manner of a race number or a pit
//! board, with a large x-height so body text reads small. Original, hand
//! defined below; digits are all one width, so times and numbers line up.
//!
//! Glyphs are drawn in units where the capitals are 10 tall: baseline 0,
//! x-height 7, descenders to -3. Each is a list of paths separated by `;`:
//!   - `x,y x,y,r x,y ...`: a polyline; a third number rounds that corner
//!     with a fillet of radius r (shortened to fit the segments beside it);
//!     a leading `z` closes it (every corner may then be rounded);
//!   - `.x,y`: a dot;
//!   - `a cx,cy,r,start,sweep`: an arc, angles in degrees anticlockwise
//!     from +x (y up).

use crate::Overlay;
use std::collections::HashMap;
use std::sync::OnceLock;

/// Stroke width as a share of the capital height.
pub const LIGHT: f32 = 0.075;
pub const REGULAR: f32 = 0.105;
pub const BOLD: f32 = 0.155;

/// Glyph units per capital height.
const CAP: f32 = 10.0;
/// Space between neighbouring strokes' edges [units].
const GAP: f32 = 1.9;
/// The same, for [`glyph_paths`]' users: two glyphs sit their widths, a
/// stroke and this apart [units of a tenth of the capital height].
pub const LETTER_GAP: f32 = GAP;
/// A word space [units].
const SPACE: f32 = 3.6;
/// A dot's diameter, in stroke widths.
const DOT: f32 = 1.35;

/// How text is drawn: its capital height [px], stroke weight (a share of
/// that height) and extra space between letters [px].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TextStyle {
    pub size: f32,
    pub weight: f32,
    pub tracking: f32,
}

impl TextStyle {
    pub const fn new(size: f32) -> Self {
        Self { size, weight: REGULAR, tracking: 0.0 }
    }

    pub const fn weight(self, weight: f32) -> Self {
        Self { weight, ..self }
    }

    pub const fn bold(self) -> Self {
        self.weight(BOLD)
    }

    pub const fn light(self) -> Self {
        self.weight(LIGHT)
    }

    /// Extra space between letters, as a share of the capital height.
    pub const fn spaced(self, share: f32) -> Self {
        Self { tracking: share * self.size, ..self }
    }

    /// Pixels per glyph unit.
    fn unit(self) -> f32 {
        self.size / CAP
    }

    /// The stroke's width [px].
    pub fn stroke(self) -> f32 {
        self.weight * self.size
    }

    /// Height of the lower-case letters [px].
    pub fn x_height(self) -> f32 {
        0.7 * self.size
    }

    /// How far descenders reach below the baseline [px].
    pub fn descent(self) -> f32 {
        0.3 * self.size + 0.5 * self.stroke()
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Stroke {
    Line([f32; 2], [f32; 2]),
    /// Centre, radius, start angle and signed sweep [rad] (y up,
    /// anticlockwise positive).
    Arc([f32; 2], f32, f32, f32),
    Dot([f32; 2]),
}

#[derive(Debug, Clone, PartialEq)]
struct Glyph {
    width: f32,
    strokes: Vec<Stroke>,
}

/// (character, width [units], strokes).
const GLYPHS: &[(char, f32, &str)] = &[
    ('A', 8.0, "0,0 0,10,3 8,10,3 8,0; 0,4.6 8,4.6"),
    ('B', 7.5, "0,0 0,10 6.2,10,2.4 6.2,5.3,2.4 0,5.3; 0,5.3 7.5,5.3,2.6 7.5,0,2.6 0,0"),
    ('C', 7.5, "7.5,10 0,10,3 0,0,3 7.5,0"),
    ('D', 7.5, "z 0,0 0,10 7.5,10,3.2 7.5,0,3.2"),
    ('E', 7.0, "7,10 0,10 0,0 7,0; 0,5.2 6,5.2"),
    ('F', 7.0, "7,10 0,10 0,0; 0,5.2 6,5.2"),
    ('G', 7.5, "7.5,10 0,10,3 0,0,3 7.5,0,3 7.5,5 4,5"),
    ('H', 7.5, "0,0 0,10; 7.5,0 7.5,10; 0,5.2 7.5,5.2"),
    ('I', 0.0, "0,0 0,10"),
    ('J', 6.5, "6.5,10 6.5,0,2.8 0,0,1.4 0,2.6"),
    ('K', 7.5, "0,0 0,10; 7.5,10 2.2,5.2 0,5.2; 2.2,5.2 7.5,0"),
    ('L', 6.5, "0,10 0,0 6.5,0"),
    ('M', 9.0, "0,0 0,10 4.5,3.6 9,10 9,0"),
    ('N', 7.5, "0,0 0,10 7.5,0 7.5,10"),
    ('O', 8.0, "z 0,0,3 0,10,3 8,10,3 8,0,3"),
    ('P', 7.5, "0,0 0,10 7.5,10,2.6 7.5,4.6,2.6 0,4.6"),
    ('Q', 8.0, "z 0,0,3 0,10,3 8,10,3 8,0,3; 5,2.6 8.4,-0.8"),
    ('R', 7.5, "0,0 0,10 7.5,10,2.6 7.5,4.6,2.6 0,4.6; 4.4,4.6 7.5,0"),
    ('S', 7.5, "7.5,10 0,10,2.5 0,5.2,2.5 7.5,5.2,2.6 7.5,0,2.6 0,0"),
    ('T', 8.0, "0,10 8,10; 4,10 4,0"),
    ('U', 7.5, "0,10 0,0,3 7.5,0,3 7.5,10"),
    ('V', 8.0, "0,10 4,0 8,10"),
    ('W', 11.0, "0,10 2.6,0 5.5,7.5 8.4,0 11,10"),
    ('X', 8.0, "0,10 8,0; 0,0 8,10"),
    ('Y', 8.0, "0,10 4,5 8,10; 4,5 4,0"),
    ('Z', 7.5, "0,10 7.5,10 0,0 7.5,0"),
    ('a', 6.5, "0.3,7 6.5,7,2.2 6.5,0; 6.5,4 0,4,1.8 0,0,1.8 6.5,0"),
    ('b', 6.5, "0,10 0,0 6.5,0,2.2 6.5,7,2.2 0,7"),
    ('c', 6.0, "6,7 0,7,2.2 0,0,2.2 6,0"),
    ('d', 6.5, "6.5,10 6.5,0 0,0,2.2 0,7,2.2 6.5,7"),
    ('e', 6.5, "0,3.6 6.5,3.6 6.5,7,2.2 0,7,2.2 0,0,2.2 6,0"),
    ('f', 4.5, "4.5,10 1.6,10,1.8 1.6,0; 0,7 4.5,7"),
    ('g', 6.5, "6.5,0 0,0,2.2 0,7,2.2 6.5,7; 6.5,7 6.5,-3,2.2 0.3,-3"),
    ('h', 6.5, "0,10 0,0; 0,7 6.5,7,2.2 6.5,0"),
    ('i', 0.0, "0,0 0,7; .0,9.4"),
    ('j', 2.2, "2.2,7 2.2,-3,1.8 0,-3; .2.2,9.4"),
    ('k', 6.0, "0,10 0,0; 6,7 1.8,3.4 0,3.4; 1.8,3.4 6,0"),
    ('l', 1.6, "0,10 0,0,1.2 1.6,0"),
    ('m', 9.5, "0,0 0,7 9.5,7,2 9.5,0; 4.75,7 4.75,0"),
    ('n', 6.5, "0,0 0,7 6.5,7,2.2 6.5,0"),
    ('o', 6.5, "z 0,0,2.2 0,7,2.2 6.5,7,2.2 6.5,0,2.2"),
    ('p', 6.5, "0,-3 0,7 6.5,7,2.2 6.5,0,2.2 0,0"),
    ('q', 6.5, "6.5,-3 6.5,7 0,7,2.2 0,0,2.2 6.5,0"),
    ('r', 4.8, "0,0 0,7; 0,4.4 0,7,2.4 4.8,7"),
    ('s', 6.0, "6,7 0,7,1.8 0,3.6,1.8 6,3.6,1.8 6,0,1.8 0,0"),
    ('t', 4.5, "1.6,10 1.6,0,1.6 4.5,0; 0,7 4.5,7"),
    ('u', 6.5, "0,7 0,0,2.2 6.5,0; 6.5,7 6.5,0"),
    ('v', 7.0, "0,7 3.5,0 7,7"),
    ('w', 10.0, "0,7 2.5,0 5,5.2 7.5,0 10,7"),
    ('x', 6.5, "0,7 6.5,0; 0,0 6.5,7"),
    ('y', 6.5, "0,7 0,0,2.2 6.5,0; 6.5,7 6.5,-3,2.2 0.3,-3"),
    ('z', 6.0, "0,7 6,7 0,0 6,0"),
    ('0', 7.0, "z 0,0,3 0,10,3 7,10,3 7,0,3"),
    ('1', 7.0, "1.6,8 4,10 4,0"),
    ('2', 7.0, "0,10 7,10,2.6 7,5.2,2.6 0,5.2,2.4 0,0 7,0"),
    ('3', 7.0, "0,10 7,10,2.6 7,0,2.6 0,0; 2.2,5.2 7,5.2"),
    ('4', 7.0, "5.2,0 5.2,10 0,3.2 7,3.2"),
    ('5', 7.0, "7,10 0,10 0,5.4 7,5.4,2.6 7,0,2.6 0,0"),
    ('6', 7.0, "7,10 0,10,2.6 0,0,2.6 7,0,2.6 7,5.4,2.6 0,5.4"),
    ('7', 7.0, "0,10 7,10 2.4,0"),
    ('8', 7.0, "z 0.4,5.3,2.2 0.4,10,2.2 6.6,10,2.2 6.6,5.3,2.2; z 0,0,2.6 0,5.3,2.6 7,5.3,2.6 7,0,2.6"),
    ('9', 7.0, "0,0 7,0,2.6 7,10,2.6 0,10,2.6 0,4.6,2.6 7,4.6"),
    ('.', 0.0, ".0,0"),
    (',', 0.8, "0.8,0.6 0,-1.8"),
    (':', 0.0, ".0,0; .0,6"),
    (';', 0.8, ".0.8,6; 0.8,0.6 0,-1.8"),
    ('!', 0.0, "0,10 0,3.4; .0,0"),
    ('?', 6.0, "0,10 6,10,2.4 6,5.4,2.2 3,5.4,1.4 3,3.2; .3,0"),
    ('\'', 0.0, "0,10 0,7.4"),
    ('"', 2.0, "0,10 0,7.4; 2,10 2,7.4"),
    ('-', 4.4, "0,4.4 4.4,4.4"),
    ('\u{2013}', 6.0, "0,4.4 6,4.4"),
    ('\u{2014}', 9.0, "0,4.4 9,4.4"),
    ('+', 6.0, "0,4.4 6,4.4; 3,1.4 3,7.4"),
    ('=', 6.0, "0,3 6,3; 0,6 6,6"),
    ('/', 5.0, "0,-1 5,11"),
    ('%', 7.5, "0,0 7.5,10; z 0,7,1 0,10,1 2.6,10,1 2.6,7,1; z 4.9,0,1 4.9,3,1 7.5,3,1 7.5,0,1"),
    ('(', 3.2, "a 7.2,5,7.2,123.6,112.8"),
    (')', 3.2, "a -4,5,7.2,-56.4,112.8"),
    ('[', 2.4, "2.4,11 0,11 0,-1 2.4,-1"),
    (']', 2.4, "0,11 2.4,11 2.4,-1 0,-1"),
    ('_', 7.0, "0,-1.6 7,-1.6"),
    ('<', 5.0, "5,8.4 0,4.4 5,0.4"),
    ('>', 5.0, "0,8.4 5,4.4 0,0.4"),
    ('#', 7.5, "2.2,0 3.2,10; 5,0 6,10; 0,3.3 7.5,3.3; 0,6.7 7.5,6.7"),
    ('$', 7.0, "7,8.6 0,8.6,2.2 0,5,2.2 7,5,2.2 7,1.4,2.2 0,1.4; 3.5,10.6 3.5,8.6; 3.5,1.4 3.5,-0.6"),
    ('&', 8.0, "8,0 1.4,6.4,1 1.4,10,1.6 5.4,10,1.6 5.4,7.2,1.2 0,3.6,1.4 0,0,2 4.6,0,2 8,3.8"),
    ('*', 5.0, "2.5,4.6 2.5,10; 0.2,6 4.8,8.6; 0.2,8.6 4.8,6"),
    ('@', 10.0, "7,6.8 2.6,6.8,1.6 2.6,2.2,1.6 7,2.2; 7,6.8 7,2.2 10,2.2,1.4 10,10,3 0,10,3 0,-0.8,3 7.6,-0.8"),
    ('\\', 5.0, "0,11 5,-1"),
    ('^', 5.2, "0,6.6 2.6,10 5.2,6.6"),
    ('`', 1.4, "0,10 1.4,8.2"),
    ('{', 3.2, "3.2,11 1.6,11,1.4 1.6,6,0.8 0,5; 0,5 1.6,4,0.8 1.6,-1,1.4 3.2,-1"),
    ('}', 3.2, "0,11 1.6,11,1.4 1.6,6,0.8 3.2,5; 3.2,5 1.6,4,0.8 1.6,-1,1.4 0,-1"),
    ('|', 0.0, "0,11 0,-1"),
    ('~', 5.6, "a 1.4,4.4,1.4,180,-180; a 4.2,4.4,1.4,180,180"),
    ('\u{b0}', 2.6, "z 0,7.4,1.2 0,10,1.2 2.6,10,1.2 2.6,7.4,1.2"),
    // Superscript two (m^2): the 2 at under half size, its foot at 5.6.
    ('\u{b2}', 3.2, "0,10 3.2,10,1.2 3.2,7.9,1.2 0,7.9,1.1 0,5.6 3.2,5.6"),
    ('\u{b7}', 0.0, ".0,4.4"),
    ('\u{d7}', 5.0, "0,1.8 5,6.8; 0,6.8 5,1.8"),
    ('\u{2190}', 8.0, "0,4.4 8,4.4; 3.2,7.6 0,4.4 3.2,1.2"),
    ('\u{2192}', 8.0, "0,4.4 8,4.4; 4.8,7.6 8,4.4 4.8,1.2"),
    ('\u{2191}', 6.4, "3.2,0 3.2,9; 0,5.8 3.2,9 6.4,5.8"),
    ('\u{2193}', 6.4, "3.2,9 3.2,0; 0,3.2 3.2,0 6.4,3.2"),
    ('\u{2039}', 3.2, "3.2,8 0,4.4 3.2,0.8"),
    ('\u{203a}', 3.2, "0,8 3.2,4.4 0,0.8"),
    ('\u{2713}', 7.0, "0,4.6 2.6,1.2 7,8.6"),
];

/// Every glyph, built once.
fn glyphs() -> &'static HashMap<char, Glyph> {
    static GLYPH_MAP: OnceLock<HashMap<char, Glyph>> = OnceLock::new();
    GLYPH_MAP.get_or_init(|| GLYPHS.iter().map(|&(c, width, def)| (c, Glyph { width, strokes: parse(def) })).collect())
}

/// `ch`'s glyph, or the question mark's (and None for a space).
fn glyph(ch: char) -> Option<&'static Glyph> {
    if ch == ' ' {
        return None;
    }
    let map = glyphs();
    map.get(&ch).or_else(|| map.get(&'?'))
}

/// Whether `ch` has a glyph of its own.
pub fn has_glyph(ch: char) -> bool {
    ch == ' ' || glyphs().contains_key(&ch)
}

fn numbers(s: &str) -> Vec<f32> {
    s.split(',').map(|v| v.trim().parse::<f32>().unwrap_or_else(|_| panic!("font: bad number {v:?}"))).collect()
}

/// One glyph's strokes from its definition (see the module docs).
fn parse(def: &str) -> Vec<Stroke> {
    let mut strokes = Vec::new();
    for path in def.split(';').map(str::trim).filter(|p| !p.is_empty()) {
        if let Some(rest) = path.strip_prefix('.') {
            let v = numbers(rest);
            strokes.push(Stroke::Dot([v[0], v[1]]));
        } else if let Some(rest) = path.strip_prefix("a ") {
            let v = numbers(rest);
            strokes.push(Stroke::Arc([v[0], v[1]], v[2], v[3].to_radians(), v[4].to_radians()));
        } else {
            let (closed, rest) = match path.strip_prefix("z ") {
                Some(rest) => (true, rest),
                None => (false, path),
            };
            let points: Vec<Vec<f32>> = rest.split_whitespace().map(numbers).collect();
            filleted(&points, closed, &mut strokes);
        }
    }
    strokes
}

/// A polyline through `points` ([x, y] or [x, y, radius]) with its corners
/// rounded as asked: lines between the fillets' tangent points, and an arc
/// for each fillet.
fn filleted(points: &[Vec<f32>], closed: bool, out: &mut Vec<Stroke>) {
    let n = points.len();
    let at = |i: usize| [points[i % n][0], points[i % n][1]];
    let radius = |i: usize| points[i % n].get(2).copied().unwrap_or(0.0);
    let sub = |a: [f32; 2], b: [f32; 2]| [a[0] - b[0], a[1] - b[1]];
    let len = |v: [f32; 2]| v[0].hypot(v[1]);
    // Where each vertex's fillet starts and ends (the vertex itself when it
    // is sharp, or an end of an open path).
    let mut ends = Vec::with_capacity(n);
    for i in 0..n {
        let p = at(i);
        let interior = closed || (i > 0 && i + 1 < n);
        let r = radius(i);
        if !interior || r <= 0.0 {
            ends.push((p, p));
            continue;
        }
        let (a, b) = (at(i + n - 1), at(i + 1));
        let (la, lb) = (len(sub(p, a)), len(sub(b, p)));
        let (u1, u2) = (sub(p, a).map(|v| v / la), sub(b, p).map(|v| v / lb));
        let turn = (u1[0] * u2[0] + u1[1] * u2[1]).clamp(-1.0, 1.0).acos();
        if turn < 1e-3 {
            ends.push((p, p));
            continue;
        }
        let half_tan = (0.5 * turn).tan();
        let t = (r * half_tan).min(0.5 * la).min(0.5 * lb);
        let r = t / half_tan;
        let entry = [p[0] - u1[0] * t, p[1] - u1[1] * t];
        let exit = [p[0] + u2[0] * t, p[1] + u2[1] * t];
        let left = u1[0] * u2[1] - u1[1] * u2[0] > 0.0;
        let normal = if left { [-u1[1], u1[0]] } else { [u1[1], -u1[0]] };
        let centre = [entry[0] + normal[0] * r, entry[1] + normal[1] * r];
        let start = (entry[1] - centre[1]).atan2(entry[0] - centre[0]);
        out.push(Stroke::Arc(centre, r, start, if left { turn } else { -turn }));
        ends.push((entry, exit));
    }
    let segments = if closed { n } else { n - 1 };
    for i in 0..segments {
        let from = ends[i].1;
        let to = ends[(i + 1) % n].0;
        out.push(Stroke::Line(from, to));
    }
}

/// A glyph as plain geometry, for drawing it outside the overlay (a race
/// number painted on a car): its width between the centres of its
/// outermost strokes, and each stroke's centreline as a polyline (arcs cut
/// into pieces of at most `max_angle` [rad]; a dot is one point), in
/// units of a tenth of the capital height, baseline at y 0, y up. Drawn
/// with round caps and joins `weight` x 10 units wide, it is the overlay's
/// glyph. None for a space or a character without a glyph.
pub fn glyph_paths(ch: char, max_angle: f32) -> Option<(f32, Vec<Vec<[f32; 2]>>)> {
    if !glyphs().contains_key(&ch) {
        return None;
    }
    let g = glyph(ch)?;
    let paths = g
        .strokes
        .iter()
        .map(|s| match *s {
            Stroke::Line(a, b) => vec![a, b],
            Stroke::Dot(c) => vec![c],
            Stroke::Arc(c, r, start, sweep) => {
                let n = ((sweep.abs() / max_angle.max(1e-3)).ceil() as usize).max(1);
                (0..=n)
                    .map(|k| {
                        let a = start + sweep * k as f32 / n as f32;
                        [c[0] + r * a.cos(), c[1] + r * a.sin()]
                    })
                    .collect()
            }
        })
        .collect();
    Some((g.width, paths))
}

/// How far the pen moves for `ch` [units], stroke width `stroke` [units].
fn advance_units(ch: char, stroke: f32) -> f32 {
    match glyph(ch) {
        None => SPACE,
        Some(g) => g.width + stroke + GAP,
    }
}

/// Width of `text` drawn in `style` [px], from the left edge of its first
/// stroke to the right edge of its last.
pub fn text_width(text: &str, style: TextStyle) -> f32 {
    let stroke = style.weight * CAP;
    let mut w = 0.0;
    let mut n = 0;
    for ch in text.chars() {
        w += advance_units(ch, stroke) * style.unit() + style.tracking;
        n += 1;
    }
    if n == 0 { 0.0 } else { w - GAP * style.unit() - style.tracking }
}

/// Draw `text` with the top of its capitals at `y` and its left edge at
/// `x` [px]; returns its width.
pub fn draw_text(o: &mut Overlay, x: f32, y: f32, style: TextStyle, text: &str, color: [f32; 4]) -> f32 {
    let u = style.unit();
    let stroke_units = style.weight * CAP;
    let width = style.stroke();
    let baseline = y + style.size;
    let mut pen = x + 0.5 * width;
    for ch in text.chars() {
        if let Some(g) = glyph(ch) {
            let p = |q: [f32; 2]| [pen + q[0] * u, baseline - q[1] * u];
            for s in &g.strokes {
                match *s {
                    Stroke::Line(a, b) => {
                        let (a, b) = (p(a), p(b));
                        o.line(a[0], a[1], b[0], b[1], width, color);
                    }
                    // y flips: an anticlockwise sweep (y up) turns clockwise
                    // on screen, where the overlay's angles run clockwise.
                    Stroke::Arc(c, r, start, sweep) => {
                        let c = p(c);
                        o.arc(c[0], c[1], r * u, -start, -sweep, width, color);
                    }
                    Stroke::Dot(c) => {
                        let c = p(c);
                        o.disc(c[0], c[1], 0.5 * DOT * width, color);
                    }
                }
            }
        }
        pen += advance_units(ch, stroke_units) * u + style.tracking;
    }
    text_width(text, style)
}

/// Draw `text` right-aligned to `right`.
pub fn draw_text_right(o: &mut Overlay, right: f32, y: f32, style: TextStyle, text: &str, color: [f32; 4]) -> f32 {
    let w = text_width(text, style);
    draw_text(o, right - w, y, style, text, color)
}

/// Draw `text` centred on `centre`.
pub fn draw_text_centred(o: &mut Overlay, centre: f32, y: f32, style: TextStyle, text: &str, color: [f32; 4]) -> f32 {
    let w = text_width(text, style);
    draw_text(o, centre - 0.5 * w, y, style, text, color)
}

/// `text` broken into lines no wider than `width` [px], at spaces (a word
/// longer than a line gets a line of its own).
pub fn wrap(text: &str, style: TextStyle, width: f32) -> Vec<String> {
    let mut lines = Vec::new();
    let mut line = String::new();
    for word in text.split_whitespace() {
        let candidate = if line.is_empty() { word.to_string() } else { format!("{line} {word}") };
        if !line.is_empty() && text_width(&candidate, style) > width {
            lines.push(std::mem::replace(&mut line, word.to_string()));
        } else {
            line = candidate;
        }
    }
    if !line.is_empty() {
        lines.push(line);
    }
    lines
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The window pixels a drawing lights (coverage over a half).
    fn lit(o: &Overlay, w: usize, h: usize) -> Vec<(usize, usize)> {
        let mut out = Vec::new();
        for y in 0..h {
            for x in 0..w {
                let at = [x as f32 + 0.5, y as f32 + 0.5];
                if o.quads().iter().any(|q| q.coverage(at) > 0.5) {
                    out.push((x, y));
                }
            }
        }
        out
    }

    #[test]
    fn every_glyph_parses_and_stays_in_its_box() {
        for &(ch, width, _) in GLYPHS {
            let g = &glyphs()[&ch];
            assert!(!g.strokes.is_empty(), "{ch:?}");
            let inside = |p: [f32; 2]| (-0.6..=width + 0.6).contains(&p[0]) && (-3.6..=11.6).contains(&p[1]);
            for s in &g.strokes {
                let ok = match *s {
                    Stroke::Line(a, b) => inside(a) && inside(b),
                    Stroke::Dot(c) => inside(c),
                    // The arc's ends (the fillets' round off corners inside
                    // the box).
                    Stroke::Arc(c, r, start, sweep) => {
                        assert!(r > 0.0 && sweep.abs() <= std::f32::consts::TAU, "{ch:?}");
                        let end = |a: f32| [c[0] + r * a.cos(), c[1] + r * a.sin()];
                        inside(end(start)) && inside(end(start + sweep))
                    }
                };
                assert!(ok, "{ch:?}: {s:?} outside 0..{width}");
            }
        }
    }

    #[test]
    fn fillets_join_their_lines_smoothly() {
        // An O: four sides and four quarter circles, end to end.
        let g = &glyphs()[&'O'];
        let arcs: Vec<_> = g.strokes.iter().filter(|s| matches!(s, Stroke::Arc(..))).collect();
        let lines: Vec<_> = g.strokes.iter().filter(|s| matches!(s, Stroke::Line(..))).collect();
        assert_eq!((arcs.len(), lines.len()), (4, 4));
        for a in arcs {
            let Stroke::Arc(c, r, start, sweep) = *a else { unreachable!() };
            assert!((r - 3.0).abs() < 1e-4 && (sweep.abs() - std::f32::consts::FRAC_PI_2).abs() < 1e-4);
            // Each end of the arc meets the end of a line.
            for ang in [start, start + sweep] {
                let e = [c[0] + r * ang.cos(), c[1] + r * ang.sin()];
                let meets = lines.iter().any(|l| {
                    let Stroke::Line(p, q) = **l else { unreachable!() };
                    [p, q].iter().any(|x| (x[0] - e[0]).hypot(x[1] - e[1]) < 1e-3)
                });
                assert!(meets, "arc end {e:?}");
            }
        }
        // A fillet too big for its sides is shrunk to fit: the S's left
        // side (4.8 long) holds two of 2.5.
        let s = &glyphs()[&'S'];
        assert!(s.strokes.iter().all(|st| match *st {
            Stroke::Line(a, b) => (a[0] - b[0]).hypot(a[1] - b[1]) >= -1e-4,
            Stroke::Arc(_, r, ..) => r <= 2.61,
            Stroke::Dot(_) => true,
        }));
    }

    #[test]
    fn text_is_as_wide_as_measured_and_sits_on_its_line() {
        let style = TextStyle::new(20.0);
        let mut o = Overlay::new();
        let w = draw_text(&mut o, 10.0, 10.0, style, "Apex Hg 0:58.210", [1.0; 4]);
        assert_eq!(w, text_width("Apex Hg 0:58.210", style));
        let px = lit(&o, 320, 50);
        let (x0, x1) = (px.iter().map(|p| p.0).min().unwrap(), px.iter().map(|p| p.0).max().unwrap());
        let (y0, y1) = (px.iter().map(|p| p.1).min().unwrap(), px.iter().map(|p| p.1).max().unwrap());
        // Stroke edges at the measured ends, within a pixel.
        assert!((x0 as f32 - 10.0).abs() <= 1.0, "left {x0}");
        assert!((x1 as f32 + 1.0 - (10.0 + w)).abs() <= 1.0, "right {x1} vs {}", 10.0 + w);
        // Capitals from y to y + size (plus half a stroke), the p's
        // descender below.
        assert!((y0 as f32 - (10.0 - 0.5 * style.stroke())).abs() <= 1.0, "top {y0}");
        assert!(y1 as f32 > 30.0 + 0.25 * style.size, "descender {y1}");
        // Bold is wider, tracked text wider still.
        assert!(text_width("Apex", style.bold()) > text_width("Apex", style));
        assert!(text_width("Apex", style.spaced(0.2)) > text_width("Apex", style.bold()));
        assert_eq!(text_width("", style), 0.0);
    }

    #[test]
    fn digits_line_up_and_unknown_characters_show() {
        let style = TextStyle::new(16.0);
        let widths: Vec<f32> = ('0'..='9').map(|d| text_width(&d.to_string(), style)).collect();
        assert!(widths.iter().all(|w| (w - widths[0]).abs() < 1e-4), "{widths:?}");
        for ch in ('A'..='Z').chain('a'..='z').chain('0'..='9').chain(".,:;!?'\"-+=/%()[]_<>".chars()) {
            assert!(has_glyph(ch), "{ch:?}");
        }
        // No glyph: drawn as a question mark, not skipped.
        let mut o = Overlay::new();
        draw_text(&mut o, 0.0, 0.0, style, "\u{1}", [1.0; 4]);
        assert!(!o.quads().is_empty());
        let mut space = Overlay::new();
        draw_text(&mut space, 0.0, 0.0, style, "  ", [1.0; 4]);
        assert!(space.quads().is_empty());
    }

    /// Every printable ASCII character has a glyph of its own (APE-138: a
    /// `#` drew as a `?`), none the same strokes as another.
    #[test]
    fn every_printable_ascii_character_has_a_glyph() {
        let missing: String = (' '..='~').filter(|&ch| !has_glyph(ch)).collect();
        assert!(missing.is_empty(), "no glyph for {missing:?}");
        let mut shapes: Vec<(char, &Glyph)> = Vec::new();
        for ch in '!'..='~' {
            let g = &glyphs()[&ch];
            if let Some((other, _)) = shapes.iter().find(|(_, s)| *s == g) {
                panic!("{ch:?} is drawn as {other:?}");
            }
            shapes.push((ch, g));
        }
    }

    #[test]
    fn wrapping_keeps_lines_inside_the_width() {
        let style = TextStyle::new(12.0);
        let text = "Terrain: Environment Agency LIDAR Composite DTM 2022, 1 m (c) Environment Agency copyright and/or database right 2022.";
        let lines = wrap(text, style, 300.0);
        assert!(lines.len() > 2);
        for l in &lines {
            assert!(text_width(l, style) <= 300.0, "{l}");
        }
        assert_eq!(lines.join(" "), text);
        assert_eq!(wrap("Supercalifragilistic", style, 10.0), ["Supercalifragilistic"]);
    }
}

