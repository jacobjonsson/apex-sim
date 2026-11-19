//! `track-editor render`: the browser's map drawn in software, so an agent
//! sees what Jacob sees. The layers are the tiles' (`tiles::render` over
//! one view), the overlays the track's vector data drawn with `draw`: a
//! 10 m grid and a scale bar, the asphalt edges with s labels, kerbs,
//! run-off, barriers, buildings, the pit lane, the edits and the notes.
//!
//! Everything is drawn in the track frame of the `main` build; another
//! build (`--compare`) is moved onto it through the grid (its frame's
//! origin may differ when the start line moved).

use crate::draw::{Canvas, Rgba};
use crate::geometry::Built;
use crate::notes::{Notes, Status};
use crate::tiles::{Layer, Sources, View};
use apex_track_import::edits::{Action, BarrierAction, Edits, GridPoint, Side};

/// The largest picture side [px].
pub const MAX_PX: usize = 2000;

/// An overlay.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Overlay {
    Track,
    Kerbs,
    Runoff,
    Barriers,
    Buildings,
    Pit,
    Edits,
    Notes,
    Grid,
}

impl Overlay {
    pub const ALL: [Self; 9] = [Self::Track, Self::Kerbs, Self::Runoff, Self::Barriers, Self::Buildings, Self::Pit, Self::Edits, Self::Notes, Self::Grid];

    pub fn parse(s: &str) -> Result<Self, String> {
        Self::ALL.into_iter().find(|o| o.name() == s).ok_or_else(|| format!("no overlay {s:?} (track, kerbs, runoff, barriers, buildings, pit, edits, notes, grid)"))
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Track => "track",
            Self::Kerbs => "kerbs",
            Self::Runoff => "runoff",
            Self::Barriers => "barriers",
            Self::Buildings => "buildings",
            Self::Pit => "pit",
            Self::Edits => "edits",
            Self::Notes => "notes",
            Self::Grid => "grid",
        }
    }
}

/// What to draw.
#[derive(Debug)]
pub struct Scene<'a> {
    pub view: View,
    pub layers: &'a [Layer],
    pub sources: &'a Sources,
    pub overlays: &'a [Overlay],
    /// The build drawn.
    pub main: &'a Built,
    /// With `--compare`: the current build, its edges dashed under the
    /// main (preview) build's solid ones.
    pub compare: Option<&'a Built>,
    pub edits: Option<&'a Edits>,
    pub notes: Option<&'a Notes>,
    /// A line of text for the top-left corner.
    pub title: String,
}

const WHITE: Rgba = [255, 255, 255, 255];
const HALO: Rgba = [0, 0, 0, 200];
const EDIT: Rgba = [255, 60, 230, 255];

/// The browser's colours (`web/dom.js`, `C`), so a picture reads with the
/// editor's legend: the asphalt edges cyan left and violet right, kerbs red
/// raised and orange flat, run-off sand gravel and grey paved, barriers by
/// kind, the pit lane, buildings and stands, notes by status.
pub mod colour {
    use crate::draw::Rgba;
    pub const LEFT: Rgba = [0x4f, 0xc1, 0xc9, 255];
    pub const RIGHT: Rgba = [0xc4, 0x8f, 0xe0, 255];
    pub const RAISED: Rgba = [0xd4, 0x47, 0x3d, 255];
    pub const FLAT: Rgba = [0xe0, 0x88, 0x2c, 255];
    pub const GRAVEL: Rgba = [0xb5, 0x9b, 0x67, 255];
    pub const PAVED: Rgba = [0x8d, 0x97, 0xa3, 255];
    pub const PIT: Rgba = [0xb8, 0xbe, 0xc6, 255];
    pub const BUILDING: Rgba = [0xb9, 0xbe, 0xc5, 255];
    pub const GRANDSTAND: Rgba = [0x9f, 0xb0, 0xf0, 255];
    pub const NOTE_OPEN: Rgba = [0xd9, 0xaa, 0x3c, 255];
    pub const NOTE_ANSWERED: Rgba = [0x5f, 0xa3, 0xdc, 255];
    pub const NOTE_RESOLVED: Rgba = [0x7d, 0x9c, 0x82, 255];

    /// A barrier kind's colour, and whether the browser dashes it.
    pub fn barrier(kind: apex_track::scenery::BarrierKind) -> (Rgba, bool) {
        use apex_track::scenery::BarrierKind as B;
        match kind {
            B::Wall => ([0xe9, 0xe9, 0xe9, 255], false),
            B::PitWall => ([0xff, 0xff, 0xff, 255], false),
            B::GuardRail => ([0x9c, 0xc3, 0xe4, 255], false),
            B::TyreWall => ([0x7f, 0xcf, 0x8a, 255], false),
            B::CatchFence => ([0xd9, 0xcf, 0x6c, 255], true),
            B::Fence => ([0xa5, 0xa5, 0xa5, 255], true),
        }
    }

    /// `c` at `alpha` of 255.
    pub fn alpha(c: Rgba, alpha: u8) -> Rgba {
        [c[0], c[1], c[2], alpha]
    }
}
use colour::alpha;

/// Draw a scene.
pub fn render(sc: &Scene) -> Canvas {
    let v = sc.view;
    let mut c = Canvas::new(v.w, v.h, [24, 24, 28, 255]);
    for &layer in sc.layers {
        if let Some(rgba) = crate::tiles::render(layer, sc.sources, &v) {
            c.over(&rgba);
        }
    }
    let k = (v.w.max(v.h) as f64 / 1000.0).max(1.0);
    let has = |o: Overlay| sc.overlays.contains(&o);
    if has(Overlay::Grid) {
        grid(&mut c, &v, k);
    }
    let main_shift = [0.0, 0.0];
    if has(Overlay::Runoff) {
        runoff(&mut c, &v, sc.main, main_shift);
    }
    if has(Overlay::Buildings) {
        buildings(&mut c, &v, sc.main, main_shift, k);
    }
    if has(Overlay::Kerbs) {
        kerbs(&mut c, &v, sc.main, main_shift);
    }
    if has(Overlay::Pit) {
        pit(&mut c, &v, sc.main, main_shift, k);
    }
    if has(Overlay::Barriers) {
        barriers(&mut c, &v, sc.main, main_shift, k);
    }
    // As the browser compares: the other build's edges dashed and dimmed
    // under the main build's solid ones, both in the sides' colours.
    if let Some(cur) = sc.compare {
        let o = sc.main.origin();
        let shift = [cur.origin()[0] - o[0], cur.origin()[1] - o[1]];
        for (e, col) in cur.edges().iter().zip([colour::LEFT, colour::RIGHT]) {
            let pts = to_px(&v, e, shift);
            c.dashed(&pts, 2.0 * k, 8.0 * k, 6.0 * k, alpha(col, 170));
        }
    }
    if has(Overlay::Track) || sc.compare.is_some() {
        for (e, col) in sc.main.edges().iter().zip([colour::LEFT, colour::RIGHT]) {
            c.polyline(&to_px(&v, e, main_shift), 2.0 * k, col);
        }
        s_labels(&mut c, &v, sc.main, k);
    }
    if has(Overlay::Edits)
        && let Some(e) = sc.edits
    {
        edits(&mut c, &v, sc.main, e, k);
    }
    if has(Overlay::Notes)
        && let Some(n) = sc.notes
    {
        notes(&mut c, &v, sc.main, n, k);
    }
    if has(Overlay::Grid) {
        scale_bar(&mut c, &v, k);
    }
    if !sc.title.is_empty() {
        c.text(8.0 * k, 8.0 * k, 2.0 * k, &sc.title, WHITE, Some(HALO));
    }
    if sc.compare.is_some() {
        let y = 8.0 * k + 20.0 * k;
        let w = c.text(8.0 * k, y, 2.0 * k, "PREVIEW (SOLID) ", WHITE, Some(HALO));
        c.text(8.0 * k + w, y, 2.0 * k, "CURRENT (DASHED)", alpha(WHITE, 190), Some(HALO));
    }
    c
}

/// Frame points (of a build `shift` away from the view's) to pixels.
fn to_px(v: &View, pts: &[[f64; 2]], shift: [f64; 2]) -> Vec<[f64; 2]> {
    pts.iter().map(|p| v.px(p[0] + shift[0], p[1] + shift[1])).collect()
}

/// A grid point to pixels.
fn grid_px(v: &View, p: &GridPoint) -> [f64; 2] {
    v.px(p[0] - v.origin[0], p[1] - v.origin[1])
}

/// The 10 m grid (every 50 m stronger), aligned to the track frame.
fn grid(c: &mut Canvas, v: &View, k: f64) {
    let step = if v.res > 1.0 { 100.0 } else { 10.0 };
    let (x1, y0) = (v.x0 + v.w as f64 * v.res, v.y1 - v.h as f64 * v.res);
    let mut x = (v.x0 / step).ceil() * step;
    while x <= x1 {
        let strong = (x / (5.0 * step)).round() * 5.0 * step == x;
        let a = v.px(x, v.y1);
        c.polyline(&[a, [a[0], v.h as f64]], if strong { 1.2 * k } else { 0.8 * k }, [255, 255, 255, if strong { 90 } else { 45 }]);
        x += step;
    }
    let mut y = (y0 / step).ceil() * step;
    while y <= v.y1 {
        let strong = (y / (5.0 * step)).round() * 5.0 * step == y;
        let a = v.px(v.x0, y);
        c.polyline(&[a, [v.w as f64, a[1]]], if strong { 1.2 * k } else { 0.8 * k }, [255, 255, 255, if strong { 90 } else { 45 }]);
        y += step;
    }
}

/// A scale bar in the bottom-left corner: a round length near a fifth of
/// the width.
fn scale_bar(c: &mut Canvas, v: &View, k: f64) {
    let target = v.w as f64 * v.res / 5.0;
    let len = [1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0, 200.0, 500.0, 1000.0, 2000.0].into_iter().rev().find(|&l| l <= target).unwrap_or(1.0);
    let px = len / v.res;
    let (x, y) = (12.0 * k, v.h as f64 - 16.0 * k);
    c.rect(x - 4.0 * k, y - 22.0 * k, px + 8.0 * k, 30.0 * k, [0, 0, 0, 150]);
    c.polyline(&[[x, y], [x + px, y]], 3.0 * k, WHITE);
    c.polyline(&[[x, y - 6.0 * k], [x, y + 3.0 * k]], 2.0 * k, WHITE);
    c.polyline(&[[x + px, y - 6.0 * k], [x + px, y + 3.0 * k]], 2.0 * k, WHITE);
    c.text(x + 4.0 * k, y - 19.0 * k, 2.0 * k, &format!("{len:.0} M"), WHITE, None);
}

/// Tick marks and lap distances every 50 m (100 m when zoomed out),
/// outside the right edge; the start line across the track.
fn s_labels(c: &mut Canvas, v: &View, b: &Built, k: f64) {
    let st = b.track.stations();
    let every = if v.res > 0.5 { 100.0 } else { 50.0 };
    let mut next = 0.0;
    for q in st {
        if q.s + 1e-6 < next {
            continue;
        }
        next = (q.s / every).floor() * every + every;
        let hw = q.half_width * q.bank.cos();
        let a = v.px(q.centre.x - hw * q.left.x, q.centre.y - hw * q.left.y);
        let out = v.px(q.centre.x - (hw + 6.0) * q.left.x, q.centre.y - (hw + 6.0) * q.left.y);
        if !(0.0..v.w as f64).contains(&a[0]) || !(0.0..v.h as f64).contains(&a[1]) {
            continue;
        }
        let colour = if q.s < 1.0 { [255, 230, 0, 255] } else { WHITE };
        if q.s < 1.0 {
            let l = v.px(q.centre.x + hw * q.left.x, q.centre.y + hw * q.left.y);
            c.polyline(&[l, a], 3.0 * k, colour);
        }
        c.polyline(&[a, out], 1.5 * k, colour);
        let label = format!("{:.0}", (q.s / every).floor() * every);
        let dx = out[0] - a[0];
        let tx = if dx >= 0.0 { out[0] + 3.0 * k } else { out[0] - 3.0 * k - crate::draw::text_width(&label, 1.5 * k) };
        c.text(tx, out[1] - 5.0 * k, 1.5 * k, &label, colour, Some(HALO));
    }
}

/// Runs of stations where `f` holds.
fn runs(n: usize, f: impl Fn(usize) -> bool) -> Vec<(usize, usize)> {
    let mut out = Vec::new();
    let mut start = None;
    for i in 0..=n {
        let on = i < n && f(i);
        match (on, start) {
            (true, None) => start = Some(i),
            (false, Some(s)) => {
                out.push((s, i));
                start = None;
            }
            _ => {}
        }
    }
    out
}

/// The band between two offsets (from the centreline, positive left) over
/// stations [a, b), one more to close the gap to the next run.
fn band(b: &Built, (a, e): (usize, usize), inner: &dyn Fn(usize) -> f64, outer: &dyn Fn(usize) -> f64) -> Vec<[f64; 2]> {
    let st = b.track.stations();
    let n = st.len();
    let idx: Vec<usize> = (a..=e.min(n)).map(|i| i % n).collect();
    let at = |i: usize, off: f64| [st[i].centre.x + off * st[i].left.x, st[i].centre.y + off * st[i].left.y];
    let mut poly: Vec<[f64; 2]> = idx.iter().map(|&i| at(i, inner(i))).collect();
    poly.extend(idx.iter().rev().map(|&i| at(i, outer(i))));
    poly
}

fn edge_offset(b: &Built, i: usize, side: usize) -> f64 {
    let q = &b.track.stations()[i];
    let hw = q.half_width * q.bank.cos();
    if side == 1 { hw } else { -hw }
}

fn kerbs(c: &mut Canvas, v: &View, b: &Built, shift: [f64; 2]) {
    let kinds = b.track.kerb_kinds();
    for side in [0, 1] {
        let sign = if side == 1 { 1.0 } else { -1.0 };
        for kind in [apex_track::KerbKind::Raised, apex_track::KerbKind::Flat] {
            let colour = alpha(if kind == apex_track::KerbKind::Raised { colour::RAISED } else { colour::FLAT }, 230);
            for r in runs(kinds.len(), |i| kinds[i][side] == Some(kind)) {
                let poly = band(b, r, &|i| edge_offset(b, i, side), &|i| edge_offset(b, i, side) + sign * b.track.kerb_strip(i)[side]);
                c.polygon(&to_px(v, &poly, shift), colour);
            }
        }
    }
}

fn runoff(c: &mut Canvas, v: &View, b: &Built, shift: [f64; 2]) {
    let n = b.track.stations().len();
    for side in [0, 1] {
        let sign = if side == 1 { 1.0 } else { -1.0 };
        for gravel in [true, false] {
            let colour = if gravel { alpha(colour::GRAVEL, 110) } else { alpha(colour::PAVED, 90) };
            let is = |i: usize| b.track.runoff_at(i)[side].is_some_and(|r| (r.material == apex_track::Material::Gravel) == gravel);
            for r in runs(n, is) {
                let inner = |i: usize| edge_offset(b, i, side) + sign * b.track.kerb_strip(i)[side];
                let outer = |i: usize| inner(i) + sign * b.track.runoff_at(i)[side].map_or(0.0, |r| r.depth);
                let poly = band(b, r, &inner, &outer);
                c.polygon(&to_px(v, &poly, shift), colour);
            }
        }
    }
}

fn barriers(c: &mut Canvas, v: &View, b: &Built, shift: [f64; 2], k: f64) {
    for bar in &b.scenery.barrier {
        let (col, dashed) = colour::barrier(bar.kind);
        let pts = to_px(v, &bar.points, shift);
        if dashed {
            c.dashed(&pts, 2.0 * k, 5.0 * k, 4.0 * k, col);
        } else {
            c.polyline(&pts, 2.5 * k, col);
        }
    }
}

fn buildings(c: &mut Canvas, v: &View, b: &Built, shift: [f64; 2], k: f64) {
    for bd in &b.scenery.building {
        let col = if bd.kind == apex_track::scenery::BuildingKind::Grandstand { colour::GRANDSTAND } else { colour::BUILDING };
        let mut pts = to_px(v, &bd.footprint, shift);
        c.polygon(&pts, alpha(col, 45));
        if let Some(&first) = pts.first() {
            pts.push(first);
        }
        c.polyline(&pts, 1.5 * k, col);
    }
}

fn pit(c: &mut Canvas, v: &View, b: &Built, shift: [f64; 2], k: f64) {
    let Some(p) = b.track.pit_lane() else { return };
    for sign in [1.0, -1.0] {
        let pts: Vec<[f64; 2]> = p.stations().iter().map(|q| [q.centre.x + sign * q.half_width * q.left.x, q.centre.y + sign * q.half_width * q.left.y]).collect();
        c.dashed(&to_px(v, &pts, shift), 1.5 * k, 6.0 * k, 4.0 * k, colour::PIT);
    }
}

/// A label with its id beside a pixel point.
fn label(c: &mut Canvas, at: [f64; 2], text: &str, colour: Rgba, k: f64) {
    c.text(at[0] + 6.0 * k, at[1] - 14.0 * k, 1.5 * k, text, colour, Some(HALO));
}

/// The stretch of an edge between the stations nearest two grid points
/// (in driving order), for kerb and run-off edits.
fn stretch(v: &View, b: &Built, from: &GridPoint, to: &GridPoint, side: usize) -> Vec<[f64; 2]> {
    let o = b.origin();
    let (i, j) = (b.nearest(from[0] - o[0], from[1] - o[1]), b.nearest(to[0] - o[0], to[1] - o[1]));
    let n = b.track.stations().len();
    let count = (j + n - i) % n + 1;
    let edge = &b.edges()[if side == 1 { 0 } else { 1 }];
    (0..count).map(|d| edge[(i + d) % n]).map(|p| v.px(p[0], p[1])).collect()
}

fn edits(c: &mut Canvas, v: &View, b: &Built, e: &Edits, k: f64) {
    let faded = |on: bool| if on { EDIT } else { [255, 160, 240, 150] };
    let line = |c: &mut Canvas, pts: &[GridPoint], on: bool, id: &str| {
        let px: Vec<[f64; 2]> = pts.iter().map(|p| grid_px(v, p)).collect();
        if on {
            c.polyline(&px, 2.5 * k, EDIT);
        } else {
            c.dashed(&px, 2.0 * k, 6.0 * k, 4.0 * k, faded(false));
        }
        for p in &px {
            c.disc(*p, 3.0 * k, faded(on));
        }
        if let Some(p) = px.first() {
            label(c, *p, id, faded(on), k);
        }
    };
    for l in &e.centrelines {
        line(c, &l.points, l.enabled, &l.id);
    }
    for l in &e.edges {
        line(c, &l.points, l.enabled, &format!("{} {}", l.id, l.side.name()));
    }
    for b2 in &e.barriers {
        if b2.action == BarrierAction::Add {
            line(c, &b2.points, b2.enabled, &format!("{} +{}", b2.id, b2.kind.as_deref().unwrap_or("")));
        } else {
            let p = grid_px(v, &b2.points[0]);
            let r = 6.0 * k;
            c.polyline(&[[p[0] - r, p[1] - r], [p[0] + r, p[1] + r]], 2.5 * k, faded(b2.enabled));
            c.polyline(&[[p[0] - r, p[1] + r], [p[0] + r, p[1] - r]], 2.5 * k, faded(b2.enabled));
            label(c, p, &format!("{} delete", b2.id), faded(b2.enabled), k);
        }
    }
    for s in &e.stands {
        let mut pts = s.corners.clone();
        pts.push(s.corners[0]);
        line(c, &pts, s.enabled, &s.id);
    }
    let sides = |s: Side| match s {
        Side::Left => vec![1],
        Side::Right => vec![0],
        Side::Both => vec![0, 1],
    };
    let spans: Vec<(&str, bool, Side, &GridPoint, &GridPoint, String)> = e
        .kerbs
        .iter()
        .map(|x| (x.id.as_str(), x.enabled, x.side, &x.from, &x.to, if x.action == Action::Set { "kerb".to_string() } else { "no kerb".to_string() }))
        .chain(e.runoff.iter().map(|x| (x.id.as_str(), x.enabled, x.side, &x.from, &x.to, if x.action == Action::Set { x.surface.clone().unwrap_or_default() } else { "no runoff".into() })))
        .collect();
    for (id, on, side, from, to, what) in spans {
        for s in sides(side) {
            let pts = stretch(v, b, from, to, s);
            c.polyline(&pts, 5.0 * k, [faded(on)[0], faded(on)[1], faded(on)[2], 140]);
        }
        let (a, z) = (grid_px(v, from), grid_px(v, to));
        c.disc(a, 4.0 * k, faded(on));
        c.disc(z, 4.0 * k, faded(on));
        label(c, a, &format!("{id} {what}"), faded(on), k);
    }
    if let Some(p) = &e.pit_lane
        && let Some(pts) = &p.points
    {
        line(c, pts, true, "pit");
    }
    if let Some(s) = &e.start {
        let p = grid_px(v, &s.at);
        c.disc(p, 5.0 * k, [255, 230, 0, 255]);
        label(c, p, "start", [255, 230, 0, 255], k);
    }
}

fn notes(c: &mut Canvas, v: &View, _b: &Built, n: &Notes, k: f64) {
    for note in &n.notes {
        let p = grid_px(v, &note.at);
        let colour = match note.status {
            Status::Open => colour::NOTE_OPEN,
            Status::Answered => colour::NOTE_ANSWERED,
            Status::Resolved => colour::NOTE_RESOLVED,
        };
        c.disc(p, 7.0 * k, [0, 0, 0, 200]);
        c.disc(p, 5.5 * k, colour);
        label(c, p, &note.id, colour, k);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn runs_of_stations() {
        assert_eq!(runs(6, |i| i == 1 || i == 2 || i == 5), vec![(1, 3), (5, 6)]);
        assert!(runs(3, |_| false).is_empty());
        assert_eq!(Overlay::parse("kerbs").unwrap(), Overlay::Kerbs);
        assert!(Overlay::parse("trees").is_err());
    }

    /// The picture's colours are the browser's (`web/dom.js`, `C`).
    #[test]
    fn colours_match_the_browser() {
        use apex_track::scenery::BarrierKind as B;
        let dom = std::fs::read_to_string(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("web/dom.js")).unwrap();
        let hex = |c: Rgba| format!("'#{:02x}{:02x}{:02x}'", c[0], c[1], c[2]);
        let has = |key: &str, c: Rgba| {
            let line = format!("{key}: {}", hex(c));
            assert!(dom.contains(&line), "web/dom.js has no `{line}`");
        };
        has("left", colour::LEFT);
        has("right", colour::RIGHT);
        has("raised", colour::RAISED);
        has("flat", colour::FLAT);
        has("gravel", colour::GRAVEL);
        has("paved", colour::PAVED);
        has("pit", colour::PIT);
        has("building", colour::BUILDING);
        has("grandstand", colour::GRANDSTAND);
        has("open", colour::NOTE_OPEN);
        for k in [B::Wall, B::PitWall, B::GuardRail, B::TyreWall, B::CatchFence, B::Fence] {
            has(crate::findings::barrier_name(k), colour::barrier(k).0);
        }
    }
}
