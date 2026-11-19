//! The land beyond a track's own ground, out to the haze (APE-101): fields,
//! hedgerows and woods on gentle hills, placed from noise, for the renderer
//! to draw as low meshes the aerial perspective fades.
//!
//! A track's ground ([`crate::Terrain`]) covers its extent plus a margin;
//! beyond, the world is the flat z = 0 plane, and a measured heightmap fades
//! down to it over its outer [`HEIGHTMAP_FADE`]. Imported tracks sit on
//! hillsides tens of metres above that plane (Brands Hatch's rim averages
//! 41 m), so from the track the land seemed to end in a cliff of grass, with
//! nothing on it.
//!
//! **Measured** (APE-130), where the track's scenery file names a far file
//! ([`crate::far`], kilometres of coarse LiDAR and OpenStreetMap land use):
//!
//! - **The ground** is its samples' (20 m), drawn as their triangles, which
//!   [`Horizon::height`] follows exactly. Within [`SEAM`] of `inner`'s
//!   edge it is pulled onto the track's own ground there (the difference,
//!   smoothed along the edge, fading out), so it runs on from the rim
//!   without a step; over the grid's last [`MEASURED_TAPER`] it sinks to the
//!   flat world beyond, which lies under all of it
//!   ([`Horizon::plane_level`]; the renderer puts its ground plane there).
//! - **Fields and towns** are the samples' land use, drawn by the renderer.
//! - **The sea** (APE-355), where the grid reaches it: its samples stay at
//!   its level (neither pulled to the track's ground nor sunk at the
//!   grid's edge), and it runs on beyond the grid to the haze
//!   ([`Measured::sea_beyond`]).
//! - **Woods** ([`Measured::woods`]) are the canopy where it stands in a
//!   mass: in a mapped wood, or among [`WOOD_NEIGHBOURS`] or more treed
//!   samples round it.
//! - **Hedgerows** are the mapped hedges outside `core`.
//! - **Trees** ([`Horizon::trees`], APE-153): the trees the LiDAR canopy
//!   shows standing in the mapped hedges, and the canopy outside the woods
//!   and the mapped hedges, standing alone or in a line: each such sample a
//!   tree, and a line of them an unmapped hedgerow from sample to sample.
//!
//! **Made up**, elsewhere, continuing what was measured:
//!
//! - **The ground** ([`Horizon::height`]): at the inner edge of the
//!   heightmap's rim, the measured height there (smoothed along the edge);
//!   outward it drifts to the edge's mean and gains hills of value noise
//!   (kilometres across, as high as the edge's own relief), and over its
//!   last [`TAPER`] it sinks to z = 0. It is laid over the rim too, so the
//!   land runs on where the measurement stopped; what stands in the rim is
//!   lifted onto it ([`Horizon::ground`]).
//! - **Fields** on a jittered grid (about [`FIELD`] across) from the edge
//!   of everything the track's scenery covers out to [`RADIUS`]: pasture,
//!   arable or, where a low-frequency noise is high, woods.
//! - **Hedgerows** along most field edges between open fields, with a tree
//!   standing out of them every few tens of metres.
//!
//! Everything is in the track's frame and deterministic (hashed from the
//! grid), so it is the same every run.

use crate::far::{FarLand, LandUse};
use crate::scenery::{Scenery, Tree, hash2, unit, value_noise};
use apex_core::math::Vec3;
use std::sync::Arc;
use crate::{HEIGHTMAP_FADE, Track};

/// How far the far land reaches from the middle of the track's ground [m].
pub const RADIUS: f64 = 6000.0;
/// Over its last this much it sinks to the z = 0 plane [m].
pub const TAPER: f64 = 1500.0;
/// Fields are about this wide [m].
pub const FIELD: f64 = 230.0;
/// Where a track has no ground of its own (flat), the far land starts this
/// far beyond its scenery [m].
const FLAT_MARGIN: f64 = 300.0;
/// Edge heights are sampled this often along the edge [m]; smoothed over
/// this far either way at the edge [m], and over the second outward (each
/// sample is drawn out along the edge's normal: unsmoothed, the bumps of
/// the edge would run out as ridges).
const EDGE_STEP: f64 = 8.0;
const EDGE_SMOOTH: [f64; 2] = [16.0, 200.0];
/// The second smoothing takes over within this far of the edge [m].
const EDGE_BLEND: f64 = 400.0;

/// What a field is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Land {
    /// Grass, grazed or cut.
    Pasture,
    /// A crop: green, gold or ploughed with the season.
    Arable,
    /// A wood filling the field.
    Wood,
}

/// A field: a quadrilateral, counter-clockwise from above.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Field {
    pub corners: [[f64; 2]; 4],
    pub land: Land,
    /// Varies its tone (and a wood's canopy).
    pub seed: u32,
}

/// A hedgerow along a field edge.
#[derive(Debug, Clone, PartialEq)]
pub struct Hedgerow {
    pub from: [f64; 2],
    pub to: [f64; 2],
    /// The hedge's height [m].
    pub height: f64,
    /// Trees standing in it: (share of the way along, 0..1, height [m],
    /// crown radius [m]).
    pub trees: Vec<(f64, f64, f64)>,
    pub seed: u32,
}

/// An axis-aligned rectangle [x0, y0, x1, y1] [m].
pub type Rect = [f64; 4];

/// The far land round a track.
#[derive(Debug, Clone)]
pub struct Horizon {
    /// Everything the track's own ground and scenery cover: the fields
    /// start at its edge.
    pub core: Rect,
    /// Inside this the track's ground is as measured; between it and
    /// `core` (a heightmap's faded rim) the far land is laid over it.
    pub inner: Rect,
    /// The middle of `core`; the far land reaches [`RADIUS`] from it.
    pub centre: [f64; 2],
    pub fields: Vec<Field>,
    pub hedgerows: Vec<Hedgerow>,
    /// Trees standing on their own in the measured far land (APE-153): in
    /// hedges, mapped or not, and alone in the fields; none in the
    /// procedural far land (its trees are in its hedgerows).
    pub trees: Vec<Tree>,
    /// Heights along `inner`'s edge, every [`EDGE_STEP`] counter-clockwise
    /// from its (x0, y0) corner, smoothed a little and a lot.
    edge: [Vec<f64>; 2],
    /// The edge's mean height, and the hills' height either way [m].
    mean: f64,
    relief: f64,
    /// The measured far land, when the track has one (APE-130): then the
    /// ground is its, the hedgerows its mapped hedges, and there are no
    /// made-up fields (the drawn land is in its samples).
    pub measured: Option<Measured>,
}

/// Measured far land sinks to the level beyond over this much of its
/// grid's edge [m].
pub const MEASURED_TAPER: f64 = 1000.0;
/// Measured far land is pulled onto the track's own ground at the
/// heightmap's edge (the two are sampled differently), the pull fading out
/// over this far [m].
const SEAM: f64 = 300.0;
/// A hedge tree joins the hedge within this of it [m].
const HEDGE_TREE_REACH: f64 = 6.0;
/// A treed sample with this many treed samples or more of the eight round
/// it stands in a wood, mapped or not (APE-153); with fewer, outside a
/// mapped wood, it is a tree on its own or in a line.
pub const WOOD_NEIGHBOURS: usize = 4;
/// Treed samples within this of a mapped hedge are its trees [m].
const HEDGE_SAMPLE_REACH: f64 = 12.0;
/// A sample's canopy is the mean of its tall 10 m cells, under the tree's
/// top: a tree on its own is this much taller.
const TREE_PEAK: f64 = 1.25;
/// A sample in a line of them is a tree when its canopy is this tall, else
/// only hedge [m]; a sample alone is always a tree.
const LINE_TREE_MIN: f64 = 4.5;
/// The canopy of a sample within this of a building is its roof (APE-154
/// mapped them; the canopy is the surface over the ground, roofs and all,
/// away from built-up land) [m]: its trees and woods are left out.
const ROOF_REACH: f64 = 4.0;

/// The far land's samples whose canopy is a roof: within half a sample and
/// [`ROOF_REACH`] of a building's footprint.
fn roofed(l: &FarLand) -> Vec<bool> {
    let mut out = vec![false; l.cols * l.rows];
    let reach = 0.5 * l.cell + ROOF_REACH;
    for b in &l.buildings {
        let (sn, cs) = b.angle.sin_cos();
        let r = b.half[0].hypot(b.half[1]) + reach;
        let cell = |v: f64, o: f64, n: usize| ((((v - o) / l.cell).floor().max(0.0)) as usize).min(n - 1);
        let (i0, i1) = (cell(b.centre[0] - r, l.origin[0], l.cols), cell(b.centre[0] + r, l.origin[0], l.cols) + 1);
        let (j0, j1) = (cell(b.centre[1] - r, l.origin[1], l.rows), cell(b.centre[1] + r, l.origin[1], l.rows) + 1);
        for j in j0..=j1.min(l.rows - 1) {
            for i in i0..=i1.min(l.cols - 1) {
                let [x, y] = l.position(i, j);
                let (dx, dy) = (x - b.centre[0], y - b.centre[1]);
                // Out of the footprint along its length and across it.
                let (u, v) = ((dx * cs + dy * sn).abs() - b.half[0], (-dx * sn + dy * cs).abs() - b.half[1]);
                if u.max(0.0).hypot(v.max(0.0)) < reach {
                    out[l.index(i, j)] = true;
                }
            }
        }
    }
    out
}

/// A far building stands at least this far from the track's own scenery
/// [m], and this far off its asphalt's edge [m] (APE-160).
const CLEAR: f64 = 2.0;
const CLEAR_OF_TRACK: f64 = 15.0;

/// Which of the far land's buildings are drawn (APE-160): all those clear
/// of the circuit ([`CLEAR_OF_TRACK`] off its asphalt) and of its own
/// scenery ([`CLEAR`] from its buildings, grandstands, garages, pit lane,
/// gantry, posts, boards, barriers and trees). Inside the track's ground
/// too: its scenery maps buildings only round the circuit (the recipe's
/// box), so between those and the far land there were none; where it maps
/// one, that one stands, not the far land's.
pub fn clear_buildings(l: &FarLand, track: &Track, scenery: &Scenery) -> Vec<bool> {
    // What stands there: points, each with its reach [m]; and outlines.
    let mut points: Vec<[f64; 3]> = Vec::new();
    let mut outlines: Vec<Vec<[f64; 2]>> = Vec::new();
    let line = |a: [f64; 2], b: [f64; 2], r: f64, points: &mut Vec<[f64; 3]>| {
        let n = ((b[0] - a[0]).hypot(b[1] - a[1])).ceil().max(1.0) as usize;
        for k in 0..=n {
            let t = k as f64 / n as f64;
            points.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, r]);
        }
    };
    let blocks = scenery.grandstands.iter().chain(scenery.pits.as_ref().and_then(|p| p.garages.as_ref()));
    for o in scenery.buildings.iter().map(|b| b.footprint.clone()).chain(blocks.map(|b| b.corners().map(|c| [c.x, c.y]).to_vec())) {
        for k in 0..o.len() {
            line(o[k], o[(k + 1) % o.len()], 0.0, &mut points);
        }
        outlines.push(o);
    }
    for b in &scenery.barriers {
        for s in b.points.windows(2) {
            line([s[0].x, s[0].y], [s[1].x, s[1].y], 0.5 - CLEAR, &mut points);
        }
    }
    if let Some(p) = &scenery.pits {
        for [a, b] in &p.lane {
            line([a.x, a.y], [b.x, b.y], 1.0, &mut points);
        }
    }
    if let Some(g) = &scenery.gantry {
        points.push([g.centre.x, g.centre.y, g.half_span + 3.0]);
    }
    points.extend(scenery.marshal_posts.iter().chain(scenery.brake_boards.iter().map(|b| &b.at)).map(|p| [p.position.x, p.position.y, 2.0]));
    points.extend(scenery.trees.iter().map(|t| [t.base.x, t.base.y, 0.5 - CLEAR]));
    points.extend(track.stations().iter().map(|s| [s.centre.x, s.centre.y, s.half_width + CLEAR_OF_TRACK]));
    let reach = points.iter().map(|p| p[2]).fold(0.0, f64::max) + CLEAR;
    // On a grid of BUCKET squares.
    const BUCKET: f64 = 25.0;
    let key = |x: f64, y: f64| ((x / BUCKET).floor() as i64, (y / BUCKET).floor() as i64);
    let mut buckets: std::collections::HashMap<(i64, i64), Vec<usize>> = std::collections::HashMap::new();
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for (k, p) in points.iter().enumerate() {
        buckets.entry(key(p[0], p[1])).or_default().push(k);
        lo = [lo[0].min(p[0]), lo[1].min(p[1])];
        hi = [hi[0].max(p[0]), hi[1].max(p[1])];
    }
    l.buildings
        .iter()
        .map(|b| {
            let r = b.half[0].hypot(b.half[1]) + reach;
            let c = b.centre;
            if c[0] < lo[0] - r || c[0] > hi[0] + r || c[1] < lo[1] - r || c[1] > hi[1] + r {
                return true;
            }
            let (sn, cs) = b.angle.sin_cos();
            // How far (x, y) is outside the rectangle.
            let out = |x: f64, y: f64| {
                let (dx, dy) = (x - c[0], y - c[1]);
                let (u, v) = ((dx * cs + dy * sn).abs() - b.half[0], (-dx * sn + dy * cs).abs() - b.half[1]);
                u.max(0.0).hypot(v.max(0.0))
            };
            let (k0, k1) = (key(c[0] - r, c[1] - r), key(c[0] + r, c[1] + r));
            for bx in k0.0..=k1.0 {
                for by in k0.1..=k1.1 {
                    for &k in buckets.get(&(bx, by)).map_or(&[][..], Vec::as_slice) {
                        let p = points[k];
                        if out(p[0], p[1]) < p[2] + CLEAR {
                            return false;
                        }
                    }
                }
            }
            // Wholly inside an outline (its edges are points, above).
            let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0), (0.0, 0.0)].map(|(s, t)| [c[0] + s * b.half[0] * cs - t * b.half[1] * sn, c[1] + s * b.half[0] * sn + t * b.half[1] * cs]);
            !outlines.iter().any(|o| corners.iter().any(|q| crate::scenery::point_in_polygon(o, q[0], q[1])))
        })
        .collect()
}

/// The measured far land as drawn (APE-130).
#[derive(Clone)]
pub struct Measured {
    pub land: Arc<FarLand>,
    /// The canopy drawn as woods, per sample [m]: zero where no trees
    /// stand, inside `core` (the track's own trees stand there) and where
    /// they are [`Horizon::trees`] (APE-153).
    pub woods: Vec<f32>,
    /// The ground at each sample [m]: as measured, pulled onto the
    /// track's ground at `inner`'s edge, sunk to `level` at the grid's
    /// edge.
    pub z: Vec<f64>,
    /// The flat world beyond [m]: below all of the measured ground.
    pub level: f64,
    /// Per building of the far land, whether it is drawn (APE-160): clear
    /// of the track and its own scenery ([`clear_buildings`]).
    pub clear: Vec<bool>,
}

impl std::fmt::Debug for Measured {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Measured {{ {:?}, level {} }}", self.land, self.level)
    }
}

impl Measured {
    /// The ground at (x, y), between the samples as the drawn grid's
    /// triangles have it (each cell split from its (0, 0) to its (1, 1)
    /// corner); `level` outside the grid.
    pub fn height(&self, x: f64, y: f64) -> f64 {
        let l = &self.land;
        let fx = (x - l.origin[0]) / l.cell;
        let fy = (y - l.origin[1]) / l.cell;
        let (mx, my) = ((l.cols - 1) as f64, (l.rows - 1) as f64);
        if !(0.0..=mx).contains(&fx) || !(0.0..=my).contains(&fy) {
            return self.level;
        }
        let (i, j) = ((fx.floor() as usize).min(l.cols - 2), (fy.floor() as usize).min(l.rows - 2));
        let (u, v) = (fx - i as f64, fy - j as f64);
        let z = |a: usize, b: usize| self.z[l.index(a, b)];
        let (z00, z10, z11, z01) = (z(i, j), z(i + 1, j), z(i + 1, j + 1), z(i, j + 1));
        if u >= v { z00 + (z10 - z00) * u + (z11 - z10) * v } else { z00 + (z11 - z01) * u + (z01 - z00) * v }
    }

    /// Where the drawn land reaches: the samples' extent.
    pub fn extent(&self) -> Rect {
        self.land.extent()
    }

    /// The sea beyond the grid (APE-355): rectangles out to [`SEA_REACH`]
    /// from its edges, at the sea's level ([`FarLand::sea`]). Each run of
    /// sea samples along an edge runs on straight out from it, and a
    /// corner that is sea fills the square beyond it, so the sea reaches
    /// the haze where the grid's edge meets it (a coast runs on roughly
    /// straight beyond a grid kilometres wide). Empty without a sea.
    pub fn sea_beyond(&self) -> Vec<Rect> {
        let l = &self.land;
        if l.sea.is_none() {
            return Vec::new();
        }
        let e = l.extent();
        let r = SEA_REACH;
        let mut out = Vec::new();
        // Runs of sea samples along an edge: (first, last) sample index.
        let runs = |n: usize, sea: &dyn Fn(usize) -> bool| -> Vec<(usize, usize)> {
            let mut v = Vec::new();
            let mut start = None;
            for k in 0..=n {
                match (k < n && sea(k), start) {
                    (true, None) => start = Some(k),
                    (false, Some(s)) => {
                        if k - 1 > s {
                            v.push((s, k - 1));
                        }
                        start = None;
                    }
                    _ => {}
                }
            }
            v
        };
        let (cols, rows) = (l.cols, l.rows);
        for (a, b) in runs(rows, &|j| l.is_sea(0, j)) {
            out.push([e[0] - r, l.position(0, a)[1], e[0], l.position(0, b)[1]]);
        }
        for (a, b) in runs(rows, &|j| l.is_sea(cols - 1, j)) {
            out.push([e[2], l.position(0, a)[1], e[2] + r, l.position(0, b)[1]]);
        }
        for (a, b) in runs(cols, &|i| l.is_sea(i, 0)) {
            out.push([l.position(a, 0)[0], e[1] - r, l.position(b, 0)[0], e[1]]);
        }
        for (a, b) in runs(cols, &|i| l.is_sea(i, rows - 1)) {
            out.push([l.position(a, 0)[0], e[3], l.position(b, 0)[0], e[3] + r]);
        }
        for (i, j, x, y) in [(0, 0, e[0] - r, e[1] - r), (cols - 1, 0, e[2], e[1] - r), (0, rows - 1, e[0] - r, e[3]), (cols - 1, rows - 1, e[2], e[3])] {
            if l.is_sea(i, j) {
                out.push([x, y, x + r, y + r]);
            }
        }
        out
    }
}

/// The sea runs on this far beyond the far land's grid [m] (APE-355): to
/// the haze, as the renderer's ground plane does (an 80 km square under
/// the eye).
pub const SEA_REACH: f64 = 40_000.0;

impl Horizon {
    /// The far land round `track` and its `scenery`.
    pub fn build(track: &Track, scenery: &Scenery) -> Self {
        let terrain = track.terrain();
        let (cols, rows, origin, cell) = terrain.grid();
        // What the track's own scenery covers.
        let mut cover = scenery.trees.iter().map(|t| [t.base.x, t.base.y]).chain(track.stations().iter().map(|s| [s.centre.x, s.centre.y]));
        let first = cover.next().unwrap_or([0.0, 0.0]);
        let seen = cover.fold([first[0], first[1], first[0], first[1]], |r, p| [r[0].min(p[0]), r[1].min(p[1]), r[2].max(p[0]), r[3].max(p[1])]);
        let (inner, core) = if cols >= 2 && rows >= 2 {
            let grid = [origin.0, origin.1, origin.0 + (cols - 1) as f64 * cell, origin.1 + (rows - 1) as f64 * cell];
            // A measured heightmap is as measured inside its faded rim;
            // a blended one is flat beyond its samples anyway.
            let rim = if track.definition.heightmap.is_some() { HEIGHTMAP_FADE } else { 0.0 };
            let inner = [grid[0] + rim, grid[1] + rim, grid[2] - rim, grid[3] - rim];
            let core = [grid[0].min(seen[0] - 20.0), grid[1].min(seen[1] - 20.0), grid[2].max(seen[2] + 20.0), grid[3].max(seen[3] + 20.0)];
            (inner, core)
        } else {
            let core = [seen[0] - FLAT_MARGIN, seen[1] - FLAT_MARGIN, seen[2] + FLAT_MARGIN, seen[3] + FLAT_MARGIN];
            (core, core)
        };
        let perimeter = 2.0 * (inner[2] - inner[0] + inner[3] - inner[1]);
        let n = (perimeter / EDGE_STEP).ceil().max(4.0) as usize;
        let raw: Vec<f64> = (0..n)
            .map(|k| {
                let [x, y] = perimeter_point(&inner, k as f64 * perimeter / n as f64);
                terrain.height(x, y)
            })
            .collect();
        let smoothed = |over: f64| -> Vec<f64> {
            let reach = (over / EDGE_STEP).round() as isize;
            (0..n as isize).map(|k| (-reach..=reach).map(|j| raw[(k + j).rem_euclid(n as isize) as usize]).sum::<f64>() / (2 * reach + 1) as f64).collect()
        };
        let edge = EDGE_SMOOTH.map(smoothed);
        let mean = edge[1].iter().sum::<f64>() / n as f64;
        let (lo, hi) = edge[1].iter().fold((f64::MAX, f64::MIN), |(lo, hi), &z| (lo.min(z), hi.max(z)));
        let relief = (0.8 * (hi - lo)).clamp(6.0, 45.0);
        let centre = [0.5 * (core[0] + core[2]), 0.5 * (core[1] + core[3])];
        let mut h = Self { core, inner, centre, fields: Vec::new(), hedgerows: Vec::new(), trees: Vec::new(), edge, mean, relief, measured: None };
        match &scenery.far {
            Some(far) => {
                let mut m = h.measure(far.clone(), &raw);
                m.clear = clear_buildings(&m.land, track, scenery);
                h.measured = Some(m);
                h.place_hedges();
                h.place_trees();
            }
            None => h.place_fields(),
        }
        h
    }

    /// The measured far land's ground (see [`Measured::z`]); `raw`: the
    /// track's ground every [`EDGE_STEP`] round `inner`'s edge.
    fn measure(&self, land: Arc<FarLand>, raw: &[f64]) -> Measured {
        let n = raw.len();
        let r = self.inner;
        let p = perimeter(&r);
        let mut m = Measured { z: land.ground.iter().map(|&z| f64::from(z)).collect(), woods: Vec::new(), clear: Vec::new(), land, level: 0.0 };
        // The pull at the edge: the track's ground less the far land's,
        // smoothed as the edge is.
        let diff: Vec<f64> = (0..n)
            .map(|k| {
                let [x, y] = perimeter_point(&r, k as f64 * p / n as f64);
                raw[k] - m.height(x, y)
            })
            .collect();
        let reach = (EDGE_SMOOTH[0] / EDGE_STEP).round() as isize;
        let pull: Vec<f64> = (0..n as isize).map(|k| (-reach..=reach).map(|j| diff[(k + j).rem_euclid(n as isize) as usize]).sum::<f64>() / (2 * reach + 1) as f64).collect();
        let pull_at = |q: [f64; 2]| {
            let t = perimeter_param(&r, q) * n as f64 / p;
            let (k, f) = (t.floor(), t - t.floor());
            let a = pull[(k as isize).rem_euclid(n as isize) as usize];
            let b = pull[(k as isize + 1).rem_euclid(n as isize) as usize];
            a + (b - a) * f
        };
        let l = m.land.clone();
        let mut z = m.z.clone();
        // The sea (APE-355) stays level: neither pulled nor sunk (it runs on
        // beyond the grid at its level, `Measured::sea_beyond`).
        let sea: Vec<bool> = (0..l.rows).flat_map(|j| (0..l.cols).map(move |i| (i, j))).map(|(i, j)| l.is_sea(i, j)).collect();
        for j in 0..l.rows {
            for i in 0..l.cols {
                let [x, y] = l.position(i, j);
                let (q, d) = nearest_edge(&r, x, y);
                if !sea[l.index(i, j)] {
                    z[l.index(i, j)] += pull_at(q) * (1.0 - smooth(0.0, SEAM, d));
                }
            }
        }
        // The world beyond: below every sample.
        let lowest = z.iter().copied().fold(f64::INFINITY, f64::min);
        m.level = (lowest - 2.0).min(0.0);
        let e = l.extent();
        for j in 0..l.rows {
            for i in 0..l.cols {
                let [x, y] = l.position(i, j);
                let inside = (x - e[0]).min(e[2] - x).min(y - e[1]).min(e[3] - y);
                let k = l.index(i, j);
                if !sea[k] {
                    z[k] = m.level + (z[k] - m.level) * smooth(0.0, MEASURED_TAPER, inside);
                }
            }
        }
        m.z = z;
        m
    }

    /// The measured far land's hedges as hedgerows, segment by segment,
    /// and the trees mapped in them, on the hedge's line; none inside
    /// `core` (the track's own scenery stands there). The trees stand on
    /// their own ([`Horizon::trees`], APE-153: a swelling of the hedge's
    /// bank, they were solid lumps, brown in winter).
    fn place_hedges(&mut self) {
        let Some(m) = &self.measured else { return };
        let land = m.land.clone();
        let roofs = roofed(&land);
        // Whether the sample nearest (x, y) is a roof's.
        let on_roof = |x: f64, y: f64| {
            let (i, j) = (((x - land.origin[0]) / land.cell).round(), ((y - land.origin[1]) / land.cell).round());
            i >= 0.0 && j >= 0.0 && (i as usize) < land.cols && (j as usize) < land.rows && roofs[land.index(i as usize, j as usize)]
        };
        // Trees bucketed on a 100 m grid.
        let key = |x: f64, y: f64| ((x / 100.0).floor() as i64, (y / 100.0).floor() as i64);
        let mut buckets: std::collections::HashMap<(i64, i64), Vec<usize>> = std::collections::HashMap::new();
        for (k, t) in land.hedge_trees.iter().enumerate() {
            buckets.entry(key(t[0], t[1])).or_default().push(k);
        }
        let mut taken = vec![false; land.hedge_trees.len()];
        let c = self.core;
        for (a, line) in land.hedges.iter().enumerate() {
            for (b, s) in line.windows(2).enumerate() {
                let (p, q) = (s[0], s[1]);
                let len = (q[0] - p[0]).hypot(q[1] - p[1]);
                let mid = [0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1])];
                if len < 1.0 || !self.covers(mid[0], mid[1]) || (mid[0] > c[0] && mid[0] < c[2] && mid[1] > c[1] && mid[1] < c[3]) {
                    continue;
                }
                let h = hash2(hash2(a as u64, b as u64), 0x4ED6E);
                let height = 2.5 + 2.0 * unit(h >> 40);
                let mut trees = Vec::new();
                let (lo, hi) = (key(p[0].min(q[0]) - HEDGE_TREE_REACH, p[1].min(q[1]) - HEDGE_TREE_REACH), key(p[0].max(q[0]) + HEDGE_TREE_REACH, p[1].max(q[1]) + HEDGE_TREE_REACH));
                for bx in lo.0..=hi.0 {
                    for by in lo.1..=hi.1 {
                        for &k in buckets.get(&(bx, by)).map_or(&[][..], Vec::as_slice) {
                            let t = land.hedge_trees[k];
                            let along = ((t[0] - p[0]) * (q[0] - p[0]) + (t[1] - p[1]) * (q[1] - p[1])) / (len * len);
                            let off = ((t[0] - p[0]) * (q[1] - p[1]) - (t[1] - p[1]) * (q[0] - p[0])).abs() / len;
                            let (x, y) = (p[0] + (q[0] - p[0]) * along, p[1] + (q[1] - p[1]) * along);
                            if !taken[k] && (0.0..1.0).contains(&along) && off < HEDGE_TREE_REACH && t[2] > height && self.covers(x, y) && !on_roof(x, y) {
                                taken[k] = true;
                                let seed = hash2(k as u64, 0x7EE5) as u32;
                                trees.push(Tree { base: Vec3::new(x, y, 0.0), height: t[2], crown: 0.35 * t[2], conifer: false, seed });
                            }
                        }
                    }
                }
                self.trees.extend(trees);
                self.hedgerows.push(Hedgerow { from: p, to: q, height, trees: Vec::new(), seed: h as u32 });
            }
        }
    }

    /// The measured canopy split into woods and trees (APE-153; before, all
    /// of it was woods, a lone tree a column 20 m square, and only the
    /// mapped hedges had trees). Outside `core`, a treed sample is wood in a
    /// mapped wood or among [`WOOD_NEIGHBOURS`] treed samples; else, within
    /// [`HEDGE_SAMPLE_REACH`] of a mapped hedge, it is that hedge's (its
    /// trees are mapped with it); else it stands in the fields: a tree
    /// [`TREE_PEAK`] times its canopy tall, jittered off the sample, and
    /// next to another such sample a hedge between them, a tree only where
    /// its canopy reaches [`LINE_TREE_MIN`]. Every tree stands on the far
    /// land's ground. The canopy next to a building outside a mapped wood
    /// is its roof ([`roofed`]): neither.
    fn place_trees(&mut self) {
        let Some(m) = &self.measured else { return };
        let l = m.land.clone();
        let (cols, rows) = (l.cols, l.rows);
        let c = self.core;
        let in_core = |p: [f64; 2]| p[0] > c[0] && p[0] < c[2] && p[1] > c[1] && p[1] < c[3];
        let roofs = roofed(&l);
        let canopy = |i: usize, j: usize| {
            let k = l.index(i, j);
            if roofs[k] && l.land_use(i, j).0 != LandUse::Wood { 0.0 } else { f64::from(l.canopy[k]) }
        };
        // The samples near a mapped hedge.
        let mut hedged = vec![false; cols * rows];
        for g in &self.hedgerows {
            let (p, q) = (g.from, g.to);
            let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
            let len2 = (dx * dx + dy * dy).max(1e-9);
            let r = HEDGE_SAMPLE_REACH;
            let cell = |v: f64, o: f64, n: usize| (((v - o) / l.cell).floor().max(0.0) as usize).min(n - 1);
            let (i0, i1) = (cell(p[0].min(q[0]) - r, l.origin[0], cols), cell(p[0].max(q[0]) + r, l.origin[0], cols) + 1);
            let (j0, j1) = (cell(p[1].min(q[1]) - r, l.origin[1], rows), cell(p[1].max(q[1]) + r, l.origin[1], rows) + 1);
            for j in j0..=j1.min(rows - 1) {
                for i in i0..=i1.min(cols - 1) {
                    let [x, y] = l.position(i, j);
                    let t = (((x - p[0]) * dx + (y - p[1]) * dy) / len2).clamp(0.0, 1.0);
                    if (x - p[0] - t * dx).hypot(y - p[1] - t * dy) < r {
                        hedged[l.index(i, j)] = true;
                    }
                }
            }
        }
        let mut woods = vec![0.0f32; cols * rows];
        let mut field = vec![false; cols * rows];
        for j in 0..rows {
            for i in 0..cols {
                let k = l.index(i, j);
                let h = canopy(i, j);
                if h <= 0.0 || in_core(l.position(i, j)) {
                    continue;
                }
                let around = (j.saturating_sub(1)..=(j + 1).min(rows - 1))
                    .flat_map(|y| (i.saturating_sub(1)..=(i + 1).min(cols - 1)).map(move |x| (x, y)))
                    .filter(|&(x, y)| (x, y) != (i, j) && canopy(x, y) > 0.0)
                    .count();
                if l.land_use(i, j).0 == LandUse::Wood || around >= WOOD_NEIGHBOURS {
                    woods[k] = h as f32;
                } else if !hedged[k] {
                    field[k] = true;
                }
            }
        }
        let is_field = |i: isize, j: isize| i >= 0 && j >= 0 && (i as usize) < cols && (j as usize) < rows && field[l.index(i as usize, j as usize)];
        for j in 0..rows {
            for i in 0..cols {
                if !field[l.index(i, j)] {
                    continue;
                }
                let (ii, jj) = (i as isize, j as isize);
                let h = canopy(i, j);
                let seed = hash2(hash2(i as u64, j as u64), 0x00F1_E7D5);
                let p = l.position(i, j);
                // Hedges to the field samples next to this one: across and
                // up, and on the diagonals with no sample at the corner
                // between (a line, not a square).
                let mut links = 0;
                for (dx, dy) in [(1, 0), (0, 1), (-1, 0), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1)] {
                    if !is_field(ii + dx, jj + dy) || (dx != 0 && dy != 0 && (is_field(ii + dx, jj) || is_field(ii, jj + dy))) {
                        continue;
                    }
                    links += 1;
                    // Each once, from the sample further south-west.
                    if (dy, dx) > (0, 0) {
                        let (x, y) = ((ii + dx) as usize, (jj + dy) as usize);
                        let q = l.position(x, y);
                        let s = hash2(seed, (dx + 2 + 4 * (dy + 2)) as u64);
                        let height = (h.min(canopy(x, y)) * (0.4 + 0.15 * unit(s >> 20))).clamp(2.0, 4.0);
                        if self.covers(0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1])) {
                            self.hedgerows.push(Hedgerow { from: p, to: q, height, trees: Vec::new(), seed: s as u32 });
                        }
                    }
                }
                if links > 0 && h < LINE_TREE_MIN {
                    continue;
                }
                // Off the sample: alone anywhere in its cell, in a line a
                // little either side of it.
                let reach = if links == 0 { 0.3 } else { 0.12 } * l.cell;
                let (x, y) = (p[0] + reach * (2.0 * unit(seed) - 1.0), p[1] + reach * (2.0 * unit(seed >> 21) - 1.0));
                let height = (TREE_PEAK * h).clamp(4.0, 30.0);
                let crown = (0.3 + 0.12 * unit(seed >> 42)) * height;
                if !self.covers(x, y) {
                    continue;
                }
                self.trees.push(Tree { base: Vec3::new(x, y, 0.0), height, crown, conifer: false, seed: seed as u32 });
            }
        }
        let ground: Vec<f64> = self.trees.iter().map(|t| self.height(t.base.x, t.base.y)).collect();
        for (t, z) in self.trees.iter_mut().zip(ground) {
            t.base.z = z;
        }
        if let Some(m) = &mut self.measured {
            m.woods = woods;
        }
    }

    /// The far land's ground at (x, y) [m] (anywhere; it is drawn outside
    /// `inner`).
    pub fn height(&self, x: f64, y: f64) -> f64 {
        if let Some(m) = &self.measured {
            // Inside `inner`: as at the nearest point of its edge.
            let (q, d) = nearest_edge(&self.inner, x, y);
            let p = if d == 0.0 { q } else { [x, y] };
            return m.height(p[0], p[1]);
        }
        let r = &self.inner;
        let mut q = [x.clamp(r[0], r[2]), y.clamp(r[1], r[3])];
        let d = (x - q[0]).hypot(y - q[1]);
        if d == 0.0 {
            // Inside: as at the nearest point of the edge.
            let to = [x - r[0], r[2] - x, y - r[1], r[3] - y];
            let k = (0..4).min_by(|&a, &b| to[a].total_cmp(&to[b])).unwrap_or(0);
            q = match k {
                0 => [r[0], y],
                1 => [r[2], y],
                2 => [x, r[1]],
                _ => [x, r[3]],
            };
        }
        let w = smooth(0.0, EDGE_BLEND, d);
        let e = self.edge_height(0, q) * (1.0 - w) + self.edge_height(1, q) * w;
        let base = e + (self.mean - e) * smooth(0.0, 2500.0, d);
        // Hills: two octaves of noise kilometres across, growing in away
        // from the edge (what was measured is kept as it is there).
        let hills = 0.65 * value_noise(x / 2300.0 + 7.1, y / 2300.0 - 3.3) + 0.35 * value_noise(x / 900.0 - 1.7, y / 900.0 + 5.9) - 0.5;
        let z = base + 2.0 * self.relief * hills * smooth(0.0, 1800.0, d);
        let far = (x - self.centre[0]).hypot(y - self.centre[1]);
        (z * (1.0 - smooth(RADIUS - TAPER, RADIUS, far))).max(0.0)
    }

    /// Whether the far land is drawn at (x, y): outside `inner`, within
    /// [`RADIUS`].
    pub fn covers(&self, x: f64, y: f64) -> bool {
        let r = &self.inner;
        let outside = !(x > r[0] && x < r[2] && y > r[1] && y < r[3]);
        match &self.measured {
            Some(m) => {
                let e = m.extent();
                outside && x > e[0] && x < e[2] && y > e[1] && y < e[3]
            }
            None => outside && (x - self.centre[0]).hypot(y - self.centre[1]) < RADIUS,
        }
    }

    /// The flat world's height beyond the far land [m]: 0, or below the
    /// lowest of the measured far land (the renderer's ground plane goes
    /// there).
    pub fn plane_level(&self) -> f64 {
        self.measured.as_ref().map_or(0.0, |m| m.level)
    }

    /// The ground as drawn at (x, y): the track's (`ground`), or where the
    /// far land is laid over it, whichever is higher. What stands there is
    /// lifted onto it.
    pub fn ground(&self, ground: f64, x: f64, y: f64) -> f64 {
        if self.covers(x, y) { ground.max(self.height(x, y)) } else { ground }
    }

    /// The edge height at `q`, a point on `inner`'s edge, smoothed a little
    /// (`which` 0) or a lot (1).
    fn edge_height(&self, which: usize, q: [f64; 2]) -> f64 {
        let edge = &self.edge[which];
        let n = edge.len();
        let t = perimeter_param(&self.inner, q) * n as f64 / perimeter(&self.inner);
        let k = t.floor();
        let f = t - k;
        let a = edge[(k as isize).rem_euclid(n as isize) as usize];
        let b = edge[(k as isize + 1).rem_euclid(n as isize) as usize];
        a + (b - a) * f
    }

    /// The fields on a jittered grid outside `core`, and the hedgerows
    /// between them.
    fn place_fields(&mut self) {
        let core = self.core;
        // Grid lines: `core`'s edges are lines; outward and between them,
        // lines about FIELD apart (some closer, some wider).
        let lines = |lo: f64, hi: f64, centre: f64, salt: u64| -> Vec<f64> {
            let spacing = |k: u64| FIELD * (0.65 + 0.7 * unit(hash2(k, salt)));
            let mut v = vec![lo, hi];
            let mut x = lo;
            let mut k = 0;
            while x > centre - RADIUS {
                x -= spacing(k);
                k += 1;
                v.push(x);
            }
            x = hi;
            while x < centre + RADIUS {
                x += spacing(k);
                k += 1;
                v.push(x);
            }
            let inside = ((hi - lo) / FIELD).round().max(1.0) as usize;
            v.extend((1..inside).map(|i| lo + (hi - lo) * i as f64 / inside as f64));
            v.sort_by(f64::total_cmp);
            v
        };
        let xs = lines(core[0], core[2], self.centre[0], 0xF1E1D);
        let ys = lines(core[1], core[3], self.centre[1], 0xF1E1E);
        // Corners jittered, except where they lie on `core`'s edge (fields
        // meet it exactly).
        let on_edge = |x: f64, y: f64| {
            let in_x = x >= core[0] && x <= core[2];
            let in_y = y >= core[1] && y <= core[3];
            ((x == core[0] || x == core[2]) && in_y) || ((y == core[1] || y == core[3]) && in_x)
        };
        let corner = |i: usize, j: usize| -> [f64; 2] {
            let (x, y) = (xs[i], ys[j]);
            if on_edge(x, y) || i == 0 || j == 0 || i + 1 == xs.len() || j + 1 == ys.len() {
                return [x, y];
            }
            let h = hash2(i as u64 ^ 0xC0FFEE, j as u64);
            let sx = (xs[i + 1] - xs[i - 1]) * 0.5;
            let sy = (ys[j + 1] - ys[j - 1]) * 0.5;
            [x + 0.45 * sx * (unit(h) - 0.5), y + 0.45 * sy * (unit(h >> 20) - 0.5)]
        };
        let inside_core = |i: usize, j: usize| {
            let (cx, cy) = (0.5 * (xs[i] + xs[i + 1]), 0.5 * (ys[j] + ys[j + 1]));
            cx > core[0] && cx < core[2] && cy > core[1] && cy < core[3]
        };
        let (nx, ny) = (xs.len() - 1, ys.len() - 1);
        let mut land = vec![None; nx * ny];
        for j in 0..ny {
            for i in 0..nx {
                if inside_core(i, j) {
                    continue;
                }
                let c = [corner(i, j), corner(i + 1, j), corner(i + 1, j + 1), corner(i, j + 1)];
                let (mx, my) = ((c[0][0] + c[2][0]) * 0.5, (c[0][1] + c[2][1]) * 0.5);
                if (mx - self.centre[0]).hypot(my - self.centre[1]) > RADIUS - 0.5 * FIELD {
                    continue;
                }
                let h = hash2(i as u64, j as u64 ^ 0xF1E1D5);
                let woods = 0.75 * value_noise(mx / 1100.0 + 3.7, my / 1100.0 - 8.1) + 0.25 * value_noise(mx / 380.0, my / 380.0);
                let kind = if woods > 0.66 || unit(h >> 7) < 0.04 {
                    Land::Wood
                } else if unit(h >> 27) < 0.45 {
                    Land::Arable
                } else {
                    Land::Pasture
                };
                land[j * nx + i] = Some(kind);
                self.fields.push(Field { corners: c, land: kind, seed: h as u32 });
            }
        }
        // Hedgerows on edges between two open fields (or a field and the
        // world's edge), not along `core` (its own trees are there).
        let at = |i: usize, j: usize| if i < nx && j < ny { land[j * nx + i] } else { None };
        let open = |l: Option<Land>| matches!(l, Some(Land::Pasture | Land::Arable));
        for j in 0..=ny {
            for i in 0..=nx {
                // The edge from corner (i, j) up to (i, j + 1), between
                // cells (i - 1, j) and (i, j); and along to (i + 1, j),
                // between (i, j - 1) and (i, j).
                for (along, a, b) in [
                    (false, i.checked_sub(1).and_then(|i| at(i, j)), at(i, j)),
                    (true, j.checked_sub(1).and_then(|j| at(i, j)), at(i, j)),
                ] {
                    let (to_i, to_j) = if along { (i + 1, j) } else { (i, j + 1) };
                    if to_i >= xs.len() || to_j >= ys.len() {
                        continue;
                    }
                    let fields = usize::from(a.is_some()) + usize::from(b.is_some());
                    if fields == 0 || !(a.is_none() || open(a)) || !(b.is_none() || open(b)) {
                        continue;
                    }
                    let (p, q) = (corner(i, j), corner(to_i, to_j));
                    if on_edge(p[0], p[1]) && on_edge(q[0], q[1]) || !self.covers(0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1])) {
                        continue;
                    }
                    let h = hash2(hash2(i as u64, j as u64), u64::from(along) + 0x4ED6E);
                    if unit(h) > 0.62 {
                        continue;
                    }
                    let len = (q[0] - p[0]).hypot(q[1] - p[1]);
                    let mut trees = Vec::new();
                    let mut s = 10.0 + 40.0 * unit(h >> 20);
                    let mut k = 0u64;
                    while s < len - 5.0 {
                        let t = hash2(h, k);
                        let height = 9.0 + 9.0 * unit(t);
                        trees.push((s / len, height, (0.3 + 0.1 * unit(t >> 20)) * height));
                        s += 18.0 + 55.0 * unit(t >> 40);
                        k += 1;
                    }
                    self.hedgerows.push(Hedgerow { from: p, to: q, height: 2.5 + 2.0 * unit(h >> 40), trees, seed: h as u32 });
                }
            }
        }
    }
}

/// The point of `r`'s edge nearest (x, y), and how far outside `r` (x, y)
/// is (0 inside).
pub fn nearest_edge(r: &Rect, x: f64, y: f64) -> ([f64; 2], f64) {
    let q = [x.clamp(r[0], r[2]), y.clamp(r[1], r[3])];
    let d = (x - q[0]).hypot(y - q[1]);
    if d > 0.0 {
        return (q, d);
    }
    let to = [x - r[0], r[2] - x, y - r[1], r[3] - y];
    let k = (0..4).min_by(|&a, &b| to[a].total_cmp(&to[b])).unwrap_or(0);
    let q = match k {
        0 => [r[0], y],
        1 => [r[2], y],
        2 => [x, r[1]],
        _ => [x, r[3]],
    };
    (q, 0.0)
}

/// 0 at `a`, 1 at `b`, smooth between.
fn smooth(a: f64, b: f64, x: f64) -> f64 {
    let t = ((x - a) / (b - a)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn perimeter(r: &Rect) -> f64 {
    2.0 * (r[2] - r[0] + r[3] - r[1])
}

/// The point `s` [m] round `r`'s edge, counter-clockwise from (x0, y0).
fn perimeter_point(r: &Rect, s: f64) -> [f64; 2] {
    let (w, h) = (r[2] - r[0], r[3] - r[1]);
    let s = s.rem_euclid(perimeter(r));
    if s < w {
        [r[0] + s, r[1]]
    } else if s < w + h {
        [r[2], r[1] + s - w]
    } else if s < 2.0 * w + h {
        [r[2] - (s - w - h), r[3]]
    } else {
        [r[0], r[3] - (s - 2.0 * w - h)]
    }
}

/// How far round `r`'s edge [m] its point `q` is (the inverse of
/// [`perimeter_point`]).
fn perimeter_param(r: &Rect, q: [f64; 2]) -> f64 {
    let (w, h) = (r[2] - r[0], r[3] - r[1]);
    let e = 1e-9 * (w + h);
    if (q[1] - r[1]).abs() <= e && q[0] < r[2] {
        q[0] - r[0]
    } else if (q[0] - r[2]).abs() <= e && q[1] < r[3] {
        w + q[1] - r[1]
    } else if (q[1] - r[3]).abs() <= e && q[0] > r[0] {
        w + h + r[2] - q[0]
    } else {
        2.0 * w + h + r[3] - q[1]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::TrackLibrary;
    use std::path::PathBuf;

    fn data() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    fn load(file: &str) -> (Track, Scenery) {
        let track = Track::load(&data(), file).unwrap();
        let scenery = Scenery::load(&data(), file, &track).unwrap();
        (track, scenery)
    }

    /// A track with the procedural far land: its scenery without the
    /// measured one (the procedural land is the fallback where a track has
    /// no `.far` file).
    fn load_procedural(file: &str) -> (Track, Scenery) {
        let (track, mut scenery) = load(file);
        scenery.far = None;
        (track, scenery)
    }

    /// The library tracks with measured far land (a `.far` file named by
    /// their scenery): Zandvoort's (APE-355; the old tracks', APE-130 and
    /// APE-155, went with them, APE-314), Magny-Cours' and the Nurburgring's
    /// (APE-418, from Copernicus GLO-30).
    fn measured() -> Vec<String> {
        let lib = TrackLibrary::load(&data()).unwrap();
        let files: Vec<String> = lib.tracks.iter().filter(|t| load(&t.file).1.far.is_some()).map(|t| t.file.clone()).collect();
        if files.is_empty() {
            eprintln!("no library track has measured far land yet");
        }
        files
    }

    /// The measured far land as stored, away from the heightmap's edge and
    /// the grid's: how many samples were checked.
    fn as_stored(file: &str, h: &Horizon) -> usize {
        let m = h.measured.as_ref().unwrap_or_else(|| panic!("{file}: no measured far land"));
        let l = &m.land;
        let mut checked = 0;
        for j in (0..l.rows).step_by(7) {
            for i in (0..l.cols).step_by(7) {
                let [x, y] = l.position(i, j);
                let (_, d) = nearest_edge(&h.inner, x, y);
                let e = l.extent();
                let inside = (x - e[0]).min(e[2] - x).min(y - e[1]).min(e[3] - y);
                if d > SEAM && inside > MEASURED_TAPER {
                    assert!((h.height(x, y) - f64::from(l.ground[l.index(i, j)])).abs() < 1e-6, "{file}: ({x:.0}, {y:.0})");
                    checked += 1;
                }
            }
        }
        checked
    }

    /// Out across the edge of `inner` every 1 m, 64 times round it: no
    /// step over [`step_max`] from the track's ground onto the far land's
    /// (the 20 m grid meets the 2 m one within its sampling, as the made-up
    /// land did). The largest step [m].
    fn seamless(file: &str, track: &Track, h: &Horizon) -> f64 {
        let r = h.inner;
        let mut worst: f64 = 0.0;
        for k in 0..64 {
            let q = perimeter_point(&r, perimeter(&r) * f64::from(k) / 64.0);
            let c = [0.5 * (r[0] + r[2]), 0.5 * (r[1] + r[3])];
            let (dx, dy) = (q[0] - c[0], q[1] - c[1]);
            let n = dx.hypot(dy);
            let mut last = track.terrain().height(q[0] - 30.0 * dx / n, q[1] - 30.0 * dy / n);
            for s in -29..400 {
                let (x, y) = (q[0] + f64::from(s) * dx / n, q[1] + f64::from(s) * dy / n);
                let z = if h.covers(x, y) { h.height(x, y) } else { track.terrain().height(x, y) };
                assert!((z - last).abs() < step_max(file), "{file}: a {:.2} m step at ({x:.0}, {y:.0})", z - last);
                worst = worst.max((z - last).abs());
                last = z;
            }
        }
        worst
    }

    /// The largest step [`seamless`] allows [m]: Kent's chalk downs kept
    /// under 1.5 m; Zandvoort's edge crosses the dunes' faces, 1.83 m where
    /// it crosses one north of the circuit (APE-355; 5 of 27,456 steps over
    /// 1.3 m). The Nurburgring's crosses the Eifel's hillsides and the
    /// circuit's embankments, 25 % and steeper, which the far land's 20 m
    /// samples (its LiDAR ground's cell means there, APE-418) smooth: 2.00 m
    /// where it crosses one west of the Mercedes-Arena.
    fn step_max(file: &str) -> f64 {
        if file.contains("nurburgring") { 2.5 } else { 2.0 }
    }

    fn area(c: &[[f64; 2]; 4]) -> f64 {
        crate::scenery::polygon_area(c)
    }

    /// The sea beyond the grid (APE-355): a coast running north through a
    /// 6 x 5 grid, sea west of it and in the north-west corner's square; a
    /// lake (water above the sea's level) and a lone sea sample on an edge
    /// run on nowhere.
    #[test]
    fn the_sea_runs_on_beyond_the_grid() {
        let (cols, rows) = (6, 5);
        let mut land = FarLand { origin: [100.0, 200.0], cell: 20.0, cols, rows, sea: Some(-3.0), ..FarLand::default() };
        for j in 0..rows {
            for i in 0..cols {
                // Sea in the two western columns, and the third in the
                // north row; a lake at (4, 0) on the south edge.
                let sea = i < 2 || (i == 2 && j == rows - 1);
                let lake = (i, j) == (4, 0);
                land.ground.push(if sea { -3.0 } else if lake { 1.0 } else { 4.0 });
                land.canopy.push(0.0);
                land.land.push(if sea || lake { LandUse::Water as u8 } else { LandUse::Sand as u8 });
            }
        }
        let m = Measured { z: land.ground.iter().map(|&z| f64::from(z)).collect(), land: Arc::new(land), woods: Vec::new(), level: -5.0, clear: Vec::new() };
        let r = SEA_REACH;
        let mut got = m.sea_beyond();
        got.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let mut want = vec![
            // The west edge, all of it; the south edge's two sea samples
            // and the north edge's three; the two western corners.
            [100.0 - r, 200.0, 100.0, 280.0],
            [100.0, 200.0 - r, 120.0, 200.0],
            [100.0, 280.0, 140.0, 280.0 + r],
            [100.0 - r, 200.0 - r, 100.0, 200.0],
            [100.0 - r, 280.0, 100.0, 280.0 + r],
        ];
        want.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert_eq!(got, want);
        assert!(m.land.is_sea(0, 0) && !m.land.is_sea(4, 0) && !m.land.is_sea(3, 2));
        // No sea, none beyond.
        let dry = Measured { land: Arc::new(FarLand { sea: None, ..(*m.land).clone() }), ..m.clone() };
        assert!(dry.sea_beyond().is_empty());
    }

    #[test]
    fn the_perimeter_goes_round_and_back() {
        let r = [-10.0, 5.0, 30.0, 25.0];
        for s in [0.0, 12.5, 40.0, 51.0, 70.0, 95.0, 119.0] {
            let p = perimeter_point(&r, s);
            assert!((perimeter_param(&r, p) - s).abs() < 1e-9, "{s} {p:?}");
        }
    }

    /// The fields tile the ring outside the core without gaps or overlaps
    /// (their areas add up to the grid cells'), all counter-clockwise, none
    /// in the core, none past the far land's edge; woods, pasture and
    /// arable all present, and hedgerows only between open fields.
    #[test]
    fn fields_tile_the_land_outside_the_core() {
        let (track, scenery) = load_procedural("tracks/zandvoort.toml");
        let h = Horizon::build(&track, &scenery);
        assert!(h.fields.len() > 1000, "{} fields", h.fields.len());
        let core = h.core;
        for f in &h.fields {
            assert!(area(&f.corners) > 0.15 * FIELD * FIELD, "{f:?}");
            let (mx, my) = (f.corners.iter().map(|c| c[0]).sum::<f64>() / 4.0, f.corners.iter().map(|c| c[1]).sum::<f64>() / 4.0);
            assert!(!(mx > core[0] && mx < core[2] && my > core[1] && my < core[3]), "a field in the core: {f:?}");
            assert!((mx - h.centre[0]).hypot(my - h.centre[1]) < RADIUS);
            // Not crossing into the core: every corner on or outside it.
            for c in f.corners {
                assert!(!(c[0] > core[0] + 1e-6 && c[0] < core[2] - 1e-6 && c[1] > core[1] + 1e-6 && c[1] < core[3] - 1e-6), "{f:?}");
            }
        }
        let count = |l: Land| h.fields.iter().filter(|f| f.land == l).count() as f64 / h.fields.len() as f64;
        let (wood, arable, pasture) = (count(Land::Wood), count(Land::Arable), count(Land::Pasture));
        assert!((0.05..0.4).contains(&wood) && arable > 0.2 && pasture > 0.2, "wood {wood:.2} arable {arable:.2} pasture {pasture:.2}");
        // Shared corners: every corner not on the outer rim is used by
        // four fields or by fields and the core.
        let mut uses = std::collections::HashMap::new();
        for f in &h.fields {
            for c in f.corners {
                *uses.entry((c[0].to_bits(), c[1].to_bits())).or_insert(0) += 1;
            }
        }
        assert!(uses.values().filter(|&&n| n == 4).count() > h.fields.len() / 2, "the fields share their corners");
        assert!(h.hedgerows.len() > 500, "{} hedgerows", h.hedgerows.len());
        let trees: usize = h.hedgerows.iter().map(|g| g.trees.len()).sum();
        assert!(trees > 2 * h.hedgerows.len(), "{trees} hedgerow trees");
        for g in &h.hedgerows {
            assert!(g.trees.iter().all(|t| (0.0..1.0).contains(&t.0) && t.1 > g.height));
            let mid = [(g.from[0] + g.to[0]) * 0.5, (g.from[1] + g.to[1]) * 0.5];
            assert!(h.covers(mid[0], mid[1]), "a hedgerow inside: {g:?}");
        }
    }

    /// The far land meets the measured ground at the inner edge of the
    /// heightmap's rim (within the smoothing: inside the range of the
    /// ground the edge's average is taken over), stays at or above the plane
    /// beyond (z = 0, or below the measured far land), rises and falls
    /// into hills, and sinks to that plane at its edge; the rim
    /// it covers is clear of the track (nothing on the asphalt is lifted).
    /// The procedural far land's (Zandvoort's measured one, APE-355, meets
    /// the ground as `every_measured_far_land_meets_its_track` checks).
    #[test]
    fn the_far_land_continues_the_measured_ground() {
        let file = "tracks/zandvoort.toml";
        let (track, scenery) = load_procedural(file);
        let h = Horizon::build(&track, &scenery);
        let r = h.inner;
        let terrain = track.terrain();
        let per = perimeter(&r);
        // The edge is averaged over EDGE_SMOOTH[0] either way of samples
        // EDGE_STEP apart, so from this far either way.
        let reach = (EDGE_SMOOTH[0] + EDGE_STEP) as i32;
        let (mut worst, mut off): (f64, f64) = (0.0, 0.0);
        for k in 0..400 {
            let s = per * f64::from(k) / 400.0;
            let p = perimeter_point(&r, s);
            let (lo, hi) = (-reach..=reach)
                .map(|j| perimeter_point(&r, (s + f64::from(j)).rem_euclid(per)))
                .map(|q| terrain.height(q[0], q[1]))
                .fold((f64::MAX, f64::MIN), |(lo, hi), z| (lo.min(z), hi.max(z)));
            let z = h.height(p[0], p[1]);
            assert!(z > lo - 0.05 && z < hi + 0.05, "{file}: the far land at {z:.2} m, the measured edge {lo:.2} .. {hi:.2} m round ({:.0}, {:.0})", p[0], p[1]);
            worst = worst.max((z - terrain.height(p[0], p[1])).abs());
            off += (z - terrain.height(p[0], p[1])).abs() / 400.0;
        }
        // Zandvoort's edge crosses the dunes: up to a few metres off a dune's
        // crest, half a metre on average.
        eprintln!("{file}: the far land {off:.2} m off the measured edge on average, {worst:.2} m at most");
        assert!(off < 0.5, "{file}: the far land is {off:.2} m off the measured edge on average");
        let mut lo = f64::MAX;
        let mut hi = f64::MIN;
        for k in 0..2000 {
            let a = f64::from(k) * 0.37;
            let d = 200.0 + 3500.0 * unit(hash2(k as u64, 3));
            let (x, y) = (h.centre[0] + d * a.cos(), h.centre[1] + d * a.sin());
            if h.covers(x, y) {
                let z = h.height(x, y);
                lo = lo.min(z);
                hi = hi.max(z);
            }
        }
        assert!(lo >= h.plane_level() && hi - lo > 4.0, "{file}: hills {lo:.1} .. {hi:.1} m");
        assert_eq!(h.height(h.centre[0] + 3.0 * RADIUS, h.centre[1]), h.plane_level());
        for s in track.stations() {
            for side in [-1.0, 1.0] {
                let p = s.centre + s.left * (side * (s.half_width + 30.0));
                assert!(!h.covers(p.x, p.y), "{file}: the far land over the track at {p:?}");
            }
        }
    }

    /// A digest of the procedural far land: its rectangles, fields,
    /// hedgerows and the ground on a grid out past its edge.
    fn procedural_digest(h: &Horizon) -> u64 {
        use std::fmt::Write as _;
        let mut d = apex_core::digest::Fnv64::new();
        let _ = write!(d, "{:?}{:?}{:?}{:?}{:?}", h.core, h.inner, h.centre, h.fields, h.hedgerows);
        for j in -40..=40 {
            for i in -40..=40 {
                let (x, y) = (h.centre[0] + f64::from(i) * 170.0, h.centre[1] + f64::from(j) * 170.0);
                d.bytes(&h.height(x, y).to_bits().to_le_bytes());
                d.bytes(&[u8::from(h.covers(x, y))]);
            }
        }
        d.finish()
    }

    /// The procedural far land does not change by accident (the digest
    /// taken on Zandvoort when it became the only track, APE-314; the old
    /// tracks' had held since APE-130).
    #[test]
    fn procedural_far_land_is_unchanged() {
        let (file, want) = ("tracks/zandvoort.toml", 0xe97b_bc15_b5c7_52a3u64);
        let (track, scenery) = load_procedural(file);
        let h = Horizon::build(&track, &scenery);
        let got = procedural_digest(&h);

        assert_eq!(got, want, "{file}: the procedural far land changed");
    }

    /// Every measured far land (Zandvoort's, APE-355; the old tracks' were
    /// Brands Hatch's, APE-130, and Cadwell Park's, Oulton Park's and
    /// Snetterton's, APE-155), 12 km square at 20 m: as stored away from
    /// the edges, the track's ground running on into it without a step (at
    /// most [`step_max`] between 1 m samples out across the heightmap's
    /// edge), the plane beyond under all of it, the hedgerows outside the
    /// track's own scenery, and its villages and roads (APE-154) on it.
    /// Every measured far land's canopy is split into woods and trees
    /// (APE-153): thousands of trees, outside the core, none on a building
    /// (APE-154: the canopy is the roofs there too), most of the canopy
    /// woods.
    #[test]
    fn every_measured_far_land_has_its_trees() {
        for file in &measured() {
            let (track, scenery) = load(file);
            let h = Horizon::build(&track, &scenery);
            let m = h.measured.as_ref().unwrap();
            let c = h.core;
            // The buildings by their centres' x, each with how far from its
            // centre a tree can be on it: a footprint lies no nearer a tree
            // than its centre less its half diagonal (1 m to spare). A tree
            // is tried only against those that can reach it, not thousands.
            let mut by_x: Vec<_> = m.land.buildings.iter().map(|b| (b.half[0].hypot(b.half[1]) + ROOF_REACH + 1.0, b)).collect();
            by_x.sort_by(|a, b| a.1.centre[0].total_cmp(&b.1.centre[0]));
            let widest = by_x.iter().map(|n| n.0).fold(0.0, f64::max);
            for t in &h.trees {
                assert!(!(t.base.x > c[0] && t.base.x < c[2] && t.base.y > c[1] && t.base.y < c[3]), "{file}: {t:?} in the core");
                let from = by_x.partition_point(|n| n.1.centre[0] < t.base.x - widest);
                for &(reach, b) in by_x[from..].iter().take_while(|n| n.1.centre[0] <= t.base.x + widest) {
                    if (t.base.x - b.centre[0]).hypot(t.base.y - b.centre[1]) > reach {
                        continue;
                    }
                    let (sn, cs) = b.angle.sin_cos();
                    let (dx, dy) = (t.base.x - b.centre[0], t.base.y - b.centre[1]);
                    let (u, v) = ((dx * cs + dy * sn).abs() - b.half[0], (-dx * sn + dy * cs).abs() - b.half[1]);
                    assert!(u.max(0.0).hypot(v.max(0.0)) > ROOF_REACH, "{file}: {t:?} on {b:?}");
                }
            }
            let woods = m.woods.iter().filter(|&&w| w > 0.0).count();
            let treed = m.land.canopy.iter().filter(|&&w| w > 0.0).count();
            eprintln!("{file}: {} trees, {} hedgerows, {woods} of {treed} treed samples woods", h.trees.len(), h.hedgerows.len());
            // From a surface model (APE-418) the canopy is the mapped
            // woods' alone: almost all of it woods, few trees (at their
            // edges); from LiDAR thousands of trees in the fields.
            if m.land.woods_only {
                assert!(woods > 9 * treed / 10 && woods > 10_000, "{file}: {woods} of {treed} woods");
            } else {
                assert!(h.trees.len() > 2000 && woods > treed / 2, "{file}: {} trees, {woods} of {treed} woods", h.trees.len());
            }
        }
    }

    #[test]
    fn every_measured_far_land_meets_its_track() {
        for file in &measured() {
            let (track, scenery) = load(file);
            let h = Horizon::build(&track, &scenery);
            let m = h.measured.as_ref().unwrap_or_else(|| panic!("{file}: no measured far land"));
            let l = &m.land;
            assert!(l.cols >= 600 && l.rows >= 600 && l.cell == 20.0, "{file}: {l:?}");
            let checked = as_stored(file, &h);
            let step = seamless(file, &track, &h);
            let (lo, hi) = m.z.iter().fold((f64::MAX, f64::MIN), |(lo, hi), &z| (lo.min(z), hi.max(z)));
            assert!(checked > 3000 && m.level < lo + 1e-9 && hi - lo > 20.0, "{file}: {checked} samples, {lo:.0} .. {hi:.0} m, level {}", m.level);
            let c = h.core;
            for g in &h.hedgerows {
                let mid = [(g.from[0] + g.to[0]) * 0.5, (g.from[1] + g.to[1]) * 0.5];
                assert!(h.covers(mid[0], mid[1]) && !(mid[0] > c[0] && mid[0] < c[2] && mid[1] > c[1] && mid[1] < c[3]), "{file}: {g:?}");
            }
            // Villages and roads on the grid (round Magny-Cours only the N7
            // and two secondary roads: its departmental roads are tertiary,
            // 32 lines in all, APE-418).
            let e = l.extent();
            assert!(l.buildings.len() > 1000 && l.roads.len() > 20, "{file}: {l:?}");
            for b in &l.buildings {
                assert!(b.centre[0] > e[0] - 20.0 && b.centre[0] < e[2] + 20.0 && b.centre[1] > e[1] - 20.0 && b.centre[1] < e[3] + 20.0, "{file}: {b:?}");
                assert!(b.half[0] >= b.half[1] && b.half[1] > 0.5 && b.height >= 0.25 && b.height <= 40.0, "{file}: {b:?}");
            }
            for r in &l.roads {
                assert!(r.width > 3.0 && r.width < 30.0 && r.line.len() >= 2, "{file}: {r:?}");
            }
            eprintln!(
                "{file}: {} x {}, {lo:.0} .. {hi:.0} m, level {:.0}; {checked} samples as stored; steps up to {step:.2} m at the edge; {} hedgerows, {} buildings, {} roads",
                l.cols,
                l.rows,
                m.level,
                h.hedgerows.len(),
                l.buildings.len(),
                l.roads.len()
            );
        }
    }

    /// The far land's buildings are drawn up to the circuit (APE-160), but
    /// none on the track's own buildings, on its trees or by its asphalt:
    /// those the track's scenery maps stand instead.
    #[test]
    fn far_buildings_stand_clear_of_the_track_and_its_scenery() {
        for file in &measured() {
            let (track, scenery) = load(file);
            let h = Horizon::build(&track, &scenery);
            let m = h.measured.as_ref().unwrap();
            let l = &m.land;
            assert_eq!(m.clear.len(), l.buildings.len());
            let c = h.core;
            let in_core = |p: [f64; 2]| p[0] > c[0] && p[0] < c[2] && p[1] > c[1] && p[1] < c[3];
            let (mut near, mut kept) = (0, 0);
            // A far building stands down for each the track's own scenery
            // maps (Zandvoort's town reaches the circuit: 327 for its 321,
            // APE-355), and a few more by its trees and barriers.
            let all = m.clear.iter().filter(|&&c| c).count();
            assert!(all + 200 + scenery.buildings.len() > l.buildings.len(), "{file}: {all} of {} far buildings clear", l.buildings.len());
            for (b, &clear) in l.buildings.iter().zip(&m.clear) {
                if !in_core(b.centre) {
                    continue;
                }
                near += 1;
                if !clear {
                    continue;
                }
                kept += 1;
                for o in &scenery.buildings {
                    assert!(!crate::scenery::point_in_polygon(&o.footprint, b.centre[0], b.centre[1]), "{file}: {b:?} in a building of the track's");
                }
                for t in &scenery.trees {
                    let (sn, cs) = b.angle.sin_cos();
                    let (dx, dy) = (t.base.x - b.centre[0], t.base.y - b.centre[1]);
                    assert!((dx * cs + dy * sn).abs() > b.half[0] || (-dx * sn + dy * cs).abs() > b.half[1], "{file}: {b:?} on a tree {t:?}");
                }
                let s = track.stations().iter().min_by(|a, z| (a.centre.x - b.centre[0]).hypot(a.centre.y - b.centre[1]).total_cmp(&(z.centre.x - b.centre[0]).hypot(z.centre.y - b.centre[1]))).unwrap();
                assert!((s.centre.x - b.centre[0]).hypot(s.centre.y - b.centre[1]) > s.half_width + CLEAR_OF_TRACK, "{file}: {b:?} by the track");
            }
            eprintln!("{file}: {kept} of the {near} far buildings round the track clear of it and its scenery");
            assert!(kept > 0 && kept < near, "{file}: {kept} of {near}");
        }
    }

    /// Every library track gets far land: fields round it, starting where
    /// its own scenery ends.
    #[test]
    fn every_library_track_has_far_land() {
        let lib = TrackLibrary::load(&data()).unwrap();
        for t in &lib.tracks {
            let (track, scenery) = load(&t.file);
            let h = Horizon::build(&track, &scenery);
            match &h.measured {
                Some(_) => assert!(h.fields.is_empty() && h.hedgerows.len() > 100, "{}: {} hedgerows", t.id, h.hedgerows.len()),
                None => assert!(h.fields.len() > 500 && !h.hedgerows.is_empty(), "{}: {} fields", t.id, h.fields.len()),
            }
            assert!(scenery.trees.iter().all(|tr| tr.base.x >= h.core[0] && tr.base.x <= h.core[2] && tr.base.y >= h.core[1] && tr.base.y <= h.core[3]), "{}", t.id);
        }
    }
}
