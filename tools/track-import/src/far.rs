//! The far land round a circuit (APE-130): the ground, woods and hedges
//! kilometres out, measured, for `apex_track::horizon` in place of its
//! made-up hills and fields (`<output>.far.toml` and `<output>.far`, read
//! by `apex_track::far`).
//!
//! From the recipe's `[far]` table: the LiDAR DTM and first-return DSM
//! over a grid box, scaled down to 10 m by the WCS, and the OpenStreetMap
//! land use, woods and hedges over it.
//!
//! - **Ground:** every [`CELL`] (20 m), the mean of the four 10 m DTM cells
//!   round the sample, above Ordnance Datum.
//! - **Land use:** the mapped areas (closed `landuse`/`natural=wood` ways
//!   and multipolygons, even-odd so holes stay open) filled on the 10 m
//!   cells, biggest first so what is mapped inside another area wins; a
//!   sample takes the use most of its four cells have, and a tone hashed
//!   from the area's id.
//! - **Canopy:** the first-return surface minus the ground, the mean of
//!   those of the four cells that stand over [`TREE_MIN`] (a lone tree in
//!   a hedge as well as a wood). None on built-up land (roofs).
//! - **Hedges:** the mapped `barrier=hedge` lines, and the trees standing
//!   in them: the canopy's peaks along the line over [`HEDGE_TREE_MIN`],
//!   at least [`HEDGE_TREE_GAP`] apart.
//! - **Buildings** (APE-154): each mapped footprint over [`BUILDING_MIN`]
//!   as the smallest rectangle round it, shrunk to the footprint's area
//!   (an L-shaped house a block of the same floor), its roof the median
//!   canopy of the cells inside it (the surface over the ground: the roof
//!   there), or of the cell under a small one's middle; where that is no
//!   roof ([`ROOF_RANGE`]) a height guessed from its size.
//! - **Roads** (APE-154): the mapped motorways, trunk, primary and
//!   secondary roads and their links, not in tunnels, as lines with a
//!   width from their class and lanes.

use crate::geotiff::Raster;
use crate::osm::{Relation, Way};
use apex_track::far::{FarBuilding, LandUse, Road, building_fits, encode, encode_buildings};
use serde::Deserialize;
use std::fmt::Write as _;

/// The recipe's `[far]` table.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Recipe {
    /// National Grid box [e0, n0, e1, n1] [m].
    pub grid: [f64; 4],
    /// The grids are fetched at this cell [m].
    pub cell: f64,
    /// Output path without extension, relative to `data/` (layouts of one
    /// venue name the same file and share it).
    pub output: String,
    /// Input file names inside `raw`.
    #[serde(default = "default_dtm")]
    pub dtm: String,
    #[serde(default = "default_dsm")]
    pub dsm: String,
    #[serde(default = "default_landuse")]
    pub landuse: String,
    /// Buildings and major roads (APE-154).
    #[serde(default = "default_built")]
    pub built: String,
}

fn default_dtm() -> String {
    "far_dtm_10m.tif".into()
}

fn default_dsm() -> String {
    "far_dsm_10m.tif".into()
}

fn default_landuse() -> String {
    "far_osm_landuse.json".into()
}

fn default_built() -> String {
    "far_osm_built.json".into()
}

/// The far land's sample spacing [m]: two fetched cells.
pub const CELL: f64 = 20.0;
/// Stored ground and canopy units [m].
pub const SCALE: f64 = 0.05;
pub const CANOPY_SCALE: f64 = 0.25;
/// Canopy over this is a tree [m].
pub const TREE_MIN: f64 = 3.0;
/// Trees in a hedge: peaks of the canopy along it over this [m], at least
/// this far apart [m].
pub const HEDGE_TREE_MIN: f64 = 5.0;
pub const HEDGE_TREE_GAP: f64 = 10.0;
/// Hedges are simplified to within this [m].
const HEDGE_TOLERANCE: f64 = 1.0;
/// Footprints smaller than this are left out (sheds) [m^2].
pub const BUILDING_MIN: f64 = 15.0;
/// A roof is this far over the ground [m]: canopy outside it is a garden
/// or a tree, and the height is guessed.
pub const ROOF_RANGE: (f64, f64) = (2.5, 40.0);
/// A small building's height read under its middle only within this [m]
/// (a garden tree beside it reads taller).
const SMALL_ROOF_RANGE: (f64, f64) = (3.0, 12.0);
/// Below this floor area [m^2] a building's height is read under its middle.
const SMALL: f64 = 250.0;
/// Roads are simplified to within this [m].
const ROAD_TOLERANCE: f64 = 1.5;

/// (lat, lon) to grid easting and northing.
pub type ToGrid<'a> = &'a dyn Fn(&(f64, f64)) -> (f64, f64);

/// What the far land is built from.
pub struct Inputs<'a> {
    pub dtm: &'a Raster,
    pub dsm: &'a Raster,
    pub ways: &'a [Way],
    pub relations: &'a [Relation],
    /// Building footprints and major roads (APE-154; empty without them).
    pub built: &'a [Way],
    /// The box [e0, n0, e1, n1].
    pub grid: [f64; 4],
    pub to_grid: ToGrid<'a>,
    /// The circuit's outline on the grid, drawn on the overlay.
    pub outline: &'a [(f64, f64)],
}

/// The result.
pub struct Built {
    /// Sample (0, 0) on the grid [m].
    pub origin: [f64; 2],
    pub cols: usize,
    pub rows: usize,
    /// Per sample: ground above OD [m], canopy [m], land byte.
    pub ground: Vec<f64>,
    pub canopy: Vec<f64>,
    pub land: Vec<u8>,
    /// Hedges and their trees, [m] from `origin`.
    pub hedges: Vec<Vec<[f64; 2]>>,
    pub hedge_trees: Vec<[f64; 3]>,
    /// Buildings and roads, [m] from `origin`.
    pub buildings: Vec<FarBuilding>,
    pub roads: Vec<Road>,
    pub report: Vec<String>,
    /// Overlay image (10 m a pixel, north up).
    pub image: (usize, usize, Vec<u8>),
}

/// What a mapped area's tags make it.
pub fn classify(tag: impl Fn(&str) -> Option<String>) -> Option<LandUse> {
    if tag("natural").as_deref() == Some("wood") {
        return Some(LandUse::Wood);
    }
    Some(match tag("landuse")?.as_str() {
        "forest" => LandUse::Wood,
        "farmland" => LandUse::Arable,
        "meadow" | "grass" | "village_green" | "recreation_ground" | "allotments" | "cemetery" | "greenfield" | "flowerbed" => LandUse::Pasture,
        "orchard" | "vineyard" | "plant_nursery" => LandUse::Orchard,
        "residential" | "industrial" | "commercial" | "retail" | "railway" | "construction" | "garages" | "education" | "religious" | "military"
        | "brownfield" | "depot" | "institutional" | "civic" | "farmyard" | "highway" | "fairground" => LandUse::Built,
        "quarry" | "landfill" => LandUse::Bare,
        "reservoir" | "basin" | "salt_pond" => LandUse::Water,
        _ => return None,
    })
}

/// Priority when the cells round a sample split evenly.
fn rank(l: LandUse) -> u8 {
    match l {
        LandUse::Wood => 7,
        LandUse::Built => 6,
        LandUse::Water => 5,
        LandUse::Orchard => 4,
        LandUse::Arable => 3,
        LandUse::Pasture => 2,
        LandUse::Bare => 1,
        LandUse::Unmapped => 0,
    }
}

/// An area to fill: its edges on the grid, and its land byte.
struct Area {
    edges: Vec<[(f64, f64); 2]>,
    code: u8,
    /// Its bounding box's area: big areas are filled first.
    size: f64,
}

fn tone(id: u64) -> u8 {
    let h = id.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    ((h >> 59) & 0x0F) as u8
}

/// Fills `area` on the cells (centres at `x0 + (c + 0.5) cell`, rows from
/// the north) with even-odd crossings.
fn fill(cells: &mut [u8], cols: usize, rows: usize, west: f64, north: f64, cell: f64, area: &Area) {
    let (lo, hi) = area.edges.iter().fold((f64::MAX, f64::MIN), |(lo, hi), e| (lo.min(e[0].1).min(e[1].1), hi.max(e[0].1).max(e[1].1)));
    let r0 = (((north - hi) / cell - 0.5).floor().max(0.0)) as usize;
    let r1 = (((north - lo) / cell - 0.5).ceil().max(0.0) as usize).min(rows.saturating_sub(1));
    let mut xs = Vec::new();
    for r in r0..=r1 {
        let y = north - (r as f64 + 0.5) * cell;
        xs.clear();
        for &[a, b] in &area.edges {
            if (a.1 <= y) != (b.1 <= y) {
                xs.push(a.0 + (y - a.1) / (b.1 - a.1) * (b.0 - a.0));
            }
        }
        xs.sort_by(f64::total_cmp);
        for pair in xs.chunks_exact(2) {
            let c0 = ((pair[0] - west) / cell - 0.5).ceil().max(0.0) as usize;
            let c1 = ((pair[1] - west) / cell - 0.5).floor();
            if c1 < 0.0 {
                continue;
            }
            for c in c0..=(c1 as usize).min(cols - 1) {
                cells[r * cols + c] = area.code;
            }
        }
    }
}

/// Douglas-Peucker.
fn simplify(p: &[[f64; 2]], tolerance: f64) -> Vec<[f64; 2]> {
    if p.len() < 3 {
        return p.to_vec();
    }
    let mut keep = vec![false; p.len()];
    keep[0] = true;
    keep[p.len() - 1] = true;
    let mut stack = vec![(0, p.len() - 1)];
    while let Some((a, b)) = stack.pop() {
        let (pa, pb) = (p[a], p[b]);
        let (dx, dy) = (pb[0] - pa[0], pb[1] - pa[1]);
        let len = dx.hypot(dy).max(1e-9);
        let (mut worst, mut at) = (0.0, a);
        for (k, q) in p.iter().enumerate().take(b).skip(a + 1) {
            let d = ((q[0] - pa[0]) * dy - (q[1] - pa[1]) * dx).abs() / len;
            if d > worst {
                worst = d;
                at = k;
            }
        }
        if worst > tolerance {
            keep[at] = true;
            stack.push((a, at));
            stack.push((at, b));
        }
    }
    p.iter().zip(keep).filter(|(_, k)| *k).map(|(q, _)| *q).collect()
}

pub fn build(i: &Inputs) -> Result<Built, String> {
    let fetched = i.dtm.pixel.0;
    if (i.dtm.pixel.0 - i.dtm.pixel.1).abs() > 1e-6 || (i.dsm.pixel.0 - fetched).abs() > 1e-6 || i.dsm.cols != i.dtm.cols || i.dsm.rows != i.dtm.rows {
        return Err(format!("far: the DTM ({} x {} at {:?}) and DSM ({} x {} at {:?}) must be one grid", i.dtm.cols, i.dtm.rows, i.dtm.pixel, i.dsm.cols, i.dsm.rows, i.dsm.pixel));
    }
    if (CELL / fetched - 2.0).abs() > 1e-6 {
        return Err(format!("far: fetched at {fetched} m; the far land samples every {CELL} m, two fetched cells"));
    }
    let (west, north) = i.dtm.origin;
    let (cols10, rows10) = (i.dtm.cols, i.dtm.rows);
    let mut report = Vec::new();
    report.push(format!(
        "far grids: {cols10} x {rows10} at {fetched} m, E {west:.0}..{:.0}, N {:.0}..{north:.0}",
        west + cols10 as f64 * fetched,
        north - rows10 as f64 * fetched
    ));

    // Land use on the 10 m cells.
    let segments = |pts: &[(f64, f64)]| -> Vec<[(f64, f64); 2]> {
        let g: Vec<(f64, f64)> = pts.iter().map(i.to_grid).collect();
        g.windows(2).map(|w| [w[0], w[1]]).collect()
    };
    let mut areas: Vec<Area> = Vec::new();
    let mut add = |edges: Vec<[(f64, f64); 2]>, land: LandUse, id: u64| {
        if edges.is_empty() {
            return;
        }
        let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
        for e in &edges {
            for p in e {
                lo = (lo.0.min(p.0), lo.1.min(p.1));
                hi = (hi.0.max(p.0), hi.1.max(p.1));
            }
        }
        areas.push(Area { edges, code: land as u8 | (tone(id) << 4), size: (hi.0 - lo.0) * (hi.1 - lo.1) });
    };
    let (mut ways_used, mut relations_used) = (0, 0);
    for w in i.ways {
        let closed = w.points.len() >= 4 && w.points.first() == w.points.last();
        if let (true, Some(land)) = (closed, classify(|k| w.tag(k).map(str::to_string))) {
            add(segments(&w.points), land, w.id);
            ways_used += 1;
        }
    }
    for r in i.relations {
        if let Some(land) = classify(|k| r.tag(k).map(str::to_string)) {
            add(r.members.iter().flat_map(|m| segments(m)).collect(), land, r.id ^ (1 << 62));
            relations_used += 1;
        }
    }
    areas.sort_by(|a, b| b.size.total_cmp(&a.size));
    let mut cells = vec![0u8; cols10 * rows10];
    for a in &areas {
        fill(&mut cells, cols10, rows10, west, north, fetched, a);
    }
    report.push(format!("land use: {ways_used} mapped ways and {relations_used} multipolygons filled"));

    // Canopy on the 10 m cells.
    let chm: Vec<f64> = (0..cols10 * rows10)
        .map(|k| {
            let (c, r) = ((k % cols10) as isize, (k / cols10) as isize);
            match (i.dsm.at(c, r), i.dtm.at(c, r)) {
                (Some(s), Some(t)) => (s - t).max(0.0),
                _ => 0.0,
            }
        })
        .collect();

    // The 20 m samples: sample (i, j) at the corner shared by cells
    // (2i, 2j) .. (2i + 1, 2j + 1), counted from the south-west.
    let (cols, rows) = (cols10 / 2, rows10 / 2);
    let south = north - rows10 as f64 * fetched;
    let origin = [west + fetched, south + fetched];
    let (mut ground, mut canopy, mut land) = (vec![f64::NAN; cols * rows], vec![0.0; cols * rows], vec![0u8; cols * rows]);
    let mut missing = 0usize;
    for j in 0..rows {
        for i2 in 0..cols {
            // Cells (column, row from the north).
            let quad = [(2 * i2, rows10 - 1 - 2 * j), (2 * i2 + 1, rows10 - 1 - 2 * j), (2 * i2, rows10 - 2 - 2 * j), (2 * i2 + 1, rows10 - 2 - 2 * j)];
            let zs: Vec<f64> = quad.iter().filter_map(|&(c, r)| i.dtm.at(c as isize, r as isize)).collect();
            let k = j * cols + i2;
            if zs.is_empty() {
                missing += 1;
            } else {
                ground[k] = zs.iter().sum::<f64>() / zs.len() as f64;
            }
            let codes = quad.map(|(c, r)| cells[r * cols10 + c]);
            let best = codes
                .iter()
                .max_by_key(|&&code| (codes.iter().filter(|&&o| o & 0x0F == code & 0x0F).count(), rank(LandUse::from_code(code))))
                .copied()
                .unwrap_or(0);
            land[k] = best;
            let use_ = LandUse::from_code(best);
            let tall: Vec<f64> = quad.iter().map(|&(c, r)| chm[r * cols10 + c]).filter(|&h| h > TREE_MIN).collect();
            if use_ != LandUse::Built && !tall.is_empty() {
                canopy[k] = tall.iter().sum::<f64>() / tall.len() as f64;
            }
        }
    }
    // Gaps in the ground: the nearest sample's (rare: the composite covers
    // England).
    if missing > 0 {
        let known: Vec<usize> = (0..ground.len()).filter(|&k| ground[k].is_finite()).collect();
        if known.is_empty() {
            return Err("far: the DTM has no data".into());
        }
        for k in 0..ground.len() {
            if !ground[k].is_finite() {
                let (x, y) = ((k % cols) as f64, (k / cols) as f64);
                let n = known.iter().min_by(|&&a, &&b| {
                    let d = |q: usize| ((q % cols) as f64 - x).hypot((q / cols) as f64 - y);
                    d(a).total_cmp(&d(b))
                });
                ground[k] = ground[*n.unwrap_or(&known[0])];
            }
        }
        report.push(format!("ground: {missing} samples without data, filled from the nearest"));
    }
    let (lo, hi) = ground.iter().fold((f64::MAX, f64::MIN), |(lo, hi), &z| (lo.min(z), hi.max(z)));
    report.push(format!("ground: {cols} x {rows} samples {CELL} m apart, {lo:.1} .. {hi:.1} m above OD"));
    let share = |l: LandUse| 100.0 * land.iter().filter(|&&c| LandUse::from_code(c) == l).count() as f64 / land.len() as f64;
    report.push(format!(
        "land: pasture {:.0} %, arable {:.0} %, wood {:.0} %, orchard {:.0} %, built {:.0} %, bare {:.0} %, water {:.0} %, unmapped {:.0} %",
        share(LandUse::Pasture),
        share(LandUse::Arable),
        share(LandUse::Wood),
        share(LandUse::Orchard),
        share(LandUse::Built),
        share(LandUse::Bare),
        share(LandUse::Water),
        share(LandUse::Unmapped)
    ));
    let treed = canopy.iter().filter(|&&c| c > 0.0).count();
    let mean_canopy = canopy.iter().filter(|&&c| c > 0.0).sum::<f64>() / treed.max(1) as f64;
    report.push(format!("canopy: {:.0} % of samples under trees, {mean_canopy:.1} m tall on average", 100.0 * treed as f64 / canopy.len() as f64));

    // Hedges and their trees.
    let chm_at = |e: f64, n: f64| match (i.dsm.sample(e, n), i.dtm.sample(e, n)) {
        (Some(s), Some(t)) => (s - t).max(0.0),
        _ => 0.0,
    };
    let (mut hedges, mut hedge_trees): (Vec<Vec<[f64; 2]>>, Vec<[f64; 3]>) = (Vec::new(), Vec::new());
    let mut hedge_length = 0.0;
    let inside = |p: &(f64, f64)| p.0 > i.grid[0] && p.0 < i.grid[2] && p.1 > i.grid[1] && p.1 < i.grid[3];
    for w in i.ways.iter().filter(|w| w.tag("barrier") == Some("hedge")) {
        let g: Vec<(f64, f64)> = w.points.iter().map(i.to_grid).collect();
        // Split where it leaves the box.
        for run in g.split(|p| !inside(p)).filter(|r| r.len() >= 2) {
            let line: Vec<[f64; 2]> = run.iter().map(|p| [p.0 - origin[0], p.1 - origin[1]]).collect();
            if line.windows(2).map(|s| (s[1][0] - s[0][0]).hypot(s[1][1] - s[0][1])).sum::<f64>() < 2.0 {
                continue;
            }
            // Peaks of the canopy along it, every 2 m.
            let mut along: Vec<([f64; 2], f64)> = Vec::new();
            for s in line.windows(2) {
                let len = (s[1][0] - s[0][0]).hypot(s[1][1] - s[0][1]);
                hedge_length += len;
                let n = (len / 2.0).ceil().max(1.0) as usize;
                for k in 0..n {
                    let t = k as f64 / n as f64;
                    let p = [s[0][0] + (s[1][0] - s[0][0]) * t, s[0][1] + (s[1][1] - s[0][1]) * t];
                    along.push((p, chm_at(p[0] + origin[0], p[1] + origin[1])));
                }
            }
            let reach = (0.5 * HEDGE_TREE_GAP / 2.0) as usize;
            let mut last: Option<[f64; 2]> = None;
            for k in 0..along.len() {
                let (p, h) = along[k];
                let window = &along[k.saturating_sub(reach)..(k + reach + 1).min(along.len())];
                if h > HEDGE_TREE_MIN && window.iter().all(|&(_, o)| o <= h) && last.is_none_or(|q| (q[0] - p[0]).hypot(q[1] - p[1]) >= HEDGE_TREE_GAP) {
                    hedge_trees.push([(p[0] * 10.0).round() / 10.0, (p[1] * 10.0).round() / 10.0, (h * 10.0).round() / 10.0]);
                    last = Some(p);
                }
            }
            hedges.push(simplify(&line, HEDGE_TOLERANCE).into_iter().map(|q| [(q[0] * 10.0).round() / 10.0, (q[1] * 10.0).round() / 10.0]).collect());
        }
    }
    report.push(format!("hedges: {} mapped, {:.0} km, {} trees standing in them", hedges.len(), hedge_length / 1000.0, hedge_trees.len()));

    // Buildings and roads (APE-154).
    let chm_cell = |c: isize, r: isize| (c >= 0 && r >= 0 && (c as usize) < cols10 && (r as usize) < rows10).then(|| chm[r as usize * cols10 + c as usize]);
    let (buildings, roads) = villages(i, origin, &chm_cell, (west, north, fetched), &mut report);

    // Overlay at 10 m: land use, shaded by the hill, the canopy darker;
    // hedges black, their trees red, the circuit white.
    let mut rgb = vec![0u8; cols10 * rows10 * 3];
    for r in 0..rows10 {
        for c in 0..cols10 {
            let base: [f64; 3] = match LandUse::from_code(cells[r * cols10 + c]) {
                LandUse::Unmapped => [150.0, 150.0, 150.0],
                LandUse::Pasture => [120.0, 190.0, 90.0],
                LandUse::Arable => [220.0, 200.0, 120.0],
                LandUse::Wood => [40.0, 110.0, 40.0],
                LandUse::Orchard => [150.0, 200.0, 60.0],
                LandUse::Built => [190.0, 120.0, 120.0],
                LandUse::Bare => [230.0, 230.0, 220.0],
                LandUse::Water => [80.0, 130.0, 220.0],
            };
            let z = |dc: isize, dr: isize| i.dtm.at(c as isize + dc, r as isize + dr).or(i.dtm.at(c as isize, r as isize)).unwrap_or(0.0);
            // Light from the north-west.
            let shade = (1.0 + 0.04 * ((z(-1, 0) - z(1, 0)) + (z(0, -1) - z(0, 1))) / 2.0).clamp(0.5, 1.4);
            let dark = if chm[r * cols10 + c] > TREE_MIN { 0.55 } else { 1.0 };
            for (k, v) in base.iter().enumerate() {
                rgb[(r * cols10 + c) * 3 + k] = (v * shade * dark).clamp(0.0, 255.0) as u8;
            }
        }
    }
    let mut dot = |e: f64, n: f64, color: [u8; 3]| {
        let (c, r) = (((e - west) / fetched).floor(), ((north - n) / fetched).floor());
        if c >= 0.0 && r >= 0.0 && (c as usize) < cols10 && (r as usize) < rows10 {
            let k = (r as usize * cols10 + c as usize) * 3;
            rgb[k..k + 3].copy_from_slice(&color);
        }
    };
    let line = |a: [f64; 2], b: [f64; 2], color: [u8; 3], dot: &mut dyn FnMut(f64, f64, [u8; 3])| {
        let n = ((b[0] - a[0]).hypot(b[1] - a[1]) / (0.5 * fetched)).ceil().max(1.0) as usize;
        for k in 0..=n {
            let t = k as f64 / n as f64;
            dot(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, color);
        }
    };
    // Roads dark grey, buildings brick red (APE-154).
    for r in &roads {
        for s in r.line.windows(2) {
            line([s[0][0] + origin[0], s[0][1] + origin[1]], [s[1][0] + origin[0], s[1][1] + origin[1]], [70, 70, 75], &mut dot);
        }
    }
    for b in &buildings {
        let (u, v) = ([b.angle.cos(), b.angle.sin()], [-b.angle.sin(), b.angle.cos()]);
        let (e, n) = (b.centre[0] + origin[0], b.centre[1] + origin[1]);
        let reach = b.half[0].hypot(b.half[1]);
        let mut y = n - reach;
        while y <= n + reach {
            let mut x = e - reach;
            while x <= e + reach {
                let (dx, dy) = (x - e, y - n);
                if (dx * u[0] + dy * u[1]).abs() <= b.half[0] && (dx * v[0] + dy * v[1]).abs() <= b.half[1] {
                    dot(x, y, [120, 40, 35]);
                }
                x += 0.5 * fetched;
            }
            y += 0.5 * fetched;
        }
        dot(e, n, [120, 40, 35]);
    }
    for h in &hedges {
        for s in h.windows(2) {
            line([s[0][0] + origin[0], s[0][1] + origin[1]], [s[1][0] + origin[0], s[1][1] + origin[1]], [20, 20, 20], &mut dot);
        }
    }
    for t in &hedge_trees {
        dot(t[0] + origin[0], t[1] + origin[1], [230, 30, 30]);
    }
    for k in 0..i.outline.len() {
        let (a, b) = (i.outline[k], i.outline[(k + 1) % i.outline.len()]);
        line([a.0, a.1], [b.0, b.1], [255, 255, 255], &mut dot);
    }

    Ok(Built { origin, cols, rows, ground, canopy, land, hedges, hedge_trees, buildings, roads, report, image: (cols10, rows10, rgb) })
}

/// The highway classes drawn as roads (and their `_link`s).
pub const MAJOR_ROADS: [&str; 4] = ["motorway", "trunk", "primary", "secondary"];

/// A major road's width from its tags [m], or None: not a major road, or
/// in a tunnel. Lanes as tagged (else three each way on a motorway, one on
/// a link, two otherwise) at the class's lane width, plus a motorway's hard
/// shoulder and strips.
pub fn road_width(tag: impl Fn(&str) -> Option<String>) -> Option<f64> {
    let class = tag("highway")?;
    let (base, link) = class.strip_suffix("_link").map_or((class.as_str(), false), |b| (b, true));
    if !MAJOR_ROADS.contains(&base) || tag("tunnel").is_some_and(|t| t != "no") || tag("covered").as_deref() == Some("yes") {
        return None;
    }
    let lane = match base {
        "motorway" | "trunk" => 3.65,
        "primary" => 3.5,
        _ => 3.2,
    };
    let tagged = tag("lanes").and_then(|l| l.trim().parse::<f64>().ok()).filter(|l| (1.0..=8.0).contains(l));
    let lanes = tagged.unwrap_or(if link { 1.0 } else if base == "motorway" { 3.0 } else { 2.0 });
    let edge = if base == "motorway" && !link { 4.3 } else { 0.6 };
    Some(lanes * lane + edge)
}

/// A height for a building whose roof the LiDAR does not show, from its
/// floor area [m^2]: a shed, a house's ridge, a barn, a works.
pub fn guess_height(area: f64) -> f64 {
    if area < 40.0 {
        2.75
    } else if area < SMALL {
        7.5
    } else if area < 1500.0 {
        8.0
    } else {
        10.0
    }
}

/// Twice the signed area of a ring (counter-clockwise positive), about
/// its first point (grid coordinates are large).
fn ring_area2(p: &[[f64; 2]]) -> f64 {
    let o = p[0];
    (0..p.len())
        .map(|k| {
            let (a, b) = (p[k], p[(k + 1) % p.len()]);
            (a[0] - o[0]) * (b[1] - o[1]) - (b[0] - o[0]) * (a[1] - o[1])
        })
        .sum()
}

/// Whether `q` is inside the ring (even-odd).
fn in_ring(p: &[[f64; 2]], q: [f64; 2]) -> bool {
    let mut inside = false;
    for k in 0..p.len() {
        let (a, b) = (p[k], p[(k + 1) % p.len()]);
        if (a[1] > q[1]) != (b[1] > q[1]) && q[0] < a[0] + (q[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) {
            inside = !inside;
        }
    }
    inside
}

/// The convex hull, counter-clockwise (Andrew's monotone chain).
fn hull(points: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut p = points.to_vec();
    p.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    p.dedup();
    if p.len() < 3 {
        return p;
    }
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    let mut h: Vec<[f64; 2]> = Vec::with_capacity(2 * p.len());
    for pass in 0..2 {
        let start = h.len();
        let it: Box<dyn Iterator<Item = &[f64; 2]>> = if pass == 0 { Box::new(p.iter()) } else { Box::new(p.iter().rev()) };
        for &q in it {
            while h.len() >= start + 2 && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
                h.pop();
            }
            h.push(q);
        }
        h.pop();
    }
    h
}

/// The smallest rectangle round `points` (each edge of their hull tried as
/// a side): its middle, half its length and half its width (length the
/// longer), and its length's direction (0..pi).
pub fn min_rect(points: &[[f64; 2]]) -> ([f64; 2], [f64; 2], f64) {
    let o = points[0];
    let local: Vec<[f64; 2]> = points.iter().map(|p| [p[0] - o[0], p[1] - o[1]]).collect();
    let h = hull(&local);
    let mut best = (f64::INFINITY, [0.0; 2], [0.0; 2], 0.0);
    for k in 0..h.len() {
        let (a, b) = (h[k], h[(k + 1) % h.len()]);
        let len = (b[0] - a[0]).hypot(b[1] - a[1]);
        if len < 1e-9 {
            continue;
        }
        let u = [(b[0] - a[0]) / len, (b[1] - a[1]) / len];
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for p in &h {
            let (s, t) = (p[0] * u[0] + p[1] * u[1], -p[0] * u[1] + p[1] * u[0]);
            lo = [lo[0].min(s), lo[1].min(t)];
            hi = [hi[0].max(s), hi[1].max(t)];
        }
        let area = (hi[0] - lo[0]) * (hi[1] - lo[1]);
        if area < best.0 - 1e-9 {
            let (ms, mt) = (0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1]));
            let centre = [o[0] + ms * u[0] - mt * u[1], o[1] + ms * u[1] + mt * u[0]];
            let (hs, ht) = (0.5 * (hi[0] - lo[0]), 0.5 * (hi[1] - lo[1]));
            let (half, angle) = if hs >= ht { ([hs, ht], u[1].atan2(u[0])) } else { ([ht, hs], u[0].atan2(-u[1])) };
            best = (area, centre, half, angle.rem_euclid(std::f64::consts::PI));
        }
    }
    if !best.0.is_finite() {
        return (o, [0.0; 2], 0.0);
    }
    (best.1, best.2, best.3)
}

/// The buildings and roads over the box, [m] from `origin` (the 10 m
/// canopy by cell, `cells`: west, north and the cell [m]).
fn villages(i: &Inputs, origin: [f64; 2], chm: &dyn Fn(isize, isize) -> Option<f64>, cells: (f64, f64, f64), report: &mut Vec<String>) -> (Vec<FarBuilding>, Vec<Road>) {
    let (west, north, cell) = cells;
    let in_box = |p: [f64; 2]| p[0] > i.grid[0] && p[0] < i.grid[2] && p[1] > i.grid[1] && p[1] < i.grid[3];
    let to_grid = |p: &(f64, f64)| {
        let g = (i.to_grid)(p);
        [g.0, g.1]
    };
    let mut buildings = Vec::new();
    let (mut sheds, mut measured, mut floor) = (0usize, 0usize, 0.0);
    for w in i.built.iter().filter(|w| w.tag("highway").is_none()) {
        if w.points.len() < 4 || w.points.first() != w.points.last() {
            continue;
        }
        let ring: Vec<[f64; 2]> = w.points[..w.points.len() - 1].iter().map(to_grid).collect();
        let area = 0.5 * ring_area2(&ring).abs();
        if area < BUILDING_MIN {
            sheds += 1;
            continue;
        }
        let (centre, half, angle) = min_rect(&ring);
        if !in_box(centre) || half[1] <= 0.0 {
            continue;
        }
        // The roof: the canopy of the cells whose middles are inside, or
        // under a small one's middle.
        let (lo, hi) = ring.iter().fold(([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]), |(lo, hi), p| ([lo[0].min(p[0]), lo[1].min(p[1])], [hi[0].max(p[0]), hi[1].max(p[1])]));
        let (c0, c1) = (((lo[0] - west) / cell - 0.5).ceil() as isize, ((hi[0] - west) / cell - 0.5).floor() as isize);
        let (r0, r1) = (((north - hi[1]) / cell - 0.5).ceil() as isize, ((north - lo[1]) / cell - 0.5).floor() as isize);
        let mut roofs: Vec<f64> = Vec::new();
        for r in r0..=r1 {
            for c in c0..=c1 {
                let q = [west + (c as f64 + 0.5) * cell, north - (r as f64 + 0.5) * cell];
                if in_ring(&ring, q) && let Some(h) = chm(c, r) {
                    roofs.push(h);
                }
            }
        }
        roofs.sort_by(f64::total_cmp);
        let read = if roofs.is_empty() {
            let h = chm(((centre[0] - west) / cell).floor() as isize, ((north - centre[1]) / cell).floor() as isize);
            h.filter(|&h| area < SMALL && (SMALL_ROOF_RANGE.0..=SMALL_ROOF_RANGE.1).contains(&h))
        } else {
            Some(roofs[roofs.len() / 2]).filter(|h| (ROOF_RANGE.0..=ROOF_RANGE.1).contains(h))
        };
        measured += usize::from(read.is_some());
        floor += area;
        // Shrunk to the footprint's area.
        let k = (area / (4.0 * half[0] * half[1])).sqrt().clamp(0.6, 1.0);
        let b = FarBuilding {
            centre: [centre[0] - origin[0], centre[1] - origin[1]],
            half: [half[0] * k, half[1] * k],
            angle,
            height: read.unwrap_or_else(|| guess_height(area)),
            measured: read.is_some(),
        };
        if building_fits(&b) {
            buildings.push(b);
        }
    }
    let mean = buildings.iter().map(|b| b.height).sum::<f64>() / buildings.len().max(1) as f64;
    report.push(format!(
        "buildings: {} mapped over {BUILDING_MIN} m^2 ({sheds} smaller left out), {:.0} % of the box built on, {:.0} % with a roof height from the LiDAR, {mean:.1} m tall on average",
        buildings.len(),
        100.0 * floor / ((i.grid[2] - i.grid[0]) * (i.grid[3] - i.grid[1])),
        100.0 * measured as f64 / buildings.len().max(1) as f64
    ));

    let mut roads = Vec::new();
    let mut length = [0.0; MAJOR_ROADS.len()];
    for w in i.built {
        let Some(width) = road_width(|k| w.tag(k).map(str::to_string)) else { continue };
        let class = MAJOR_ROADS.iter().position(|c| w.tag("highway").is_some_and(|h| h.starts_with(c))).unwrap_or(0);
        let g: Vec<[f64; 2]> = w.points.iter().map(to_grid).collect();
        for run in g.split(|p| !in_box(*p)).filter(|r| r.len() >= 2) {
            let line: Vec<[f64; 2]> = run.iter().map(|p| [p[0] - origin[0], p[1] - origin[1]]).collect();
            length[class] += line.windows(2).map(|s| (s[1][0] - s[0][0]).hypot(s[1][1] - s[0][1])).sum::<f64>();
            let line: Vec<[f64; 2]> = simplify(&line, ROAD_TOLERANCE).into_iter().map(|q| [(q[0] * 10.0).round() / 10.0, (q[1] * 10.0).round() / 10.0]).collect();
            roads.push(Road { width: (width * 10.0).round() / 10.0, line });
        }
    }
    report.push(format!(
        "roads: {} lines, {:.0} km of motorway, {:.0} of trunk, {:.0} of primary and {:.0} of secondary road (and their links)",
        roads.len(),
        length[0] / 1e3,
        length[1] / 1e3,
        length[2] / 1e3,
        length[3] / 1e3
    ));
    (buildings, roads)
}

/// The far file's text (`file`: the samples' file name).
pub fn file_text(b: &Built, header: &[String], file: &str) -> String {
    let mut t = String::new();
    for l in header {
        let _ = writeln!(t, "# {l}");
    }
    let _ = writeln!(t, "\n# Samples: {} x {}, {CELL} m apart from the south-west, in {file}.", b.cols, b.rows);
    let _ = writeln!(t, "file = {file:?}");
    let _ = writeln!(t, "origin = [{:.1}, {:.1}]", b.origin[0], b.origin[1]);
    let _ = writeln!(t, "cell = {CELL}");
    let _ = writeln!(t, "cols = {}", b.cols);
    let _ = writeln!(t, "rows = {}", b.rows);
    let _ = writeln!(t, "scale = {SCALE}");
    let _ = writeln!(t, "canopy_scale = {CANOPY_SCALE}");
    let _ = writeln!(t, "# Building blocks after the samples (APE-154).");
    let _ = writeln!(t, "buildings = {}", b.buildings.len());
    let _ = writeln!(t, "\n# Hedges: [x, y] [m] from the origin.");
    let _ = writeln!(t, "hedges = [");
    for h in &b.hedges {
        let _ = writeln!(t, "    [{}],", h.iter().map(|p| format!("[{:.1}, {:.1}]", p[0], p[1])).collect::<Vec<_>>().join(", "));
    }
    let _ = writeln!(t, "]");
    let _ = writeln!(t, "\n# Trees standing in them: [x, y, height] [m].");
    let _ = writeln!(t, "hedge_trees = [");
    for tr in &b.hedge_trees {
        let _ = writeln!(t, "    [{:.1}, {:.1}, {:.1}],", tr[0], tr[1], tr[2]);
    }
    let _ = writeln!(t, "]");
    let _ = writeln!(t, "\n# The major roads (APE-154): carriageway width [m], line [x, y] [m] from the origin.");
    let _ = writeln!(t, "roads = [");
    for r in &b.roads {
        let _ = writeln!(t, "    {{ width = {:.1}, line = [{}] }},", r.width, r.line.iter().map(|p| format!("[{:.1}, {:.1}]", p[0], p[1])).collect::<Vec<_>>().join(", "));
    }
    let _ = writeln!(t, "]");
    t
}

/// The samples' bytes, then the buildings'.
pub fn bytes(b: &Built) -> Vec<u8> {
    let mut out = encode(&b.ground, &b.canopy, &b.land, SCALE, CANOPY_SCALE);
    out.extend(encode_buildings(&b.buildings));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A square with a square hole, filled even-odd from unjoined members:
    /// the ring is filled, the hole is not.
    #[test]
    fn fills_areas_even_odd() {
        let ring = |a: f64, b: f64| vec![[(a, a), (b, a)], [(b, a), (b, b)], [(b, b), (a, b)], [(a, b), (a, a)]];
        let mut edges = ring(0.0, 100.0);
        edges.extend(ring(40.0, 60.0));
        let area = Area { edges, code: LandUse::Wood as u8, size: 1e4 };
        // 10 x 10 cells of 10 m, the north edge at 100.
        let mut cells = vec![0u8; 100];
        fill(&mut cells, 10, 10, 0.0, 100.0, 10.0, &area);
        let at = |x: usize, y: usize| cells[(9 - y) * 10 + x];
        assert_eq!(at(0, 0), 3);
        assert_eq!(at(9, 9), 3);
        assert_eq!(at(4, 4), 0, "the hole");
        assert_eq!(at(5, 5), 0, "the hole");
        assert_eq!(at(3, 4), 3);
        assert_eq!(cells.iter().filter(|&&c| c == 3).count(), 96);
    }

    #[test]
    fn classifies_tags() {
        let tags = |k: &'static str, v: &'static str| move |key: &str| (key == k).then(|| v.to_string());
        assert_eq!(classify(tags("natural", "wood")), Some(LandUse::Wood));
        assert_eq!(classify(tags("landuse", "farmland")), Some(LandUse::Arable));
        assert_eq!(classify(tags("landuse", "residential")), Some(LandUse::Built));
        assert_eq!(classify(tags("landuse", "meadow")), Some(LandUse::Pasture));
        assert_eq!(classify(tags("barrier", "hedge")), None);
    }

    /// The smallest rectangle round a footprint: a rotated rectangle comes
    /// back as itself, an L its bounding box along its sides.
    #[test]
    fn fits_rectangles_to_footprints() {
        let (a, c) = (0.5f64, [557_000.0, 164_000.0]);
        let (u, v) = ([a.cos(), a.sin()], [-a.sin(), a.cos()]);
        let at = |s: f64, t: f64| [c[0] + s * u[0] + t * v[0], c[1] + s * u[1] + t * v[1]];
        // Clockwise, with a point on a side.
        let ring = [at(-6.0, 4.0), at(6.0, 4.0), at(6.0, -4.0), at(0.0, -4.0), at(-6.0, -4.0)];
        let (centre, half, angle) = min_rect(&ring);
        assert!((centre[0] - c[0]).abs() < 1e-6 && (centre[1] - c[1]).abs() < 1e-6, "{centre:?}");
        assert!((half[0] - 6.0).abs() < 1e-6 && (half[1] - 4.0).abs() < 1e-6, "{half:?}");
        assert!((angle - a).abs() < 1e-9, "{angle}");
        assert!((0.5 * ring_area2(&ring).abs() - 96.0).abs() < 1e-6);
        // Wider across than along: the length turns a quarter.
        let (_, half, angle) = min_rect(&[at(-2.0, -9.0), at(2.0, -9.0), at(2.0, 9.0), at(-2.0, 9.0)]);
        assert!((half[0] - 9.0).abs() < 1e-6 && (angle - (a + std::f64::consts::FRAC_PI_2)).abs() < 1e-9, "{half:?} {angle}");
        // An L: 10 x 10 less a 5 x 5 corner.
        let l = [[0.0, 0.0], [10.0, 0.0], [10.0, 5.0], [5.0, 5.0], [5.0, 10.0], [0.0, 10.0]];
        let (centre, half, _) = min_rect(&l);
        assert!((centre[0] - 5.0).abs() < 1e-9 && (centre[1] - 5.0).abs() < 1e-9 && (half[0] - 5.0).abs() < 1e-9);
        assert!(in_ring(&l, [2.0, 8.0]) && !in_ring(&l, [8.0, 8.0]));
    }

    /// Major roads get a width from their class and lanes; tunnels and
    /// minor roads none. Guessed heights grow with the floor.
    #[test]
    fn widths_and_heights() {
        let tags = |kv: &'static [(&'static str, &'static str)]| move |key: &str| kv.iter().find(|(k, _)| *k == key).map(|(_, v)| v.to_string());
        let w = |kv| road_width(tags(kv));
        assert!((w(&[("highway", "motorway")]).unwrap() - 15.25).abs() < 1e-9);
        assert!((w(&[("highway", "motorway"), ("lanes", "4")]).unwrap() - 18.9).abs() < 1e-9);
        assert!((w(&[("highway", "primary")]).unwrap() - 7.6).abs() < 1e-9);
        assert!((w(&[("highway", "secondary")]).unwrap() - 7.0).abs() < 1e-9);
        assert!((w(&[("highway", "trunk_link")]).unwrap() - 4.25).abs() < 1e-9);
        assert_eq!(w(&[("highway", "primary"), ("tunnel", "yes")]), None);
        assert!(w(&[("highway", "primary"), ("tunnel", "no")]).is_some());
        assert_eq!(w(&[("highway", "tertiary")]), None);
        assert_eq!(w(&[("building", "yes")]), None);
        assert!(guess_height(20.0) < guess_height(100.0) && guess_height(100.0) < guess_height(5000.0));
    }

    #[test]
    fn simplifies_lines() {
        let p = [[0.0, 0.0], [5.0, 0.2], [10.0, 0.0], [10.0, 10.0]];
        assert_eq!(simplify(&p, 1.0), vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]]);
        assert_eq!(simplify(&p, 0.1).len(), 4);
    }
}
