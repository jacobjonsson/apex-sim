use crate::geotiff::Raster;
use crate::osm::{Relation, Way};
use apex_track::far::{FarBuilding, LandUse, Road, building_fits, encode, encode_buildings};
use serde::Deserialize;
use std::fmt::Write as _;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Recipe {
    pub grid: [f64; 4],
    pub cell: f64,
    pub output: String,
    #[serde(default = "default_dtm")]
    pub dtm: String,
    #[serde(default = "default_dsm")]
    pub dsm: String,
    #[serde(default = "default_landuse")]
    pub landuse: String,
    #[serde(default = "default_built")]
    pub built: String,
    #[serde(default)]
    pub unmapped: Unmapped,
    #[serde(default)]
    pub sea: Option<f64>,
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

pub const CELL: f64 = 20.0;
pub const SCALE: f64 = 0.05;
pub const CANOPY_SCALE: f64 = 0.25;
pub const TREE_MIN: f64 = 3.0;
pub const HEDGE_TREE_MIN: f64 = 5.0;
pub const HEDGE_TREE_GAP: f64 = 10.0;
const HEDGE_TOLERANCE: f64 = 1.0;
pub const BUILDING_MIN: f64 = 15.0;
const SLIVER_HALF: f64 = 0.525;
pub const ROOF_RANGE: (f64, f64) = (2.5, 40.0);
const SMALL_ROOF_RANGE: (f64, f64) = (3.0, 12.0);
const SMALL: f64 = 250.0;
const ROAD_TOLERANCE: f64 = 1.5;
pub const SEA_MIN: f64 = 1.0e6;
pub const LAKE_MIN: f64 = 2000.0;
const ISLAND_MAX: f64 = 1000.0;
const SHORE_RISE: f64 = 3.0;

pub type ToGrid<'a> = &'a dyn Fn(&(f64, f64)) -> (f64, f64);

pub struct Inputs<'a> {
    pub dtm: &'a Raster,
    pub dsm: &'a Raster,
    pub ways: &'a [Way],
    pub relations: &'a [Relation],
    pub built: &'a [Way],
    pub grid: [f64; 4],
    pub to_grid: ToGrid<'a>,
    pub outline: &'a [(f64, f64)],
    pub unmapped: Unmapped,
    pub sea: Option<f64>,
    pub surface: Option<SurfaceModel<'a>>,
}

#[derive(Clone, Copy)]
pub struct SurfaceModel<'a> {
    pub near: Option<&'a Raster>,
    pub near_surface: Option<&'a Raster>,
}

const SEE_THROUGH: f64 = 0.5;

pub const WOOD_DEPTH: f64 = 10.0;
const WOOD_EDGE: usize = 2;
const OPEN_MIN: usize = 500;
const WOODS_MIN: usize = 200;
const NEAR_BLEND: f64 = 200.0;

pub struct Built {
    pub origin: [f64; 2],
    pub cols: usize,
    pub rows: usize,
    pub ground: Vec<f64>,
    pub canopy: Vec<f64>,
    pub land: Vec<u8>,
    pub hedges: Vec<Vec<[f64; 2]>>,
    pub hedge_trees: Vec<[f64; 3]>,
    pub buildings: Vec<FarBuilding>,
    pub roads: Vec<Road>,
    pub sea: Option<f64>,
    pub woods_only: bool,
    pub notes: Vec<String>,
    pub report: Vec<String>,
    pub image: (usize, usize, Vec<u8>),
}

pub fn classify(tag: impl Fn(&str) -> Option<String>) -> Option<LandUse> {
    match tag("natural").as_deref() {
        Some("wood") => return Some(LandUse::Wood),
        Some("water") => return Some(LandUse::Water),
        Some("beach" | "sand" | "dune") => return Some(LandUse::Sand),
        Some("heath" | "grassland") if tag("landuse").is_none() => return Some(LandUse::Dune),
        Some("scrub") if tag("landuse").is_none() => return Some(LandUse::Scrub),
        Some("wetland") if tag("landuse").is_none() => return Some(LandUse::Pasture),
        _ => {}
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

fn rank(l: LandUse) -> u8 {
    match l {
        LandUse::Wood => 10,
        LandUse::Built => 9,
        LandUse::Water => 8,
        LandUse::Sand => 7,
        LandUse::Scrub => 6,
        LandUse::Orchard => 5,
        LandUse::Dune => 4,
        LandUse::Arable => 3,
        LandUse::Pasture => 2,
        LandUse::Bare => 1,
        LandUse::Unmapped => 0,
    }
}

struct Area {
    edges: Vec<[(f64, f64); 2]>,
    code: u8,
    size: f64,
}

fn tone(id: u64) -> u8 {
    let h = id.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    ((h >> 59) & 0x0F) as u8
}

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
        for pair in xs.as_chunks::<2>().0 {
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

    let (water, filled) = find_water(i, &mut report);
    let i = &Inputs { dtm: &filled, unmapped: i.unmapped.clone(), ..*i };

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
    for (c, &w) in cells.iter_mut().zip(&water) {
        if w != DRY {
            *c = LandUse::Water as u8;
        }
    }
    let mut notes = Vec::new();
    let woods = i.surface.map(|sm| woods_from_land_use(i.dtm, sm, &cells, &mut report, &mut notes));
    let i = &Inputs { dtm: woods.as_ref().map_or(i.dtm, |w| &w.0), dsm: woods.as_ref().map_or(i.dsm, |w| &w.1), unmapped: i.unmapped.clone(), ..*i };
    if let Some(z) = i.sea {
        let low = |k: usize, cells: &[u8]| LandUse::from_code(cells[k]) == LandUse::Unmapped && i.dtm.at((k % cols10) as isize, (k / cols10) as isize).is_some_and(|g| g < z + SHORE_RISE);
        let mut stack: Vec<usize> = (0..cells.len()).filter(|&k| water[k] == SEA).collect();
        let mut shore = 0usize;
        while let Some(k) = stack.pop() {
            let (c, r) = (k % cols10, k / cols10);
            for (ok, j) in [(c > 0, k.wrapping_sub(1)), (c + 1 < cols10, k + 1), (r > 0, k.wrapping_sub(cols10)), (r + 1 < rows10, k + cols10)] {
                if ok && low(j, &cells) {
                    cells[j] = LandUse::Sand as u8;
                    shore += 1;
                    stack.push(j);
                }
            }
        }
        report.push(format!("shore: {:.2} km^2 of unmapped land along the sea under {SHORE_RISE} m over it taken as sand", shore as f64 * fetched * fetched / 1e6));
    }

    let chm: Vec<f64> = (0..cols10 * rows10)
        .map(|k| {
            let (c, r) = ((k % cols10) as isize, (k / cols10) as isize);
            match (i.dsm.at(c, r), i.dtm.at(c, r)) {
                (Some(s), Some(t)) => (s - t).max(0.0),
                _ => 0.0,
            }
        })
        .collect();

    let inferred = infer_unmapped(i, &mut cells, &chm, (west, north, fetched, cols10, rows10), &mut report);

    let (cols, rows) = (cols10 / 2, rows10 / 2);
    let south = north - rows10 as f64 * fetched;
    let origin = [west + fetched, south + fetched];
    let (mut ground, mut canopy, mut land) = (vec![f64::NAN; cols * rows], vec![0.0; cols * rows], vec![0u8; cols * rows]);
    let mut missing = 0usize;
    for j in 0..rows {
        for i2 in 0..cols {
            let quad = [(2 * i2, rows10 - 1 - 2 * j), (2 * i2 + 1, rows10 - 1 - 2 * j), (2 * i2, rows10 - 2 - 2 * j), (2 * i2 + 1, rows10 - 2 - 2 * j)];
            let k = j * cols + i2;
            let at_sea = |&(c, r): &(usize, usize)| water[r * cols10 + c] == SEA;
            if let Some(z) = i.sea.filter(|_| quad.iter().filter(|q| at_sea(q)).count() >= 2) {
                ground[k] = z;
                land[k] = LandUse::Water as u8;
                continue;
            }
            let zs: Vec<f64> = quad.iter().filter(|q| !at_sea(q)).filter_map(|&(c, r)| i.dtm.at(c as isize, r as isize)).collect();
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
    report.push(format!("ground: {cols} x {rows} samples {CELL} m apart, {lo:.1} .. {hi:.1} m above the datum"));
    let sea_samples = i.sea.map_or(0, |z| ground.iter().zip(&land).filter(|&(&g, &l)| g == z && LandUse::from_code(l) == LandUse::Water).count());
    let share = |l: LandUse| 100.0 * land.iter().filter(|&&c| LandUse::from_code(c) == l).count() as f64 / land.len() as f64;
    report.push(format!(
        "land: pasture {:.0} %, dune grassland and heath {:.0} %, scrub {:.0} %, arable {:.0} %, wood {:.0} %, orchard {:.0} %, built {:.0} %, bare {:.0} %, sand {:.0} %, water {:.0} % (the sea {:.0} %), unmapped {:.0} %",
        share(LandUse::Pasture),
        share(LandUse::Dune),
        share(LandUse::Scrub),
        share(LandUse::Arable),
        share(LandUse::Wood),
        share(LandUse::Orchard),
        share(LandUse::Built),
        share(LandUse::Bare),
        share(LandUse::Sand),
        share(LandUse::Water),
        100.0 * sea_samples as f64 / land.len() as f64,
        share(LandUse::Unmapped)
    ));
    let treed = canopy.iter().filter(|&&c| c > 0.0).count();
    let mean_canopy = canopy.iter().filter(|&&c| c > 0.0).sum::<f64>() / treed.max(1) as f64;
    report.push(format!("canopy: {:.0} % of samples under trees, {mean_canopy:.1} m tall on average", 100.0 * treed as f64 / canopy.len() as f64));

    let chm_at = |e: f64, n: f64| match (i.dsm.sample(e, n), i.dtm.sample(e, n)) {
        (Some(s), Some(t)) => (s - t).max(0.0),
        _ => 0.0,
    };
    let (mut hedges, mut hedge_trees): (Vec<Vec<[f64; 2]>>, Vec<[f64; 3]>) = (Vec::new(), Vec::new());
    let mut hedge_length = 0.0;
    let inside = |p: &(f64, f64)| p.0 > i.grid[0] && p.0 < i.grid[2] && p.1 > i.grid[1] && p.1 < i.grid[3];
    for w in i.ways.iter().filter(|w| w.tag("barrier") == Some("hedge")) {
        let g: Vec<(f64, f64)> = w.points.iter().map(i.to_grid).collect();
        for run in g.split(|p| !inside(p)).filter(|r| r.len() >= 2) {
            let line: Vec<[f64; 2]> = run.iter().map(|p| [p.0 - origin[0], p.1 - origin[1]]).collect();
            if line.windows(2).map(|s| (s[1][0] - s[0][0]).hypot(s[1][1] - s[0][1])).sum::<f64>() < 2.0 {
                continue;
            }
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

    let chm_cell = |c: isize, r: isize| (woods.is_none() && c >= 0 && r >= 0 && (c as usize) < cols10 && (r as usize) < rows10).then(|| chm[r as usize * cols10 + c as usize]);
    let (buildings, roads) = villages(i, origin, &chm_cell, (west, north, fetched), &mut report);

    let mut rgb = vec![0u8; cols10 * rows10 * 3];
    for r in 0..rows10 {
        for c in 0..cols10 {
            let mut base: [f64; 3] = match LandUse::from_code(cells[r * cols10 + c]) {
                LandUse::Unmapped => [150.0, 150.0, 150.0],
                LandUse::Pasture => [120.0, 190.0, 90.0],
                LandUse::Arable => [220.0, 200.0, 120.0],
                LandUse::Wood => [40.0, 110.0, 40.0],
                LandUse::Orchard => [150.0, 200.0, 60.0],
                LandUse::Built => [190.0, 120.0, 120.0],
                LandUse::Bare => [230.0, 230.0, 220.0],
                LandUse::Water => [80.0, 130.0, 220.0],
                LandUse::Sand => [235.0, 220.0, 170.0],
                LandUse::Dune => [170.0, 170.0, 120.0],
                LandUse::Scrub => [70.0, 95.0, 50.0],
            };
            if inferred[r * cols10 + c] {
                base = base.map(|v| 0.6 * v + 0.4 * 200.0);
            }
            let z = |dc: isize, dr: isize| i.dtm.at(c as isize + dc, r as isize + dr).or(i.dtm.at(c as isize, r as isize)).unwrap_or(0.0);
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

    let sea = i.sea.filter(|_| sea_samples > 0);
    let woods_only = woods.is_some();
    Ok(Built { origin, cols, rows, ground, canopy, land, hedges, hedge_trees, buildings, roads, sea, woods_only, notes, report, image: (cols10, rows10, rgb) })
}

fn median(v: &mut [f64]) -> f64 {
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

fn cell_mean(r: &Raster, [x0, y0, x1, y1]: [f64; 4]) -> Option<f64> {
    let (e0, n1, p, q) = (r.origin.0, r.origin.1, r.pixel.0, r.pixel.1);
    let first = |v: f64| (v - 0.5).ceil();
    let (c0, c1) = (first((x0 - e0) / p), first((x1 - e0) / p));
    let (r0, r1) = (first((n1 - y1) / q), first((n1 - y0) / q));
    let all = (c1 - c0) * (r1 - r0);
    let (c0, c1) = (c0.max(0.0) as isize, c1.min(r.cols as f64) as isize);
    let (r0, r1) = (r0.max(0.0) as isize, r1.min(r.rows as f64) as isize);
    let (mut sum, mut count) = (0.0, 0usize);
    for row in r0..r1 {
        for col in c0..c1 {
            if let Some(z) = r.at(col, row) {
                sum += z;
                count += 1;
            }
        }
    }
    (all > 0.0 && count as f64 >= 0.5 * all).then(|| sum / count as f64)
}

fn woods_from_land_use(surface: &Raster, sm: SurfaceModel, cells: &[u8], report: &mut Vec<String>, notes: &mut Vec<String>) -> (Raster, Raster) {
    let (cols, rows, cell) = (surface.cols, surface.rows, surface.pixel.0);
    let n = cols * rows;
    let wood: Vec<bool> = cells.iter().map(|&c| LandUse::from_code(c) == LandUse::Wood).collect();
    let mut sum = vec![0u32; (cols + 1) * (rows + 1)];
    for r in 0..rows {
        for c in 0..cols {
            sum[(r + 1) * (cols + 1) + c + 1] = u32::from(wood[r * cols + c]) + sum[r * (cols + 1) + c + 1] + sum[(r + 1) * (cols + 1) + c] - sum[r * (cols + 1) + c];
        }
    }
    let share: Vec<f64> = (0..n)
        .map(|k| {
            let (c, r) = (k % cols, k / cols);
            let (c0, c1, r0, r1) = (c.saturating_sub(WOOD_EDGE), (c + WOOD_EDGE + 1).min(cols), r.saturating_sub(WOOD_EDGE), (r + WOOD_EDGE + 1).min(rows));
            let s = sum[r1 * (cols + 1) + c1] + sum[r0 * (cols + 1) + c0] - sum[r0 * (cols + 1) + c1] - sum[r1 * (cols + 1) + c0];
            f64::from(s) / ((c1 - c0) * (r1 - r0)) as f64
        })
        .collect();
    let near: Vec<Option<(f64, f64)>> = (0..n)
        .map(|k| {
            let near = sm.near?;
            let (c, r) = (k % cols, k / cols);
            let (x0, y1) = (surface.origin.0 + c as f64 * cell, surface.origin.1 - r as f64 * cell);
            let mean = cell_mean(near, [x0, y1 - cell, x0 + cell, y1])?;
            let (e0, n1) = near.origin;
            let (e1, n0) = (e0 + near.cols as f64 * near.pixel.0, n1 - near.rows as f64 * near.pixel.1);
            let inside = (x0 - e0).min(e1 - x0 - cell).min(y1 - cell - n0).min(n1 - y1);
            Some((mean, inside))
        })
        .collect();
    let (mut open, mut inside, mut lidar_canopy) = (Vec::new(), Vec::new(), Vec::new());
    for k in 0..n {
        let (Some(s), Some((g, _))) = (surface.at((k % cols) as isize, (k / cols) as isize), near[k]) else { continue };
        let land = LandUse::from_code(cells[k]);
        if share[k] == 0.0 && !matches!(land, LandUse::Built | LandUse::Water) {
            open.push(s - g);
        } else if wood[k] && share[k] == 1.0 {
            inside.push(s - g);
            let (x0, y1) = (surface.origin.0 + (k % cols) as f64 * cell, surface.origin.1 - (k / cols) as f64 * cell);
            if let Some(top) = sm.near_surface.and_then(|d| cell_mean(d, [x0, y1 - cell, x0 + cell, y1])) {
                lidar_canopy.push((top - g).max(0.0));
            }
        }
    }
    let measured_open = open.len() >= OPEN_MIN;
    let offset = if measured_open { median(&mut open) } else { 0.0 };
    let measured_woods = inside.len() >= WOODS_MIN;
    let depth = if measured_woods { (median(&mut inside) - offset).max(0.0) } else { WOOD_DEPTH };
    let lidar_canopy = (measured_woods && lidar_canopy.len() >= WOODS_MIN).then(|| median(&mut lidar_canopy));
    let crowns = lidar_canopy.filter(|&c| depth < SEE_THROUGH * c);
    let mut ground = surface.clone();
    let mut top = surface.clone();
    let mut lidar = 0usize;
    for k in 0..n {
        let Some(s) = surface.at((k % cols) as isize, (k / cols) as isize) else { continue };
        let mut g = s - offset - depth * share[k];
        if let Some((z, d)) = near[k] {
            let b = (d / NEAR_BLEND).clamp(0.0, 1.0);
            let b = b * b * (3.0 - 2.0 * b);
            g += b * (z - g);
            lidar += usize::from(b > 0.0);
        }
        ground.data[k] = g as f32;
        top.data[k] = if wood[k] { (s - offset).max(g + crowns.unwrap_or(0.0)) as f32 } else { g as f32 };
    }
    if sm.near.is_some() {
        report.push(format!("the track's LiDAR ground: {:.2} km^2 of the box, its own there (each cell's mean), blended into the surface model's over {NEAR_BLEND} m inside its edge", lidar as f64 * cell * cell / 1e6));
    }
    let woods = 100.0 * wood.iter().filter(|&&w| w).count() as f64 / n as f64;
    if measured_open {
        let rms = (open.iter().map(|d| (d - offset).powi(2)).sum::<f64>() / open.len() as f64).sqrt();
        let mut abs: Vec<f64> = open.iter().map(|d| (d - offset).abs()).collect();
        abs.sort_by(f64::total_cmp);
        report.push(format!(
            "surface model against the track's LiDAR ground over the {} open cells they share (no wood within {} m, not built on): median {offset:+.2} m, taken off all of it; then RMS {rms:.2} m, 95 % within {:.2} m",
            open.len(),
            WOOD_EDGE as f64 * cell,
            abs[abs.len() * 95 / 100]
        ));
    } else {
        report.push(format!("surface model: {} open cells shared with the track's LiDAR ground (under {OPEN_MIN}): no offset taken off", open.len()));
    }
    let how = if measured_woods {
        let rms = (inside.iter().map(|d| (d - offset - depth).powi(2)).sum::<f64>() / inside.len() as f64).sqrt();
        report.push(format!(
            "woods: {woods:.0} % of the box mapped; inside them ({} cells shared with the track's LiDAR ground) the surface model stands a median {depth:.1} m over it (RMS {rms:.1} m about that): the ground taken that far under it in every mapped wood, tapered over {} m either side of its edge, its canopy that tall",
            inside.len(),
            WOOD_EDGE as f64 * cell
        ));
        format!("{depth:.1} m, the median the track's LiDAR ground measured under {} cells of mapped wood", inside.len())
    } else {
        report.push(format!(
            "woods: {woods:.0} % of the box mapped; {} cells inside them shared with the track's LiDAR ground (under {WOODS_MIN}): the ground taken {WOOD_DEPTH} m under the surface model in every mapped wood, tapered over {} m either side of its edge, its canopy that tall",
            inside.len(),
            WOOD_EDGE as f64 * cell
        ));
        format!("{WOOD_DEPTH:.1} m, about what the Nurburgring's LiDAR ground measured under its woods (APE-418; none of the mapped woods here meets the track's LiDAR)")
    };
    notes.push(format!("  The depth here: {how}."));
    if let Some(c) = crowns {
        report.push(format!(
            "woods' crowns: the radar sees through them (it stands {depth:.1} m over the ground where the track's LiDAR surface stands a median {c:.1} m over it, in {} cells of mapped wood): their canopy taken {c:.1} m over the ground",
            inside.len()
        ));
        notes.push(format!("  The woods' crowns {c:.1} m over the ground, the median the track's LiDAR measured in them: the surface model sees through them."));
    }
    if measured_open {
        notes.push(format!("  All of it moved {:+.2} m onto the track's datum (the median against its LiDAR ground over open land).", -offset));
    }
    (ground, top)
}

const DRY: u8 = 0;
const LAKE: u8 = 1;
const SEA: u8 = 2;

pub(crate) fn components(mask: &[bool], cols: usize, rows: usize) -> (Vec<u32>, Vec<(usize, bool)>) {
    let mut label = vec![u32::MAX; mask.len()];
    let mut runs = Vec::new();
    let mut stack = Vec::new();
    for start in 0..mask.len() {
        if !mask[start] || label[start] != u32::MAX {
            continue;
        }
        let id = runs.len() as u32;
        let (mut size, mut edge) = (0usize, false);
        label[start] = id;
        stack.push(start);
        while let Some(k) = stack.pop() {
            size += 1;
            let (c, r) = (k % cols, k / cols);
            edge |= c == 0 || r == 0 || c + 1 == cols || r + 1 == rows;
            for (ok, j) in [(c > 0, k.wrapping_sub(1)), (c + 1 < cols, k + 1), (r > 0, k.wrapping_sub(cols)), (r + 1 < rows, k + cols)] {
                if ok && mask[j] && label[j] == u32::MAX {
                    label[j] = id;
                    stack.push(j);
                }
            }
        }
        runs.push((size, edge));
    }
    (label, runs)
}

fn find_water(i: &Inputs, report: &mut Vec<String>) -> (Vec<u8>, Raster) {
    let (cols, rows) = (i.dtm.cols, i.dtm.rows);
    let n = cols * rows;
    let area = i.dtm.pixel.0 * i.dtm.pixel.1;
    let gap: Vec<bool> = (0..n)
        .map(|k| {
            let (c, r) = ((k % cols) as isize, (k / cols) as isize);
            i.dtm.at(c, r).is_none() && i.dsm.at(c, r).is_none()
        })
        .collect();
    let (gl, gaps) = components(&gap, cols, rows);
    let kind = |g: usize| {
        let (size, edge) = gaps[g];
        let a = size as f64 * area;
        if i.sea.is_some() && edge && a >= SEA_MIN {
            SEA
        } else if a >= LAKE_MIN {
            LAKE
        } else {
            DRY
        }
    };
    let kinds: Vec<u8> = (0..gaps.len()).map(kind).collect();
    let mut water: Vec<u8> = (0..n).map(|k| if gap[k] { kinds[gl[k] as usize] } else { DRY }).collect();
    let dry: Vec<bool> = gap.iter().map(|g| !g).collect();
    let (ll, lands) = components(&dry, cols, rows);
    let mut ashore = vec![false; lands.len()];
    for k in (0..n).filter(|&k| dry[k]) {
        let (c, r) = (k % cols, k / cols);
        for (ok, j) in [(c > 0, k.wrapping_sub(1)), (c + 1 < cols, k + 1), (r > 0, k.wrapping_sub(cols)), (r + 1 < rows, k + cols)] {
            if ok && !dry[j] && water[j] != SEA {
                ashore[ll[k] as usize] = true;
            }
        }
    }
    let mut islands = 0usize;
    if i.sea.is_some() {
        for k in 0..n {
            let id = if dry[k] { ll[k] as usize } else { continue };
            let (size, edge) = lands[id];
            if !edge && !ashore[id] && size as f64 * area < ISLAND_MAX {
                water[k] = SEA;
                islands += 1;
            }
        }
    }
    let mut filled = i.dtm.clone();
    let holes = filled.fill_holes();
    if let Some(z) = i.sea {
        for (d, _) in filled.data.iter_mut().zip(&water).filter(|(_, w)| **w == SEA) {
            *d = z as f32;
        }
    }
    let count = |w: u8| water.iter().filter(|&&x| x == w).count();
    let lakes = kinds.iter().filter(|&&k| k == LAKE).count();
    let (sea, lake) = (count(SEA), count(LAKE));
    let wet_gaps = (0..n).filter(|&k| gap[k] && water[k] != DRY).count();
    report.push(format!(
        "water (neither ground nor surface in the grids): the sea {:.1} % of the box{} ({islands} cells of islands in it), {lakes} lakes {:.2} %; the ground's other gaps filled from round about, {:.1} % of the box",
        100.0 * sea as f64 / n as f64,
        i.sea.map_or(String::new(), |z| format!(" at {z:.2} m")),
        100.0 * lake as f64 / n as f64,
        100.0 * holes.saturating_sub(wet_gaps) as f64 / n as f64
    ));
    (water, filled)
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Unmapped {
    pub arable: f64,
    pub field: f64,
    #[serde(default)]
    pub scrub: f64,
}

impl Default for Unmapped {
    fn default() -> Self {
        Self { arable: 0.5, field: 300.0, scrub: 0.0 }
    }
}

const FIELD_WALL: f64 = 1.0;
const ROUGH: f64 = 0.25;
const ROUGH_SHARE: f64 = 0.1;
const SMALL_FIELD: usize = 50;
const PADDOCK: usize = 300;
const VILLAGE_REACH: usize = 6;
const FIELD_SPLIT: f64 = 2.5;

fn infer_unmapped(i: &Inputs, cells: &mut [u8], chm: &[f64], g: (f64, f64, f64, usize, usize), report: &mut Vec<String>) -> Vec<bool> {
    let (west, north, cell, cols, rows) = g;
    let unmapped = &i.unmapped;
    let n_cells = cols * rows;
    let mut wall = vec![false; n_cells];
    let mut mark = |e: f64, n: f64| {
        let (c, r) = (((e - west) / cell).floor(), ((north - n) / cell).floor());
        if c >= 0.0 && r >= 0.0 && (c as usize) < cols && (r as usize) < rows {
            wall[r as usize * cols + c as usize] = true;
        }
    };
    let lines = i
        .ways
        .iter()
        .filter(|w| w.tag("barrier") == Some("hedge") || w.tag("natural") == Some("tree_row"))
        .chain(i.built.iter().filter(|w| road_width(|k| w.tag(k).map(str::to_string)).is_some()));
    for w in lines {
        let g: Vec<(f64, f64)> = w.points.iter().map(i.to_grid).collect();
        for s in g.windows(2) {
            let n = ((s[1].0 - s[0].0).hypot(s[1].1 - s[0].1) / (0.25 * cell)).ceil().max(1.0) as usize;
            for k in 0..=n {
                let t = k as f64 / n as f64;
                mark(s[0].0 + (s[1].0 - s[0].0) * t, s[0].1 + (s[1].1 - s[0].1) * t);
            }
        }
    }
    for (w, &h) in wall.iter_mut().zip(chm) {
        *w |= h > FIELD_WALL;
    }
    let open = |k: usize, wall: &[bool], cells: &[u8]| !wall[k] && LandUse::from_code(cells[k]) == LandUse::Unmapped;
    let mut village = vec![false; n_cells];
    for r in 0..rows {
        for c in 0..cols {
            if LandUse::from_code(cells[r * cols + c]) == LandUse::Built {
                for y in r.saturating_sub(VILLAGE_REACH)..=(r + VILLAGE_REACH).min(rows - 1) {
                    for x in c.saturating_sub(VILLAGE_REACH)..=(c + VILLAGE_REACH).min(cols - 1) {
                        village[y * cols + x] = true;
                    }
                }
            }
        }
    }
    let span = unmapped.field;
    let seed_of = |e: f64, n: f64| -> u64 {
        let (gx, gy) = ((e / span).floor() as i64, (n / span).floor() as i64);
        let mut best = (f64::INFINITY, 0u64);
        for dy in -1..=1 {
            for dx in -1..=1 {
                let (x, y) = (gx + dx, gy + dy);
                let h = (x as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (y as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F);
                let h = h ^ (h >> 29);
                let (jx, jy) = (((h & 0xFFFF) as f64 / 65535.0 - 0.5) * 0.8, (((h >> 16) & 0xFFFF) as f64 / 65535.0 - 0.5) * 0.8);
                let (sx, sy) = ((x as f64 + 0.5 + jx) * span, (y as f64 + 0.5 + jy) * span);
                let d = (sx - e).hypot(sy - n);
                if d < best.0 {
                    best = (d, h);
                }
            }
        }
        best.1
    };
    let flood = |key: &dyn Fn(usize) -> u64, label: &mut [u32], fields: &mut Vec<(usize, usize, bool, u64)>| {
        let mut stack = Vec::new();
        for start in 0..n_cells {
            if label[start] != u32::MAX || !open(start, &wall, cells) {
                continue;
            }
            let id = fields.len() as u32;
            let mut f = (0usize, 0usize, false, key(start));
            label[start] = id;
            stack.push(start);
            while let Some(k) = stack.pop() {
                f.0 += 1;
                f.1 += usize::from(chm[k] > ROUGH);
                f.2 |= village[k];
                let (c, r) = (k % cols, k / cols);
                for (ok, j) in [(c > 0, k.wrapping_sub(1)), (c + 1 < cols, k + 1), (r > 0, k.wrapping_sub(cols)), (r + 1 < rows, k + cols)] {
                    if ok && label[j] == u32::MAX && key(j) == f.3 && open(j, &wall, cells) {
                        label[j] = id;
                        stack.push(j);
                    }
                }
            }
            fields.push(f);
        }
    };
    let (mut bounded, mut runs) = (vec![u32::MAX; n_cells], Vec::new());
    flood(&|_| 0, &mut bounded, &mut runs);
    let big = (FIELD_SPLIT * (span / cell).powi(2)) as usize;
    let key = |k: usize| {
        let b = bounded[k];
        if b != u32::MAX && runs[b as usize].0 > big {
            seed_of(west + ((k % cols) as f64 + 0.5) * cell, north - ((k / cols) as f64 + 0.5) * cell)
        } else {
            u64::from(b).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0x5EED
        }
    };
    let keys: Vec<u64> = (0..n_cells).map(key).collect();
    let (mut label, mut fields) = (vec![u32::MAX; n_cells], Vec::new());
    flood(&|k| keys[k], &mut label, &mut fields);
    let split = runs.iter().filter(|r| r.0 > big).count();
    let (mut small, mut paddock, mut rough) = (0usize, 0usize, 0usize);
    let sure: Vec<bool> = fields
        .iter()
        .map(|&(n, r, v, _)| {
            let (s, p, ro) = (n < SMALL_FIELD, v && n < PADDOCK, r as f64 > ROUGH_SHARE * n as f64);
            small += usize::from(s) * n;
            paddock += usize::from(p && !s) * n;
            rough += usize::from(ro && !p && !s) * n;
            s || p || ro
        })
        .collect();
    let total: usize = fields.iter().map(|f| f.0).sum();
    let free = total - small - paddock - rough;
    let p = (unmapped.arable * total as f64 / free.max(1) as f64).clamp(0.0, 1.0);
    let rough_scrub = if unmapped.scrub > 0.0 { rough } else { 0 };
    let q = ((unmapped.scrub * total as f64 - rough_scrub as f64) / free.max(1) as f64).clamp(0.0, 1.0 - p);
    let uses: Vec<u8> = fields
        .iter()
        .zip(&sure)
        .enumerate()
        .map(|(k, (f, &grass))| {
            let h = f.3.wrapping_add(k as u64).wrapping_mul(0xD6E8_FEB8_6659_FD93);
            let h = h ^ (h >> 32);
            let draw = (h & 0xFFFF_FFFF) as f64 / 4_294_967_296.0;
            let rough_field = f.1 as f64 > ROUGH_SHARE * f.0 as f64 && !(f.2 && f.0 < PADDOCK);
            let land = if unmapped.scrub > 0.0 && (rough_field || (!grass && draw >= p && draw < p + q)) {
                LandUse::Scrub
            } else if !grass && draw < p {
                LandUse::Arable
            } else {
                LandUse::Pasture
            };
            land as u8 | (((h >> 40) & 0x0F) as u8) << 4
        })
        .collect();
    let mut inferred = vec![false; n_cells];
    let (mut arable, mut scrub) = (0usize, 0usize);
    for k in 0..n_cells {
        if label[k] != u32::MAX {
            cells[k] = uses[label[k] as usize];
            inferred[k] = true;
            arable += usize::from(LandUse::from_code(cells[k]) == LandUse::Arable);
            scrub += usize::from(LandUse::from_code(cells[k]) == LandUse::Scrub);
        }
    }
    let unmapped_cells = cells.iter().zip(&inferred).filter(|&(&c, &f)| f || LandUse::from_code(c) == LandUse::Unmapped).count();
    let pc = |n: usize| 100.0 * n as f64 / unmapped_cells.max(1) as f64;
    report.push(format!(
        "unmapped land: {:.0} % of the box; {} fields of it, {} runs bigger than {FIELD_SPLIT} fields split into fields about {:.0} m across: {:.0} % arable, {:.0} % grass ({:.0} small, {:.0} by a village, {:.0} rough in the LiDAR, the rest by the region's {:.0} % crops), {:.0} % their bounds (hedges, roads: grass)",
        100.0 * unmapped_cells as f64 / n_cells as f64,
        fields.len(),
        split,
        span,
        pc(arable),
        pc(total - arable - scrub),
        pc(small),
        pc(paddock),
        pc(rough),
        100.0 * unmapped.arable,
        pc(unmapped_cells - total)
    ));
    if unmapped.scrub > 0.0 {
        report.push(format!(
            "  scrub: {:.0} % of the unmapped land (the region's {:.0} %: the rough fields first, then fields drawn after the crops), not grass",
            pc(scrub),
            100.0 * unmapped.scrub
        ));
    }
    inferred
}

pub const MAJOR_ROADS: [&str; 4] = ["motorway", "trunk", "primary", "secondary"];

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

fn ring_area2(p: &[[f64; 2]]) -> f64 {
    let o = p[0];
    (0..p.len())
        .map(|k| {
            let (a, b) = (p[k], p[(k + 1) % p.len()]);
            (a[0] - o[0]) * (b[1] - o[1]) - (b[0] - o[0]) * (a[1] - o[1])
        })
        .sum()
}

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

fn villages(i: &Inputs, origin: [f64; 2], chm: &dyn Fn(isize, isize) -> Option<f64>, cells: (f64, f64, f64), report: &mut Vec<String>) -> (Vec<FarBuilding>, Vec<Road>) {
    let (west, north, cell) = cells;
    let in_box = |p: [f64; 2]| p[0] > i.grid[0] && p[0] < i.grid[2] && p[1] > i.grid[1] && p[1] < i.grid[3];
    let to_grid = |p: &(f64, f64)| {
        let g = (i.to_grid)(p);
        [g.0, g.1]
    };
    let mut buildings = Vec::new();
    let (mut sheds, mut slivers, mut measured, mut floor) = (0usize, 0usize, 0usize, 0.0);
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
        if half[1] * (area / (4.0 * half[0] * half[1])).sqrt().clamp(0.6, 1.0) < SLIVER_HALF {
            slivers += 1;
            continue;
        }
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
        "buildings: {} mapped over {BUILDING_MIN} m^2 ({sheds} smaller and {slivers} slivers a metre wide or less left out), {:.0} % of the box built on, {:.0} % with a roof height from the LiDAR, {mean:.1} m tall on average",
        buildings.len(),
        100.0 * floor / ((i.grid[2] - i.grid[0]) * (i.grid[3] - i.grid[1])),
        100.0 * measured as f64 / buildings.len().max(1) as f64
    ));

    let mut roads = Vec::new();
    let mut length = [0.0; MAJOR_ROADS.len()];
    let (mut bridges, mut span, mut over) = (0usize, 0.0, 0.0f64);
    for w in i.built {
        let Some(width) = road_width(|k| w.tag(k).map(str::to_string)) else { continue };
        let class = MAJOR_ROADS.iter().position(|c| w.tag("highway").is_some_and(|h| h.starts_with(c))).unwrap_or(0);
        let bridge = w.tag("bridge").is_some_and(|b| b != "no");
        let g: Vec<[f64; 2]> = w.points.iter().map(to_grid).collect();
        for run in g.split(|p| !in_box(*p)).filter(|r| r.len() >= 2) {
            let line: Vec<[f64; 2]> = run.iter().map(|p| [p[0] - origin[0], p[1] - origin[1]]).collect();
            let len = line.windows(2).map(|s| (s[1][0] - s[0][0]).hypot(s[1][1] - s[0][1])).sum::<f64>();
            length[class] += len;
            let round = |q: [f64; 2]| [(q[0] * 10.0).round() / 10.0, (q[1] * 10.0).round() / 10.0];
            if bridge {
                let line: Vec<[f64; 2]> = densify(&line, BRIDGE_STEP).into_iter().map(round).collect();
                let (deck, clearance) = deck(i, origin, &line);
                bridges += 1;
                span += len;
                over = over.max(clearance);
                roads.push(Road { width: (width * 10.0).round() / 10.0, line, deck });
            } else {
                let line: Vec<[f64; 2]> = simplify(&line, ROAD_TOLERANCE).into_iter().map(round).collect();
                roads.push(Road { width: (width * 10.0).round() / 10.0, line, deck: Vec::new() });
            }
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
    report.push(format!("bridges: {bridges}, {span:.0} m in all, their decks from the LiDAR surface, up to {over:.1} m over the ground under them"));
    (buildings, roads)
}

const BRIDGE_STEP: f64 = 10.0;
const DECK_RANGE: (f64, f64) = (-0.5, 3.0);
const DECK_CAMBER: f64 = 0.05;

fn densify(line: &[[f64; 2]], step: f64) -> Vec<[f64; 2]> {
    let mut out = vec![line[0]];
    for s in line.windows(2) {
        let n = ((s[1][0] - s[0][0]).hypot(s[1][1] - s[0][1]) / step).ceil().max(1.0) as usize;
        out.extend((1..=n).map(|k| {
            let t = k as f64 / n as f64;
            [s[0][0] + (s[1][0] - s[0][0]) * t, s[0][1] + (s[1][1] - s[0][1]) * t]
        }));
    }
    out
}

fn deck(i: &Inputs, origin: [f64; 2], line: &[[f64; 2]]) -> (Vec<f64>, f64) {
    let at = |r: &Raster, p: [f64; 2]| r.sample(p[0] + origin[0], p[1] + origin[1]);
    let ground: Vec<f64> = line.iter().map(|&p| at(i.dtm, p).unwrap_or(0.0)).collect();
    let surface: Vec<f64> = line.iter().zip(&ground).map(|(&p, &g)| at(i.dsm, p).unwrap_or(g)).collect();
    let along: Vec<f64> = std::iter::once(0.0)
        .chain(line.windows(2).scan(0.0, |s, w| {
            *s += (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
            Some(*s)
        }))
        .collect();
    let (n, len) = (line.len(), along[line.len() - 1].max(1e-9));
    let (z0, z1) = (ground[0], ground[n - 1]);
    let mut over: f64 = 0.0;
    let deck = (0..n)
        .map(|k| {
            let straight = z0 + (z1 - z0) * along[k] / len;
            if k == 0 || k + 1 == n {
                return (straight * 100.0).round() / 100.0;
            }
            let mut three = [surface[k - 1], surface[k], surface[k + 1]];
            three.sort_by(f64::total_cmp);
            let rise = DECK_RANGE.1.min(DECK_CAMBER * along[k].min(len - along[k]) + 0.2);
            let z = three[1].clamp(straight + DECK_RANGE.0, straight + rise);
            over = over.max(z - ground[k]);
            (z * 100.0).round() / 100.0
        })
        .collect();
    (deck, over)
}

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
    if b.woods_only {
        let _ = writeln!(t, "# The canopy is the mapped woods' alone (APE-418): the ground and the surface are one surface model.");
        let _ = writeln!(t, "woods_only = true");
    }
    if let Some(z) = b.sea {
        let _ = writeln!(t, "# The sea's level [m above the datum] (APE-355): its samples are water at it.");
        let _ = writeln!(t, "sea = {z:.2}");
    }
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
    let _ = writeln!(t, "\n# The major roads (APE-154): carriageway width [m], line [x, y] [m] from the origin;");
    let _ = writeln!(t, "# a bridge's deck (APE-160) at each point [m above OD].");
    let _ = writeln!(t, "roads = [");
    for r in &b.roads {
        let line = r.line.iter().map(|p| format!("[{:.1}, {:.1}]", p[0], p[1])).collect::<Vec<_>>().join(", ");
        if r.deck.is_empty() {
            let _ = writeln!(t, "    {{ width = {:.1}, line = [{line}] }},", r.width);
        } else {
            let _ = writeln!(t, "    {{ width = {:.1}, line = [{line}], deck = [{}] }},", r.width, r.deck.iter().map(|z| format!("{z:.2}")).collect::<Vec<_>>().join(", "));
        }
    }
    let _ = writeln!(t, "]");
    t
}

pub fn bytes(b: &Built) -> Vec<u8> {
    let mut out = encode(&b.ground, &b.canopy, &b.land, SCALE, CANOPY_SCALE);
    out.extend(encode_buildings(&b.buildings));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fills_areas_even_odd() {
        let ring = |a: f64, b: f64| vec![[(a, a), (b, a)], [(b, a), (b, b)], [(b, b), (a, b)], [(a, b), (a, a)]];
        let mut edges = ring(0.0, 100.0);
        edges.extend(ring(40.0, 60.0));
        let area = Area { edges, code: LandUse::Wood as u8, size: 1e4 };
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
        assert_eq!(classify(tags("natural", "water")), Some(LandUse::Water));
        assert_eq!(classify(tags("natural", "beach")), Some(LandUse::Sand));
        assert_eq!(classify(tags("natural", "sand")), Some(LandUse::Sand));
        assert_eq!(classify(tags("natural", "heath")), Some(LandUse::Dune));
        assert_eq!(classify(tags("natural", "grassland")), Some(LandUse::Dune));
        assert_eq!(classify(tags("natural", "scrub")), Some(LandUse::Scrub));
        assert_eq!(classify(tags("natural", "wetland")), Some(LandUse::Pasture));
        assert_eq!(classify(tags("natural", "coastline")), None);
    }

    #[test]
    fn finds_the_sea_and_the_lakes() {
        let (cols, rows) = (200, 150);
        let ground = |x: f64| 0.5 + 0.02 * (x - 800.0);
        let sea = |c: usize| c < 80;
        let boat = |c: usize, r: usize| (c, r) == (40, 75);
        let pond = |c: usize, r: usize| (120..125).contains(&c) && (50..55).contains(&r);
        let house = |c: usize, r: usize| (160..162).contains(&c) && (100..102).contains(&r);
        let speck = |c: usize, r: usize| (c, r) == (100, 10);
        let mut dtm = raster(cols, rows, |x, _| ground(x));
        let mut dsm = raster(cols, rows, |x, _| ground(x));
        let nodata = -9999.0f32;
        for r in 0..rows {
            for c in 0..cols {
                let k = r * cols + c;
                if (sea(c) && !boat(c, r)) || pond(c, r) || speck(c, r) {
                    dtm.data[k] = nodata;
                    dsm.data[k] = nodata;
                } else if house(c, r) {
                    dtm.data[k] = nodata;
                    dsm.data[k] += 8.0;
                }
            }
        }
        dtm.nodata = Some(nodata);
        dsm.nodata = Some(nodata);
        let to_grid = |p: &(f64, f64)| (p.1, p.0);
        let i = Inputs { sea: Some(-0.5), ..inputs(&dtm, &dsm, &to_grid, Unmapped::default()) };
        let mut report = Vec::new();
        let (water, filled) = find_water(&i, &mut report);
        let at = |c: usize, r: usize| water[r * cols + c];
        assert_eq!((at(0, 0), at(79, 149), at(40, 75)), (SEA, SEA, SEA), "the sea and the boat in it: {report:?}");
        assert_eq!((at(122, 52), at(100, 10), at(160, 100), at(80, 75)), (LAKE, DRY, DRY, DRY), "{report:?}");
        assert_eq!((filled.at(5, 5), filled.at(40, 75)), (Some(-0.5), Some(-0.5)));
        let bed = filled.at(122, 52).unwrap();
        assert!(bed > ground(1195.0) - 0.1 && bed < ground(1255.0) + 0.1, "{bed}");
        assert!(filled.at(160, 100).is_some_and(|z| (z - ground(1605.0)).abs() < 0.3), "{:?}", filled.at(160, 100));
        assert!(report[0].starts_with("water (") && report[0].contains("1 lakes") && report[0].contains("(1 cells of islands"), "{report:?}");
        let (water, _) = find_water(&inputs(&dtm, &dsm, &to_grid, Unmapped::default()), &mut Vec::new());
        assert_eq!((water[0], water[75 * cols + 40]), (LAKE, DRY));

        let b = build(&i).unwrap();
        let sample = |i: usize, j: usize| (b.ground[j * b.cols + i], LandUse::from_code(b.land[j * b.cols + i]));
        assert_eq!(b.sea, Some(-0.5));
        assert_eq!(sample(20, 30), (-0.5, LandUse::Water));
        assert_eq!(sample(39, 30), (-0.5, LandUse::Water));
        let (z, land) = sample(42, 30);
        assert!(land == LandUse::Sand && (z - ground(850.0)).abs() < 0.01, "{z} {land:?}");
        assert!(!matches!(sample(70, 30).1, LandUse::Sand | LandUse::Water), "{:?}", sample(70, 30));
        assert!(b.report.iter().any(|l| l.starts_with("shore: 0.15 km^2")), "{:?}", b.report);
        assert!(file_text(&b, &[], "x.far").contains("\nsea = -0.50\n"));
    }

    #[test]
    fn fits_rectangles_to_footprints() {
        let (a, c) = (0.5f64, [557_000.0, 164_000.0]);
        let (u, v) = ([a.cos(), a.sin()], [-a.sin(), a.cos()]);
        let at = |s: f64, t: f64| [c[0] + s * u[0] + t * v[0], c[1] + s * u[1] + t * v[1]];
        let ring = [at(-6.0, 4.0), at(6.0, 4.0), at(6.0, -4.0), at(0.0, -4.0), at(-6.0, -4.0)];
        let (centre, half, angle) = min_rect(&ring);
        assert!((centre[0] - c[0]).abs() < 1e-6 && (centre[1] - c[1]).abs() < 1e-6, "{centre:?}");
        assert!((half[0] - 6.0).abs() < 1e-6 && (half[1] - 4.0).abs() < 1e-6, "{half:?}");
        assert!((angle - a).abs() < 1e-9, "{angle}");
        assert!((0.5 * ring_area2(&ring).abs() - 96.0).abs() < 1e-6);
        let (_, half, angle) = min_rect(&[at(-2.0, -9.0), at(2.0, -9.0), at(2.0, 9.0), at(-2.0, 9.0)]);
        assert!((half[0] - 9.0).abs() < 1e-6 && (angle - (a + std::f64::consts::FRAC_PI_2)).abs() < 1e-9, "{half:?} {angle}");
        let l = [[0.0, 0.0], [10.0, 0.0], [10.0, 5.0], [5.0, 5.0], [5.0, 10.0], [0.0, 10.0]];
        let (centre, half, _) = min_rect(&l);
        assert!((centre[0] - 5.0).abs() < 1e-9 && (centre[1] - 5.0).abs() < 1e-9 && (half[0] - 5.0).abs() < 1e-9);
        assert!(in_ring(&l, [2.0, 8.0]) && !in_ring(&l, [8.0, 8.0]));
    }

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

    fn raster(cols: usize, rows: usize, f: impl Fn(f64, f64) -> f64) -> Raster {
        let data = (0..rows).flat_map(|r| (0..cols).map(move |c| (c, r))).map(|(c, r)| f((c as f64 + 0.5) * 10.0, (rows - r) as f64 * 10.0 - 5.0) as f32).collect();
        Raster { cols, rows, origin: (0.0, rows as f64 * 10.0), pixel: (10.0, 10.0), data, nodata: None, epsg: Some(27700) }
    }

    fn inputs<'a>(dtm: &'a Raster, dsm: &'a Raster, to_grid: ToGrid<'a>, unmapped: Unmapped) -> Inputs<'a> {
        Inputs { dtm, dsm, ways: &[], relations: &[], built: &[], grid: [0.0, 0.0, 10.0 * dtm.cols as f64, 10.0 * dtm.rows as f64], to_grid, outline: &[], unmapped, sea: None, surface: None }
    }

    #[test]
    fn bridges_take_their_deck_from_the_surface() {
        let valley = |x: f64| if (60.0..140.0).contains(&x) { 40.0 } else { 50.0 };
        let dtm = raster(20, 10, |x, _| valley(x));
        let dsm = raster(20, 10, |_, _| 50.0);
        let to_grid = |p: &(f64, f64)| (p.1, p.0);
        let i = inputs(&dtm, &dsm, &to_grid, Unmapped::default());
        let line = densify(&[[45.0, 50.0], [155.0, 50.0]], BRIDGE_STEP);
        assert!(line.len() >= 12 && line.windows(2).all(|w| (w[1][0] - w[0][0]) <= BRIDGE_STEP + 1e-9));
        let (deck, over) = deck(&i, [0.0, 0.0], &line);
        assert!(deck.iter().all(|&z| (z - 50.0).abs() < 1e-6), "{deck:?}");
        assert!((over - 10.0).abs() < 1e-6, "{over}");
        let (deck, _) = deck_of_missed(&dtm, &line);
        assert!(deck.iter().all(|&z| (49.5 - 1e-6..=50.0).contains(&z)), "{deck:?}");
    }

    #[test]
    fn slivers_mapped_as_buildings_are_left_out() {
        let dtm = raster(100, 100, |_, _| 10.0);
        let to_grid = |p: &(f64, f64)| (p.1, p.0);
        let rect = |id: u64, e: f64, n: f64, w: f64, h: f64| crate::osm::Way {
            id,
            nodes: vec![1, 2, 3, 4, 1],
            points: vec![(n, e), (n, e + w), (n + h, e + w), (n + h, e), (n, e)],
            tags: vec![("building".into(), "yes".into())],
        };
        let built = [rect(1, 300.0, 300.0, 10.0, 8.0), rect(2, 500.0, 500.0, 17.0, 1.0), rect(3, 600.0, 600.0, 30.0, 0.9)];
        let i = Inputs { built: &built, ..inputs(&dtm, &dtm, &to_grid, Unmapped::default()) };
        let mut report = Vec::new();
        let (buildings, _) = villages(&i, [0.0, 0.0], &|_, _| None, (0.0, 1000.0, 10.0), &mut report);
        assert_eq!(buildings.len(), 1, "{buildings:?}");
        assert!(buildings[0].half[1] > 3.0);
        assert!(report.iter().any(|l| l.contains("2 slivers")), "{report:?}");
    }

    #[test]
    fn woods_come_from_the_land_use_on_a_surface_model() {
        let (cols, rows) = (100, 100);
        let in_wood = |c: usize, r: usize| (30..70).contains(&c) && (30..70).contains(&r);
        let plane = |x: f64, _: f64| 50.0 + 0.05 * x;
        let near = raster(60, rows, |x, y| plane(x, y) - if (250.0..260.0).contains(&x) { 2.0 } else { 0.0 });
        let mut surface = raster(cols, rows, |x, y| plane(x, y) + 0.5);
        let mut cells = vec![LandUse::Arable as u8; cols * rows];
        for r in 0..rows {
            for c in 0..cols {
                if in_wood(c, r) {
                    surface.data[r * cols + c] += 18.0;
                    cells[r * cols + c] = LandUse::Wood as u8;
                }
            }
        }
        let (mut report, mut notes) = (Vec::new(), Vec::new());
        let near_top = raster(60, rows, |x, y| plane(x, y) + if (300.0..700.0).contains(&x) && (300.0..700.0).contains(&(1000.0 - y)) { 24.0 } else { 0.0 });
        let (ground, top) = woods_from_land_use(&surface, SurfaceModel { near: Some(&near), near_surface: Some(&near_top) }, &cells, &mut report, &mut notes);
        let at = |r: &Raster, c: usize, rr: usize| r.at(c as isize, rr as isize).unwrap();
        let flat = |c: usize| plane((c as f64 + 0.5) * 10.0, 0.0);
        for (c, r) in [(5, 5), (50, 50), (95, 40), (35, 35), (15, 50)] {
            assert!((at(&ground, c, r) - flat(c)).abs() < 1e-3, "({c}, {r}): {} against {}", at(&ground, c, r), flat(c));
        }
        assert!((at(&ground, 25, 50) - (flat(25) - 2.0)).abs() < 1e-3, "{}", at(&ground, 25, 50));
        assert!((at(&top, 50, 50) - at(&ground, 50, 50) - 18.0).abs() < 1e-3);
        assert_eq!(at(&top, 27, 50), at(&ground, 27, 50));
        let edge = at(&surface, 69, 50) - 0.5 - at(&ground, 69, 50);
        assert!(edge > 5.0 && edge < 15.0, "{edge}");
        assert!(at(&ground, 70, 50) < flat(70) - 1.0);
        assert!(report.iter().any(|l| l.contains("median +0.50 m")) && report.iter().any(|l| l.contains("a median 18.0 m over it")), "{report:?}");
        assert!(notes.iter().any(|l| l.contains("-0.50 m onto the track's datum")), "{notes:?}");
        assert!(!report.iter().any(|l| l.contains("sees through")), "{report:?}");
        let (ground, _) = woods_from_land_use(&surface, SurfaceModel { near: None, near_surface: None }, &cells, &mut Vec::new(), &mut notes);
        assert!((at(&ground, 50, 50) - (at(&surface, 50, 50) - WOOD_DEPTH)).abs() < 1e-3);
        assert_eq!(at(&ground, 5, 5), at(&surface, 5, 5));

        let mut thin = raster(cols, rows, |x, y| plane(x, y) + 0.5);
        for r in 0..rows {
            for c in 0..cols {
                if in_wood(c, r) {
                    thin.data[r * cols + c] += 1.0;
                }
            }
        }
        let pines = raster(60, rows, |x, y| plane(x, y) + if (300.0..700.0).contains(&x) && (300.0..700.0).contains(&(1000.0 - y)) { 9.0 } else { 0.0 });
        let mut report = Vec::new();
        let (ground, top) = woods_from_land_use(&thin, SurfaceModel { near: Some(&near), near_surface: Some(&pines) }, &cells, &mut report, &mut notes);
        assert!((at(&ground, 50, 50) - (flat(50) - 0.0)).abs() < 1e-3, "{}", at(&ground, 50, 50));
        assert!((at(&top, 50, 50) - at(&ground, 50, 50) - 9.0).abs() < 1e-3, "{}", at(&top, 50, 50) - at(&ground, 50, 50));
        assert_eq!(at(&top, 27, 50), at(&ground, 27, 50));
        assert!(report.iter().any(|l| l.contains("sees through") && l.contains("a median 9.0 m")), "{report:?}");
    }

    fn deck_of_missed(dtm: &Raster, line: &[[f64; 2]]) -> (Vec<f64>, f64) {
        let to_grid = |p: &(f64, f64)| (p.1, p.0);
        deck(&inputs(dtm, dtm, &to_grid, Unmapped::default()), [0.0, 0.0], line)
    }

    #[test]
    fn unmapped_land_becomes_fields() {
        let (cols, rows) = (300, 300);
        let dtm = raster(cols, rows, |_, _| 20.0);
        let dsm = raster(cols, rows, |x, _| if (1500.0..1510.0).contains(&x) { 22.0 } else { 20.0 });
        let to_grid = |p: &(f64, f64)| (p.1, p.0);
        let i = inputs(&dtm, &dsm, &to_grid, Unmapped { arable: 0.8, field: 300.0, scrub: 0.0 });
        let chm: Vec<f64> = (0..cols * rows).map(|k| f64::from(dsm.data[k] - dtm.data[k])).collect();
        let mut cells = vec![0u8; cols * rows];
        let mut chm = chm;
        for r in 0..10 {
            for c in 0..10 {
                cells[r * cols + c] = LandUse::Built as u8;
            }
            chm[r * cols + 15] = 2.0;
        }
        for c in 10..=15 {
            chm[10 * cols + c] = 2.0;
        }
        let mut report = Vec::new();
        let inferred = infer_unmapped(&i, &mut cells, &chm, (0.0, 3000.0, 10.0, cols, rows), &mut report);
        let at = |c: usize, r: usize| LandUse::from_code(cells[r * cols + c]);
        assert_eq!(at(150, 100), LandUse::Unmapped, "the hedge");
        assert!(!inferred[100 * cols + 150]);
        assert_eq!(at(12, 5), LandUse::Pasture, "the paddock");
        assert_eq!(at(5, 5), LandUse::Built);
        let (arable, fields) = cells.iter().zip(&inferred).filter(|(_, f)| **f).fold((0, 0), |(a, n), (&c, _)| (a + usize::from(LandUse::from_code(c) == LandUse::Arable), n + 1));
        let share = arable as f64 / fields as f64;
        assert!((0.6..0.95).contains(&share), "{share:.2} arable: {report:?}");
        let tones: std::collections::HashSet<u8> = cells.iter().map(|c| c >> 4).collect();
        assert!(tones.len() > 8, "{} tones", tones.len());
        assert!(report[0].starts_with("unmapped land: 100 %"), "{report:?}");
    }

    #[test]
    fn unmapped_land_becomes_scrub_where_the_region_has_it() {
        let (cols, rows) = (300, 300);
        let dtm = raster(cols, rows, |_, _| 20.0);
        let to_grid = |p: &(f64, f64)| (p.1, p.0);
        let i = inputs(&dtm, &dtm, &to_grid, Unmapped { arable: 0.3, field: 150.0, scrub: 0.5 });
        let mut chm = vec![0.0; cols * rows];
        for r in 0..rows {
            for c in 0..30 {
                chm[r * cols + c] = 0.6;
            }
        }
        for r in 0..rows {
            chm[r * cols + 30] = 2.0;
        }
        let mut cells = vec![0u8; cols * rows];
        let mut report = Vec::new();
        infer_unmapped(&i, &mut cells, &chm, (0.0, 3000.0, 10.0, cols, rows), &mut report);
        let count = |u: LandUse| cells.iter().filter(|&&c| LandUse::from_code(c) == u).count() as f64 / (cols * rows) as f64;
        assert!(cells.chunks(cols).all(|row| row[..30].iter().all(|&c| LandUse::from_code(c) == LandUse::Scrub)), "the rough strip is scrub");
        assert!((0.4..0.6).contains(&count(LandUse::Scrub)), "{:.2} scrub: {report:?}", count(LandUse::Scrub));
        assert!((0.2..0.4).contains(&count(LandUse::Arable)), "{:.2} arable: {report:?}", count(LandUse::Arable));
        assert!(report.iter().any(|l| l.contains("scrub:")), "{report:?}");
    }
}
