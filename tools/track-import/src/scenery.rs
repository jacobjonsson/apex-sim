//! The scenery around an imported track (`<output>.scenery.toml`, read by
//! `apex_track::scenery`): what stands there, measured.
//!
//! - **Canopy height:** the LiDAR first-return surface (DSM: tree tops,
//!   roofs) minus the ground (DTM), every metre over the heightmap's
//!   extent.
//! - **Buildings:** the OpenStreetMap footprints (`building=*`), each as
//!   tall as the 80th percentile of the canopy height inside it (dropped if
//!   the LiDAR shows nothing there: gone or not yet built); grandstands
//!   (`building=grandstand`) are drawn as such. Unmapped buildings are
//!   found as smooth raised patches (roofs are planes, crowns are not):
//!   cells over 2.5 m whose surface is flat to within 0.25 m (second
//!   differences) over most of a 5 x 5 window, in patches of 40 m^2 or more
//!   that fill most of their smallest bounding rectangle, which becomes
//!   the building.
//! - **Trees:** local maxima of the smoothed canopy height above 3 m that
//!   are not on a roof, in a window that grows with the tree (2 m, plus
//!   0.15 m per metre of height up to 5 m: crowns of tall trees are
//!   wider); the crown's radius is where the canopy falls to half the
//!   top's height, averaged over eight directions, and at least 0.55 of
//!   the way to the nearest other tree (in a wood the crowns touch).
//! - **Barriers:** the mapped `barrier` ways checked against the surface
//!   model, and those it shows that are not mapped, solid or not (see
//!   `barriers`, APE-357). Hedges are left to the LiDAR (they come out as
//!   rows of small trees).
//!
//! Everything is in the track's frame (x east, y north from the start
//! line). The placed scenery (guard rails along the verges, pits, gantry,
//! ...) is added when the sim loads it.

use crate::geotiff::Raster;
use crate::osm::Way;
use apex_track::Track;
use crate::barriers::Status;
use apex_track::scenery::{BarrierKind, BuildingKind, convex_hull, min_area_rect, point_in_polygon, polygon_area};
use std::fmt::Write as _;

/// Canopy over this is a tree (or a roof) [m].
const TREE_MIN: f64 = 3.0;
/// Raised and smooth over this is a roof [m].
const ROOF_MIN: f64 = 2.5;
/// A cell is smooth when its second differences are under this [m].
const SMOOTH: f64 = 0.25;
/// Share of smooth cells in the 5 x 5 window for a roof.
const ROOF_SHARE: f64 = 0.75;
/// Smallest unmapped building [m^2] and how much of its rectangle it fills.
const BUILDING_MIN_AREA: usize = 40;
const BUILDING_FILL: f64 = 0.55;
/// Nothing within this of the heightmap's border (it fades to z = 0 there) [m].
const BORDER: f64 = 10.0;

/// (lat, lon) to grid easting and northing.
pub type ToGrid<'a> = &'a dyn Fn(&(f64, f64)) -> (f64, f64);

/// What the scenery is built from.
pub struct Inputs<'a> {
    pub dtm: &'a Raster,
    pub dsm: &'a Raster,
    pub features: &'a [Way],
    /// Grid easting and northing of the track frame's origin [m].
    pub origin: (f64, f64),
    /// The heightmap's extent in the track frame: [x0, y0, x1, y1].
    pub extent: [f64; 4],
    /// The built track (to keep things off it).
    pub track: &'a Track,
    /// (lat, lon) to grid.
    pub to_grid: ToGrid<'a>,
    /// The barriers, measured (`barriers::measure`).
    pub barriers: &'a crate::barriers::Measured,
}

/// A building found or mapped: kind, height above the ground [m],
/// footprint [x, y] (counter-clockwise).
#[derive(Debug, Clone)]
pub struct FoundBuilding {
    pub kind: BuildingKind,
    pub height: f64,
    pub footprint: Vec<[f64; 2]>,
    pub mapped: bool,
    /// A grandstand's seats are under a roof (else open: `seats`).
    pub roof: bool,
    /// Its colour from above in the photo (sRGB): an open stand's seats, a
    /// traced building's roof.
    pub colour: Option<[u8; 3]>,
    /// A comment for the scenery file: what it is, where from.
    pub note: Option<String>,
}

/// The result.
pub struct Built {
    pub trees: Vec<[f64; 4]>,
    pub buildings: Vec<FoundBuilding>,
    /// Kind, points, solid, and a note on where it comes from.
    pub barriers: Vec<(BarrierKind, Vec<[f64; 2]>, bool, String)>,
    pub report: Vec<String>,
    /// Overlay image (1 px per metre, north up) and its size.
    pub image: (usize, usize, Vec<u8>),
}

/// The canopy height grid: 1 m cells over the extent.
struct Grid {
    x0: f64,
    y0: f64,
    cols: usize,
    rows: usize,
    /// Surface and canopy height (surface minus ground); NaN without data.
    dsm: Vec<f64>,
    chm: Vec<f64>,
}

impl Grid {
    fn idx(&self, c: isize, r: isize) -> Option<usize> {
        (c >= 0 && r >= 0 && (c as usize) < self.cols && (r as usize) < self.rows).then(|| r as usize * self.cols + c as usize)
    }
    fn chm(&self, c: isize, r: isize) -> f64 {
        self.idx(c, r).map_or(f64::NAN, |i| self.chm[i])
    }
    fn dsm(&self, c: isize, r: isize) -> f64 {
        self.idx(c, r).map_or(f64::NAN, |i| self.dsm[i])
    }
    /// Cell centre in the track frame.
    fn xy(&self, c: usize, r: usize) -> [f64; 2] {
        [self.x0 + c as f64 + 0.5, self.y0 + r as f64 + 0.5]
    }
}

pub fn build(i: &Inputs) -> Built {
    let mut report = Vec::new();
    let [ex0, ey0, ex1, ey1] = i.extent;
    let (x0, y0) = ((ex0 + BORDER).floor(), (ey0 + BORDER).floor());
    let (cols, rows) = (((ex1 - BORDER) - x0).floor().max(0.0) as usize, ((ey1 - BORDER) - y0).floor().max(0.0) as usize);
    let mut g = Grid { x0, y0, cols, rows, dsm: vec![f64::NAN; cols * rows], chm: vec![f64::NAN; cols * rows] };
    let mut covered = 0usize;
    for r in 0..rows {
        for c in 0..cols {
            let [x, y] = g.xy(c, r);
            let (e, n) = (x + i.origin.0, y + i.origin.1);
            if let (Some(s), Some(t)) = (i.dsm.sample(e, n), i.dtm.sample(e, n)) {
                g.dsm[r * cols + c] = s;
                g.chm[r * cols + c] = (s - t).max(0.0);
                covered += 1;
            }
        }
    }
    report.push(format!("canopy: {cols} x {rows} m grid, {:.0} % covered by both surface and ground", 100.0 * covered as f64 / (cols * rows).max(1) as f64));

    // Mapped buildings.
    let to_local = |p: &(f64, f64)| {
        let (e, n) = (i.to_grid)(p);
        [e - i.origin.0, n - i.origin.1]
    };
    let mut mask = vec![false; cols * rows];
    let mut buildings = Vec::new();
    let mut dropped = 0;
    for w in i.features.iter().filter(|w| w.tag("building").is_some()) {
        if w.points.len() < 4 || w.points.first() != w.points.last() {
            continue;
        }
        let mut fp: Vec<[f64; 2]> = w.points[..w.points.len() - 1].iter().map(to_local).collect();
        if polygon_area(&fp) < 0.0 {
            fp.reverse();
        }
        if fp.iter().any(|p| p[0] < x0 || p[1] < y0 || p[0] > x0 + cols as f64 || p[1] > y0 + rows as f64) {
            continue;
        }
        let cells = cells_in(&g, &fp);
        let mut h: Vec<f64> = cells.iter().map(|&k| g.chm[k]).filter(|v| v.is_finite()).collect();
        for &k in &cells {
            mask[k] = true;
        }
        h.sort_by(f64::total_cmp);
        let height = match h.len() {
            0 => f64::NAN,
            n if n < 5 => h[n - 1],
            n => h[(0.8 * (n - 1) as f64).round() as usize],
        };
        if height.is_nan() || height < ROOF_MIN || fp.iter().any(|p| i.track.on_mesh(p[0], p[1])) {
            dropped += 1;
            continue;
        }
        // The sim builds a grandstand as the footprint's smallest box: a
        // curved one (the Nurburgring's Mercedes-Tribune, round the arena)
        // would reach onto the track. It stays a building of its own shape.
        let boxed_on_track = || {
            min_area_rect(&fp).is_none_or(|(c, u, h)| {
                [(1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0)].iter().any(|(a, b)| {
                    let (x, y) = (c[0] + a * h[0] * u[0] - b * h[1] * u[1], c[1] + a * h[0] * u[1] + b * h[1] * u[0]);
                    i.track.on_mesh(x, y)
                })
            })
        };
        let grandstand = w.tag("building") == Some("grandstand");
        let kind = if grandstand && !boxed_on_track() { BuildingKind::Grandstand } else { BuildingKind::Block };
        let note = match grandstand_note(w, height) {
            Some(n) if kind == BuildingKind::Block => Some(format!("{n}; curved: kept as a building, its box would reach onto the track")),
            n => n,
        };
        buildings.push(FoundBuilding { kind, height: height.min(40.0), footprint: fp, mapped: true, roof: true, colour: None, note });
    }
    let mapped = buildings.len();

    // Smooth raised cells: roofs.
    let smooth: Vec<bool> = (0..rows * cols)
        .map(|k| {
            let (c, r) = ((k % cols) as isize, (k / cols) as isize);
            let z = g.dsm(c, r);
            let dx = g.dsm(c - 1, r) + g.dsm(c + 1, r) - 2.0 * z;
            let dy = g.dsm(c, r - 1) + g.dsm(c, r + 1) - 2.0 * z;
            dx.abs() < SMOOTH && dy.abs() < SMOOTH
        })
        .collect();
    let roof: Vec<bool> = (0..rows * cols)
        .map(|k| {
            if g.chm[k].is_nan() || g.chm[k] <= ROOF_MIN {
                return false;
            }
            let (c, r) = ((k % cols) as isize, (k / cols) as isize);
            let (mut n, mut s) = (0, 0);
            for dr in -2..=2 {
                for dc in -2..=2 {
                    if let Some(j) = g.idx(c + dc, r + dr)
                        && g.chm[j] > ROOF_MIN
                    {
                        n += 1;
                        s += usize::from(smooth[j]);
                    }
                }
            }
            n >= 9 && s as f64 >= ROOF_SHARE * n as f64
        })
        .collect();
    // Unmapped buildings: patches of roof away from the mapped ones.
    let near_mapped = dilate(&mask, cols, rows, 2);
    let mut seen = vec![false; cols * rows];
    let mut found = 0;
    for start in 0..rows * cols {
        if !roof[start] || seen[start] || near_mapped[start] {
            continue;
        }
        let mut patch = vec![start];
        seen[start] = true;
        let mut head = 0;
        while head < patch.len() {
            let k = patch[head];
            head += 1;
            let (c, r) = ((k % cols) as isize, (k / cols) as isize);
            for (dc, dr) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                if let Some(j) = g.idx(c + dc, r + dr)
                    && roof[j]
                    && !seen[j]
                    && !near_mapped[j]
                {
                    seen[j] = true;
                    patch.push(j);
                }
            }
        }
        if patch.len() < BUILDING_MIN_AREA {
            continue;
        }
        let pts: Vec<[f64; 2]> = patch.iter().flat_map(|&k| {
            let [x, y] = g.xy(k % cols, k / cols);
            [[x - 0.5, y - 0.5], [x + 0.5, y - 0.5], [x + 0.5, y + 0.5], [x - 0.5, y + 0.5]]
        }).collect();
        let hull = convex_hull(&pts);
        let Some((centre, u, h)) = min_area_rect(&hull) else { continue };
        let fill = patch.len() as f64 / (4.0 * h[0] * h[1]);
        if fill < BUILDING_FILL || i.track.on_mesh(centre[0], centre[1]) {
            continue;
        }
        let v = [-u[1], u[0]];
        let fp: Vec<[f64; 2]> = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
            .iter()
            .map(|(a, b)| [centre[0] + a * h[0] * u[0] + b * h[1] * v[0], centre[1] + a * h[0] * u[1] + b * h[1] * v[1]])
            .collect();
        if fp.iter().any(|p| i.track.on_mesh(p[0], p[1])) {
            continue;
        }
        let mut hs: Vec<f64> = patch.iter().map(|&k| g.chm[k]).collect();
        hs.sort_by(f64::total_cmp);
        let fp = if polygon_area(&fp) < 0.0 { fp.into_iter().rev().collect() } else { fp };
        for &k in &patch {
            mask[k] = true;
        }
        buildings.push(FoundBuilding { kind: BuildingKind::Block, height: hs[hs.len() / 2].min(40.0), footprint: fp, mapped: false, roof: true, colour: None, note: None });
        found += 1;
    }
    report.push(format!("buildings: {mapped} mapped (OpenStreetMap footprints, LiDAR heights), {dropped} mapped but not in the LiDAR or on the track, {found} found in the LiDAR"));

    // Trees: local maxima of the smoothed canopy, off the roofs.
    let no_tree = dilate(&mask, cols, rows, 1);
    let smoothed: Vec<f64> = (0..rows * cols)
        .map(|k| {
            let (c, r) = ((k % cols) as isize, (k / cols) as isize);
            let (mut s, mut w) = (0.0, 0.0);
            for dr in -1..=1isize {
                for dc in -1..=1isize {
                    let v = g.chm(c + dc, r + dr);
                    if v.is_finite() {
                        let wt = [1.0, 2.0, 1.0][(dc + 1) as usize] * [1.0, 2.0, 1.0][(dr + 1) as usize];
                        s += v * wt;
                        w += wt;
                    }
                }
            }
            if w > 0.0 { s / w } else { f64::NAN }
        })
        .collect();
    let sm = |c: isize, r: isize| g.idx(c, r).map_or(f64::NAN, |k| smoothed[k]);
    let mut trees = Vec::new();
    for k in 0..rows * cols {
        let top = smoothed[k];
        if top.is_nan() || top < TREE_MIN || no_tree[k] || roof[k] {
            continue;
        }
        let (c, r) = ((k % cols) as isize, (k / cols) as isize);
        let radius = (1.5 + 0.15 * top).clamp(2.0, 5.0);
        let ri = radius.ceil() as isize;
        let mut is_max = true;
        'window: for dr in -ri..=ri {
            for dc in -ri..=ri {
                if (dc == 0 && dr == 0) || ((dc * dc + dr * dr) as f64) > radius * radius {
                    continue;
                }
                let v = sm(c + dc, r + dr);
                // Ties go to the first cell in scan order.
                if v > top || (v == top && (dr < 0 || (dr == 0 && dc < 0))) {
                    is_max = false;
                    break 'window;
                }
            }
        }
        if !is_max {
            continue;
        }
        let [x, y] = g.xy(c as usize, r as usize);
        if i.track.on_mesh(x, y) {
            continue;
        }
        let height = (-1..=1).flat_map(|dr| (-1..=1).map(move |dc| (dc, dr))).map(|(dc, dr)| g.chm(c + dc, r + dr)).filter(|v| v.is_finite()).fold(top, f64::max);
        // Crown: out along eight directions to half the top's height (or
        // where the next crown rises).
        let mut reach = 0.0;
        for d in 0..8 {
            let a = f64::from(d) * std::f64::consts::FRAC_PI_4;
            let (dx, dy) = (a.cos(), a.sin());
            let mut prev = top;
            let mut t = 1.0;
            while t < 9.0 {
                let v = sm((c as f64 + dx * t).round() as isize, (r as f64 + dy * t).round() as isize);
                if v.is_nan() || v < 0.5 * height || v > prev + 0.3 {
                    break;
                }
                prev = v;
                t += 1.0;
            }
            reach += t - 0.5;
        }
        let crown = (reach / 8.0).clamp(1.0, 0.45 * height + 1.0);
        trees.push([x, y, height, crown]);
    }
    // In a wood the crowns touch: the half-height rule reads them narrow
    // (the canopy between two tops dips less than that), so each crown
    // reaches at least most of the way to its nearest neighbour.
    let nearest = nearest_neighbours(&trees, 10.0);
    for (t, d) in trees.iter_mut().zip(nearest) {
        t[3] = t[3].max(0.55 * d.min(10.0)).clamp(1.0, 0.45 * t[2] + 1.0);
    }
    report.push(format!("trees: {} from the LiDAR canopy (tallest {:.0} m)", trees.len(), trees.iter().map(|t| t[2]).fold(0.0, f64::max)));

    // Barriers: measured.
    let barriers: Vec<(BarrierKind, Vec<[f64; 2]>, bool, String)> = i
        .barriers
        .barriers
        .iter()
        .map(|b| {
            let c = &i.barriers.checks[b.check];
            let what = match c.status {
                Status::Present => "in the DSM".to_string(),
                Status::Moved => format!("moved {:.1} m onto the DSM's ridge", c.shift.abs()),
                Status::Missing => "not in the DSM".to_string(),
                Status::Found | Status::Far | Status::Hand => format!("over {:.0} m from the track, not checked", crate::barriers::REACH),
            };
            let on = match (c.on_fence, b.kind) {
                (false, _) => String::new(),
                (true, BarrierKind::CatchFence) => format!(", standing on a {}", if c.kind == Some(BarrierKind::Wall) { "wall" } else { "guard rail" }),
                (true, _) => ", under its debris fence".to_string(),
            };
            let note = match c.way {
                Some(id) => format!("way {id} ({}): {what}{on}", c.tags),
                None if c.status == Status::Hand => c.tags.clone(),
                None => format!("not mapped, found in the DSM: a ridge {:.1} m high", c.height),
            };
            (b.kind, b.points.clone(), b.solid, note)
        })
        .collect();
    let image = overlay(&g, &trees, &buildings, &barriers, i.track);
    Built { trees, buildings, barriers, report, image }
}

/// A mapped grandstand's comment in the scenery file.
fn grandstand_note(w: &Way, height: f64) -> Option<String> {
    (w.tag("building") == Some("grandstand")).then(|| format!("{} (OpenStreetMap way {}): in the surface model, {height:.1} m", w.tag("name").unwrap_or("grandstand"), w.id))
}

/// Each tree's distance to its nearest neighbour (at most `reach`).
fn nearest_neighbours(trees: &[[f64; 4]], reach: f64) -> Vec<f64> {
    let key = |x: f64, y: f64| ((x / reach).floor() as i64, (y / reach).floor() as i64);
    let mut grid: std::collections::HashMap<(i64, i64), Vec<usize>> = std::collections::HashMap::new();
    for (k, t) in trees.iter().enumerate() {
        grid.entry(key(t[0], t[1])).or_default().push(k);
    }
    trees
        .iter()
        .enumerate()
        .map(|(k, t)| {
            let (kx, ky) = key(t[0], t[1]);
            let mut best = reach;
            for bx in kx - 1..=kx + 1 {
                for by in ky - 1..=ky + 1 {
                    for &j in grid.get(&(bx, by)).into_iter().flatten() {
                        if j != k {
                            best = best.min((trees[j][0] - t[0]).hypot(trees[j][1] - t[1]));
                        }
                    }
                }
            }
            best
        })
        .collect()
}

/// Cells whose centres are inside a polygon.
fn cells_in(g: &Grid, fp: &[[f64; 2]]) -> Vec<usize> {
    let (lo, hi) = fp.iter().fold(([f64::MAX; 2], [f64::MIN; 2]), |(lo, hi), p| ([lo[0].min(p[0]), lo[1].min(p[1])], [hi[0].max(p[0]), hi[1].max(p[1])]));
    let mut out = Vec::new();
    let c0 = (lo[0] - g.x0).floor().max(0.0) as usize;
    let r0 = (lo[1] - g.y0).floor().max(0.0) as usize;
    let c1 = ((hi[0] - g.x0).ceil().max(0.0) as usize).min(g.cols);
    let r1 = ((hi[1] - g.y0).ceil().max(0.0) as usize).min(g.rows);
    for r in r0..r1 {
        for c in c0..c1 {
            let [x, y] = g.xy(c, r);
            if point_in_polygon(fp, x, y) {
                out.push(r * g.cols + c);
            }
        }
    }
    out
}

/// A mask grown by `k` cells.
fn dilate(mask: &[bool], cols: usize, rows: usize, k: isize) -> Vec<bool> {
    let mut out = mask.to_vec();
    for r in 0..rows as isize {
        for c in 0..cols as isize {
            if !mask[r as usize * cols + c as usize] {
                continue;
            }
            for dr in -k..=k {
                for dc in -k..=k {
                    let (cc, rr) = (c + dc, r + dr);
                    if cc >= 0 && rr >= 0 && (cc as usize) < cols && (rr as usize) < rows {
                        out[rr as usize * cols + cc as usize] = true;
                    }
                }
            }
        }
    }
    out
}

/// The scenery file's text; `measured_barriers`: the barriers are
/// measured round the whole lap, so the sim places no rails of its own.
pub fn file_text(b: &Built, header: &[String], measured_barriers: bool) -> String {
    let mut t = String::new();
    for l in header {
        let _ = writeln!(t, "# {l}");
    }
    let _ = writeln!(t, "\n# Trees: [x, y, height, crown radius] [m], from the LiDAR canopy.");
    let _ = writeln!(t, "trees = [");
    for tr in &b.trees {
        let _ = writeln!(t, "    [{:.1}, {:.1}, {:.1}, {:.1}],", tr[0], tr[1], tr[2], tr[3]);
    }
    let _ = writeln!(t, "]");
    if measured_barriers {
        let _ = writeln!(t, "\n# The barriers are measured round the whole lap: no guard rails, tyre walls or");
        let _ = writeln!(t, "# catch fences placed along the verges (the pit wall still, where none is here).");
        let _ = writeln!(t, "[trackside]\nrails = false");
    }
    let _ = writeln!(t, "\n# Barriers: OpenStreetMap's, checked against the LiDAR surface, and those it shows that");
    let _ = writeln!(t, "# are not mapped (APE-357). solid = false: behind another barrier or out of reach of the");
    let _ = writeln!(t, "# track (drawn, not hit).");
    for (kind, pts, solid, note) in &b.barriers {
        let _ = writeln!(t, "\n# {note}\n[[barrier]]\nkind = \"{}\"", crate::barriers::kind_name(*kind));
        if !solid {
            let _ = writeln!(t, "solid = false");
        }
        let _ = writeln!(t, "points = [{}]", pts.iter().map(|p| format!("[{:.1}, {:.1}]", p[0], p[1])).collect::<Vec<_>>().join(", "));
    }
    for bl in &b.buildings {
        let kind = match bl.kind {
            BuildingKind::Block => "block",
            BuildingKind::Grandstand => "grandstand",
        };
        if let Some(note) = &bl.note {
            let _ = write!(t, "\n# {note}");
        }
        let _ = writeln!(t, "\n[[building]]\nkind = \"{kind}\"\nheight = {:.1}", bl.height);
        if bl.kind == BuildingKind::Grandstand && !bl.roof {
            let _ = writeln!(t, "roof = false");
        }
        if let Some([r, g, b]) = bl.colour {
            let _ = writeln!(t, "colour = [{r}, {g}, {b}]");
        }
        let _ = writeln!(t, "footprint = [{}]", bl.footprint.iter().map(|p| format!("[{:.1}, {:.1}]", p[0], p[1])).collect::<Vec<_>>().join(", "));
    }
    t
}

/// The overlay: canopy height in grey (black ground, white 25 m), the
/// track in dark red, mapped buildings red, found ones orange, tree crowns
/// green rings, barriers blue (debris fences cyan). North up, 1 px per m.
fn overlay(g: &Grid, trees: &[[f64; 4]], buildings: &[FoundBuilding], barriers: &[(BarrierKind, Vec<[f64; 2]>, bool, String)], track: &Track) -> (usize, usize, Vec<u8>) {
    let (w, h) = (g.cols, g.rows);
    let mut img = vec![0u8; w * h * 3];
    for r in 0..h {
        for c in 0..w {
            let v = g.chm[r * w + c];
            let [x, y] = g.xy(c, r);
            let px = ((h - 1 - r) * w + c) * 3;
            let grey = if v.is_finite() { (v / 25.0 * 255.0).clamp(0.0, 255.0) as u8 } else { 40 };
            let rgb = if track.on_mesh(x, y) { [110, 30, 30] } else { [grey, grey, grey] };
            img[px..px + 3].copy_from_slice(&rgb);
        }
    }
    let mut put = |x: f64, y: f64, rgb: [u8; 3]| {
        let (c, r) = ((x - g.x0).floor(), (y - g.y0).floor());
        if c >= 0.0 && r >= 0.0 && (c as usize) < w && (r as usize) < h {
            let px = ((h - 1 - r as usize) * w + c as usize) * 3;
            img[px..px + 3].copy_from_slice(&rgb);
        }
    };
    let line = |a: [f64; 2], b: [f64; 2], rgb: [u8; 3], put: &mut dyn FnMut(f64, f64, [u8; 3])| {
        let n = ((b[0] - a[0]).hypot(b[1] - a[1]) * 2.0).ceil().max(1.0) as usize;
        for k in 0..=n {
            let t = k as f64 / n as f64;
            put(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, rgb);
        }
    };
    for t in trees {
        let n = (t[3] * 8.0).ceil() as usize;
        for k in 0..n {
            let a = k as f64 / n as f64 * std::f64::consts::TAU;
            put(t[0] + t[3] * a.cos(), t[1] + t[3] * a.sin(), [40, 220, 60]);
        }
        put(t[0], t[1], [255, 255, 0]);
    }
    for b in buildings {
        let rgb = if b.mapped { [255, 40, 40] } else { [255, 150, 0] };
        for k in 0..b.footprint.len() {
            line(b.footprint[k], b.footprint[(k + 1) % b.footprint.len()], rgb, &mut put);
        }
    }
    for (kind, pts, _, _) in barriers {
        let rgb = if *kind == BarrierKind::CatchFence { [0, 230, 255] } else { [60, 90, 255] };
        for p in pts.windows(2) {
            line(p[0], p[1], rgb, &mut put);
        }
    }
    (w, h, img)
}
