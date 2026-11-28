use crate::geotiff::Raster;
use crate::osm::Way;
use apex_track::Track;
use crate::barriers::Status;
use apex_track::scenery::{BarrierKind, BuildingKind, convex_hull, min_area_rect, point_in_polygon, polygon_area};
use std::fmt::Write as _;

const TREE_MIN: f64 = 3.0;
const ROOF_MIN: f64 = 2.5;
const SMOOTH: f64 = 0.25;
const ROOF_SHARE: f64 = 0.75;
const BUILDING_MIN_AREA: usize = 40;
const BUILDING_FILL: f64 = 0.55;
const BORDER: f64 = 10.0;

pub type ToGrid<'a> = &'a dyn Fn(&(f64, f64)) -> (f64, f64);

pub struct Inputs<'a> {
    pub dtm: &'a Raster,
    pub dsm: &'a Raster,
    pub features: &'a [Way],
    pub origin: (f64, f64),
    pub extent: [f64; 4],
    pub track: &'a Track,
    pub to_grid: ToGrid<'a>,
    pub barriers: &'a crate::barriers::Measured,
}

#[derive(Debug, Clone)]
pub struct FoundBuilding {
    pub kind: BuildingKind,
    pub height: f64,
    pub footprint: Vec<[f64; 2]>,
    pub mapped: bool,
    pub roof: bool,
    pub colour: Option<[u8; 3]>,
    pub note: Option<String>,
}

pub struct Built {
    pub trees: Vec<[f64; 4]>,
    pub buildings: Vec<FoundBuilding>,
    pub barriers: Vec<(BarrierKind, Vec<[f64; 2]>, bool, String)>,
    pub report: Vec<String>,
    pub image: (usize, usize, Vec<u8>),
}

struct Grid {
    x0: f64,
    y0: f64,
    cols: usize,
    rows: usize,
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
    fn xy(&self, c: usize, r: usize) -> [f64; 2] {
        [self.x0 + c as f64 + 0.5, self.y0 + r as f64 + 0.5]
    }
}

pub fn build(i: &Inputs) -> Built {
    let mut report = Vec::new();
    let [ex0, ey0, ex1, ey1] = i.extent;
    let corner_east = i.dsm.origin.0;
    let corner_north = i.dsm.origin.1;
    let (x0, y0) = (on_lattice(ex0 + BORDER, corner_east - i.origin.0), on_lattice(ey0 + BORDER, corner_north - i.origin.1));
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
    let nearest = nearest_neighbours(&trees, 10.0);
    for (t, d) in trees.iter_mut().zip(nearest) {
        t[3] = t[3].max(0.55 * d.min(10.0)).clamp(1.0, 0.45 * t[2] + 1.0);
    }
    report.push(format!("trees: {} from the LiDAR canopy (tallest {:.0} m)", trees.len(), trees.iter().map(|t| t[2]).fold(0.0, f64::max)));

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

fn on_lattice(from: f64, sample: f64) -> f64 {
    let corner = sample - 0.5;
    corner + (from - corner).ceil()
}

fn grandstand_note(w: &Way, height: f64) -> Option<String> {
    (w.tag("building") == Some("grandstand")).then(|| format!("{} (OpenStreetMap way {}): in the surface model, {height:.1} m", w.tag("name").unwrap_or("grandstand"), w.id))
}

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

#[cfg(test)]
mod tests {
    use super::*;

    const PIXEL: f64 = 0.5;
    const WEST: f64 = 1000.0;
    const NORTH: f64 = 5200.0;

    fn canopy(trees: &[[f64; 4]]) -> (Raster, Raster) {
        let (cols, rows) = ((400.0 / PIXEL) as usize, (200.0 / PIXEL) as usize);
        let mut dsm = vec![0.0f32; cols * rows];
        for r in 0..rows {
            for c in 0..cols {
                let (e, n) = (WEST + (c as f64 + 0.5) * PIXEL, NORTH - (r as f64 + 0.5) * PIXEL);
                let rough = ((c * 7919 + r * 104_729) % 997) as f64 / 997.0 - 0.5;
                let top = trees.iter().map(|t| t[2] * (-((e - t[0]).powi(2) + (n - t[1]).powi(2)) / (2.0 * t[3] * t[3])).exp()).fold(0.0, f64::max);
                dsm[r * cols + c] = (top + if top > 1.0 { 0.6 * rough } else { 0.0 }) as f32;
            }
        }
        let raster = |data| Raster { cols, rows, origin: (WEST, NORTH), pixel: (PIXEL, PIXEL), data, nodata: None, epsg: None };
        (raster(vec![0.0; cols * rows]), raster(dsm))
    }

    #[test]
    fn trees_hold_when_the_track_frame_moves_by_a_fraction_of_a_cell() {
        let planted: Vec<[f64; 4]> = (0..40)
            .map(|k| {
                let (a, b) = (k % 10, k / 10);
                [WEST + 40.0 + 30.0 * f64::from(a) + f64::from((k * 37) % 11) * 0.37, NORTH - 30.0 - 25.0 * f64::from(b) - f64::from((k * 53) % 7) * 0.41, 6.0 + f64::from((k * 29) % 13), 1.8 + f64::from((k * 17) % 5) * 0.4]
            })
            .collect();
        let (dtm, dsm) = canopy(&planted);
        let track = Track::from_toml_str("name = \"oval\"\nwidth = 10.0\npoints = [[0, 0, 0], [100, 0, 0], [200, 0, 0], [260, 60, 0], [200, 120, 0], [100, 120, 0], [0, 120, 0], [-60, 60, 0]]\n").unwrap();
        let barriers = crate::barriers::Measured { barriers: Vec::new(), checks: Vec::new(), report: Vec::new() };
        let to_grid = |p: &(f64, f64)| *p;
        let trees_from = |origin: (f64, f64)| {
            let extent = [WEST - origin.0, NORTH - 200.0 - origin.1, WEST + 400.0 - origin.0, NORTH - origin.1];
            let inputs = Inputs { dtm: &dtm, dsm: &dsm, features: &[], origin, extent, track: &track, to_grid: &to_grid, barriers: &barriers };
            build(&inputs).trees.iter().map(|t| [t[0] + origin.0, t[1] + origin.1, t[2]]).collect::<Vec<_>>()
        };
        let base = trees_from((WEST + 60.0, NORTH - 380.0));
        assert!(base.len().abs_diff(planted.len()) <= 2, "{} trees found of {} planted", base.len(), planted.len());
        for (de, dn) in [(0.13, 0.0), (0.0, 0.31), (0.27, 0.52), (0.71, 0.9), (0.5, 0.5)] {
            let moved = trees_from((WEST + 60.0 + de, NORTH - 380.0 + dn));
            assert_eq!(moved.len(), base.len(), "moved by {de}, {dn}");
            for t in &moved {
                let near = base.iter().map(|b| (b[0] - t[0]).hypot(b[1] - t[1])).fold(f64::MAX, f64::min);
                assert!(near < 0.01, "moved by {de}, {dn}: a tree at {t:?} is {near:.2} m from the nearest found before");
            }
        }
    }
}
