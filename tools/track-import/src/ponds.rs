use crate::far::components;
use crate::build::{HEIGHT_SCALE, Heightmap};
use crate::geotiff::{Photo, Raster};
use std::collections::HashMap;
use std::fmt::Write as _;

pub const MIN_AREA: f64 = 150.0;
const RIM_LOW: f64 = 0.2;
const OUTLINE_TOLERANCE: f64 = 0.4;
const SHORE_SMOOTHING: f64 = 1.5;
pub const TRACK_CLEARANCE: f64 = 15.0;
const PHOTO_STRIDE: usize = 3;
const ABOVE_SEA: f64 = 0.5;
const BED_SHORE: f64 = 0.2;
const BED_SLOPE: f64 = 0.15;
const BED_DEEPEST: f64 = 1.5;
const SHORE_GRADE: f64 = 0.3;
const BANK_GRADE: f64 = 0.2;
const BANK_STEEPEST: f64 = 0.6;
const BANK_REACH: f64 = 3.0;

#[derive(Debug, Clone, PartialEq)]
pub struct Pond {
    pub outline: Vec<[f64; 2]>,
    pub area: f64,
    pub level: f64,
    pub rim: [f64; 3],
    pub centre: [f64; 2],
    pub colour: Option<[u8; 3]>,
}

#[derive(Debug, Default)]
pub struct Found {
    pub ponds: Vec<Pond>,
    pub report: Vec<String>,
}

pub struct Inputs<'a> {
    pub dsm: &'a Raster,
    pub dtm: &'a Raster,
    pub photo: Option<&'a Photo>,
    pub extent: [f64; 4],
    pub sea: Option<f64>,
    pub keep_off: &'a [([f64; 2], f64)],
}

struct Crop {
    c0: isize,
    r0: isize,
    cols: usize,
    rows: usize,
    px: f64,
    west: f64,
    north: f64,
}

impl Crop {
    fn over(r: &Raster, [e0, n0, e1, n1]: [f64; 4]) -> Option<Self> {
        let px = r.pixel.0;
        let c0 = ((e0 - r.origin.0) / px).floor().max(0.0) as isize;
        let c1 = (((e1 - r.origin.0) / px).ceil() as isize).min(r.cols as isize);
        let r0 = ((r.origin.1 - n1) / r.pixel.1).floor().max(0.0) as isize;
        let r1 = (((r.origin.1 - n0) / r.pixel.1).ceil() as isize).min(r.rows as isize);
        (c1 > c0 + 2 && r1 > r0 + 2).then(|| Crop {
            c0,
            r0,
            cols: (c1 - c0) as usize,
            rows: (r1 - r0) as usize,
            px,
            west: r.origin.0 + c0 as f64 * px,
            north: r.origin.1 - r0 as f64 * r.pixel.1,
        })
    }

    fn centre(&self, k: usize) -> [f64; 2] {
        [self.west + ((k % self.cols) as f64 + 0.5) * self.px, self.north - ((k / self.cols) as f64 + 0.5) * self.px]
    }

    fn vertex(&self, (vc, vr): (i32, i32)) -> [f64; 2] {
        [self.west + f64::from(vc) * self.px, self.north - f64::from(vr) * self.px]
    }
}

pub fn find(i: &Inputs) -> Found {
    let Some(g) = Crop::over(i.dsm, i.extent) else {
        return Found { ponds: Vec::new(), report: vec!["ponds: the surface model does not cover the ground".into()] };
    };
    let no_surface: Vec<bool> = (0..g.cols * g.rows).map(|k| i.dsm.at(g.c0 + (k % g.cols) as isize, g.r0 + (k / g.cols) as isize).is_none()).collect();
    let off = corridor(i.keep_off, &g);
    let gap: Vec<bool> = no_surface.iter().zip(&off).map(|(&a, &b)| a && !b).collect();
    let by_track = no_surface.iter().zip(&off).filter(|&(&a, &b)| a && b).count() as f64 * g.px * g.px;
    let (label, runs) = components(&gap, g.cols, g.rows);
    let cell_area = g.px * g.px;
    let kept: HashMap<u32, usize> = runs.iter().enumerate().filter(|(_, (size, edge))| !edge && *size as f64 * cell_area >= MIN_AREA).enumerate().map(|(slot, (id, _))| (id as u32, slot)).collect();
    let mut cells: Vec<Vec<usize>> = vec![Vec::new(); kept.len()];
    for (k, l) in label.iter().enumerate() {
        if let Some(&slot) = kept.get(l) {
            cells[slot].push(k);
        }
    }
    let mut ids: Vec<(u32, usize)> = kept.into_iter().collect();
    ids.sort_unstable_by_key(|&(_, slot)| slot);
    let (mut ponds, mut beach) = (Vec::new(), Vec::new());
    for (id, slot) in ids {
        let own = &cells[slot];
        let area = own.len() as f64 * cell_area;
        let centre = own.iter().map(|&k| g.centre(k)).fold([0.0; 2], |a, p| [a[0] + p[0] / own.len() as f64, a[1] + p[1] / own.len() as f64]);
        let mut rim: Vec<f64> = rim_cells(own, &label, id, &g)
            .into_iter()
            .filter(|&k| !no_surface[k])
            .filter_map(|k| {
                let p = g.centre(k);
                i.dtm.sample(p[0], p[1])
            })
            .collect();
        if rim.is_empty() {
            continue;
        }
        rim.sort_by(f64::total_cmp);
        let at = |q: f64| rim[((rim.len() - 1) as f64 * q).round() as usize];
        let level = at(RIM_LOW);
        if i.sea.is_some_and(|sea| level < sea + ABOVE_SEA) {
            beach.push(format!("{area:.0} m^2 at E {:.0} N {:.0} ({level:.2} m)", centre[0], centre[1]));
            continue;
        }
        let outline = outline(own, &label, id, &g);
        if outline.len() < 3 {
            continue;
        }
        let colour = i.photo.and_then(|p| mean_colour(p, own.iter().step_by(PHOTO_STRIDE).map(|&k| g.centre(k))));
        ponds.push(Pond { outline, area, level, rim: [at(0.1), at(0.5), at(0.9)], centre, colour });
    }
    ponds.sort_by(|a, b| b.area.total_cmp(&a.area));
    let mut report = vec![format!(
        "ponds: {} gaps in the surface model of {MIN_AREA:.0} m^2 or more inside the ground ({:.3} km^2), the water at the low fifth of the ground round each{}",
        ponds.len(),
        ponds.iter().map(|p| p.area).sum::<f64>() / 1e6,
        if by_track > 0.0 { format!("; {by_track:.0} m^2 of gaps within {TRACK_CLEARANCE:.0} m of the asphalt left dry") } else { String::new() }
    )];
    if !beach.is_empty() {
        report.push(format!("  {} left out on the beach, their ground within {ABOVE_SEA} m of the sea's level: {}", beach.len(), beach.join(", ")));
    }
    for p in &ponds {
        let mut line = format!(
            "  pond {:.0} m^2 at E {:.0} N {:.0}: water at {:.2} m (ground round it {:.2} / {:.2} / {:.2} m, 10/50/90 %), outline {} points",
            p.area,
            p.centre[0],
            p.centre[1],
            p.level,
            p.rim[0],
            p.rim[1],
            p.rim[2],
            p.outline.len()
        );
        if let Some(c) = p.colour {
            let _ = write!(line, ", the photo [{}, {}, {}]", c[0], c[1], c[2]);
        }
        report.push(line);
    }
    Found { ponds, report }
}

fn corridor(circles: &[([f64; 2], f64)], g: &Crop) -> Vec<bool> {
    let mut off = vec![false; g.cols * g.rows];
    for &(c, radius) in circles {
        let (fc, fr) = ((c[0] - g.west) / g.px - 0.5, (g.north - c[1]) / g.px - 0.5);
        let reach = radius / g.px;
        let span = |f: f64, n: usize| ((f - reach).floor().max(0.0) as usize, ((f + reach).ceil().max(-1.0) + 1.0).min(n as f64) as usize);
        let ((a0, a1), (b0, b1)) = (span(fc, g.cols), span(fr, g.rows));
        for r in b0..b1 {
            for col in a0..a1 {
                if (col as f64 - fc).hypot(r as f64 - fr) <= reach {
                    off[r * g.cols + col] = true;
                }
            }
        }
    }
    off
}

fn neighbours(k: usize, g: &Crop) -> [Option<usize>; 4] {
    let (c, r) = (k % g.cols, k / g.cols);
    [(r > 0).then(|| k - g.cols), (r + 1 < g.rows).then(|| k + g.cols), (c > 0).then(|| k - 1), (c + 1 < g.cols).then(|| k + 1)]
}

fn rim_cells(own: &[usize], label: &[u32], id: u32, g: &Crop) -> Vec<usize> {
    let mut rim: Vec<usize> = own.iter().flat_map(|&k| neighbours(k, g)).flatten().filter(|&j| label[j] != id).collect();
    rim.sort_unstable();
    rim.dedup();
    rim
}

fn outline(own: &[usize], label: &[u32], id: u32, g: &Crop) -> Vec<[f64; 2]> {
    let mut next: HashMap<(i32, i32), Vec<(i32, i32)>> = HashMap::new();
    for &k in own {
        let (c, r) = ((k % g.cols) as i32, (k / g.cols) as i32);
        let [up, down, left, right] = neighbours(k, g).map(|j| j.is_some_and(|j| label[j] == id));
        let sides = [(up, (c + 1, r), (c, r)), (left, (c, r), (c, r + 1)), (down, (c, r + 1), (c + 1, r + 1)), (right, (c + 1, r + 1), (c + 1, r))];
        for (inside, a, b) in sides {
            if !inside {
                next.entry(a).or_default().push(b);
            }
        }
    }
    let mut starts: Vec<(i32, i32)> = next.keys().copied().collect();
    starts.sort_unstable();
    let mut best: Vec<(i32, i32)> = Vec::new();
    for start in starts {
        let mut ring = Vec::new();
        let mut at = start;
        while let Some(to) = next.get_mut(&at).and_then(Vec::pop) {
            ring.push(at);
            at = to;
        }
        if ring.len() > best.len() {
            best = ring;
        }
    }
    let ring: Vec<[f64; 2]> = best.iter().map(|&v| g.vertex(v)).collect();
    let mut ring = apex_track::scenery::simplify_ring(&smoothed(&ring, SHORE_SMOOTHING / g.px), OUTLINE_TOLERANCE);
    if apex_track::scenery::polygon_area(&ring) < 0.0 {
        ring.reverse();
    }
    ring
}

fn smoothed(ring: &[[f64; 2]], sigma_points: f64) -> Vec<[f64; 2]> {
    let n = ring.len();
    let reach = ((3.0 * sigma_points).ceil() as usize).min(n.saturating_sub(1) / 2);
    let weights: Vec<f64> = (0..=reach).map(|k| (-0.5 * (k as f64 / sigma_points).powi(2)).exp()).collect();
    let total = weights[0] + 2.0 * weights[1..].iter().sum::<f64>();
    (0..n)
        .map(|i| {
            let mut p = [ring[i][0] * weights[0], ring[i][1] * weights[0]];
            for (k, w) in weights.iter().enumerate().skip(1) {
                let (a, b) = (ring[(i + k) % n], ring[(i + n - k) % n]);
                p = [p[0] + w * (a[0] + b[0]), p[1] + w * (a[1] + b[1])];
            }
            [p[0] / total, p[1] / total]
        })
        .collect()
}

fn mean_colour(photo: &Photo, points: impl Iterator<Item = [f64; 2]>) -> Option<[u8; 3]> {
    let (mut sum, mut n) = ([0u64; 3], 0u64);
    for p in points {
        if let Some(c) = photo.at(p[0], p[1]) {
            for (s, v) in sum.iter_mut().zip(c) {
                *s += u64::from(v);
            }
            n += 1;
        }
    }
    (n > 0).then(|| sum.map(|s| (s / n) as u8))
}

pub fn contains(p: &Pond, x: f64, y: f64) -> bool {
    apex_track::scenery::point_in_polygon(&p.outline, x, y)
}

pub fn table(ponds: &[Pond], frame: (f64, f64, f64)) -> String {
    let mut t = String::new();
    if ponds.is_empty() {
        return t;
    }
    let _ = writeln!(t, "\n# Dune ponds (APE-367): the surface model's gaps over water, drawn as water at");
    let _ = writeln!(t, "# their level (the low fifth of the ground round each), their beds carved into");
    let _ = writeln!(t, "# the heightmap (track-import's ponds.rs). Track frame.");
    for p in ponds {
        let points: Vec<String> = p.outline.iter().map(|q| format!("[{:.2}, {:.2}]", q[0] - frame.0, q[1] - frame.1)).collect();
        let _ = writeln!(t, "[[pond]]\nlevel = {:.3}\noutline = [{}]", p.level - frame.2, points.join(", "));
    }
    t
}

pub fn carve(h: &mut Heightmap, frame: (f64, f64, f64), ponds: &[Pond]) -> String {
    let rings: Vec<Shore> = ponds.iter().map(|p| Shore::of(p, frame)).collect();
    let (mut carved, mut deepest) = (0usize, 0.0f64);
    let (mut lifted, mut lowered) = (Moved::default(), Moved::default());
    for (own, shore) in rings.iter().enumerate() {
        let index = |v: f64, o: f64, n: usize| (((v - o) / h.cell).floor().max(0.0) as usize).min(n - 1);
        let (c0, c1) = (index(shore.lo[0] - BANK_REACH, h.origin.0, h.cols), index(shore.hi[0] + BANK_REACH, h.origin.0, h.cols) + 1);
        let (r0, r1) = (index(shore.lo[1] - BANK_REACH, h.origin.1, h.rows), index(shore.hi[1] + BANK_REACH, h.origin.1, h.rows) + 1);
        for r in r0..r1.min(h.rows) {
            for c in c0..c1.min(h.cols) {
                let (x, y) = (h.origin.0 + c as f64 * h.cell, h.origin.1 + r as f64 * h.cell);
                let away = shore.signed_distance(x, y);
                let at = r * h.cols + c;
                let quantise = |z: f64| ((z - frame.2) * h.fade(at) / HEIGHT_SCALE).round().clamp(0.0, f64::from(i16::MAX)) as i16;
                if away < 0.0 {
                    let depth = bed_depth(-away);
                    let bed = quantise(shore.level - depth);
                    if bed < h.z[at] {
                        h.z[at] = bed;
                        carved += 1;
                        deepest = deepest.max(depth);
                    }
                } else if away <= BANK_REACH && !rings.iter().enumerate().any(|(k, o)| k != own && o.holds(x, y)) {
                    let ground = f64::from(h.z[at]) * HEIGHT_SCALE / h.fade(at).max(1e-9) + frame.2;
                    let bank = ground.clamp(shore.level + BANK_GRADE * away, shore.level + BANK_STEEPEST * away);
                    let z = quantise(bank);
                    if z != h.z[at] {
                        let moved = if z > h.z[at] { &mut lifted } else { &mut lowered };
                        moved.add((bank - ground).abs());
                        h.z[at] = z;
                    }
                }
            }
        }
    }
    format!(
        "ponds: their beds carved into the ground at {carved} samples, sloping {SHORE_GRADE} m per metre from the drawn shore to {BED_SHORE} m plus {BED_SLOPE} m per metre out, {deepest:.1} m at the most; the banks within {BANK_REACH} m of the shore held between {BANK_GRADE} and {BANK_STEEPEST} m per metre above the water: lifted at {} samples (by {:.2} m at the most), lowered at {} (by {:.2} m at the most)",
        lifted.samples, lifted.most, lowered.samples, lowered.most
    )
}

#[derive(Default)]
struct Moved {
    samples: usize,
    most: f64,
}

impl Moved {
    fn add(&mut self, by: f64) {
        self.samples += 1;
        self.most = self.most.max(by);
    }
}

fn bed_depth(from_shore: f64) -> f64 {
    (SHORE_GRADE * from_shore).min(BED_SHORE + BED_SLOPE * from_shore).min(BED_DEEPEST)
}

struct Shore {
    ring: Vec<[f64; 2]>,
    lo: [f64; 2],
    hi: [f64; 2],
    level: f64,
}

impl Shore {
    fn of(p: &Pond, frame: (f64, f64, f64)) -> Self {
        let ring: Vec<[f64; 2]> = apex_track::scenery::drawn_pond_outline(&p.outline).iter().map(|q| [q[0] - frame.0, q[1] - frame.1]).collect();
        let (lo, hi) = ring.iter().fold(([f64::MAX; 2], [f64::MIN; 2]), |(lo, hi), q| ([lo[0].min(q[0]), lo[1].min(q[1])], [hi[0].max(q[0]), hi[1].max(q[1])]));
        Shore { ring, lo, hi, level: p.level }
    }

    fn holds(&self, x: f64, y: f64) -> bool {
        x >= self.lo[0] && x <= self.hi[0] && y >= self.lo[1] && y <= self.hi[1] && apex_track::scenery::point_in_polygon(&self.ring, x, y)
    }

    fn signed_distance(&self, x: f64, y: f64) -> f64 {
        let d = apex_track::scenery::distance_to_polygon(&self.ring, x, y);
        if self.holds(x, y) { -d } else { d }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn raster(cols: usize, rows: usize, f: impl Fn(usize, usize) -> f32) -> Raster {
        let data = (0..cols * rows).map(|k| f(k % cols, k / cols)).collect();
        Raster { cols, rows, origin: (1000.0, 2000.0), pixel: (0.5, 0.5), data, nodata: Some(-9999.0), epsg: Some(28992) }
    }

    #[test]
    fn finds_a_pond_and_its_level() {
        let (cols, rows) = (120, 100);
        let in_pond = |c: usize, r: usize| (30..70).contains(&c) && (20..60).contains(&r) && !((30..40).contains(&c) && (20..30).contains(&r));
        let tiny = |c: usize, r: usize| (100..105).contains(&c) && (80..85).contains(&r);
        let edge = |c: usize, _: usize| c < 3;
        let dsm = raster(cols, rows, |c, r| if in_pond(c, r) || tiny(c, r) || edge(c, r) { -9999.0 } else { 9.0 });
        let dtm = raster(cols, rows, |c, _| 2.0 + 0.01 * c as f32);
        let found = find(&Inputs { dsm: &dsm, dtm: &dtm, photo: None, extent: [1000.0, 1950.0, 1060.0, 2000.0], sea: Some(0.0), keep_off: &[] });
        assert_eq!(found.ponds.len(), 1, "{:?}", found.report);
        let p = &found.ponds[0];
        assert!((p.area - (1600.0 - 100.0) * 0.25).abs() < 1e-9, "{}", p.area);
        assert!(p.level > 2.29 && p.level < 2.5 && p.rim[0] <= p.level && p.level <= p.rim[2], "{:?}", p.rim);
        assert!((apex_track::scenery::polygon_area(&p.outline) - p.area).abs() < 0.05 * p.area, "{} {:?}", apex_track::scenery::polygon_area(&p.outline), p.outline);
        assert!(p.outline.len() >= 6 && p.outline.len() < 12, "{:?}", p.outline);
        assert!(contains(p, 1000.0 + 50.0 * 0.5, 2000.0 - 40.0 * 0.5));
        assert!(!contains(p, 1000.0 + 35.0 * 0.5, 2000.0 - 25.0 * 0.5));
        let track = [([1000.0 + 30.0 * 0.5, 2000.0 - 40.0 * 0.5], 8.0)];
        let found = find(&Inputs { dsm: &dsm, dtm: &dtm, photo: None, extent: [1000.0, 1950.0, 1060.0, 2000.0], sea: Some(0.0), keep_off: &track });
        assert_eq!(found.ponds.len(), 1, "{:?}", found.report);
        assert!(found.ponds[0].area < p.area - 60.0 && found.ponds[0].area > p.area - 110.0 && found.report[0].contains("of the asphalt left dry"), "{} {:?}", found.ponds[0].area, found.report);
        assert!(!contains(&found.ponds[0], 1000.0 + 31.0 * 0.5, 2000.0 - 40.0 * 0.5));
        let found = find(&Inputs { dsm: &dsm, dtm: &dtm, photo: None, extent: [1000.0, 1950.0, 1060.0, 2000.0], sea: Some(2.0), keep_off: &[] });
        assert!(found.ponds.is_empty() && found.report[1].contains("1 left out on the beach"), "{:?}", found.report);
    }

    #[test]
    fn carves_a_bed_under_the_water() {
        let pond = Pond { outline: vec![[10.0, 10.0], [30.0, 10.0], [30.0, 30.0], [10.0, 30.0]], area: 400.0, level: 5.0, rim: [5.0; 3], centre: [20.0, 20.0], colour: None };
        let mut h = Heightmap { origin: (-300.0, -300.0), cell: 2.0, cols: 300, rows: 300, z: vec![600; 300 * 300] };
        let report = carve(&mut h, (100.0, 100.0, 0.0), &[pond]);
        let at = |x: f64, y: f64| f64::from(h.z[((y + 300.0) / 2.0) as usize * 300 + ((x + 300.0) / 2.0) as usize]) * HEIGHT_SCALE;
        assert!((at(-60.0, -80.0) - 6.0).abs() < 1e-9 && (at(-94.0, -80.0) - 6.0).abs() < 1e-9);
        assert!((at(-80.0, -80.0) - (5.0 - BED_DEEPEST)).abs() < 0.011, "{}", at(-80.0, -80.0));
        assert!(at(-88.0, -80.0) > at(-84.0, -80.0) && at(-88.0, -80.0) < 5.0 - BED_SHORE + 0.011, "{} {}", at(-88.0, -80.0), at(-84.0, -80.0));
        assert!((at(-90.0, -80.0) - 5.0).abs() < 0.011, "the shore at the water's level: {}", at(-90.0, -80.0));
        assert!(report.contains("carved into the ground at 81 samples") && report.contains("lowered at 40"), "{report}");
    }

    #[test]
    fn a_staircase_shore_is_smoothed_to_its_line() {
        let step = 4;
        let mut ring = Vec::new();
        for k in 0..10 {
            for i in 0..step {
                ring.push([f64::from(k * step + i) * 0.5, f64::from(k * step) * 0.5]);
            }
            for i in 0..step {
                ring.push([f64::from((k + 1) * step) * 0.5, f64::from(k * step + i) * 0.5]);
            }
        }
        ring.push([20.0, 20.0]);
        ring.extend((1..80).map(|k| [20.0 - f64::from(k) * 0.25, 20.0]));
        ring.extend((0..80).map(|k| [0.0, 20.0 - f64::from(k) * 0.25]));
        let smooth = smoothed(&ring, SHORE_SMOOTHING / 0.5);
        let on_the_stairs = |r: &[f64; 2]| r[0] > 4.0 && r[0] < 16.0 && r[1] < r[0] + 0.01 && r[1] > 3.0;
        let spread = |v: Vec<f64>| (v.iter().copied().fold(f64::MIN, f64::max) - v.iter().copied().fold(f64::MAX, f64::min)) / 2f64.sqrt();
        let raw = spread(ring.iter().filter(|r| on_the_stairs(r)).map(|r| r[0] - r[1]).collect());
        let after = spread(smooth.iter().zip(&ring).filter(|(_, r)| on_the_stairs(r)).map(|(p, _)| p[0] - p[1]).collect());
        assert!(raw > 1.0 && after < 0.15, "2 m steps: the shore {raw:.2} m either side of its line before, {after:.2} m after");
    }

    fn ground_at(h: &Heightmap, x: f64, y: f64) -> f64 {
        let (fx, fy) = ((x - h.origin.0) / h.cell, (y - h.origin.1) / h.cell);
        let (c, r) = (fx.floor() as usize, fy.floor() as usize);
        let (tx, ty) = (fx - c as f64, fy - r as f64);
        let z = |c: usize, r: usize| f64::from(h.z[r * h.cols + c]) * HEIGHT_SCALE;
        (z(c, r) * (1.0 - tx) + z(c + 1, r) * tx) * (1.0 - ty) + (z(c, r + 1) * (1.0 - tx) + z(c + 1, r + 1) * tx) * ty
    }

    #[test]
    fn the_shore_follows_the_drawn_outline_on_a_low_bank() {
        let outline: Vec<[f64; 2]> = (0..96).map(|k| f64::from(k) * std::f64::consts::TAU / 96.0).map(|a| [120.3 + 21.7 * a.cos(), 119.1 + 16.4 * a.sin()]).collect();
        let pond = Pond { outline, area: 1118.0, level: 5.0, rim: [5.0; 3], centre: [120.3, 119.1], colour: None };
        let mut h = Heightmap { origin: (-300.0, -300.0), cell: 2.0, cols: 300, rows: 300, z: vec![505; 300 * 300] };
        carve(&mut h, (100.0, 100.0, 0.0), std::slice::from_ref(&pond));
        let shore = Shore::of(&pond, (100.0, 100.0, 0.0));
        let n = shore.ring.len();
        let mut worst = 0.0f64;
        for i in 0..n {
            let (a, b) = (shore.ring[i], shore.ring[(i + 1) % n]);
            let len = (b[0] - a[0]).hypot(b[1] - a[1]);
            let out = [(b[1] - a[1]) / len, -(b[0] - a[0]) / len];
            for k in 0..8 {
                let t = (f64::from(k) + 0.5) / 8.0;
                let p = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
                let (wet, dry) = (ground_at(&h, p[0] - 0.5 * out[0], p[1] - 0.5 * out[1]), ground_at(&h, p[0] + 0.5 * out[0], p[1] + 0.5 * out[1]));
                assert!(wet < pond.level && dry > pond.level, "at {p:?}: {wet:.3} m half a metre in, {dry:.3} m half a metre out, the water at {}", pond.level);
                worst = worst.max((ground_at(&h, p[0], p[1]) - pond.level).abs());
            }
        }
        assert!(worst < 0.12, "the ground on the drawn shore lies up to {worst:.3} m off the water's level");
    }
}
