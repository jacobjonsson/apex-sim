use crate::far::{components, simplify};
use crate::build::{HEIGHT_SCALE, Heightmap};
use crate::geotiff::{Photo, Raster};
use std::collections::HashMap;
use std::fmt::Write as _;

pub const MIN_AREA: f64 = 150.0;
const RIM_LOW: f64 = 0.2;
const OUTLINE_TOLERANCE: f64 = 0.4;
pub const TRACK_CLEARANCE: f64 = 15.0;
const PHOTO_STRIDE: usize = 3;
const ABOVE_SEA: f64 = 0.5;
const BED_SHORE: f64 = 0.2;
const BED_SLOPE: f64 = 0.15;
const BED_DEEPEST: f64 = 1.5;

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
    let mut ring = simplify_ring(&ring);
    if apex_track::scenery::polygon_area(&ring) < 0.0 {
        ring.reverse();
    }
    ring
}

fn simplify_ring(ring: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let Some(&first) = ring.first() else { return Vec::new() };
    let far = (0..ring.len()).max_by(|&a, &b| dist2(ring[a], first).total_cmp(&dist2(ring[b], first))).unwrap_or(0);
    let mut out = simplify(&ring[..=far], OUTLINE_TOLERANCE);
    let back: Vec<[f64; 2]> = ring[far..].iter().copied().chain([first]).collect();
    out.extend(simplify(&back, OUTLINE_TOLERANCE).into_iter().skip(1));
    out.pop();
    out
}

fn dist2(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)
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
    let (mut cells, mut deepest) = (0usize, 0.0f64);
    for p in ponds {
        let ring: Vec<[f64; 2]> = p.outline.iter().map(|q| [q[0] - frame.0, q[1] - frame.1]).collect();
        let (lo, hi) = ring.iter().fold(([f64::MAX; 2], [f64::MIN; 2]), |(lo, hi), q| ([lo[0].min(q[0]), lo[1].min(q[1])], [hi[0].max(q[0]), hi[1].max(q[1])]));
        let index = |v: f64, o: f64, n: usize| (((v - o) / h.cell).floor().max(0.0) as usize).min(n - 1);
        let (c0, c1) = (index(lo[0], h.origin.0, h.cols), index(hi[0], h.origin.0, h.cols) + 1);
        let (r0, r1) = (index(lo[1], h.origin.1, h.rows), index(hi[1], h.origin.1, h.rows) + 1);
        let (w, n) = (c1.min(h.cols) - c0 + 2, r1.min(h.rows) - r0 + 2);
        let sub = |a: usize, b: usize| (c0 + a).checked_sub(1).zip((r0 + b).checked_sub(1)).filter(|&(c, r)| c < h.cols && r < h.rows);
        let wet: Vec<bool> = (0..w * n)
            .map(|k| sub(k % w, k / w).is_some_and(|(c, r)| apex_track::scenery::point_in_polygon(&ring, h.origin.0 + c as f64 * h.cell, h.origin.1 + r as f64 * h.cell)))
            .collect();
        let shore = steps_to_dry(&wet, w, n);
        for k in (0..w * n).filter(|&k| wet[k]) {
            let Some((c, r)) = sub(k % w, k / w) else { continue };
            let at = r * h.cols + c;
            let depth = (BED_SHORE + BED_SLOPE * f64::from(shore[k]) * h.cell).min(BED_DEEPEST);
            let bed = ((p.level - depth - frame.2) * h.fade(at) / HEIGHT_SCALE).round().clamp(0.0, f64::from(i16::MAX)) as i16;
            if bed < h.z[at] {
                h.z[at] = bed;
                cells += 1;
                deepest = deepest.max(depth);
            }
        }
    }
    format!("ponds: their beds carved into the ground at {cells} samples, {BED_SHORE} m under the water at the shore and {BED_SLOPE} m deeper a metre out, {deepest:.1} m at the most")
}

fn steps_to_dry(wet: &[bool], w: usize, n: usize) -> Vec<u32> {
    let mut d: Vec<u32> = wet.iter().map(|&x| if x { u32::MAX } else { 0 }).collect();
    let mut queue: std::collections::VecDeque<usize> = (0..w * n).filter(|&k| !wet[k]).collect();
    while let Some(k) = queue.pop_front() {
        let (c, r) = (k % w, k / w);
        for (ok, j) in [(c > 0, k.wrapping_sub(1)), (c + 1 < w, k + 1), (r > 0, k.wrapping_sub(w)), (r + 1 < n, k + w)] {
            if ok && d[j] == u32::MAX {
                d[j] = d[k] + 1;
                queue.push_back(j);
            }
        }
    }
    d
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
        assert!((apex_track::scenery::polygon_area(&p.outline) - p.area).abs() < 1.0, "{:?}", p.outline);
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
        assert!(report.contains("at 100 samples"), "{report}");
    }
}
