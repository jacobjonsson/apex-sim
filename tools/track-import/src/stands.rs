use crate::geotiff::{Photo, Raster};
use crate::scenery::FoundBuilding;
use crate::shadows::{self, Caster, Fit, Ground, Ray, Spread, Sun, Why};
use apex_track::Track;
use apex_track::scenery::{BuildingKind, point_in_polygon, polygon_area};
use serde::Deserialize;
use std::fmt::Write as _;

const RAISED: f64 = 2.5;
const IN_DSM: f64 = 0.5;
const HEIGHT_PERCENTILE: f64 = 0.9;
const FRONT: f64 = 2.0;
const RAKE: f64 = 0.5;
const BACK_RAIL: f64 = 1.1;
const SAME: f64 = 0.5;
const PIXEL: f64 = 0.5;
const GRID: f64 = 10.0;
const REFERENCE_HEIGHT: f64 = 3.0;
const REFERENCE_AREA: f64 = 150.0;
const REFERENCE_TREE: f64 = 12.0;
const REFERENCES: usize = 30;
const TREES: usize = 12;
const WINDOW_PER_METRE: f64 = 2.5;
const WINDOW_REACH: f64 = 45.0;
const WINDOW_PAD: f64 = 5.0;
const MIN_SCORE: f64 = 0.3;
const ELEVATIONS: [f64; 2] = [10.0, 65.0];
const UNMODELLED_REACH: f64 = 30.0;
const UNMODELLED_BEARINGS: [f64; 7] = [90.0, 105.0, 120.0, 135.0, 150.0, 165.0, 180.0];
const TALLEST: f64 = 30.0;
const PER_METRE_REACH: f64 = 2.0;
const MIN_RAYS: usize = 5;
const MIN_READ_SHARE: f64 = 0.25;
const QUARTILE_SPAN: f64 = 0.15;
const QUARTILE_FLOOR: f64 = 2.0;
const OUTLINE_SEEK: f64 = 6.0;
const STAND_HEIGHTS: [f64; 2] = [8.0, 25.0];
const MIN_RAKE: f64 = 0.3;
const BLOCK_HEIGHTS: [f64; 2] = [2.5, 20.0];

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    #[default]
    Grandstand,
    Block,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Def {
    pub name: String,
    #[serde(default)]
    pub kind: Kind,
    pub corners: Vec<[f64; 2]>,
    #[serde(default)]
    pub roof: bool,
    pub height: Option<f64>,
}

#[derive(Debug, Clone)]
pub struct Stand {
    pub name: String,
    pub building: FoundBuilding,
    pub raised: f64,
    pub dsm_height: f64,
    pub source: Source,
    pub colour: [u8; 3],
    pub area: f64,
    pub size: [f64; 2],
    pub at: (f64, f64),
    pub on_track: Vec<[f64; 2]>,
    pub estimate: (f64, Source),
    pub shadow: Option<Spread>,
    pub rays: Vec<Ray>,
    pub unread: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    Dsm,
    Shadow,
    Recipe,
    Rake,
}

impl Source {
    pub fn note(self, height: f64) -> String {
        match self {
            Self::Dsm => format!("in the surface model, {height:.1} m"),
            Self::Shadow => format!("not in the surface model (put up for the race): {height:.1} m from its shadow on the 2024 photo"),
            Self::Recipe => format!("not in the surface model (put up for the race): {height:.1} m [est]"),
            Self::Rake => format!("not in the surface model (put up for the race): {height:.1} m from its depth and rake [est]"),
        }
    }

    fn short(self) -> &'static str {
        match self {
            Self::Dsm => "surface model",
            Self::Shadow => "shadow",
            Self::Recipe => "recipe [est]",
            Self::Rake => "rake [est]",
        }
    }
}

pub struct Reference {
    pub name: String,
    pub tree: bool,
    pub height: f64,
    pub fit: Option<Fit>,
    pub per_metre: Option<f64>,
    pub check: Option<Spread>,
}

pub struct SunFit {
    pub sun: Option<Sun>,
    pub bearing: Option<Spread>,
    pub per_metre: Option<Spread>,
    pub references: Vec<Reference>,
}

pub struct Inputs<'a> {
    pub dtm: &'a Raster,
    pub dsm: &'a Raster,
    pub photo: Option<&'a Photo>,
    pub origin: (f64, f64),
    pub track: &'a Track,
}

pub fn measure(i: &Inputs, defs: &[Def], sun: Option<&Sun>) -> Vec<Stand> {
    let grid_footprints: Vec<&Vec<[f64; 2]>> = defs.iter().filter(|d| d.corners.len() >= 3).map(|d| &d.corners).collect();
    defs.iter()
        .filter(|d| d.corners.len() >= 3)
        .map(|d| {
            let mut fp: Vec<[f64; 2]> = d.corners.iter().map(|c| [c[0] - i.origin.0, c[1] - i.origin.1]).collect();
            if polygon_area(&fp) < 0.0 {
                fp.reverse();
            }
            let area = polygon_area(&fp);
            let (_, _, half) = apex_track::scenery::min_area_rect(&fp).unwrap_or(([0.0; 2], [1.0, 0.0], [0.0; 2]));
            let size = [2.0 * half[0].min(half[1]), 2.0 * half[0].max(half[1])];
            let mut h = Vec::new();
            let mut cells = 0usize;
            let (lo, hi) = bounds(&fp);
            let mut y = lo[1] + 0.25;
            while y < hi[1] {
                let mut x = lo[0] + 0.25;
                while x < hi[0] {
                    if point_in_polygon(&fp, x, y) {
                        cells += 1;
                        let (e, n) = (x + i.origin.0, y + i.origin.1);
                        if let (Some(s), Some(t)) = (i.dsm.sample(e, n), i.dtm.sample(e, n)) {
                            h.push((s - t).max(0.0));
                        }
                    }
                    x += 0.5;
                }
                y += 0.5;
            }
            h.sort_by(f64::total_cmp);
            let raised = h.iter().filter(|&&v| v > RAISED).count() as f64 / cells.max(1) as f64;
            let dsm_height = if h.is_empty() { 0.0 } else { h[((h.len() - 1) as f64 * HEIGHT_PERCENTILE).round() as usize] };
            let estimate = match d.height {
                Some(v) => (v, Source::Recipe),
                None => (FRONT + RAKE * size[0] + BACK_RAIL, Source::Rake),
            };
            let others: Vec<Vec<[f64; 2]>> = grid_footprints.iter().filter(|o| ***o != d.corners).map(|o| (*o).clone()).collect();
            let (rays, shadow, unread) = match (sun, i.photo) {
                (Some(sun), Some(photo)) => cast(i, photo, sun, d, &fp, &others),
                _ => (Vec::new(), None, Some("no sun or photo".to_string())),
            };
            let (height, source) = if raised >= IN_DSM {
                (dsm_height, Source::Dsm)
            } else if let Some(s) = shadow.filter(|_| unread.is_none()) {
                (s.median, Source::Shadow)
            } else {
                estimate
            };
            let colour = i.photo.map_or([128; 3], |p| median_colour(p, &fp, i.origin));
            let n = fp.len() as f64;
            let centre = fp.iter().fold(apex_core::math::Vec3::ZERO, |a, p| a + apex_core::math::Vec3::new(p[0] / n, p[1] / n, 0.0));
            let loc = i.track.locate(centre, None);
            let on_track: Vec<[f64; 2]> = fp.iter().filter(|p| i.track.on_mesh(p[0], p[1])).copied().collect();
            let kind = match d.kind {
                Kind::Grandstand => BuildingKind::Grandstand,
                Kind::Block => BuildingKind::Block,
            };
            let roof = d.kind == Kind::Block || d.roof;
            let seen = (d.kind == Kind::Block || !d.roof).then_some(colour);
            Stand {
                name: d.name.clone(),
                building: FoundBuilding { kind, height, footprint: fp, mapped: false, roof, colour: seen, note: None },
                raised,
                dsm_height,
                source,
                colour,
                area,
                size,
                at: (loc.s, loc.offset),
                on_track,
                estimate,
                shadow,
                rays,
                unread,
            }
        })
        .collect()
}

fn cast(i: &Inputs, photo: &Photo, sun: &Sun, d: &Def, fp: &[[f64; 2]], others: &[Vec<[f64; 2]>]) -> (Vec<Ray>, Option<Spread>, Option<String>) {
    let g = Ground { dtm: i.dtm, dsm: i.dsm, photo };
    let grid_fp: Vec<[f64; 2]> = fp.iter().map(|p| [p[0] + i.origin.0, p[1] + i.origin.1]).collect();
    let reach = sun.per_metre * TALLEST + 2.0;
    let (rays, heights) = match d.kind {
        Kind::Block => run(&g, sun, &Caster { footprint: &grid_fp, others, front: 0.0, share: |_| 1.0, reach, seek: 0.0 }),
        Kind::Grandstand => {
            let Some((c, axis, half)) = apex_track::scenery::min_area_rect(&grid_fp) else {
                return (Vec::new(), None, Some("no footprint".into()));
            };
            let (depth_axis, half_depth) = if half[0] < half[1] { (axis, half[0]) } else { ([-axis[1], axis[0]], half[1]) };
            let off = |sign: f64| {
                let p = [c[0] + sign * depth_axis[0] * half_depth - i.origin.0, c[1] + sign * depth_axis[1] * half_depth - i.origin.1];
                i.track.locate(apex_core::math::Vec3::new(p[0], p[1], 0.0), None).offset.abs()
            };
            let towards_track = if off(1.0) < off(-1.0) { depth_axis } else { [-depth_axis[0], -depth_axis[1]] };
            let share = |p: [f64; 2]| {
                let u = (p[0] - c[0]) * towards_track[0] + (p[1] - c[1]) * towards_track[1];
                ((half_depth - u) / (2.0 * half_depth)).clamp(0.0, 1.0)
            };
            run(&g, sun, &Caster { footprint: &grid_fp, others, front: FRONT, share, reach, seek: OUTLINE_SEEK })
        }
    };
    let s = shadows::spread(&heights);
    let edges = rays.iter().filter(|r| r.why != Why::NoEdge).count();
    let depth = apex_track::scenery::min_area_rect(fp).map_or(0.0, |(_, _, h)| 2.0 * h[0].min(h[1]));
    let range = if d.kind == Kind::Block { BLOCK_HEIGHTS } else { STAND_HEIGHTS };
    let unread = match s {
        None if rays.is_empty() => Some("no ray crosses it".to_string()),
        None => Some(format!("no ray read: {}", why_counts(&rays))),
        Some(s) if s.count < MIN_RAYS => Some(format!("{} rays read, fewer than {MIN_RAYS}: {}", s.count, why_counts(&rays))),
        Some(s) if (s.count as f64) < MIN_READ_SHARE * edges as f64 => Some(format!("only {} of {edges} shadow edges read: {}", s.count, why_counts(&rays))),
        Some(s) if s.high - s.low > (QUARTILE_SPAN * s.median).max(QUARTILE_FLOOR) => Some(format!("rays disagree: quartiles {:.1}..{:.1} m", s.low, s.high)),
        Some(s) if d.kind == Kind::Grandstand && implied_rake(s.median, depth) < MIN_RAKE => Some(format!("{:.1} m over its {depth:.1} m depth is a rake of {:.2} m a metre, shallower than seating ({MIN_RAKE})", s.median, implied_rake(s.median, depth))),
        Some(s) if !(range[0]..=range[1]).contains(&s.median) => Some(format!("{:.1} m is outside {:.1}..{:.1} m", s.median, range[0], range[1])),
        Some(_) => None,
    };
    (rays, s, unread)
}

fn implied_rake(height: f64, depth: f64) -> f64 {
    (height - FRONT - BACK_RAIL) / depth.max(1.0)
}

fn run<F: Fn([f64; 2]) -> f64>(g: &Ground, sun: &Sun, c: &Caster<F>) -> (Vec<Ray>, Vec<f64>) {
    let rays = shadows::rays(g, sun, c);
    let heights = rays.iter().filter_map(|r| r.height).collect();
    (rays, heights)
}

fn why_counts(rays: &[Ray]) -> String {
    let n = |w: Why| rays.iter().filter(|r| r.why == w).count();
    format!(
        "{} rays: {} read, {} no shadow edge, {} cut by something in the surface model, {} onto another traced footprint, {} the front row's shadow only",
        rays.len(),
        n(Why::Read),
        n(Why::NoEdge),
        n(Why::Obstacle),
        n(Why::OnAnother),
        n(Why::FrontRow)
    )
}

pub fn sun(i: &Inputs, buildings: &[FoundBuilding], trees: &[[f64; 4]], traced: &[Def]) -> SunFit {
    let Some(photo) = i.photo else {
        return SunFit { sun: None, bearing: None, per_metre: None, references: Vec::new() };
    };
    let in_photo = |p: &[f64; 2]| photo.at(p[0] + i.origin.0, p[1] + i.origin.1).is_some();
    let mut picked: Vec<(String, bool, f64, Vec<[f64; 2]>)> = buildings
        .iter()
        .filter(|b| b.mapped && b.height >= REFERENCE_HEIGHT && polygon_area(&b.footprint) >= REFERENCE_AREA && b.footprint.iter().all(in_photo))
        .map(|b| (b.note.clone().unwrap_or_else(|| place(i, &b.footprint, "building")), false, b.height, b.footprint.clone()))
        .collect();
    picked.sort_by(|a, b| b.2.total_cmp(&a.2));
    picked.truncate(REFERENCES);
    let mut tall: Vec<&[f64; 4]> = trees.iter().filter(|t| t[2] >= REFERENCE_TREE && in_photo(&[t[0], t[1]])).collect();
    tall.sort_by(|a, b| b[2].total_cmp(&a[2]));
    for t in tall.into_iter().take(TREES) {
        let r = t[3];
        let fp = vec![[t[0] - r, t[1] - r], [t[0] + r, t[1] - r], [t[0] + r, t[1] + r], [t[0] - r, t[1] + r]];
        picked.push((place(i, &fp, "tree"), true, t[2], fp));
    }
    let g = Ground { dtm: i.dtm, dsm: i.dsm, photo };
    let zones = Zones::of(traced);
    let fits: Vec<Option<Fit>> = std::thread::scope(|scope| {
        let jobs: Vec<_> = picked
            .iter()
            .map(|(_, _, h, fp)| {
                let (g, zones) = (&g, &zones);
                scope.spawn(move || {
                    let (lo, hi) = bounds(fp);
                    let pad = (WINDOW_PER_METRE * h).min(WINDOW_REACH) + WINDOW_PAD;
                    shadows::fit(g, [lo[0] + i.origin.0 - pad, lo[1] + i.origin.1 - pad], [hi[0] + i.origin.0 + pad, hi[1] + i.origin.1 + pad], |p| zones.contains(p))
                })
            })
            .collect();
        jobs.into_iter().map(|j| j.join().ok().flatten()).collect()
    });
    let good: Vec<&Fit> = fits.iter().zip(&picked).filter(|(_, p)| !p.1).filter_map(|(f, _)| f.as_ref()).filter(|f| usable(f)).collect();
    let bearing = shadows::spread(&good.iter().map(|f| f.sun.bearing).collect::<Vec<_>>());
    let area_per_metre = shadows::spread(&good.iter().map(|f| f.sun.per_metre).collect::<Vec<_>>());
    let Some(first) = bearing.zip(area_per_metre).map(|(b, k)| Sun { bearing: b.median, per_metre: k.median }) else {
        let references = picked.into_iter().zip(fits).map(|((name, tree, height, _), fit)| Reference { name, tree, height, fit, per_metre: None, check: None }).collect();
        return SunFit { sun: None, bearing, per_metre: None, references };
    };
    let reach = PER_METRE_REACH * TALLEST;
    let lengths: Vec<Vec<([f64; 2], f64)>> = picked
        .iter()
        .map(|(_, tree, _, fp)| {
            if *tree {
                return Vec::new();
            }
            let grid_fp: Vec<[f64; 2]> = fp.iter().map(|p| [p[0] + i.origin.0, p[1] + i.origin.1]).collect();
            let (rays, _) = run(&g, &first, &Caster { footprint: &grid_fp, others: &[], front: 0.0, share: |_| 1.0, reach, seek: 0.0 });
            rays.iter().filter(|r| r.why == Why::Read).filter_map(|r| r.to.map(|to| (r.from, (to[0] - r.from[0]).hypot(to[1] - r.from[1])))).collect()
        })
        .collect();
    let calibrated: Vec<Option<f64>> = std::thread::scope(|scope| {
        let jobs: Vec<_> = lengths
            .iter()
            .map(|l| {
                let g = &g;
                scope.spawn(move || if l.len() < MIN_RAYS { None } else { shadows::calibrate(g, first.bearing, l, reach) })
            })
            .collect();
        jobs.into_iter().map(|j| j.join().ok().flatten()).collect()
    });
    let per_metre = shadows::spread(&calibrated.iter().flatten().copied().collect::<Vec<_>>());
    let sun = Sun { bearing: first.bearing, per_metre: per_metre.map_or(first.per_metre, |k| k.median) };
    let references = picked
        .into_iter()
        .zip(fits)
        .zip(calibrated)
        .zip(&lengths)
        .map(|((((name, tree, height, _), fit), k), l)| {
            let misses: Vec<f64> = l.iter().filter_map(|(from, len)| Some(len - shadows::surface_end(&g, &sun, *from, reach)?)).collect();
            Reference { name, tree, height, fit, per_metre: k, check: shadows::spread(&misses) }
        })
        .collect();
    SunFit { sun: Some(sun), bearing, per_metre: per_metre.or(area_per_metre), references }
}

struct Zones {
    footprints: Vec<Vec<[f64; 2]>>,
    boxes: Vec<[f64; 4]>,
}

impl Zones {
    fn of(traced: &[Def]) -> Self {
        let footprints: Vec<Vec<[f64; 2]>> = traced.iter().filter(|d| d.corners.len() >= 3).map(|d| d.corners.clone()).collect();
        let boxes = footprints
            .iter()
            .map(|fp| {
                let (lo, hi) = bounds(fp);
                [lo[0] - UNMODELLED_REACH, lo[1] - UNMODELLED_REACH, hi[0] + UNMODELLED_REACH, hi[1] + UNMODELLED_REACH]
            })
            .collect();
        Self { footprints, boxes }
    }

    fn contains(&self, p: [f64; 2]) -> bool {
        self.footprints.iter().zip(&self.boxes).filter(|(_, b)| p[0] >= b[0] && p[1] >= b[1] && p[0] <= b[2] && p[1] <= b[3]).any(|(fp, _)| {
            UNMODELLED_BEARINGS.iter().any(|b| {
                let (sin, cos) = b.to_radians().sin_cos();
                (0..=UNMODELLED_REACH as usize).any(|t| point_in_polygon(fp, p[0] + sin * t as f64, p[1] + cos * t as f64))
            })
        })
    }
}

fn usable(f: &Fit) -> bool {
    f.score >= MIN_SCORE && (ELEVATIONS[0]..=ELEVATIONS[1]).contains(&f.sun.elevation()) && !f.at_edge
}

fn place(i: &Inputs, fp: &[[f64; 2]], what: &str) -> String {
    let n = fp.len() as f64;
    let (x, y) = fp.iter().fold((0.0, 0.0), |a, p| (a.0 + p[0] / n, a.1 + p[1] / n));
    let loc = i.track.locate(apex_core::math::Vec3::new(x, y, 0.0), None);
    format!("{what} at s {:.0} m, {:+.0} m (E {:.0}, N {:.0})", loc.s, loc.offset, x + i.origin.0, y + i.origin.1)
}

pub fn replaced(stands: &[Stand], buildings: &[FoundBuilding]) -> (Vec<usize>, Vec<Vec<usize>>) {
    let mut per = vec![Vec::new(); stands.len()];
    let mut keep = Vec::new();
    for (k, b) in buildings.iter().enumerate() {
        let inside = |fp: &[[f64; 2]]| {
            let (lo, hi) = bounds(&b.footprint);
            let (mut n, mut m) = (0usize, 0usize);
            let mut y = lo[1] + 0.25;
            while y < hi[1] {
                let mut x = lo[0] + 0.25;
                while x < hi[0] {
                    if point_in_polygon(&b.footprint, x, y) {
                        n += 1;
                        m += usize::from(point_in_polygon(fp, x, y));
                    }
                    x += 0.5;
                }
                y += 0.5;
            }
            n > 0 && m as f64 > SAME * n as f64
        };
        match stands.iter().position(|s| inside(&s.building.footprint)) {
            Some(s) => per[s].push(k),
            None => keep.push(k),
        }
    }
    (keep, per)
}

fn bounds(fp: &[[f64; 2]]) -> ([f64; 2], [f64; 2]) {
    fp.iter().fold(([f64::MAX; 2], [f64::MIN; 2]), |(lo, hi), p| ([lo[0].min(p[0]), lo[1].min(p[1])], [hi[0].max(p[0]), hi[1].max(p[1])]))
}

fn median_colour(p: &Photo, fp: &[[f64; 2]], origin: (f64, f64)) -> [u8; 3] {
    let (lo, hi) = bounds(fp);
    let mut ch: [Vec<u8>; 3] = Default::default();
    let mut y = lo[1] + 0.1;
    while y < hi[1] {
        let mut x = lo[0] + 0.1;
        while x < hi[0] {
            if point_in_polygon(fp, x, y)
                && edge_distance(fp, x, y) > 1.0
                && let Some(c) = p.at(x + origin.0, y + origin.1)
            {
                for k in 0..3 {
                    ch[k].push(c[k]);
                }
            }
            x += 0.2;
        }
        y += 0.2;
    }
    std::array::from_fn(|k| {
        let v = &mut ch[k];
        v.sort_unstable();
        v.get(v.len() / 2).copied().unwrap_or(128)
    })
}

fn edge_distance(p: &[[f64; 2]], x: f64, y: f64) -> f64 {
    let n = p.len();
    (0..n)
        .map(|i| {
            let (a, b) = (p[i], p[(i + 1) % n]);
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let t = (((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy).max(1e-12)).clamp(0.0, 1.0);
            (a[0] + t * dx - x).hypot(a[1] + t * dy - y)
        })
        .fold(f64::INFINITY, f64::min)
}

pub fn text(stands: &[Stand], replaced: &[Vec<usize>], mapped: &[(String, f64, f64)], sun: &SunFit) -> String {
    let mut t = String::from("Grandstands and the paddock's buildings (APE-359)\n\n");
    let _ = writeln!(t, "Mapped grandstands (OpenStreetMap building=grandstand), heights from the surface model:");
    for (name, h, area) in mapped {
        let _ = writeln!(t, "  {name}: {h:.1} m, {area:.0} m^2");
    }
    let _ = writeln!(t, "\nTraced on the aerial photo (name, where along the lap and left of it, kind, area, depth x length, raised in the surface model, height and where from, photo colour, mapped buildings it replaces):");
    for (s, r) in stands.iter().zip(replaced) {
        let kind = match (s.building.kind, s.building.roof) {
            (BuildingKind::Grandstand, true) => "stand, roofed",
            (BuildingKind::Grandstand, false) => "stand, open",
            _ => "building",
        };
        let from = s.source.short();
        let _ = writeln!(
            t,
            "  {:<28} s {:>4.0} m {:>+5.0} m  {:<14} {:>6.0} m^2 {:>5.1} x {:>5.1} m  raised {:>3.0} % ({:>4.1} m)  {:>4.1} m {:<14} rgb {:?}  replaces {}{}",
            s.name,
            s.at.0,
            s.at.1,
            kind,
            s.area,
            s.size[0],
            s.size[1],
            100.0 * s.raised,
            s.dsm_height,
            s.building.height,
            from,
            s.colour,
            r.len(),
            if s.on_track.is_empty() { String::new() } else { format!("  CORNERS ON THE TRACK'S MESH (left out by the sim): {:?}", s.on_track) }
        );
    }
    shadow_text(&mut t, stands, sun);
    let open: Vec<&Stand> = stands.iter().filter(|s| s.building.kind == BuildingKind::Grandstand).collect();
    let _ = writeln!(
        t,
        "\n{} stands traced, {:.0} m^2; {} in the surface model; {} buildings, {:.0} m^2",
        open.len(),
        open.iter().map(|s| s.area).sum::<f64>(),
        stands.iter().filter(|s| s.source == Source::Dsm).count(),
        stands.len() - open.len(),
        stands.iter().filter(|s| s.building.kind == BuildingKind::Block).map(|s| s.area).sum::<f64>()
    );
    t
}

fn shadow_text(t: &mut String, stands: &[Stand], sun: &SunFit) {
    let _ = writeln!(t, "\nThe sun on the 2024 photo (APE-368), from the shadows of things the surface model gives the height of: per object, the bearing and shadow length a metre of height that best split the photo's ground into shade and sun as the surface model casts it (the score is that split's point-biserial correlation with the photo's brightness; {MIN_SCORE} or more counts), and the length a metre that makes the shadows on the photo (rays from the mapped footprint, as for the stands) end where the surface model casts them. The sun: the bearing from the first, the length a metre from the second (the first where none):");
    for r in &sun.references {
        let fit = r.fit.map_or("no fit".to_string(), |f| format!("bearing {:>5.1} deg, {:.2} m a metre (elevation {:>4.1} deg), score {:.2} over {} pixels{}", f.sun.bearing, f.sun.per_metre, f.sun.elevation(), f.score, f.pixels, if r.tree { " [a tree: not used]" } else if usable(&f) { "" } else { " [left out]" }));
        let check = match (r.tree, r.check) {
            (true, _) => String::new(),
            (false, Some(c)) => format!(
                "; its shadow's length on the photo {}; at the sun found, {:+.1} m past the surface model's (quartiles {:+.1}..{:+.1}, {} rays)",
                r.per_metre.map_or("not calibrated".to_string(), |k| format!("{k:.2} m a metre")),
                c.median,
                c.low,
                c.high,
                c.count
            ),
            (false, None) => "; its shadow not read".to_string(),
        };
        let _ = writeln!(t, "  {:<60} {:>4.1} m  {fit}{check}", r.name, r.height);
    }
    match (sun.sun, sun.bearing, sun.per_metre) {
        (Some(s), Some(b), Some(k)) => {
            let _ = writeln!(
                t,
                "  the sun: bearing {:.1} deg (quartiles {:.1}..{:.1}, {} objects), {:.2} m of shadow a metre (quartiles {:.2}..{:.2}, {} objects), elevation {:.1} deg",
                s.bearing,
                b.low,
                b.high,
                b.count,
                s.per_metre,
                k.low,
                k.high,
                k.count,
                s.elevation()
            );
        }
        _ => {
            let _ = writeln!(t, "  the sun: not found; the stands keep their estimates");
        }
    }
    let _ = writeln!(t, "\nHeights from the shadows (rays 1 m apart along the stand in the sun's direction, each from the footprint's back edge as the photo shows it (a stand's: the lit top's edge into the shade, sought up to {OUTLINE_SEEK:.0} m either side of the traced edge; a block's: its traced edge) to where the shade ends on the photo; a stand's top a plane from its {FRONT:.0} m front row to its back, so its height is the back's; blocks flat-roofed). Estimated, measured (median, quartiles, rays read of all), the photo's back edge past the traced one (median), the rake the measured height means, used:");
    for s in stands.iter().filter(|s| s.source != Source::Dsm) {
        let measured = s.shadow.map_or("     -                ".to_string(), |m| format!("{:>5.1} m ({:>4.1}..{:>4.1}) {:>3}/{:<3}", m.median, m.low, m.high, m.count, s.rays.len()));
        let shift = shadows::spread(&s.rays.iter().filter(|r| r.why == Why::Read).filter_map(|r| r.shift).collect::<Vec<_>>()).map_or("      ".to_string(), |m| format!("{:>+5.1} m", m.median));
        let rake = match (s.building.kind, s.shadow) {
            (BuildingKind::Grandstand, Some(m)) => format!("rake {:>4.2}", implied_rake(m.median, s.size[0])),
            _ => "         ".to_string(),
        };
        let why = s.unread.as_ref().map_or(String::new(), |u| format!("  not used: {u}"));
        let _ = writeln!(t, "  {:<48} {:>5.1} m {:<13} {measured}  edge {shift}  {rake}  {:>5.1} m {}{why}", s.name, s.estimate.0, s.estimate.1.short(), s.building.height, s.source.short());
    }
    let _ = writeln!(t, "stands.png draws each ray: yellow where read, orange where left out (its end magenta), a red dot where no shadow edge was found.");
}

pub fn overview(i: &Inputs, stands: &[Stand], buildings: &[FoundBuilding]) -> Option<(usize, usize, Vec<u8>, [f64; 2])> {
    let p = i.photo?;
    let x0 = ((p.origin.0 - i.origin.0) / GRID).ceil() * GRID;
    let y1 = ((p.origin.1 - i.origin.1) / GRID).floor() * GRID;
    let x1 = ((p.origin.0 + p.cols as f64 * p.pixel - i.origin.0) / GRID).floor() * GRID;
    let y0 = ((p.origin.1 - p.rows as f64 * p.pixel - i.origin.1) / GRID).ceil() * GRID;
    let (w, h) = (((x1 - x0) / PIXEL) as usize, ((y1 - y0) / PIXEL) as usize);
    let mut img = vec![0u8; 3 * w * h];
    for r in 0..h {
        for c in 0..w {
            let (x, y) = (x0 + (c as f64 + 0.5) * PIXEL, y1 - (r as f64 + 0.5) * PIXEL);
            let mut rgb = p.at(x + i.origin.0, y + i.origin.1).unwrap_or([0; 3]);
            let step = (GRID / PIXEL) as usize;
            let on = |k: usize, every: usize| k.is_multiple_of(every * step);
            if on(c, 5) || on(r, 5) {
                rgb = [255, 255, 255];
            } else if on(c, 1) || on(r, 1) {
                rgb = rgb.map(|v| v / 2 + 90);
            }
            let k = 3 * (r * w + c);
            img[k..k + 3].copy_from_slice(&rgb);
        }
    }
    let mut put = |x: f64, y: f64, rgb: [u8; 3]| {
        let (c, r) = (((x - x0) / PIXEL).floor(), ((y1 - y) / PIXEL).floor());
        if c >= 0.0 && r >= 0.0 && (c as usize) < w && (r as usize) < h {
            let k = 3 * (r as usize * w + c as usize);
            img[k..k + 3].copy_from_slice(&rgb);
        }
    };
    for s in i.track.stations() {
        for side in [-1.0, 1.0] {
            let d = side * s.half_width * s.bank.cos();
            put(s.centre.x + s.left.x * d, s.centre.y + s.left.y * d, [200, 0, 0]);
        }
    }
    let mut outline = |fp: &[[f64; 2]], rgb: [u8; 3]| {
        for k in 0..fp.len() {
            let (a, b) = (fp[k], fp[(k + 1) % fp.len()]);
            let n = ((b[0] - a[0]).hypot(b[1] - a[1]) / (0.5 * PIXEL)).ceil().max(1.0) as usize;
            for j in 0..=n {
                let t = j as f64 / n as f64;
                put(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, rgb);
            }
        }
    };
    for b in buildings {
        outline(&b.footprint, if b.kind == BuildingKind::Grandstand { [255, 0, 255] } else { [255, 40, 40] });
    }
    for s in stands {
        outline(&s.building.footprint, if s.source == Source::Dsm { [255, 230, 0] } else { [0, 230, 255] });
    }
    for r in stands.iter().flat_map(|s| &s.rays) {
        let a = [r.from[0] - i.origin.0, r.from[1] - i.origin.1];
        let Some(to) = r.to else {
            put(a[0], a[1], [255, 0, 0]);
            continue;
        };
        let b = [to[0] - i.origin.0, to[1] - i.origin.1];
        let rgb = if r.why == Why::Read { [255, 255, 0] } else { [255, 120, 0] };
        let n = ((b[0] - a[0]).hypot(b[1] - a[1]) / (0.5 * PIXEL)).ceil().max(1.0) as usize;
        for j in 0..=n {
            let t = j as f64 / n as f64;
            put(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, if j == n { [255, 0, 255] } else { rgb });
        }
    }
    Some((w, h, img, [x0, y1]))
}
