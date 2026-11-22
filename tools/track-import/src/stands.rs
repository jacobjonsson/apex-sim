use crate::geotiff::{Photo, Raster};
use crate::scenery::FoundBuilding;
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
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    Dsm,
    Recipe,
    Rake,
}

pub struct Inputs<'a> {
    pub dtm: &'a Raster,
    pub dsm: &'a Raster,
    pub photo: Option<&'a Photo>,
    pub origin: (f64, f64),
    pub track: &'a Track,
}

pub fn measure(i: &Inputs, defs: &[Def]) -> Vec<Stand> {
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
            let (height, source) = if raised >= IN_DSM {
                (dsm_height, Source::Dsm)
            } else if let Some(v) = d.height {
                (v, Source::Recipe)
            } else {
                (FRONT + RAKE * size[0] + BACK_RAIL, Source::Rake)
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
            }
        })
        .collect()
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

pub fn text(stands: &[Stand], replaced: &[Vec<usize>], mapped: &[(String, f64, f64)]) -> String {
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
        let from = match s.source {
            Source::Dsm => "surface model",
            Source::Recipe => "recipe [est]",
            Source::Rake => "rake [est]",
        };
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
    Some((w, h, img, [x0, y1]))
}
