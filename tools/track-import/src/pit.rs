use crate::geotiff::Raster;
use crate::osm::Way;
use serde::Deserialize;

type P = (f64, f64);

#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Hint {
    #[serde(default)]
    pub none: bool,
    pub ways: Option<Vec<u64>>,
    pub width: Option<f64>,
}

pub const DEFAULT_WIDTH: f64 = 10.0;
const END_BLEND: f64 = 20.0;
const END_TAPER: f64 = 25.0;
const END_INSET: f64 = 0.2;
const MEASURE_FROM_ENDS: f64 = 40.0;
const WIDTH_RANGE: (f64, f64) = (5.0, 20.0);
const PUSH_DILATE: f64 = 30.0;
const PUSH_SIGMA: f64 = 20.0;
const PUSH_FADE: f64 = 100.0;
pub const WALL_ROOM: f64 = 1.7;
pub const WALL_ROOM_MIN: f64 = 0.45;
const WALL_FACE: f64 = 0.15;
const BUILDING_CLEAR: f64 = 1.5;
const BARRIER_CLEAR: f64 = 0.3;
const MIN_WIDTH: f64 = 5.0;
const OUTLINE_SIGMA: f64 = 3.0;
const HEIGHT_SIGMA: f64 = 3.0;
const KNOT_EVERY: usize = 4;

fn is_pit(w: &Way) -> bool {
    let pit = matches!(w.tag("raceway"), Some("pit_lane" | "pitlane")) || w.tag("name").is_some_and(|n| n.to_ascii_lowercase().contains("pit"));
    pit && w.tag("disused") != Some("yes") && w.tag("abandoned") != Some("yes") && w.points.len() >= 2 && w.nodes.len() == w.points.len()
}

fn metres(a: (f64, f64), b: (f64, f64)) -> f64 {
    let lat = (0.5 * (a.0 + b.0)).to_radians();
    ((b.0 - a.0) * 111_195.0).hypot((b.1 - a.1) * 111_195.0 * lat.cos())
}

#[derive(Debug, Clone)]
pub struct Found {
    pub ways: Vec<u64>,
    pub points: Vec<(f64, f64)>,
    pub lines: Vec<String>,
}

pub fn find(ways: &[Way], lap_ways: &[u64], listed: Option<&[u64]>) -> Result<Option<Found>, String> {
    let name = |w: &Way| w.tag("name").unwrap_or("unnamed").to_string();
    if let Some(ids) = listed {
        let points = crate::osm::chain(ways, ids)?;
        let mut lines = vec![format!("pit lane: {} ways listed in the recipe", ids.len())];
        lines.extend(ids.iter().map(|&id| format!("  way {id} {}", ways.iter().find(|w| w.id == id).map_or("?".into(), name))));
        return Ok(Some(Found { ways: ids.to_vec(), points, lines }));
    }
    let lap_nodes: std::collections::HashSet<u64> = ways.iter().filter(|w| lap_ways.contains(&w.id)).flat_map(|w| w.nodes.iter().copied()).collect();
    if lap_nodes.is_empty() {
        return Err("pit lane: none of the lap's ways are in the outline file".into());
    }
    let pits: Vec<&Way> = ways.iter().filter(|w| is_pit(w) && !lap_ways.contains(&w.id)).collect();
    let oriented: Vec<(usize, bool)> = pits
        .iter()
        .enumerate()
        .flat_map(|(k, w)| {
            let both = w.tag("oneway") != Some("yes");
            std::iter::once((k, false)).chain(both.then_some((k, true)))
        })
        .collect();
    let first = |(k, rev): (usize, bool)| if rev { *pits[k].nodes.last().unwrap_or(&0) } else { pits[k].nodes[0] };
    let last = |(k, rev): (usize, bool)| if rev { pits[k].nodes[0] } else { *pits[k].nodes.last().unwrap_or(&0) };
    let length = |(k, _): (usize, bool)| pits[k].points.windows(2).map(|p| metres(p[0], p[1])).sum::<f64>();
    let mut best: Option<(f64, Vec<(usize, bool)>)> = None;
    let mut stack: Vec<Vec<(usize, bool)>> = oriented.iter().filter(|&&o| lap_nodes.contains(&first(o))).map(|&o| vec![o]).collect();
    while let Some(path) = stack.pop() {
        let end = last(*path.last().expect("never empty"));
        if lap_nodes.contains(&end) {
            let total: f64 = path.iter().map(|&o| length(o)).sum();
            if best.as_ref().is_none_or(|b| total > b.0) {
                best = Some((total, path));
            }
            continue;
        }
        if path.len() >= 20 {
            continue;
        }
        for &o in &oriented {
            if first(o) == end && !path.iter().any(|p| p.0 == o.0) {
                let mut next = path.clone();
                next.push(o);
                stack.push(next);
            }
        }
    }
    let Some((total, path)) = best else { return Ok(None) };
    let mut points: Vec<(f64, f64)> = Vec::new();
    for &(k, rev) in &path {
        let mut p = pits[k].points.clone();
        if rev {
            p.reverse();
        }
        let skip = usize::from(!points.is_empty());
        points.extend(p.into_iter().skip(skip));
    }
    let mut lines = vec![format!("pit lane: {} ways from lap node {} to lap node {}, {total:.0} m (OpenStreetMap)", path.len(), first(path[0]), last(path[path.len() - 1]))];
    lines.extend(path.iter().map(|&(k, rev)| format!("  way {} {}{}", pits[k].id, name(pits[k]), if rev { " (driven backwards)" } else { "" })));
    Ok(Some(Found { ways: path.iter().map(|&(k, _)| pits[k].id).collect(), points, lines }))
}

#[derive(Debug, Clone)]
pub struct Built {
    pub knots: Vec<[f64; 4]>,
    pub width: f64,
    pub width_source: String,
    pub centre: Vec<P>,
    pub lefts: Vec<P>,
    pub half: Vec<f64>,
    pub min_gap: Option<f64>,
    pub short: Option<f64>,
    pub report: Vec<String>,
}

pub struct Bounds<'a> {
    pub buildings: &'a [Vec<P>],
    pub barriers: &'a [Vec<P>],
    pub inner: &'a [Vec<P>],
}

pub struct Lap<'a> {
    pub stations: &'a [[f64; 5]],
    pub lift: &'a crate::elevation::Lift,
}

impl Lap<'_> {
    fn nearest(&self, p: P) -> (usize, f64) {
        self.stations
            .iter()
            .enumerate()
            .map(|(i, s)| (i, (s[0] - p.0).hypot(s[1] - p.1)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap_or((0, f64::INFINITY))
    }
}

pub fn build(points: &[P], dtm: &Raster, intensity: &crate::build::EdgeSource, lap: &Lap, origin: (f64, f64, f64), width_setting: Option<f64>, bounds: &Bounds) -> Result<Built, String> {
    let mut report = Vec::new();
    let mut centre = smooth_open(&resample_open(points, 1.0), OUTLINE_SIGMA);
    let m = centre.len();
    if m < 20 {
        return Err(format!("pit lane: only {m} m long"));
    }
    let ds = polyline_length(&centre) / (m - 1) as f64;
    let from_end = |k: usize| (k.min(m - 1 - k)) as f64 * ds;

    let mut ends = [0usize; 2];
    for (e, end) in [0, m - 1].into_iter().enumerate() {
        let (i, miss) = lap.nearest(centre[end]);
        ends[e] = i;
        let s = lap.stations[i];
        let delta = (s[0] - centre[end].0, s[1] - centre[end].1);
        for (k, c) in centre.iter_mut().enumerate() {
            let t = 1.0 - (k.abs_diff(end) as f64 * ds / END_BLEND).min(1.0);
            c.0 += delta.0 * t;
            c.1 += delta.1 * t;
        }
        report.push(format!("pit lane {}: moved {miss:.1} m onto the lap's centreline", ["entry", "exit"][e]));
    }
    let lefts = left_normals(&centre);

    let mut widths = Vec::new();
    let mut eligible = 0;
    for k in 0..m {
        if from_end(k) < MEASURE_FROM_ENDS {
            continue;
        }
        eligible += 1;
        let (p, l) = (centre[k], lefts[k]);
        let (Some(a), Some(b)) = (crate::build::intensity_edge(p, l, intensity), crate::build::intensity_edge(p, (-l.0, -l.1), intensity)) else { continue };
        if (WIDTH_RANGE.0..=WIDTH_RANGE.1).contains(&(a + b)) {
            widths.push(a + b);
        }
    }
    widths.sort_by(f64::total_cmp);
    let measured = !intensity.is_empty() && widths.len() >= 20 && widths.len() * 5 >= eligible;
    let (width, width_source) = match (width_setting, measured) {
        (Some(w), _) => (w, "the recipe's".to_string()),
        (None, true) => (
            widths[widths.len() / 2],
            format!(
                "measured in the {} at {:.0} % of the lane ({:.1} .. {:.1} m, 10/90 %)",
                intensity.what,
                100.0 * widths.len() as f64 / eligible.max(1) as f64,
                widths[widths.len() / 10],
                widths[widths.len() * 9 / 10]
            ),
        ),
        (None, false) => (DEFAULT_WIDTH, format!("the default (edges found at {} of {eligible} stations)", widths.len())),
    };

    let end_half = ends.map(|i| (0.5 * lap.stations[i][4] - END_INSET).max(1.5));
    let mut half: Vec<f64> = (0..m)
        .map(|k| {
            let taper = |e: usize, d: f64| end_half[e] + (0.5 * width - end_half[e]) * (d / END_TAPER).clamp(0.0, 1.0);
            (0.5 * width).min(taper(0, k as f64 * ds)).min(taper(1, (m - 1 - k) as f64 * ds))
        })
        .collect();

    let fade = PUSH_FADE.min(0.25 * ((m - 1) as f64 * ds - 2.0 * END_TAPER)).max(10.0);
    let mut pushed: f64 = 0.0;
    for _ in 0..3 {
        let raw: Vec<f64> = (0..m)
            .map(|k| {
                let (i, d) = lap.nearest(centre[k]);
                if d > 60.0 || from_end(k) < END_TAPER + fade {
                    return 0.0;
                }
                (0.5 * lap.stations[i][4] + room_from_lap(lap, i, centre[k], bounds.barriers) + half[k] - d).max(0.0)
            })
            .collect();
        let reach = (PUSH_DILATE / ds).round() as usize;
        let dilated: Vec<f64> = (0..m).map(|k| raw[k.saturating_sub(reach)..(k + reach + 1).min(m)].iter().copied().fold(0.0, f64::max)).collect();
        let push = smooth_values(&dilated, PUSH_SIGMA / ds);
        let mut moved = false;
        for k in 0..m {
            let t = ((from_end(k) - END_TAPER) / fade).clamp(0.0, 1.0);
            let p = push[k] * t * t * (3.0 - 2.0 * t);
            if p < 1e-3 {
                continue;
            }
            let (i, _) = lap.nearest(centre[k]);
            let (lx, ly) = (lap.stations[i][0], lap.stations[i][1]);
            let away = (centre[k].0 - lx, centre[k].1 - ly);
            let len = away.0.hypot(away.1).max(1e-9);
            centre[k] = (centre[k].0 + away.0 / len * p, centre[k].1 + away.1 / len * p);
            pushed = pushed.max(p);
            moved = true;
        }
        if !moved {
            break;
        }
    }

    let dirs: Vec<P> = (0..m)
        .map(|k| {
            let (i, _) = lap.nearest(centre[k]);
            let v = (centre[k].0 - lap.stations[i][0], centre[k].1 - lap.stations[i][1]);
            let len = v.0.hypot(v.1).max(1e-9);
            (v.0 / len, v.1 / len)
        })
        .collect();
    let away = |k: usize| dirs[k];
    let cut_to = |k: usize, hit: Option<f64>, clear: f64| match hit {
        Some(t) if t < half[k] + clear => (half[k] - 0.5 * (t - clear + half[k])).max(0.0),
        _ => 0.0,
    };
    let mut by_barrier = false;
    let outward: Vec<f64> = (0..m)
        .map(|k| {
            let dir = away(k);
            let building = cut_to(k, ray_to_lines(centre[k], dir, bounds.buildings, true), BUILDING_CLEAR);
            let barrier = if from_end(k) < END_TAPER { 0.0 } else { cut_to(k, ray_to_lines(centre[k], dir, bounds.barriers, false), BARRIER_CLEAR) };
            by_barrier |= barrier > building;
            building.max(barrier)
        })
        .collect();
    let on_lap: Vec<f64> = (0..m)
        .map(|k| {
            if from_end(k) < END_TAPER {
                return 0.0;
            }
            let (i, d) = lap.nearest(centre[k]);
            let lap_edge = 0.5 * (0.5 * lap.stations[i][4] + half[k] - d);
            let dir = away(k);
            let line = match ray_to_lines(centre[k], (-dir.0, -dir.1), bounds.inner, false) {
                Some(t) if t < half[k] => 0.5 * (half[k] - t),
                _ => 0.0,
            };
            lap_edge.max(line).max(0.0)
        })
        .collect();
    let reach = (5.0 / ds).round() as usize;
    let spread = |raw: &[f64]| {
        let dilated: Vec<f64> = (0..m).map(|k| raw[k.saturating_sub(reach)..(k + reach + 1).min(m)].iter().copied().fold(0.0, f64::max)).collect();
        smooth_values(&dilated, 3.0 / ds)
    };
    let (trim_out, trim_in) = (spread(&outward), spread(&on_lap));
    let (mut narrowed, mut off_lap): (f64, f64) = (0.0, 0.0);
    for k in 0..m {
        let out = trim_out[k].min(half[k] - 0.5 * MIN_WIDTH).max(0.0);
        let inn = trim_in[k].min(half[k] - out - 0.5 * MIN_WIDTH).max(0.0);
        if out + inn > 1e-3 {
            let dir = away(k);
            half[k] -= out + inn;
            centre[k] = (centre[k].0 + dir.0 * (inn - out), centre[k].1 + dir.1 * (inn - out));
            narrowed = narrowed.max(2.0 * out);
            off_lap = off_lap.max(2.0 * inn);
        }
    }
    if narrowed > 0.0 {
        let what = if by_barrier { format!("{BUILDING_CLEAR} m from mapped buildings and {BARRIER_CLEAR} m from the mapped walls and guard rails beyond it") } else { format!("{BUILDING_CLEAR} m from mapped buildings") };
        report.push(format!("pit lane: narrowed by up to {narrowed:.1} m to keep {what}"));
    }
    if off_lap > 0.0 {
        let line = if bounds.inner.is_empty() { "" } else { " or the line drawn for it" };
        report.push(format!("pit lane: its inner side trimmed by up to {off_lap:.1} m back to the lap's asphalt edge{line} past the first and last {END_TAPER} m"));
    }
    let to_wall: Vec<f64> = (0..m)
        .map(|k| {
            if from_end(k) < END_TAPER + fade || trim_in[k] > 1e-3 {
                return 0.0;
            }
            let (i, d) = lap.nearest(centre[k]);
            let room = room_from_lap(lap, i, centre[k], bounds.barriers);
            if room >= WALL_ROOM {
                return 0.0;
            }
            let near = d - half[k] - 0.5 * lap.stations[i][4];
            (near - room).min(width - 2.0 * half[k]).max(0.0)
        })
        .collect();
    let eroded: Vec<f64> = (0..m).map(|k| to_wall[k.saturating_sub(reach)..(k + reach + 1).min(m)].iter().copied().fold(f64::INFINITY, f64::min)).collect();
    let grow = smooth_values(&eroded, 3.0 / ds);
    let mut widened: f64 = 0.0;
    for k in 0..m {
        let g = grow[k].min(to_wall[k]);
        if g > 1e-3 {
            let dir = away(k);
            half[k] += 0.5 * g;
            centre[k] = (centre[k].0 - dir.0 * 0.5 * g, centre[k].1 - dir.1 * 0.5 * g);
            widened = widened.max(g);
        }
    }
    if widened > 0.0 {
        report.push(format!("pit lane: its inner side widened by up to {widened:.1} m to the face of the mapped wall between it and the lap"));
    }
    let lefts = left_normals(&centre);

    let mut z = Vec::with_capacity(m);
    for k in 0..m {
        let (p, l) = (centre[k], lefts[k]);
        let samples: Vec<f64> = [-1.5, -0.75, 0.0, 0.75, 1.5]
            .iter()
            .filter_map(|&d| {
                let (e, n) = (p.0 + l.0 * d, p.1 + l.1 * d);
                dtm.sample(e, n).map(|h| match lap.lift.at(e, n) {
                    Some(dz) => h + dz,
                    None => h,
                })
            })
            .collect();
        if samples.is_empty() {
            return Err(format!("pit lane: no LiDAR height at grid ({:.1}, {:.1})", p.0, p.1));
        }
        z.push(samples.iter().sum::<f64>() / samples.len() as f64);
    }
    let z = smooth_values(&z, HEIGHT_SIGMA.max(2.0 * dtm.pixel.0) / ds);

    let mut min_gap: Option<f64> = None;
    let mut short: Option<f64> = None;
    let mut by_wall = 0.0;
    let mut beside = 0.0;
    for k in 0..m {
        if from_end(k) < END_TAPER + fade {
            continue;
        }
        let (i, d) = lap.nearest(centre[k]);
        let gap = d - half[k] - 0.5 * lap.stations[i][4];
        if gap < 15.0 {
            let room = room_from_lap(lap, i, centre[k], bounds.barriers);
            beside += ds;
            if room < WALL_ROOM {
                by_wall += ds;
            }
            min_gap = Some(min_gap.map_or(gap, |g: f64| g.min(gap)));
            short = Some(short.map_or(gap - room, |g: f64| g.min(gap - room)));
        }
    }
    let length = polyline_length(&centre);
    report.push(format!("pit lane {length:.0} m, {width:.1} m wide ({width_source}), narrowing to {:.1} and {:.1} m where it leaves and rejoins the lap", 2.0 * end_half[0], 2.0 * end_half[1]));
    if let Some(g) = min_gap {
        report.push(format!(
            "pit lane: beside the lap for {beside:.0} m, its near edge {g:.1} m or more from the lap's asphalt ({WALL_ROOM} m for the lap's grass strip and the pit wall, or at the face of a mapped wall between them, for {by_wall:.0} m; pushed out up to {pushed:.1} m to make it)"
        ));
    }

    let mut ks: Vec<usize> = (0..m).step_by(KNOT_EVERY).collect();
    if ks.last() != Some(&(m - 1)) {
        if m - 1 - ks.last().copied().unwrap_or(0) < KNOT_EVERY / 2 {
            ks.pop();
        }
        ks.push(m - 1);
    }
    let knots = ks.iter().map(|&k| [centre[k].0 - origin.0, centre[k].1 - origin.1, z[k] - origin.2, 2.0 * half[k]]).collect();
    Ok(Built { knots, width, width_source, centre, lefts, half, min_gap, short, report })
}

fn room_from_lap(lap: &Lap, i: usize, p: P, walls: &[Vec<P>]) -> f64 {
    let s = lap.stations[i];
    let lap_half = 0.5 * s[4];
    let (dx, dy) = (p.0 - s[0], p.1 - s[1]);
    let len = dx.hypot(dy);
    if len < 1e-9 {
        return WALL_ROOM;
    }
    match ray_to_lines((s[0], s[1]), (dx / len, dy / len), walls, false) {
        Some(t) if t >= lap_half && t + WALL_FACE < lap_half + WALL_ROOM => (t + WALL_FACE - lap_half).max(WALL_ROOM_MIN),
        _ => WALL_ROOM,
    }
}

fn dist(a: P, b: P) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

fn polyline_length(p: &[P]) -> f64 {
    p.windows(2).map(|w| dist(w[0], w[1])).sum()
}

fn resample_open(poly: &[P], ds: f64) -> Vec<P> {
    let length = polyline_length(poly);
    let count = (length / ds).round().max(1.0) as usize;
    let step = length / count as f64;
    let mut out = Vec::with_capacity(count + 1);
    let (mut i, mut at) = (0, 0.0);
    for k in 0..count {
        let s = k as f64 * step;
        while i + 2 < poly.len() && at + dist(poly[i], poly[i + 1]) < s {
            at += dist(poly[i], poly[i + 1]);
            i += 1;
        }
        let seg = dist(poly[i], poly[i + 1]).max(1e-12);
        let f = ((s - at) / seg).clamp(0.0, 1.0);
        out.push((poly[i].0 + (poly[i + 1].0 - poly[i].0) * f, poly[i].1 + (poly[i + 1].1 - poly[i].1) * f));
    }
    out.push(poly[poly.len() - 1]);
    out
}

fn smooth_values(v: &[f64], sigma: f64) -> Vec<f64> {
    let n = v.len();
    let r = (3.0 * sigma).ceil() as usize;
    (0..n)
        .map(|i| {
            let r = r.min(i).min(n - 1 - i);
            let (mut sum, mut total) = (0.0, 0.0);
            for (j, value) in v.iter().enumerate().take(i + r + 1).skip(i - r) {
                let w = (-0.5 * ((j as f64 - i as f64) / sigma).powi(2)).exp();
                sum += w * value;
                total += w;
            }
            sum / total
        })
        .collect()
}

fn smooth_open(p: &[P], sigma: f64) -> Vec<P> {
    let x = smooth_values(&p.iter().map(|q| q.0).collect::<Vec<_>>(), sigma);
    let y = smooth_values(&p.iter().map(|q| q.1).collect::<Vec<_>>(), sigma);
    x.into_iter().zip(y).collect()
}

fn ray_to_lines(p: P, dir: P, lines: &[Vec<P>], closed: bool) -> Option<f64> {
    let mut best: Option<f64> = None;
    for line in lines {
        let segments = if closed { line.len() } else { line.len().saturating_sub(1) };
        for k in 0..segments {
            let (a, b) = (line[k], line[(k + 1) % line.len()]);
            let (ex, ey) = (b.0 - a.0, b.1 - a.1);
            let den = dir.0 * ey - dir.1 * ex;
            if den.abs() < 1e-12 {
                continue;
            }
            let (wx, wy) = (a.0 - p.0, a.1 - p.1);
            let t = (wx * ey - wy * ex) / den;
            let u = (wx * dir.1 - wy * dir.0) / den;
            if t > 0.0 && (0.0..=1.0).contains(&u) && best.is_none_or(|b| t < b) {
                best = Some(t);
            }
        }
    }
    best
}

fn left_normals(p: &[P]) -> Vec<P> {
    let n = p.len();
    (0..n)
        .map(|i| {
            let (a, b) = (p[i.saturating_sub(3)], p[(i + 3).min(n - 1)]);
            let (tx, ty) = (b.0 - a.0, b.1 - a.1);
            let len = tx.hypot(ty).max(1e-12);
            (-ty / len, tx / len)
        })
        .collect()
}


#[cfg(test)]
mod tests {
    use super::*;

    fn way(id: u64, nodes: &[u64], name: &str, oneway: bool) -> Way {
        let points = nodes.iter().map(|&n| (51.0 + n as f64 * 1e-4, 0.0)).collect();
        let mut tags = vec![("highway".to_string(), "raceway".to_string()), ("name".to_string(), name.to_string())];
        if oneway {
            tags.push(("oneway".into(), "yes".into()));
        }
        Way { id, nodes: nodes.to_vec(), points, tags }
    }

    #[test]
    fn finds_the_pit_lane_between_lap_nodes() {
        let mut disused = way(5, &[2, 30, 6], "Disused Pit Lane", true);
        disused.tags.push(("disused".into(), "yes".into()));
        let ways = vec![
            way(1, &[1, 2, 3, 4, 5, 6, 7, 8], "Main Straight", true),
            way(2, &[8, 9, 1], "Back", true),
            way(3, &[2, 20, 21], "Pit Lane", true),
            way(4, &[21, 22, 23, 6], "Pit Lane", true),
            way(6, &[22, 40], "Pit Lane", true),
            disused,
        ];
        let found = find(&ways, &[1, 2], None).unwrap().expect("a pit lane");
        assert_eq!(found.ways, [3, 4]);
        assert_eq!(found.points.len(), 6, "the joint is not repeated");
        assert!(find(&ways[..2], &[1, 2], None).unwrap().is_none());
    }

    #[test]
    fn open_helpers() {
        let p = resample_open(&[(0.0, 0.0), (10.0, 0.0), (10.0, 5.5)], 1.0);
        assert_eq!(p.first(), Some(&(0.0, 0.0)));
        assert_eq!(p.last(), Some(&(10.0, 5.5)));
        assert_eq!(p.len(), 17);
        let s = smooth_values(&[0.0, 1.0, 0.0, 1.0, 5.0], 1.0);
        assert_eq!((s[0], s[4]), (0.0, 5.0));
    }

    #[test]
    fn a_ray_meets_a_rail_only_along_it_and_a_building_all_round() {
        let rail = vec![vec![(-5.0, 4.0), (5.0, 4.0), (5.0, -4.0), (-5.0, -4.0)]];
        let up = ray_to_lines((0.0, 0.0), (0.0, 1.0), &rail, false);
        assert!(up.is_some_and(|t| (t - 4.0).abs() < 1e-9), "{up:?}");
        assert!(ray_to_lines((0.0, 0.0), (1.0, 0.0), &rail, false).is_some_and(|t| (t - 5.0).abs() < 1e-9));
        assert_eq!(ray_to_lines((0.0, 0.0), (-1.0, 0.0), &rail, false), None, "an open rail does not close back to its start");
        let closed = ray_to_lines((0.0, 0.0), (-1.0, 0.0), &rail, true);
        assert!(closed.is_some_and(|t| (t - 5.0).abs() < 1e-9), "a building's outline closes: {closed:?}");
    }

    #[test]
    fn the_lane_starts_at_a_walls_face_between_it_and_the_lap() {
        let lift = crate::elevation::Lift::none();
        let stations = [[0.0, 0.0, 0.0, 0.0, 12.0]];
        let lap = Lap { stations: &stations, lift: &lift };
        let lane = (0.0, -12.0);
        let wall_at = |y: f64| vec![vec![(-20.0, y), (20.0, y)]];
        let room = room_from_lap(&lap, 0, lane, &wall_at(-6.5));
        assert!((room - (0.5 + WALL_FACE)).abs() < 1e-9, "a wall 0.5 m off the asphalt: room {room:.2} m");
        assert_eq!(room_from_lap(&lap, 0, lane, &wall_at(-6.1)), WALL_ROOM_MIN, "a wall at the asphalt's edge leaves the least room");
        assert_eq!(room_from_lap(&lap, 0, lane, &[]), WALL_ROOM, "no wall: room for the grass strip and a pit wall");
        assert_eq!(room_from_lap(&lap, 0, lane, &wall_at(-9.0)), WALL_ROOM, "a wall further out than the usual room is not the pit wall");
        assert_eq!(room_from_lap(&lap, 0, lane, &wall_at(-5.0)), WALL_ROOM, "a wall on the lap's asphalt is not between them");
        assert_eq!(room_from_lap(&lap, 0, lane, &wall_at(6.5)), WALL_ROOM, "a wall on the far side");
    }
}
