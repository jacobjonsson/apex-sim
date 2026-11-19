//! The pit lane from OpenStreetMap (APE-100).
//!
//! 1. **Ways:** OpenStreetMap maps the pit lane as raceway ways tagged
//!    `raceway=pit_lane` (or `pitlane`) or with "pit" in the name (not disused), drawn in
//!    driving order (`oneway=yes`) from a node of the lap (the entry) to
//!    another (the exit). Chains of them from a lap node to a lap node are
//!    found by walking way to way from end node to start node; the longest
//!    chain is the pit lane (a recipe can list the ways instead).
//! 2. **Centreline:** projected, resampled every metre and smoothed
//!    (sigma 3 m); each end is moved onto the built lap's centreline (the
//!    lap's was moved onto the middle of its asphalt), the move fading out
//!    over [`END_BLEND`].
//! 3. **Width:** the asphalt edges either side in the LiDAR intensity (or
//!    the aerial photo), as for the lap (`build::intensity_edge`), away
//!    from the ends (where the
//!    lap's asphalt lies beside): the median of the widths where both are
//!    found, or the recipe's, or [`DEFAULT_WIDTH`]. Over the last
//!    [`END_TAPER`] at each end the lane narrows to fit on the lap's
//!    asphalt, as the track requires of its ends.
//! 4. **Room beside the lap:** where the lane runs alongside the lap, its
//!    near edge is kept [`WALL_ROOM`] from the lap's asphalt (for the
//!    strip of grass the track keeps beside it and the pit wall), pushing
//!    it away where the map has it closer (at Brands Hatch the real lane is
//!    right against the straight, a thin wall between). Then its far edge
//!    is drawn in where a mapped building (the garages) stands closer than
//!    [`BUILDING_CLEAR`], the lane narrowing (to [`MIN_WIDTH`] at most).
//! 5. **Heights:** the LiDAR ground along the centreline (the mean of five
//!    samples across 3 m), smoothed (sigma 3 m, or two cells of coarse
//!    terrain). The track blends the lane into the lap's surface where
//!    they meet.
//! 6. **Knots** every 4 m and at the exit: [x, y, z, width] in the track's
//!    frame.

use crate::geotiff::Raster;
use crate::osm::Way;
use serde::Deserialize;

type P = (f64, f64);

/// The recipe's say on the pit lane (`[pit_lane]`, optional).
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Hint {
    /// Leave the pit lane out.
    #[serde(default)]
    pub none: bool,
    /// Its way ids in driving order, entry to exit (default: found).
    pub ways: Option<Vec<u64>>,
    /// Asphalt width [m] (default: measured in the LiDAR intensity, else
    /// [`DEFAULT_WIDTH`]).
    pub width: Option<f64>,
}

/// Width where it is neither measured nor given [m].
pub const DEFAULT_WIDTH: f64 = 10.0;
/// Each end's move onto the lap's centreline fades out over this [m].
const END_BLEND: f64 = 20.0;
/// The lane narrows to fit on the lap's asphalt over this at each end [m].
const END_TAPER: f64 = 25.0;
/// The ends stay this far inside the lap's asphalt edge [m].
const END_INSET: f64 = 0.2;
/// Widths are measured (and the centre moved) this far from the ends and
/// more [m]: nearer, the lap's asphalt lies beside.
const MEASURE_FROM_ENDS: f64 = 40.0;
/// Measured widths count between these [m].
const WIDTH_RANGE: (f64, f64) = (5.0, 20.0);
/// The push away from the lap (see `build`): measured only where the full
/// push applies, the largest within this either side counts [m], smoothed
/// (sigma) [m], fading in over this past the ends' taper [m] (at most a
/// quarter of what is left of the lane, on a short one).
const PUSH_DILATE: f64 = 30.0;
const PUSH_SIGMA: f64 = 20.0;
const PUSH_FADE: f64 = 100.0;
/// Beside the lap the lane's near edge stays this far from the lap's
/// asphalt [m]: the grass the track keeps beside its asphalt there (0.5 m),
/// the lane's grass skirt the pit wall stands at (1 m) and a margin.
pub const WALL_ROOM: f64 = 1.7;
/// The lane's far edge keeps this far from mapped buildings [m] (its 1 m
/// grass skirt and a margin), narrowing to this width at most [m].
const BUILDING_CLEAR: f64 = 1.5;
const MIN_WIDTH: f64 = 5.0;
const OUTLINE_SIGMA: f64 = 3.0;
const HEIGHT_SIGMA: f64 = 3.0;
const KNOT_EVERY: usize = 4;

fn is_pit(w: &Way) -> bool {
    // Both spellings are mapped (the Nurburgring's is `pitlane`).
    let pit = matches!(w.tag("raceway"), Some("pit_lane" | "pitlane")) || w.tag("name").is_some_and(|n| n.to_ascii_lowercase().contains("pit"));
    pit && w.tag("disused") != Some("yes") && w.tag("abandoned") != Some("yes") && w.points.len() >= 2 && w.nodes.len() == w.points.len()
}

fn metres(a: (f64, f64), b: (f64, f64)) -> f64 {
    let lat = (0.5 * (a.0 + b.0)).to_radians();
    ((b.0 - a.0) * 111_195.0).hypot((b.1 - a.1) * 111_195.0 * lat.cos())
}

/// The pit lane found: its ways in driving order, its (lat, lon) points
/// from the entry to the exit, and lines describing it.
#[derive(Debug, Clone)]
pub struct Found {
    pub ways: Vec<u64>,
    pub points: Vec<(f64, f64)>,
    pub lines: Vec<String>,
}

/// The pit lane: the longest chain of pit-lane ways from a node of the
/// lap's ways (`lap_ways`) to another, or the ways `listed`. None if
/// there is no such chain.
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
    // Every pit way, each way it may be driven: (index, reversed).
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

/// The pit lane built.
#[derive(Debug, Clone)]
pub struct Built {
    /// [x, y, z, width] in the track's frame, entry to exit.
    pub knots: Vec<[f64; 4]>,
    /// Typical width [m] and where it came from.
    pub width: f64,
    pub width_source: String,
    /// Grid coordinates of the centreline and half widths, every metre
    /// (for the overlay).
    pub centre: Vec<P>,
    pub lefts: Vec<P>,
    pub half: Vec<f64>,
    /// Smallest gap between the lap's asphalt edge and the lane's near
    /// edge more than [`MEASURE_FROM_ENDS`] from the ends [m] (where it
    /// runs beside the lap; None where it never comes within 60 m).
    pub min_gap: Option<f64>,
    pub report: Vec<String>,
}

/// The lap as built, for placing the lane against it.
pub struct Lap<'a> {
    /// Every station: grid easting, northing, height, bank [deg], width [m].
    pub stations: &'a [[f64; 5]],
    /// The ground's change where elevation edits moved the lap (APE-424):
    /// the lane's heights take it too (empty: none).
    pub lift: &'a crate::elevation::Lift,
}

impl Lap<'_> {
    /// The nearest station to `p`: (index, distance).
    fn nearest(&self, p: P) -> (usize, f64) {
        self.stations
            .iter()
            .enumerate()
            .map(|(i, s)| (i, (s[0] - p.0).hypot(s[1] - p.1)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap_or((0, f64::INFINITY))
    }
}

/// Builds the lane from its mapped points (grid coordinates, entry to
/// exit). `origin`: the track frame's origin (grid easting, northing,
/// height).
/// `buildings`: mapped footprints (grid coordinates), which the lane keeps
/// clear of.
pub fn build(points: &[P], dtm: &Raster, intensity: &crate::build::EdgeSource, lap: &Lap, origin: (f64, f64, f64), width_setting: Option<f64>, buildings: &[Vec<P>]) -> Result<Built, String> {
    let clear = WALL_ROOM;
    let mut report = Vec::new();
    let mut centre = smooth_open(&resample_open(points, 1.0), OUTLINE_SIGMA);
    let m = centre.len();
    if m < 20 {
        return Err(format!("pit lane: only {m} m long"));
    }
    let ds = polyline_length(&centre) / (m - 1) as f64;
    let from_end = |k: usize| (k.min(m - 1 - k)) as f64 * ds;

    // Each end onto the lap's centreline.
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

    // Width from the LiDAR intensity. (Not the centre: beside the lap the
    // lane's near edge is often the lap's asphalt, with only a thin wall
    // between that the intensity does not show.)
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

    // Narrower at the ends, to fit on the lap's asphalt.
    let end_half = ends.map(|i| (0.5 * lap.stations[i][4] - END_INSET).max(1.5));
    let mut half: Vec<f64> = (0..m)
        .map(|k| {
            let taper = |e: usize, d: f64| end_half[e] + (0.5 * width - end_half[e]) * (d / END_TAPER).clamp(0.0, 1.0);
            (0.5 * width).min(taper(0, k as f64 * ds)).min(taper(1, (m - 1 - k) as f64 * ds))
        })
        .collect();

    // Room beside the lap: where the lane runs alongside it, its near edge
    // `clear` or more from the lap's asphalt (the track puts its kerb
    // strip, a stub of verge and the pit wall there), pushing the lane
    // away where the map has it closer. The push fades in from where the
    // lane leaves the lap and out where it rejoins.
    // (Only the lane's middle counts: towards its ends it may run beside
    // the lap as a merging lane before it joins.)
    let fade = PUSH_FADE.min(0.25 * ((m - 1) as f64 * ds - 2.0 * END_TAPER)).max(10.0);
    let mut pushed: f64 = 0.0;
    for _ in 0..3 {
        let raw: Vec<f64> = (0..m)
            .map(|k| {
                let (i, d) = lap.nearest(centre[k]);
                if d > 60.0 || from_end(k) < END_TAPER + fade {
                    return 0.0;
                }
                (0.5 * lap.stations[i][4] + clear + half[k] - d).max(0.0)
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

    // Clear of mapped buildings beyond the far edge: the near edge stays,
    // the far edge comes in.
    let dirs: Vec<P> = (0..m)
        .map(|k| {
            let (i, _) = lap.nearest(centre[k]);
            let v = (centre[k].0 - lap.stations[i][0], centre[k].1 - lap.stations[i][1]);
            let len = v.0.hypot(v.1).max(1e-9);
            (v.0 / len, v.1 / len)
        })
        .collect();
    let away = |k: usize| dirs[k];
    let raw: Vec<f64> = (0..m)
        .map(|k| {
            let dir = away(k);
            match ray_to_polygons(centre[k], dir, buildings) {
                Some(t) if t < half[k] + BUILDING_CLEAR => (half[k] - 0.5 * (t - BUILDING_CLEAR + half[k])).max(0.0),
                _ => 0.0,
            }
        })
        .collect();
    let reach = (5.0 / ds).round() as usize;
    let dilated: Vec<f64> = (0..m).map(|k| raw[k.saturating_sub(reach)..(k + reach + 1).min(m)].iter().copied().fold(0.0, f64::max)).collect();
    let trim = smooth_values(&dilated, 3.0 / ds);
    let mut narrowed: f64 = 0.0;
    for k in 0..m {
        let cut = trim[k].min(half[k] - 0.5 * MIN_WIDTH).max(0.0);
        if cut > 1e-3 {
            let dir = away(k);
            half[k] -= cut;
            centre[k] = (centre[k].0 - dir.0 * cut, centre[k].1 - dir.1 * cut);
            narrowed = narrowed.max(2.0 * cut);
        }
    }
    if narrowed > 0.0 {
        report.push(format!("pit lane: narrowed by up to {narrowed:.1} m to keep {BUILDING_CLEAR} m from mapped buildings"));
    }
    let lefts = left_normals(&centre);

    // Heights.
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
    // On coarse terrain (cells of metres) over two cells, as the lap's.
    let z = smooth_values(&z, HEIGHT_SIGMA.max(2.0 * dtm.pixel.0) / ds);

    // How close it runs beside the lap where the room is kept.
    let mut min_gap: Option<f64> = None;
    let mut beside = 0.0;
    for k in 0..m {
        if from_end(k) < END_TAPER + fade {
            continue;
        }
        let (i, d) = lap.nearest(centre[k]);
        let gap = d - half[k] - 0.5 * lap.stations[i][4];
        if gap < 15.0 {
            beside += ds;
            min_gap = Some(min_gap.map_or(gap, |g: f64| g.min(gap)));
        }
    }
    let length = polyline_length(&centre);
    report.push(format!("pit lane {length:.0} m, {width:.1} m wide ({width_source}), narrowing to {:.1} and {:.1} m where it leaves and rejoins the lap", 2.0 * end_half[0], 2.0 * end_half[1]));
    if let Some(g) = min_gap {
        report.push(format!(
            "pit lane: beside the lap for {beside:.0} m, its near edge {g:.1} m or more from the lap's asphalt (room for the lap's grass strip and the pit wall; pushed out up to {pushed:.1} m to make it)"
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
    Ok(Built { knots, width, width_source, centre, lefts, half, min_gap, report })
}

fn dist(a: P, b: P) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

fn polyline_length(p: &[P]) -> f64 {
    p.windows(2).map(|w| dist(w[0], w[1])).sum()
}

/// An open polyline resampled `ds` apart (adjusted to a whole number),
/// both ends kept.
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

/// Gaussian smoothing of an open sequence, sigma in samples; the window
/// shrinks symmetrically at the ends, so the ends stay put.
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

/// Distance along the ray `p + t dir` (t > 0) to the nearest polygon edge.
fn ray_to_polygons(p: P, dir: P, polygons: &[Vec<P>]) -> Option<f64> {
    let mut best: Option<f64> = None;
    for poly in polygons {
        for k in 0..poly.len() {
            let (a, b) = (poly[k], poly[(k + 1) % poly.len()]);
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

/// Unit normals to the left of the direction of travel (differences over
/// up to 3 samples either side).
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

    /// The longest chain of pit ways from a lap node to a lap node; a
    /// branch that leaves from the middle of the lane and a disused lane
    /// are not it.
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
}
