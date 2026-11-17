//! Run-off measured in the aerial photo (APE-356). With
//! `runoff_zones = "photo"` the build looks out across both sides of the
//! built lap, beyond the kerb strip, for gravel traps and paved run-off.
//! Each station side reads the photo every [`STEP`] out to [`REACH`] and
//! sorts each pixel ([`class`]): gravel is pale, unsaturated and not
//! bluish; paved run-off grey like the track (the edge search's
//! asphalt-ness); shade dark and bluish; else something else (grass,
//! bushes, sand dunes, paint, roofs). The classes are taken by majority
//! over [`WINDOW`] either side along the lap. A station side has run-off
//! where gravel or paving starts within [`LEAD`] of the kerb strip; it runs
//! out while gaps stay under [`GAP_ACROSS`] (shade under [`SHADE_ACROSS`]),
//! and stops at an OpenStreetMap barrier (tyre wall, guard rail, wall,
//! fence: [`BARRIER_CLEAR`] short of it; gaps in the mapped barriers up to
//! [`BARRIER_BRIDGE`] bridged), halfway to another part of the lap or to
//! the pit lane, or at the photo's edge. It must be gravel or paving over
//! [`RUN_FILL`] of it (not a sandy verge with weeds); its surface is the
//! one that covers more of it.
//!
//! A zone is a run of stations of one surface along one side (each
//! station's surface the majority's over [`SURFACE_WINDOW`]), gaps up to
//! [`GAP_ALONG`] closed, at least [`MIN_LENGTH`] long; its depth beyond
//! the kerb strip is the median of its stations' (no less than the grass
//! verge's flat). The track file's zones have one depth each and widen at
//! 45 degrees from their ends, and the track's verges stop halfway to
//! another part of the lap and at a bend's inner limit, so a trap whose
//! depth varies along it is approximated: `runoff.txt` gives each zone's
//! measured area beside the track's.
//!
//! OpenStreetMap maps no `surface=gravel` or run-off areas at Zandvoort.
//! Its `natural=sand` areas (the far land's land-use file) are checked
//! against the gravel found and reported.
//!
//! Diagnostics: `runoff.png`, the lap straightened, and `runoff.txt`.

use crate::geotiff::Photo;
use crate::kerbs::{corner_name, green, luma, median, name_ranges, runs};
use crate::photo::asphaltness;
use apex_track::{RunoffDefinition, RunoffSide, RunoffSurface, Track};
use std::collections::HashMap;
use std::fmt::Write as _;

/// Across: the photo's pixel [m], and the furthest looked beyond the
/// asphalt edge [m].
const STEP: f64 = 0.2;
const REACH: f64 = 80.0;
/// Run-off starts within this of the kerb strip's outer edge [m] (a strip
/// of grass, a drain or paint between them).
const LEAD: f64 = 4.0;
/// Gaps closed across a station's run-off [m]: a drain, a patch of weeds,
/// a car's tracks. Shade (a grandstand's, a tree's) is bridged further.
const GAP_ACROSS: f64 = 2.0;
const SHADE_ACROSS: f64 = 4.0;
/// Classes are taken by majority over this either side along the lap [m].
const WINDOW: f64 = 2.0;
/// A station's run-off is gravel or paving over this share of it at least.
const RUN_FILL: f64 = 0.7;
/// Shallowest run-off at a station [m beyond the kerb strip].
const MIN_DEPTH: f64 = 1.5;
/// A station's surface is the majority's over this either side [m].
const SURFACE_WINDOW: f64 = 8.0;
/// Gaps closed along a zone, and its shortest length [m].
const GAP_ALONG: f64 = 8.0;
const MIN_LENGTH: f64 = 12.0;
/// The track's grass verge is flat this far beyond the kerb strip [m]
/// (`apex_track`'s VERGE_FLAT): zones are no shallower.
const VERGE_FLAT: f64 = 3.0;
/// A zone has run-off of its own at this share of its stations at least.
const MIN_COVERAGE: f64 = 0.6;
/// Run-off ends this far short of a barrier [m].
const BARRIER_CLEAR: f64 = 0.5;
/// OpenStreetMap sand areas this near the asphalt are counted [m].
const NEAR_SAND: f64 = 30.0;
/// Gaps in the mapped barriers bridged up to this long [m], where the
/// barrier either side stands within BARRIER_STEP of the same distance out.
const BARRIER_BRIDGE: f64 = 60.0;
const BARRIER_STEP: f64 = 2.0;
/// The halfway rule (another part of the lap, the pit lane) is checked
/// every this far out [m].
const OWNER_STEP: f64 = 1.0;
/// OpenStreetMap barriers that bound the run-off (not `kerb`: concrete
/// road kerbs).
const BARRIERS: [&str; 8] = ["fence", "wire_fence", "chain_link", "guard_rail", "wall", "jersey_barrier", "concrete_barrier", "tyres"];

/// What a pixel shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Class {
    Other,
    Gravel,
    Paved,
    Shade,
}

/// Gravel: pale (brighter than sunny asphalt, about 160), not bluish (the
/// washed stones are buff to grey), unsaturated (straw and dry grass are
/// more so) and not as white as paint or advertising boards. At Zandvoort
/// the traps read about (210, 207, 191), (226, 222, 214) and, dirtier,
/// (193, 181, 167).
fn gravel([r, g, b]: [u8; 3]) -> bool {
    let (lo, hi) = (r.min(g).min(b), r.max(g).max(b));
    let y = luma([r, g, b]);
    (GRAVEL_LUMA[0]..=GRAVEL_LUMA[1]).contains(&y)
        && i32::from(r) - i32::from(b) >= GRAVEL_WARM
        && f64::from(hi - lo) <= GRAVEL_SATURATION * f64::from(hi)
        && g <= r.saturating_add(2)
}
const GRAVEL_LUMA: [f64; 2] = [165.0, 228.0];
const GRAVEL_WARM: i32 = 0;
const GRAVEL_SATURATION: f64 = 0.15;

/// Paved: grey like the track (asphalt reads 0-3 in the edge search's
/// band, in sun or shade), not as bright as gravel or concrete, and not
/// green (grass in shade reads as cold as asphalt).
fn paved(p: [u8; 3]) -> bool {
    let y = luma(p);
    f64::from(asphaltness(p)) <= PAVED_MAX && (PAVED_LUMA[0]..=PAVED_LUMA[1]).contains(&y) && !green(p)
}
const PAVED_MAX: f64 = 6.0;
const PAVED_LUMA: [f64; 2] = [55.0, 200.0];

/// Shade: dark and bluish (a shadow on anything: a grandstand's, an
/// advertising board's on the grass), which neither starts nor ends
/// run-off.
fn shade([r, g, b]: [u8; 3]) -> bool {
    luma([r, g, b]) < SHADE_LUMA && b >= r && b + 4 >= g
}
const SHADE_LUMA: f64 = 100.0;

fn class(p: [u8; 3]) -> Class {
    if shade(p) {
        Class::Shade
    } else if paved(p) {
        Class::Paved
    } else if gravel(p) {
        Class::Gravel
    } else {
        Class::Other
    }
}

/// What the measurement needs besides the track and the photo, on the
/// photo's grid.
pub struct Inputs<'a> {
    pub track: &'a Track,
    pub photo: &'a Photo,
    /// The track frame's origin on the grid.
    pub origin: (f64, f64),
    /// The lap's named ways (grid), for the corners' names.
    pub names: &'a [(String, Vec<(f64, f64)>)],
    /// OpenStreetMap barriers: (tag, line on the grid).
    pub barriers: &'a [(String, Vec<(f64, f64)>)],
    /// OpenStreetMap `natural=sand` areas (closed rings on the grid).
    pub sand: &'a [Vec<(f64, f64)>],
}

/// Why a station side's run-off ends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum End {
    /// The surface changes (grass, dunes, bushes).
    Surface,
    Barrier,
    /// Halfway to another part of the lap or the pit lane.
    Neighbour,
    /// The photo's edge, or REACH.
    Reach,
}

/// One station side's run-off: from and to, beyond the asphalt edge [m],
/// the gravel and paved share of it, and why it ends.
#[derive(Debug, Clone, Copy)]
pub struct Run {
    pub start: f64,
    pub end: f64,
    pub gravel: f64,
    pub paved: f64,
    pub why: End,
}

impl Run {
    fn surface(&self) -> RunoffSurface {
        if self.gravel >= self.paved { RunoffSurface::Gravel } else { RunoffSurface::Asphalt }
    }
}

/// One zone found.
#[derive(Debug, Clone)]
pub struct Zone {
    /// 0 right, 1 left.
    pub side: usize,
    pub from: f64,
    pub to: f64,
    pub length: f64,
    pub surface: RunoffSurface,
    /// Beyond the kerb strip [m]: the zone's (its stations' median, no
    /// less than VERGE_FLAT), the median itself, and its stations' 10th
    /// and 90th percentiles.
    pub depth: f64,
    pub measured: f64,
    pub depth_range: (f64, f64),
    /// Measured in the photo over the zone's stations [m^2]: gravel and
    /// paving, from the kerb strip out.
    pub gravel_area: f64,
    pub paved_area: f64,
    /// Share of its stations whose run-off ends at a barrier, at a
    /// neighbour, at a change of surface.
    pub ends: [f64; 3],
    /// Share of its stations with run-off of their own (the rest are gaps
    /// closed).
    pub coverage: f64,
    pub name: String,
}

impl Zone {
    pub fn definition(&self) -> RunoffDefinition {
        let side = if self.side == 1 { RunoffSide::Left } else { RunoffSide::Right };
        RunoffDefinition { surface: self.surface, side, from: round1(self.from), to: round1(self.to), depth: self.depth }
    }
}

fn round1(x: f64) -> f64 {
    (x * 10.0).round() / 10.0
}

/// The zones, and what the measurement saw.
#[derive(Debug)]
pub struct Measured {
    pub zones: Vec<Zone>,
    /// Per station [right, left]: its run-off, if any.
    pub runs: Vec<[Option<Run>; 2]>,
    /// Per station [right, left]: how far out it was looked [m beyond the
    /// edge], and why it stopped there.
    pub limit: Vec<[(f64, End); 2]>,
    /// OpenStreetMap sand areas touching the run-off: (area [m^2], share
    /// of it inside the gravel found).
    pub sand_hits: Vec<(f64, f64)>,
    pub report: Vec<String>,
}

/// A station of the lap or the pit lane: centre (x, y), half width, and
/// its s on the lap (None for the pit lane).
type Owner = (f64, f64, f64, Option<f64>);

/// Stations of the lap and the pit lane, bucketed on a grid of CELL.
struct Owners {
    buckets: HashMap<(i64, i64), Vec<Owner>>,
    /// Stations more than this apart along the lap are other parts of it
    /// [m]: as the track's own verges take them, four times the grass
    /// verge's reach (a hairpin's legs are two parts).
    same: f64,
}
const CELL: f64 = 20.0;

impl Owners {
    fn new(track: &Track) -> Self {
        let mut buckets: HashMap<(i64, i64), Vec<Owner>> = HashMap::new();
        let key = |x: f64, y: f64| ((x / CELL).floor() as i64, (y / CELL).floor() as i64);
        for st in track.stations() {
            buckets.entry(key(st.centre.x, st.centre.y)).or_default().push((st.centre.x, st.centre.y, st.half_width, Some(st.s)));
        }
        if let Some(pit) = track.pit_lane() {
            for ps in pit.stations() {
                buckets.entry(key(ps.centre.x, ps.centre.y)).or_default().push((ps.centre.x, ps.centre.y, ps.half_width, None));
            }
        }
        let widest = track.stations().iter().map(|s| s.half_width).fold(0.0, f64::max);
        Self { buckets, same: 4.0 * (widest + track.widest_kerb_strip() + track.definition.verge_width) }
    }

    /// Whether (x, y), `l` beyond the edge of the lap's station at `s`, is
    /// nearer another part of the lap's asphalt edge (more than `same`
    /// along it) or the pit lane's.
    fn other_nearer(&self, x: f64, y: f64, s: f64, l: f64, length: f64) -> bool {
        let reach = ((l + 30.0) / CELL).ceil() as i64;
        let (kx, ky) = ((x / CELL).floor() as i64, (y / CELL).floor() as i64);
        for bx in kx - reach..=kx + reach {
            for by in ky - reach..=ky + reach {
                let Some(list) = self.buckets.get(&(bx, by)) else { continue };
                for &(cx, cy, half, at) in list {
                    let other = match at {
                        Some(t) => {
                            let along = (t - s).rem_euclid(length);
                            along.min(length - along) > self.same
                        }
                        None => true,
                    };
                    if other && (cx - x).hypot(cy - y) - half < l {
                        return true;
                    }
                }
            }
        }
        false
    }
}

/// Where segment a-b first crosses segment c-d, as a fraction along a-b.
fn crossing(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64)) -> Option<f64> {
    let (rx, ry, sx, sy) = (b.0 - a.0, b.1 - a.1, d.0 - c.0, d.1 - c.1);
    let den = rx * sy - ry * sx;
    if den.abs() < 1e-12 {
        return None;
    }
    let (qx, qy) = (c.0 - a.0, c.1 - a.1);
    let t = (qx * sy - qy * sx) / den;
    let u = (qx * ry - qy * rx) / den;
    ((0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u)).then_some(t)
}

fn inside(p: (f64, f64), ring: &[(f64, f64)]) -> bool {
    let mut odd = false;
    for k in 0..ring.len() {
        let (a, b) = (ring[k], ring[(k + 1) % ring.len()]);
        if (a.1 > p.1) != (b.1 > p.1) && p.0 < a.0 + (p.1 - a.1) / (b.1 - a.1) * (b.0 - a.0) {
            odd = !odd;
        }
    }
    odd
}

/// The grid position `l` beyond the asphalt edge on `side` (0 right, 1
/// left) of station `i`, across the banked plane as the mesh puts it.
fn at(track: &Track, origin: (f64, f64), i: usize, side: usize, l: f64) -> (f64, f64) {
    let st = &track.stations()[i % track.stations().len()];
    let sign = if side == 1 { 1.0 } else { -1.0 };
    let d = sign * (st.half_width + l) * st.bank.cos();
    (origin.0 + st.centre.x + st.left.x * d, origin.1 + st.centre.y + st.left.y * d)
}

/// The run-off along the track in the photo.
pub fn measure(i: &Inputs) -> Measured {
    let track = i.track;
    let st = track.stations();
    let n = st.len();
    let length = track.length();
    let ds = length / n as f64;
    let cells = (REACH / STEP).round() as usize;
    let offset = |k: usize| (k as f64 + 0.5) * STEP;
    let wrap = |k: isize| k.rem_euclid(n as isize) as usize;
    let window = (WINDOW / ds).round() as isize;
    let owners = Owners::new(track);
    // Barrier segments on the grid, with their boxes.
    let segments: Vec<((f64, f64), (f64, f64))> =
        i.barriers.iter().filter(|(tag, _)| BARRIERS.contains(&tag.as_str())).flat_map(|(_, line)| line.windows(2).map(|w| (w[0], w[1]))).collect();
    let sand_boxes: Vec<[f64; 4]> = i
        .sand
        .iter()
        .map(|r| r.iter().fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |b, p| [b[0].min(p.0), b[1].min(p.1), b[2].max(p.0), b[3].max(p.1)]))
        .collect();
    let in_sand = |p: (f64, f64)| i.sand.iter().zip(&sand_boxes).position(|(r, b)| p.0 >= b[0] && p.0 <= b[2] && p.1 >= b[1] && p.1 <= b[3] && inside(p, r));

    let mut runs_out = vec![[None; 2]; n];
    let mut limit = vec![[(REACH, End::Reach); 2]; n];
    let mut sand_px = vec![0usize; i.sand.len()];
    for side in 0..2 {
        // How far out each station looks: a barrier, the halfway rule, the
        // photo's edge.
        for (k, lim) in limit.iter_mut().enumerate() {
            let a = at(track, i.origin, k, side, 0.0);
            let b = at(track, i.origin, k, side, REACH);
            let (lo_x, hi_x, lo_y, hi_y) = (a.0.min(b.0), a.0.max(b.0), a.1.min(b.1), a.1.max(b.1));
            let mut best = (REACH, End::Reach);
            for &(c, d) in &segments {
                if c.0.max(d.0) < lo_x || c.0.min(d.0) > hi_x || c.1.max(d.1) < lo_y || c.1.min(d.1) > hi_y {
                    continue;
                }
                if let Some(t) = crossing(a, b, c, d) {
                    let l = t * REACH - BARRIER_CLEAR;
                    if l < best.0 {
                        best = (l.max(0.0), End::Barrier);
                    }
                }
            }
            let mut l = OWNER_STEP;
            while l < best.0 {
                let p = at(track, (0.0, 0.0), k, side, l);
                if owners.other_nearer(p.0, p.1, st[k].s, l, length) {
                    best = ((l - 0.5 * OWNER_STEP).max(0.0), End::Neighbour);
                    break;
                }
                l += OWNER_STEP;
            }
            lim[side] = best;
        }
        // Gaps in the mapped barriers (a missing segment, a marshals'
        // opening) up to BARRIER_BRIDGE bridged where it stands about as far
        // out either side.
        let barrier: Vec<bool> = limit.iter().map(|l| l[side].1 == End::Barrier).collect();
        let open: Vec<bool> = barrier.iter().map(|b| !b).collect();
        for (a, b) in runs(&open, 0) {
            let (la, lb) = (limit[wrap(a - 1)][side].0, limit[wrap(b + 1)][side].0);
            if barrier.iter().any(|&b| b) && (b - a + 1) as f64 * ds <= BARRIER_BRIDGE && (la - lb).abs() <= BARRIER_STEP {
                for k in a..=b {
                    let t = (k - a + 1) as f64 / (b - a + 2) as f64;
                    let l = la + (lb - la) * t;
                    if l < limit[wrap(k)][side].0 {
                        limit[wrap(k)][side] = (l, End::Barrier);
                    }
                }
            }
        }
        // Classes per station and cell (None: past its limit or off the
        // photo).
        let raw: Vec<Vec<Option<Class>>> = (0..n)
            .map(|k| {
                (0..cells)
                    .map(|c| {
                        let l = offset(c);
                        if l > limit[k][side].0 {
                            return None;
                        }
                        let (x, y) = at(track, i.origin, k, side, l);
                        i.photo.at(x, y).map(class)
                    })
                    .collect()
            })
            .collect();
        // The photo's edge ends the look.
        for (k, lim) in limit.iter_mut().enumerate() {
            if let Some(c) = (0..cells).find(|&c| offset(c) <= lim[side].0 && raw[k][c].is_none()) {
                lim[side] = (offset(c) - 0.5 * STEP, End::Reach);
            }
        }
        // Majority along the lap.
        let smooth: Vec<Vec<Option<Class>>> = (0..n as isize)
            .map(|k| {
                (0..cells)
                    .map(|c| {
                        raw[k as usize][c]?;
                        let mut count = [0usize; 4];
                        for j in -window..=window {
                            if let Some(cl) = raw[wrap(k + j)][c] {
                                count[cl as usize] += 1;
                            }
                        }
                        let best = (0..4).max_by_key(|&m| (count[m], m == raw[k as usize][c].map_or(9, |c| c as usize))).unwrap_or(0);
                        Some([Class::Other, Class::Gravel, Class::Paved, Class::Shade][best])
                    })
                    .collect()
            })
            .collect();
        // Each station's run.
        for k in 0..n {
            let strip = track.kerb_strip(k)[side];
            let row = &smooth[k];
            let is_runoff = |c: usize| matches!(row[c], Some(Class::Gravel | Class::Paved));
            let first_cell = (strip / STEP).floor() as usize;
            let Some(first) = (first_cell..cells).take_while(|&c| offset(c) <= strip + LEAD && row[c].is_some()).find(|&c| is_runoff(c)) else { continue };
            let (mut last, mut gap, mut shade_gap) = (first, 0.0, 0.0);
            let mut c = first + 1;
            let mut why = End::Surface;
            while c < cells {
                match row[c] {
                    None => {
                        why = limit[k][side].1;
                        break;
                    }
                    Some(Class::Gravel | Class::Paved) => {
                        last = c;
                        gap = 0.0;
                        shade_gap = 0.0;
                    }
                    Some(Class::Shade) => {
                        shade_gap += STEP;
                        if shade_gap > SHADE_ACROSS {
                            break;
                        }
                    }
                    Some(Class::Other) => {
                        gap += STEP;
                        if gap > GAP_ACROSS {
                            break;
                        }
                    }
                }
                c += 1;
            }
            if c >= cells {
                why = End::Reach;
            }
            let (start, end) = (offset(first) - 0.5 * STEP, offset(last) + 0.5 * STEP);
            if end - strip.max(start) < MIN_DEPTH {
                continue;
            }
            let count = |want: Class| (first..=last).filter(|&c| row[c] == Some(want)).count() as f64 * STEP;
            // Mostly gravel or paving: not a sandy verge with weeds.
            if count(Class::Gravel) + count(Class::Paved) < RUN_FILL * (end - start) {
                continue;
            }
            runs_out[k][side] = Some(Run { start, end, gravel: count(Class::Gravel), paved: count(Class::Paved), why });
        }
        // Gravel in OSM's sand areas.
        if !i.sand.is_empty() {
            for k in 0..n {
                let Some(r) = runs_out[k][side] else { continue };
                for (c, cl) in smooth[k].iter().enumerate() {
                    let l = offset(c);
                    if l < r.start || l > r.end || *cl != Some(Class::Gravel) {
                        continue;
                    }
                    let p = at(track, i.origin, k, side, l);
                    if let Some(a) = in_sand(p) {
                        sand_px[a] += 1;
                    }
                }
            }
        }
    }

    // Zones: runs of one surface along each side.
    let ranges = name_ranges(track, i.origin, i.names);
    let gap = (GAP_ALONG / ds).round() as isize;
    let min_len = (MIN_LENGTH / ds).round() as isize;
    let mut zones = Vec::new();
    for side in 0..2 {
        // First the surfaces, by majority over SURFACE_WINDOW either side
        // (a trap's stations flicker where paving and gravel are near
        // even), then short islands of one in the other dropped.
        let own: Vec<Option<RunoffSurface>> = runs_out.iter().map(|r| r[side].map(|r: Run| r.surface())).collect();
        let sw = (SURFACE_WINDOW / ds).round() as isize;
        let mut surface: Vec<Option<RunoffSurface>> = (0..n as isize)
            .map(|k| {
                own[k as usize]?;
                let gravel = (-sw..=sw).filter(|&j| own[wrap(k + j)] == Some(RunoffSurface::Gravel)).count();
                let paved = (-sw..=sw).filter(|&j| own[wrap(k + j)] == Some(RunoffSurface::Asphalt)).count();
                Some(if gravel >= paved { RunoffSurface::Gravel } else { RunoffSurface::Asphalt })
            })
            .collect();
        // Gaps of no run-off up to GAP_ALONG closed between stations of one
        // surface (not across the other).
        let none: Vec<bool> = surface.iter().map(Option::is_none).collect();
        for (a, b) in runs(&none, 0) {
            let (before, after) = (surface[wrap(a - 1)], surface[wrap(b + 1)]);
            if b - a < gap && before.is_some() && before == after && (b - a + 1) < n as isize {
                for k in a..=b {
                    surface[wrap(k)] = before;
                }
            }
        }
        // Short islands of one surface inside the other taken by it.
        for want in [RunoffSurface::Gravel, RunoffSurface::Asphalt] {
            let on: Vec<bool> = surface.iter().map(|s| *s == Some(want)).collect();
            for (a, b) in runs(&on, 0) {
                let (before, after) = (surface[wrap(a - 1)], surface[wrap(b + 1)]);
                if b - a + 1 < min_len && before.is_some() && before == after {
                    for k in a..=b {
                        surface[wrap(k)] = before;
                    }
                }
            }
        }
        for want in [RunoffSurface::Gravel, RunoffSurface::Asphalt] {
            let on: Vec<bool> = surface.iter().map(|s| *s == Some(want)).collect();
            for (a, b) in runs(&on, 0) {
                if b - a + 1 >= min_len {
                    zones.push(zone(track, &runs_out, side, (a, b), want, &ranges));
                }
            }
        }
    }
    zones.sort_by(|a, b| a.from.total_cmp(&b.from).then(a.side.cmp(&b.side)));
    // Not a narrow strip between two parts of the lap or beside the pit
    // lane (ending halfway to the other at most of its stations).
    let zones: Vec<Zone> = zones.into_iter().filter(|z| z.coverage >= MIN_COVERAGE && (z.ends[1] < 0.5 || z.measured >= VERGE_FLAT)).collect();

    // OSM sand areas met: their area and the share of it the gravel covers.
    let mut sand_hits = Vec::new();
    for (k, ring) in i.sand.iter().enumerate() {
        if sand_px[k] == 0 {
            continue;
        }
        let area = 0.5 * (0..ring.len()).map(|j| ring[j].0 * ring[(j + 1) % ring.len()].1 - ring[(j + 1) % ring.len()].0 * ring[j].1).sum::<f64>().abs();
        sand_hits.push((area, (sand_px[k] as f64 * STEP * ds / area).min(1.0)));
    }

    // ... and those within NEAR_SAND of the asphalt at all.
    let near_sand = i
        .sand
        .iter()
        .filter(|ring| {
            ring.iter().any(|p| {
                st.iter().any(|t| (i.origin.0 + t.centre.x - p.0).hypot(i.origin.1 + t.centre.y - p.1) - t.half_width < NEAR_SAND)
            })
        })
        .count();

    let total = |f: &dyn Fn(&Zone) -> bool| {
        let z: Vec<&Zone> = zones.iter().filter(|z| f(z)).collect();
        (z.len(), z.iter().map(|z| z.length).sum::<f64>(), z.iter().map(|z| z.gravel_area).sum::<f64>(), z.iter().map(|z| z.paved_area).sum::<f64>())
    };
    let (g, g_m, g_ga, g_pa) = total(&|z| z.surface == RunoffSurface::Gravel);
    let (p, p_m, p_ga, p_pa) = total(&|z| z.surface == RunoffSurface::Asphalt);
    let sides = runs_out.iter().flatten().filter(|r| r.is_some()).count();
    let report = vec![
        format!(
            "run-off from the aerial photo: {g} gravel zones ({g_m:.0} m along, {:.0} m^2 of gravel and {:.0} m^2 of paving in them), {p} paved ({p_m:.0} m, {:.0} m^2 paved and {:.0} m^2 gravel); run-off at {:.1} % of station sides",
            g_ga,
            g_pa,
            p_pa,
            p_ga,
            100.0 * sides as f64 / (2 * n) as f64
        ),
        format!(
            "  OpenStreetMap: no surface=gravel or run-off areas; of its natural=sand areas {near_sand} lie within {NEAR_SAND} m of the asphalt, {} meet the gravel found ({:.0} m^2)",
            sand_hits.len(),
            sand_hits.iter().map(|h| h.0).sum::<f64>() + 0.0
        ),
    ];
    Measured { zones, runs: runs_out, limit, sand_hits, report }
}

/// A zone over stations a..=b on `side`.
fn zone(track: &Track, runs_out: &[[Option<Run>; 2]], side: usize, (a, b): (isize, isize), surface: RunoffSurface, ranges: &[(String, f64, f64)]) -> Zone {
    let st = track.stations();
    let n = st.len();
    let ds = track.length() / n as f64;
    let wrap = |k: isize| k.rem_euclid(n as isize) as usize;
    let mut depths = Vec::new();
    let (mut gravel_area, mut paved_area, mut ends, mut counted) = (0.0, 0.0, [0.0; 3], 0.0_f64);
    for k in a..=b {
        let k = wrap(k);
        let strip = track.kerb_strip(k)[side];
        if let Some(r) = runs_out[k][side] {
            depths.push(r.end - strip);
            gravel_area += r.gravel * ds;
            paved_area += r.paved * ds;
            counted += 1.0;
            match r.why {
                End::Barrier => ends[0] += 1.0,
                End::Neighbour => ends[1] += 1.0,
                End::Surface => ends[2] += 1.0,
                End::Reach => {}
            }
        }
    }
    let measured = median(depths.clone());
    // No shallower than the grass verge's flat: a narrower zone would move
    // the verge's slope in towards the track.
    let depth = ((measured * 2.0).round() / 2.0).clamp(VERGE_FLAT, 200.0);
    let mut sorted = depths;
    sorted.sort_by(f64::total_cmp);
    let q = |f: f64| sorted.get(((sorted.len() as f64 - 1.0) * f).round() as usize).copied().unwrap_or(0.0);
    Zone {
        side,
        from: st[wrap(a)].s,
        to: st[wrap(b)].s,
        length: (b - a + 1) as f64 * ds,
        surface,
        depth,
        measured,
        depth_range: (q(0.1), q(0.9)),
        gravel_area,
        paved_area,
        ends: ends.map(|e| e / counted.max(1.0)),
        coverage: counted / (b - a + 1) as f64,
        name: corner_name(ranges, st[wrap((a + b) / 2)].s, track.length()),
    }
}

/// The track file's `[[runoff]]` tables.
pub fn toml(zones: &[Zone]) -> String {
    let mut t = String::new();
    if zones.is_empty() {
        return t;
    }
    let _ = writeln!(t, "\n# Run-off (APE-356): gravel traps and paved run-off measured in the aerial photo (side,");
    let _ = writeln!(t, "# start and end, depth beyond the kerb strip: the median of the zone's stations', with");
    let _ = writeln!(t, "# their 10-90 % range). The zones widen at 45 degrees from their ends.");
    for z in zones {
        let _ = writeln!(t, "[[runoff]] # {}, {:.0} m, depth {:.0}-{:.0} m", z.name, z.length, z.depth_range.0, z.depth_range.1);
        let d = z.definition();
        let _ = writeln!(t, "surface = {:?}", d.surface.name());
        let _ = writeln!(t, "side = {:?}", d.side.name());
        let _ = writeln!(t, "from = {:.1}", d.from);
        let _ = writeln!(t, "to = {:.1}", d.to);
        let _ = writeln!(t, "depth = {:.1}", d.depth);
    }
    t
}

/// The area each zone covers in the built track [m^2]: its flat (and,
/// paved, the kerb strip where there is no kerb), as far as the verge
/// reaches.
pub fn modelled_area(track: &Track, z: &Zone) -> f64 {
    let st = track.stations();
    let n = st.len();
    let ds = track.length() / n as f64;
    let (a, len) = (track.station_index(z.from), ((z.to - z.from).rem_euclid(track.length()) / ds).round() as usize);
    let mut area = 0.0;
    for j in 0..=len {
        let k = (a + j) % n;
        let Some(r) = track.runoff_at(k)[z.side] else { continue };
        let strip = track.kerb_strip(k)[z.side];
        let reach = track.verge_outer(k)[z.side] - st[k].half_width - strip - 0.5;
        let flat = r.depth.min(reach).max(0.0);
        let paved_strip = if r.material == apex_track::Material::RunoffAsphalt && track.kerb_kinds()[k][z.side].is_none() { strip } else { 0.0 };
        area += (flat + paved_strip) * ds;
    }
    area
}

/// How far the track's flat reaches beyond the kerb strip over a zone
/// (the median of its stations) [m]: the verge stops halfway to another
/// part of the lap, short of the pit lane, or at a bend's inner limit.
pub fn reach(track: &Track, z: &Zone) -> f64 {
    let st = track.stations();
    let n = st.len();
    let ds = track.length() / n as f64;
    let (a, len) = (track.station_index(z.from), ((z.to - z.from).rem_euclid(track.length()) / ds).round() as usize);
    let r: Vec<f64> = (0..=len)
        .map(|j| {
            let k = (a + j) % n;
            let flat = track.runoff_at(k)[z.side].map_or(0.0, |r| r.depth);
            (track.verge_outer(k)[z.side] - st[k].half_width - track.kerb_strip(k)[z.side] - 0.5).min(flat)
        })
        .collect();
    median(r)
}

/// `runoff.txt`: the report, one line a zone, and the corners' totals.
pub fn text(m: &Measured, track: &Track) -> String {
    let mut t = String::new();
    let _ = writeln!(t, "Run-off measured in the aerial photo (APE-356).");
    for l in &m.report {
        let _ = writeln!(t, "{l}");
    }
    let _ = writeln!(t, "\nZones (depth beyond the kerb strip, and the track's median flat there; areas in m^2: in the photo, gravel and paved; in the track; ends: share at a barrier / a neighbour / a change of surface):");
    let _ = writeln!(t, "  side   from     to  length  surface  depth  (10-90 %)  track's   gravel   paved   track   ends            corner");
    for z in &m.zones {
        let _ = writeln!(
            t,
            "  {:<5} {:6.0} {:6.0} {:6.0}  {:<7}  {:5.1}  ({:4.1}-{:4.1})  {:6.1}  {:7.0} {:7.0} {:7.0}   {:3.0}/{:3.0}/{:3.0} %   {}",
            if z.side == 1 { "left" } else { "right" },
            z.from,
            z.to,
            z.length,
            z.surface.name(),
            z.depth,
            z.depth_range.0,
            z.depth_range.1,
            reach(track, z),
            z.gravel_area,
            z.paved_area,
            modelled_area(track, z),
            100.0 * z.ends[0],
            100.0 * z.ends[1],
            100.0 * z.ends[2],
            z.name
        );
    }
    let _ = writeln!(t, "\nBy corner (m^2): in the photo gravel, paved; in the track gravel, paved:");
    let mut corners: Vec<(String, [f64; 4], f64)> = Vec::new();
    for z in &m.zones {
        let corner = z.name.trim_start_matches("after ").trim_start_matches("before ").to_string();
        let modelled = modelled_area(track, z);
        let idx = match corners.iter().position(|c| c.0 == corner) {
            Some(k) => k,
            None => {
                corners.push((corner, [0.0; 4], z.from));
                corners.len() - 1
            }
        };
        let c = &mut corners[idx].1;
        c[0] += z.gravel_area;
        c[1] += z.paved_area;
        if z.surface == RunoffSurface::Gravel {
            c[2] += modelled;
        } else {
            c[3] += modelled;
        }
    }
    corners.sort_by(|a, b| a.2.total_cmp(&b.2));
    for (name, c, _) in &corners {
        let _ = writeln!(t, "  {name:<28} {:7.0} {:7.0}   {:7.0} {:7.0}", c[0], c[1], c[2], c[3]);
    }
    let sum = |k: usize| corners.iter().map(|c| c.1[k]).sum::<f64>();
    let _ = writeln!(t, "  {:<28} {:7.0} {:7.0}   {:7.0} {:7.0}", "total", sum(0), sum(1), sum(2), sum(3));
    let _ = writeln!(t, "\nOpenStreetMap natural=sand areas the gravel meets (area m^2, share of it in the gravel found):");
    for (area, share) in &m.sand_hits {
        let _ = writeln!(t, "  {area:7.0}  {:3.0} %", 100.0 * share);
    }
    t
}

/// The lap straightened (`runoff.png`): per side, the photo from the
/// asphalt edge out to `OUTSIDE` (every `PX_ACROSS`) against distance
/// along the lap (every `PX_ALONG`), in rows of `ROW` m; left side above
/// (outside at the top), right below (outside at the bottom). Gravel
/// pixels out to where the look stops are tinted orange, paved blue
/// (every other column); marked: each station's run-off (its end: white), the zones
/// (orange gravel, blue paved, 0.6 m in), where the look stops (red: a
/// barrier, magenta: a neighbour), ticks every 50 m.
pub fn straightened(track: &Track, photo: &Photo, origin: (f64, f64), m: &Measured) -> (usize, usize, Vec<u8>) {
    const OUTSIDE: f64 = 60.0;
    const INSIDE: f64 = 2.0;
    const PX_ACROSS: f64 = 0.25;
    const PX_ALONG: f64 = 0.5;
    const ROW: f64 = 500.0;
    let n = track.stations().len();
    let ds = track.length() / n as f64;
    let w = (ROW / PX_ALONG).round() as usize;
    let across = ((INSIDE + OUTSIDE) / PX_ACROSS).round() as usize;
    let rows = (track.length() / ROW).ceil() as usize;
    let band = 2 * across + 12;
    let h = rows * band;
    let mut rgb = vec![255u8; 3 * w * h];
    let mut zone_at = vec![[None; 2]; n];
    for z in &m.zones {
        let a = (z.from / ds).round() as usize;
        let len = ((z.to - z.from).rem_euclid(track.length()) / ds).round() as usize;
        for j in 0..=len {
            zone_at[(a + j) % n][z.side] = Some((z.surface, z.depth + track.kerb_strip((a + j) % n)[z.side]));
        }
    }
    for row in 0..rows {
        for x in 0..w {
            let s = row as f64 * ROW + x as f64 * PX_ALONG;
            if s >= track.length() {
                break;
            }
            let i = (s / ds).round() as usize % n;
            for (slot, side) in [1usize, 0].into_iter().enumerate() {
                let y_of = |l: f64| {
                    let a = ((l + INSIDE) / PX_ACROSS).floor().clamp(0.0, (across - 1) as f64) as usize;
                    row * band + slot * (across + 2) + if side == 1 { across - 1 - a } else { a }
                };
                for a in 0..across {
                    let l = -INSIDE + (a as f64 + 0.5) * PX_ACROSS;
                    let (gx, gy) = at(track, origin, i, side, l);
                    let mut px = photo.at(gx, gy).unwrap_or([255, 0, 255]);
                    if x % 2 == 0 && l > 0.0 && l <= m.limit[i][side].0 {
                        let tint = match class(px) {
                            Class::Gravel => Some([255u8, 150, 40]),
                            Class::Paved => Some([40, 90, 230]),
                            _ => None,
                        };
                        if let Some(t) = tint {
                            px = std::array::from_fn(|c| ((u16::from(px[c]) + u16::from(t[c])) / 2) as u8);
                        }
                    }
                    let o = 3 * (y_of(l) * w + x);
                    rgb[o..o + 3].copy_from_slice(&px);
                }
                let mut mark = |l: f64, c: [u8; 3]| {
                    let o = 3 * (y_of(l) * w + x);
                    rgb[o..o + 3].copy_from_slice(&c);
                };
                if let Some(r) = m.runs[i][side] {
                    mark(r.end, [255, 255, 255]);
                }
                if let Some((surface, outer)) = zone_at[i][side] {
                    let c = if surface == RunoffSurface::Gravel { [255, 120, 0] } else { [0, 60, 255] };
                    mark(outer, c);
                    mark(-0.6, c);
                    mark(-0.9, c);
                }
                let (l, why) = m.limit[i][side];
                match why {
                    End::Barrier => mark(l, [230, 0, 0]),
                    End::Neighbour => mark(l, [230, 0, 200]),
                    _ => {}
                }
            }
            if (s % 50.0) < PX_ALONG {
                for y in row * band + 2 * across + 2..row * band + band {
                    let o = 3 * (y * w + x);
                    rgb[o..o + 3].copy_from_slice(&[0, 0, 0]);
                }
            }
        }
    }
    (w, h, rgb)
}

/// The zones' outer edges on the grid (for the overlays): orange gravel,
/// blue paved.
pub fn outlines(track: &Track, origin: (f64, f64)) -> Vec<crate::diagnostics::Outline> {
    let st = track.stations();
    let n = st.len();
    let mut out = Vec::new();
    for side in 0..2 {
        let Some(start) = (0..n).find(|&k| track.runoff_at(k)[side].is_none()) else { continue };
        let mut line: Vec<(f64, f64)> = Vec::new();
        let mut material = None;
        for j in 1..=n {
            let k = (start + j) % n;
            let here = track.runoff_at(k)[side];
            if here.map(|r| r.material) != material && !line.is_empty() {
                let color = if material == Some(apex_track::Material::Gravel) { [255, 140, 0] } else { [40, 110, 255] };
                out.push((std::mem::take(&mut line), color));
            }
            material = here.map(|r| r.material);
            if let Some(r) = here {
                let reach = track.verge_outer(k)[side] - st[k].half_width - 0.5;
                let l = (track.kerb_strip(k)[side] + r.depth).min(reach);
                line.push(at(track, origin, k, side, l));
            }
        }
        if !line.is_empty() {
            let color = if material == Some(apex_track::Material::Gravel) { [255, 140, 0] } else { [40, 110, 255] };
            out.push((line, color));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Pixels from the 2024 photo at Zandvoort: the gravel traps (Tarzan,
    /// Scheivlak) read gravel, the run-off's paving (in sun and in a
    /// grandstand's shade) and the track paved; grass, dunes, straw,
    /// bushes and white paint neither.
    #[test]
    fn tells_gravel_from_paving_and_grass() {
        for p in [[210, 207, 191], [226, 222, 214], [205, 199, 187], [213, 201, 189], [193, 181, 167]] {
            assert_eq!(class(p), Class::Gravel, "{p:?}");
        }
        for p in [[158, 160, 159], [123, 128, 132], [140, 141, 143]] {
            assert_eq!(class(p), Class::Paved, "{p:?}");
        }
        for p in [[145, 137, 113], [121, 139, 115], [80, 90, 77], [110, 115, 93], [254, 254, 252], [231, 231, 229], [240, 236, 230], [200, 190, 169], [240, 110, 90]] {
            assert_eq!(class(p), Class::Other, "{p:?}");
        }
    }

    /// Segments cross where they should, and a point is inside a ring.
    #[test]
    fn crossings_and_rings() {
        assert_eq!(crossing((0.0, 0.0), (10.0, 0.0), (4.0, -1.0), (4.0, 1.0)), Some(0.4));
        assert_eq!(crossing((0.0, 0.0), (10.0, 0.0), (11.0, -1.0), (11.0, 1.0)), None);
        let square = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)];
        assert!(inside((1.0, 1.0), &square) && !inside((3.0, 1.0), &square));
    }

    /// The zones come out in the track file as they were measured, and
    /// Zandvoort's file lists them: gravel and paved, on both sides.
    #[test]
    fn zones_pass_through_to_the_track_file() {
        #[derive(serde::Deserialize)]
        struct Zones {
            runoff: Vec<RunoffDefinition>,
        }
        let z = |side, from, to, surface, depth| Zone {
            side,
            from,
            to,
            length: 0.0,
            surface,
            depth,
            measured: depth,
            depth_range: (depth, depth),
            gravel_area: 0.0,
            paved_area: 0.0,
            ends: [0.0; 3],
            coverage: 1.0,
                name: "Scheivlak".into(),
        };
        let zones = [z(1, 1530.04, 1800.0, RunoffSurface::Gravel, 40.5), z(0, 4200.0, 30.0, RunoffSurface::Asphalt, 6.0)];
        let back: Zones = toml::from_str(&toml(&zones)).unwrap();
        assert_eq!(back.runoff, zones.iter().map(Zone::definition).collect::<Vec<_>>());
        assert_eq!(toml(&[]), "");

        let file: apex_track::TrackDefinition = toml::from_str(&std::fs::read_to_string("../../data/tracks/zandvoort.toml").unwrap()).unwrap();
        for surface in [RunoffSurface::Gravel, RunoffSurface::Asphalt] {
            for side in [RunoffSide::Left, RunoffSide::Right] {
                assert!(file.runoff.iter().any(|z| z.surface == surface && z.side == side), "no {surface:?} run-off on the {side:?}");
            }
        }
    }
}
