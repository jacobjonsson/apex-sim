//! Kerbs measured in the aerial photo (APE-354). With `kerbs = "photo"`
//! the build looks along both edges of the built lap for painted kerbs:
//! red, orange or yellow paint beside white (`paint`, `white`), in a band
//! starting at (or, where it borders the road, within [`START_WITHIN`] of)
//! the asphalt's edge. Each station side looks at the photo across the
//! edge every [`ACROSS`] and, at each offset, at the [`WINDOW`] either side
//! along the lap: it is kerb where that holds paint beside white (or a
//! long block of paint) and little else (`is_kerb`). A kerb is a run of
//! such stations, gaps up to [`GAP`] closed (up to [`BRIDGE`] where the
//! band stays white or painted: faded paint), at least [`MIN_LENGTH`]
//! long, its ends trimmed to where the station's own pixels are paint. Its
//! width is the median of how far out the paint reaches, from the track's
//! edge; its kind is [`KerbKind::Flat`] if its paint is [`FLAT_FROM`] wide
//! and in blocks of [`FLAT_STRIPE`] or more (Zandvoort's wide kerbs are
//! flat painted blocks of about 7 m), else [`KerbKind::Raised`] (the
//! narrow serrated ones, in stripes of about a metre). The photo shows no
//! heights: the kinds' shapes are estimates.
//!
//! Where the photo cannot be read (outside it, or in shade over
//! [`MIN_SHADE`]), the generic rule's kerbs (`apex_track`'s, by
//! curvature) stand.
//!
//! Diagnostics: `kerbs.png`, the lap straightened, and `kerbs.txt`.

use crate::geotiff::Photo;
use apex_track::{KerbKind, Track};
use std::fmt::Write as _;

/// Offsets across the edge looked at, from the asphalt edge [m].
const FROM: f64 = -0.6;
const TO: f64 = 5.0;
const ACROSS: f64 = 0.1;
/// Stations looked at either side along the lap [m]: longer than one of
/// a flat kerb's blocks (about 7 m), so a window always holds both colours.
const WINDOW: f64 = 5.0;
/// In a window: at least this share kerb-coloured, and at least
/// `MIN_EACH` of the paint and of the white.
const KERB_SHARE: f64 = 0.6;
const MIN_EACH: usize = 2;
/// Paint counts for an offset within this far of it across [m].
const PAINT_NEAR: f64 = 0.2;
/// A kerb starts within this far of the asphalt edge [m] and is at least
/// `MIN_ACROSS` wide in the photo.
const START_WITHIN: f64 = 2.5;
/// ... and, where it starts away from the edge, the photo this far inside
/// it is not grass (the measured edge can be a metre or two short) [m].
const BORDER: f64 = 0.3;
const MIN_ACROSS: f64 = 0.4;
/// Gaps closed along a kerb, and its shortest length [m].
const GAP: f64 = 8.0;
/// Longer gaps, up to this, are bridged where at least `BRIDGE_SHARE` of
/// the stations across them are white or painted over the kerb's width
/// (faded paint) [m].
const BRIDGE: f64 = 30.0;
const BRIDGE_SHARE: f64 = 0.7;
const MIN_LENGTH: f64 = 6.0;
/// The ends are trimmed to where this share of the station's own pixels
/// across the kerb are kerb-coloured.
const END_SHARE: f64 = 0.6;
/// Kerbs at least this wide in paint, in blocks at least `FLAT_STRIPE`
/// long, are flat [m]: Zandvoort's wide kerbs are painted in blocks of
/// about 7 m, its narrow serrated ones in stripes of about a metre.
const FLAT_FROM: f64 = 1.5;
const FLAT_STRIPE: f64 = 3.0;
/// Shade: the median brightness across the edge (from FROM to
/// `SHADE_TO`) below this. Sunny asphalt reads ~155, grass ~120,
/// shade ~90.
const SHADE: f64 = 100.0;
const SHADE_TO: f64 = 2.0;
/// ... over at least this far along [m].
const MIN_SHADE: f64 = 15.0;
/// A named OpenStreetMap way names a kerb when it passes within this of
/// the kerb's middle [m].
const NAME_WITHIN: f64 = 60.0;
/// Stripes are looked for every this far along [m] (the photo's pixel).
const STRIPE_STEP: f64 = 0.2;

/// The colours a photo's kerb paint and white paint read as: each photo
/// service's own (`photo::Service::kerb_levels`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Levels {
    /// White: every channel at least `white_min`, within `white_spread`
    /// of each other.
    pub white_min: u8,
    pub white_spread: u8,
    /// Paint: red at least `paint_min`, at least `over_blue` above blue
    /// and `over_green` above green.
    pub paint_min: u8,
    pub over_blue: i16,
    pub over_green: i16,
}

/// PDOK's 2024 photo (Zandvoort): white lines and kerbs' white 230-255;
/// the paint red, orange or yellow, brighter and warmer than sand (which
/// reads up to about 25 red over blue there; the narrow kerbs' red, mixed
/// with white in the 0.2 m pixels, 30-50).
pub const PDOK_LEVELS: Levels = Levels { white_min: 200, white_spread: 25, paint_min: 200, over_blue: 32, over_green: 0 };

/// Rhineland-Palatinate's DOP20 (the Nurburgring, summer 2023): duller,
/// its kerbs' white 175-210 and their red at most (210, 127, 121), mostly
/// (150-190, 110-135, 105-125) mixed with white in the 0.2 m pixels; the
/// gravel traps' sand (198, 191, 184) reads white, but never as paint.
/// The paint must be redder than green by `over_green` as well, so that
/// bare earth (brown: red barely over green) is not.
pub const RLP_LEVELS: Levels = Levels { white_min: 165, white_spread: 22, paint_min: 140, over_blue: 22, over_green: 15 };

impl Levels {
    fn white(self, [r, g, b]: [u8; 3]) -> bool {
        let (lo, hi) = (r.min(g).min(b), r.max(g).max(b));
        lo >= self.white_min && hi - lo <= self.white_spread
    }

    fn paint(self, [r, g, b]: [u8; 3]) -> bool {
        let (r16, g16, b16) = (i16::from(r), i16::from(g), i16::from(b));
        r >= self.paint_min && r16 - b16 >= self.over_blue && r16 - g16 >= self.over_green
    }
}

/// White paint in PDOK's photo.
#[cfg(test)]
fn white(p: [u8; 3]) -> bool {
    PDOK_LEVELS.white(p)
}

/// Kerb paint in PDOK's photo.
#[cfg(test)]
fn paint(p: [u8; 3]) -> bool {
    PDOK_LEVELS.paint(p)
}

/// Grass (green or straw-green): the road's border, not the road.
pub(crate) fn green([r, g, b]: [u8; 3]) -> bool {
    g > r.saturating_add(3) && g > b.saturating_add(3)
}

pub(crate) fn luma([r, g, b]: [u8; 3]) -> f64 {
    0.299 * f64::from(r) + 0.587 * f64::from(g) + 0.114 * f64::from(b)
}

/// The photo's pixel at `l` beyond the asphalt edge (negative: on the
/// asphalt) on `side` (0 right, 1 left) of station `i`, where the track
/// mesh puts it (across the banked plane).
pub fn photo_at(track: &Track, photo: &Photo, origin: (f64, f64), i: usize, side: usize, l: f64) -> Option<[u8; 3]> {
    let st = &track.stations()[i % track.stations().len()];
    let sign = if side == 1 { 1.0 } else { -1.0 };
    let d = sign * (st.half_width + l) * st.bank.cos();
    photo.at(origin.0 + st.centre.x + st.left.x * d, origin.1 + st.centre.y + st.left.y * d)
}

/// One kerb found.
#[derive(Debug, Clone, PartialEq)]
pub struct Kerb {
    /// 0 right, 1 left.
    pub side: usize,
    /// Along the lap [m]; `to` below `from` runs across the line.
    pub from: f64,
    pub to: f64,
    pub length: f64,
    /// Width from the asphalt edge [m] (None: the track's kerb_width, for
    /// the generic rule's).
    pub width: Option<f64>,
    pub kind: KerbKind,
    /// Measured in the photo, or the generic rule's where the photo cannot
    /// be read.
    pub from_photo: bool,
    /// Where the paint starts across [m from the edge], its mean colour,
    /// and the named way it lies by.
    pub inner: f64,
    pub color: [u8; 3],
    /// Mean length of its stripes or blocks of one colour [m].
    pub stripe: f64,
    pub name: String,
}

#[cfg(test)]
impl Kerb {
    pub fn definition(&self) -> apex_track::KerbDefinition {
        let side = if self.side == 1 { apex_track::RunoffSide::Left } else { apex_track::RunoffSide::Right };
        apex_track::KerbDefinition { side, from: self.from, to: self.to, width: self.width, kind: self.kind }
    }
}

/// The kerbs, and what the measurement saw.
#[derive(Debug)]
pub struct Measured {
    pub kerbs: Vec<Kerb>,
    /// Per station [right, left]: unreadable (outside the photo or shade).
    pub unreadable: Vec<[bool; 2]>,
    /// The paint's outer edge per station [right, left] [m from the edge],
    /// where a kerb was seen.
    pub outer: Vec<[Option<f64>; 2]>,
    pub report: Vec<String>,
}

/// The kerbs along `track` (built with the generic rule's kerbs, which
/// stand where the photo cannot be read) in `photo`; `origin` is the
/// track frame's on the photo's grid, `names` the lap's named ways (grid).
pub fn measure(track: &Track, photo: &Photo, origin: (f64, f64), names: &[(String, Vec<(f64, f64)>)]) -> Measured {
    measure_with(track, photo, origin, names, PDOK_LEVELS)
}

/// `measure` with a photo's own colour levels.
pub fn measure_with(track: &Track, photo: &Photo, origin: (f64, f64), names: &[(String, Vec<(f64, f64)>)], levels: Levels) -> Measured {
    let st = track.stations();
    let n = st.len();
    let ds = track.length() / n as f64;
    let cells = ((TO - FROM) / ACROSS).round() as usize + 1;
    let offset = |k: usize| FROM + k as f64 * ACROSS;
    let window = (WINDOW / ds).round() as isize;
    let wrap = |i: isize| i.rem_euclid(n as isize) as usize;

    let mut unreadable = vec![[false; 2]; n];
    let mut outer = vec![[None; 2]; n];
    let mut inner_at = vec![[0.0; 2]; n];
    for side in 0..2 {
        // Classes per station and cell: 0 other, 1 white, 2 paint.
        let class: Vec<Vec<u8>> = (0..n)
            .map(|i| {
                (0..cells)
                    .map(|k| match photo_at(track, photo, origin, i, side, offset(k)) {
                        Some(p) if levels.paint(p) => 2,
                        Some(p) if levels.white(p) => 1,
                        _ => 0,
                    })
                    .collect()
            })
            .collect();
        // Unreadable: shade over at least MIN_SHADE (a car or a pole's
        // shadow on the verge is not).
        let mut dark = vec![false; n];
        for (i, d) in dark.iter_mut().enumerate() {
            let mut lumas: Vec<f64> = (0..cells)
                .filter(|&k| offset(k) <= SHADE_TO)
                .filter_map(|k| photo_at(track, photo, origin, i, side, offset(k)).map(luma))
                .collect();
            lumas.sort_by(f64::total_cmp);
            *d = lumas.len() < 3 || lumas[lumas.len() / 2] < SHADE;
        }
        for (a, b) in runs(&dark, 0) {
            if (b - a + 1) as f64 * ds >= MIN_SHADE {
                for i in a..=b {
                    unreadable[wrap(i)][side] = true;
                }
            }
        }
        // Per station: the run of kerb cells from near the edge outwards.
        let near = (PAINT_NEAR / ACROSS).round() as usize;
        for i in 0..n as isize {
            let is_kerb = |k: usize| {
                // Paint anywhere within PAINT_NEAR across (the narrow
                // kerbs' red is faint, a pixel here and there), beside
                // white or in a long block of it.
                let (mut kerbish, mut white, mut painted) = (0, 0, 0);
                for j in -window..=window {
                    let row = &class[wrap(i + j)];
                    kerbish += usize::from(row[k] > 0);
                    white += usize::from(row[k] == 1);
                    painted += usize::from(row[k.saturating_sub(near)..(k + near + 1).min(cells)].contains(&2));
                }
                let all = (2 * window + 1) as usize;
                painted >= MIN_EACH && (white >= MIN_EACH || 2 * painted >= all) && kerbish as f64 >= KERB_SHARE * all as f64
            };
            let Some(first) = (0..cells).take_while(|&k| offset(k) <= START_WITHIN).find(|&k| is_kerb(k)) else { continue };
            // Away from the edge, it borders the road, not grass.
            let inside = offset(first) - BORDER;
            if inside > 0.0 && photo_at(track, photo, origin, wrap(i), side, inside).is_none_or(green) {
                continue;
            }
            let last = (first..cells).take_while(|&k| is_kerb(k)).last().unwrap_or(first);
            if (last - first + 1) as f64 * ACROSS >= MIN_ACROSS {
                outer[wrap(i)][side] = Some(offset(last) + 0.5 * ACROSS);
                inner_at[wrap(i)][side] = offset(first) - 0.5 * ACROSS;
            }
        }
        // The station's own pixels across the kerb: kerb-coloured?
        let own = |i: usize, inner: f64, o: f64| {
            let ks: Vec<usize> = (0..cells).filter(|&k| offset(k) >= inner.max(0.0) && offset(k) <= o).collect();
            let kerbish = ks.iter().filter(|&&k| class[i][k] > 0).count();
            !ks.is_empty() && kerbish as f64 >= END_SHARE * ks.len() as f64
        };
        // Bridge gaps up to BRIDGE where the kerb's band stays white or
        // painted (its paint faded): one kerb, not two.
        let found = |outer: &[[Option<f64>; 2]]| outer.iter().map(|o| o[side].is_some()).collect::<Vec<_>>();
        let pieces = runs(&found(&outer), 0);
        for w in 0..pieces.len() {
            let ((_, b), (c, _)) = (pieces[w], pieces[(w + 1) % pieces.len()]);
            let c = if c <= b { c + n as isize } else { c };
            let gap_len = c - b - 1;
            if pieces.len() < 2 || gap_len < 1 || gap_len as f64 * ds > BRIDGE {
                continue;
            }
            let (o, inner) = (outer[wrap(b)][side].unwrap_or(0.0).max(outer[wrap(c)][side].unwrap_or(0.0)), inner_at[wrap(b)][side].min(inner_at[wrap(c)][side]));
            let kerbish = (b + 1..c).filter(|&i| own(wrap(i), inner, o)).count();
            if kerbish as f64 >= BRIDGE_SHARE * gap_len as f64 {
                for i in b + 1..c {
                    outer[wrap(i)][side] = Some(o);
                    inner_at[wrap(i)][side] = inner;
                }
            }
        }
        // Trim each run's ends to its own paint.
        for (a, b) in runs(&found(&outer), 0) {
            let o = median((a..=b).filter_map(|i| outer[wrap(i)][side]).collect());
            let inner = median((a..=b).map(|i| inner_at[wrap(i)][side]).collect());
            let mut a2 = a;
            while a2 < b && !own(wrap(a2), inner, o) {
                outer[wrap(a2)][side] = None;
                a2 += 1;
            }
            let mut b2 = b;
            while b2 > a2 && !own(wrap(b2), inner, o) {
                outer[wrap(b2)][side] = None;
                b2 -= 1;
            }
        }
    }

    // Kerbs: the photo's stations, plus the rule's where the photo cannot
    // be read; gaps closed; short ones dropped.
    let rule = track.kerbs();
let ranges = name_ranges(track, origin, names);
    let gap = (GAP / ds).round() as isize;
    let min_len = (MIN_LENGTH / ds).round() as isize;
    let mut kerbs = Vec::new();
    for side in 0..2 {
        let on: Vec<bool> = (0..n).map(|i| outer[i][side].is_some() || (unreadable[i][side] && rule[i][side])).collect();
        for (a, b) in runs(&on, gap) {
            if b - a + 1 < min_len {
                continue;
            }
            let photo_stations: Vec<usize> = (a..=b).map(wrap).filter(|&i| outer[i][side].is_some()).collect();
            let (from, to) = (st[wrap(a)].s, st[wrap(b)].s);
            let length = (b - a + 1) as f64 * ds;
            let name = corner_name(&ranges, st[wrap((a + b) / 2)].s, track.length());
            if photo_stations.is_empty() {
                kerbs.push(Kerb { side, from, to, length, width: None, kind: KerbKind::Raised, from_photo: false, inner: 0.0, color: [0, 0, 0], stripe: 0.0, name });
                continue;
            }
            let width = median(photo_stations.iter().map(|&i| outer[i][side].unwrap_or(0.0)).collect()).clamp(apex_track::KERB_WIDTH[0], apex_track::KERB_WIDTH[1]);
            let inner = median(photo_stations.iter().map(|&i| inner_at[i][side]).collect());
            let painted = width - inner.max(0.0);
            // Mean colour of the paint in its middle third across.
            let mut sum = [0u64; 3];
            let mut count = 0;
            for &i in &photo_stations {
                for k in 0..cells {
                    let l = offset(k);
                    if l > inner + painted / 3.0
                        && l < inner + 2.0 * painted / 3.0
                        && let Some(p) = photo_at(track, photo, origin, i, side, l).filter(|&p| levels.paint(p))
                    {
                        for (s, v) in sum.iter_mut().zip(p) {
                            *s += u64::from(v);
                        }
                        count += 1;
                    }
                }
            }
            let color = if count > 0 { sum.map(|s| (s / count) as u8) } else { [0, 0, 0] };
            // Flat: wide, in long blocks of paint (Zandvoort's are about
            // 7 m); the narrow serrated kerbs' stripes are about a metre.
            let stripe = stripe_length(track, photo, origin, side, (from, length), inner.max(0.0) + 0.5 * painted, levels);
            let kind = if painted >= FLAT_FROM && stripe >= FLAT_STRIPE { KerbKind::Flat } else { KerbKind::Raised };
            kerbs.push(Kerb { side, from, to, length, width: Some((width * 10.0).round() / 10.0), kind, from_photo: true, inner, color, stripe, name });
        }
    }
    kerbs.sort_by(|a, b| a.from.total_cmp(&b.from).then(a.side.cmp(&b.side)));

    let unread = unreadable.iter().flatten().filter(|&&u| u).count();
    let total = |f: &dyn Fn(&Kerb) -> bool| {
        let k: Vec<&Kerb> = kerbs.iter().filter(|k| f(k)).collect();
        (k.len(), k.iter().map(|k| k.length).sum::<f64>())
    };
    let (all, all_m) = total(&|_| true);
    let (raised, raised_m) = total(&|k| k.from_photo && k.kind == KerbKind::Raised);
    let (flat, flat_m) = total(&|k| k.from_photo && k.kind == KerbKind::Flat);
    let (generic, generic_m) = total(&|k| !k.from_photo);
    let report = vec![
        format!(
            "kerbs from the aerial photo: {all} ({all_m:.0} m): {raised} raised ({raised_m:.0} m), {flat} flat ({flat_m:.0} m), {generic} by curvature where the photo cannot be read ({generic_m:.0} m); photo unreadable at {:.1} % of station sides",
            100.0 * unread as f64 / (2 * n) as f64
        ),
        format!("  (by curvature alone: {})", curvature_summary(rule, ds)),
    ];
    Measured { kerbs, unreadable, outer, report }
}

/// Count and length of the generic rule's kerbs.
pub fn curvature_summary(rule: &[[bool; 2]], ds: f64) -> String {
    let all = curvature_runs(rule, ds);
    format!("{} kerbs, {:.0} m", all.len(), all.iter().map(|r| r.3).sum::<f64>())
}

/// The generic rule's kerbs: (side, from, to, length [m]), by side.
pub fn curvature_runs(rule: &[[bool; 2]], ds: f64) -> Vec<(usize, f64, f64, f64)> {
    let n = rule.len() as isize;
    let mut out = Vec::new();
    for side in 0..2 {
        let on: Vec<bool> = rule.iter().map(|k| k[side]).collect();
        for (a, b) in runs(&on, 0) {
            out.push((side, a as f64 * ds, b.rem_euclid(n) as f64 * ds, (b - a + 1) as f64 * ds));
        }
    }
    out
}

/// Runs of `true` round the lap as (first, last) station, first in
/// [0, n), last possibly past n (across the line); gaps of up to `gap`
/// stations closed.
pub(crate) fn runs(on: &[bool], gap: isize) -> Vec<(isize, isize)> {
    let n = on.len() as isize;
    let at = |i: isize| on[i.rem_euclid(n) as usize];
    if !on.iter().any(|&b| b) {
        return Vec::new();
    }
    if on.iter().all(|&b| b) {
        return vec![(0, n - 1)];
    }
    // Start after a gap longer than `gap`, so no run is split by the start.
    let start = (0..n).find(|&i| !at(i) && (1..=gap).all(|k| !at(i - k))).map_or(0, |i| i + 1);
    let mut out: Vec<(isize, isize)> = Vec::new();
    let mut i = start;
    while i < start + n {
        if !at(i) {
            i += 1;
            continue;
        }
        let a = i;
        while i < start + n && at(i) {
            i += 1;
        }
        match out.last_mut() {
            Some(last) if a - last.1 - 1 <= gap => last.1 = i - 1,
            _ => out.push((a, i - 1)),
        }
    }
    // Wrap the first run's start into [0, n).
    out.into_iter()
        .map(|(a, b)| {
            let shift = a.div_euclid(n) * n;
            (a - shift, b - shift)
        })
        .collect()
}

pub(crate) fn median(mut v: Vec<f64>) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

/// Each named way's stretch of the lap: (name, start, end) [m], its nodes'
/// nearest stations, `end` below `start` across the line.
pub(crate) fn name_ranges(track: &Track, origin: (f64, f64), names: &[(String, Vec<(f64, f64)>)]) -> Vec<(String, f64, f64)> {
    let st = track.stations();
    let length = track.length();
    let s_of = |p: &(f64, f64)| {
        let (x, y) = (p.0 - origin.0, p.1 - origin.1);
        st.iter().min_by(|a, b| (a.centre.x - x).hypot(a.centre.y - y).total_cmp(&(b.centre.x - x).hypot(b.centre.y - y))).map_or(0.0, |a| a.s)
    };
    names
        .iter()
        .filter_map(|(name, pts)| {
            let mut s: Vec<f64> = pts.iter().map(s_of).collect();
            s.sort_by(f64::total_cmp);
            // The stretch is the lap less the widest gap between its nodes.
            let k = (0..s.len()).max_by(|&a, &b| {
                let gap = |i: usize| (s[(i + 1) % s.len()] - s[i]).rem_euclid(length);
                gap(a).total_cmp(&gap(b))
            })?;
            Some((name.clone(), s[(k + 1) % s.len()], s[k]))
        })
        .collect()
}

/// The corner a kerb at `s` belongs to: the named way whose stretch holds
/// it, else the nearest within NAME_WITHIN along the lap ("after X",
/// "before X"), else "-".
pub(crate) fn corner_name(ranges: &[(String, f64, f64)], s: f64, length: f64) -> String {
    let within = |a: f64, b: f64| (s - a).rem_euclid(length) <= (b - a).rem_euclid(length);
    if let Some((name, _, _)) = ranges.iter().find(|(_, a, b)| within(*a, *b)) {
        return name.clone();
    }
    let after = ranges.iter().map(|(n, _, b)| (n, (s - b).rem_euclid(length))).min_by(|a, b| a.1.total_cmp(&b.1));
    let before = ranges.iter().map(|(n, a, _)| (n, (a - s).rem_euclid(length))).min_by(|a, b| a.1.total_cmp(&b.1));
    match (after, before) {
        (Some((n, d)), Some((_, e))) if d <= e && d <= NAME_WITHIN => format!("after {n}"),
        (_, Some((m, e))) if e <= NAME_WITHIN => format!("before {m}"),
        (Some((n, d)), _) if d <= NAME_WITHIN => format!("after {n}"),
        _ => "-".to_string(),
    }
}

/// Mean length of the runs of one colour (paint or white) along a kerb
/// on `side` from `span.0` for `span.1` metres, `l` beyond the edge,
/// looked at every STRIPE_STEP [m]: stripes or blocks.
fn stripe_length(track: &Track, photo: &Photo, origin: (f64, f64), side: usize, span: (f64, f64), l: f64, levels: Levels) -> f64 {
    let st = track.stations();
    let n = st.len();
    let ds = track.length() / n as f64;
    let steps = (span.1 / STRIPE_STEP) as usize;
    let mut classes = Vec::with_capacity(steps);
    for k in 0..steps {
        let s = span.0 + k as f64 * STRIPE_STEP;
        let (i, f) = ((s / ds).floor() as usize, (s / ds).fract());
        let (a, b) = (&st[i % n], &st[(i + 1) % n]);
        let sign = if side == 1 { 1.0 } else { -1.0 };
        let at = |t: &apex_track::Station| {
            let d = sign * (t.half_width + l) * t.bank.cos();
            (t.centre.x + t.left.x * d, t.centre.y + t.left.y * d)
        };
        let (p, q) = (at(a), at(b));
        let px = photo.at(origin.0 + p.0 + (q.0 - p.0) * f, origin.1 + p.1 + (q.1 - p.1) * f);
        classes.push(px.map_or(0, |p| if levels.paint(p) { 2 } else { u8::from(levels.white(p)) }));

    }
    // Runs of paint or white, a stray other pixel inside one ignored.
    let mut lengths = Vec::new();
    let (mut current, mut len) = (0u8, 0usize);
    for (k, &c) in classes.iter().enumerate() {
        let c = if c == 0 && k + 1 < classes.len() && classes[k + 1] == current { current } else { c };
        if c == current {
            len += 1;
        } else {
            if current > 0 && len > 1 {
                lengths.push(len as f64 * STRIPE_STEP);
            }
            (current, len) = (c, 1);
        }
    }
    if lengths.is_empty() { 0.0 } else { lengths.iter().sum::<f64>() / lengths.len() as f64 }
}

/// The name of a kerb set by hand (the edits file's `[[kerb]]`, APE-413)
/// starts with this.
pub const HAND: &str = "hand edit";

/// The track file's `[[kerb]]` tables.
pub fn toml(kerbs: &[Kerb]) -> String {
    let mut t = String::new();
    if kerbs.is_empty() {
        return t;
    }
    let _ = writeln!(t, "\n# Kerbs (APE-354): measured in the aerial photo (side, start and end, width from the");
    let _ = writeln!(t, "# asphalt edge, the paint's mean colour); flat if wider than {FLAT_FROM} m, else raised. Heights and");
    let _ = writeln!(t, "# shapes are estimates (the photo shows none). \"by curvature\": the generic rule's, where");
    let _ = writeln!(t, "# the photo cannot be read (shade).");
    for k in kerbs {
        let what = if k.from_photo {
            format!("photo, rgb {:?}", k.color)
        } else if k.name.starts_with(HAND) {
            "by hand".to_string()
        } else {
            "by curvature".to_string()
        };
        let _ = writeln!(t, "[[kerb]] # {}, {:.0} m, {what}", k.name, k.length);
        let _ = writeln!(t, "side = {:?}", if k.side == 1 { "left" } else { "right" });
        let _ = writeln!(t, "from = {:.1}", k.from);
        let _ = writeln!(t, "to = {:.1}", k.to);
        if let Some(w) = k.width {
            let _ = writeln!(t, "width = {w:.1}");
        }
        let _ = writeln!(t, "kind = {:?}", k.kind.name());
    }
    t
}

/// `kerbs.txt`: the report and one line a kerb.
pub fn text(m: &Measured, rule: &[[bool; 2]], ds: f64) -> String {
    let before = curvature_summary(rule, ds);
    let mut t = String::new();
    let _ = writeln!(t, "Kerbs measured in the aerial photo (APE-354). Before: by curvature, {before}.");
    for l in &m.report {
        let _ = writeln!(t, "{l}");
    }
    let _ = writeln!(t, "\n  side   from     to  length  width  kind    source        inner  stripe  colour           corner");
    for k in &m.kerbs {
        let _ = writeln!(
            t,
            "  {:<5} {:6.0} {:6.0} {:6.0}  {:>5}  {:<6}  {:<12} {:5.1}  {:6.1}  {:<15}  {}",
            if k.side == 1 { "left" } else { "right" },
            k.from,
            k.to,
            k.length,
            k.width.map_or("-".to_string(), |w| format!("{w:.1}")),
            k.kind.name(),
            if k.from_photo { "photo" } else { "by curvature" },
            k.inner,
            k.stripe,
            format!("{:?}", k.color),
            k.name
        );
    }
    let _ = writeln!(t, "\nBefore, by curvature:\n  side   from     to  length");
    for (side, from, to, length) in curvature_runs(rule, ds) {
        let _ = writeln!(t, "  {:<5} {from:6.0} {to:6.0} {length:6.0}", if side == 1 { "left" } else { "right" });
    }
    t
}

/// The lap straightened (`kerbs.png`): per side, the photo across the
/// edge (from `-INSIDE` to `OUTSIDE`, every `PX_ACROSS`) against distance
/// along the lap (every `PX_ALONG`), in rows of `ROW` m; left side above
/// (outside at the top), right below (outside at the bottom). Marked: the
/// generic rule's kerbs (cyan, 1 m in: before), the measured kerbs (yellow
/// raised, orange flat, white by curvature: their width out, and 1.2 m in),
/// the paint's outer edge station by station (magenta), the photo
/// unreadable (purple, 1.6 m in), ticks every 50 m.
pub fn straightened(track: &Track, photo: &Photo, origin: (f64, f64), rule: &[[bool; 2]], m: &Measured) -> (usize, usize, Vec<u8>) {
    const INSIDE: f64 = 2.0;
    const OUTSIDE: f64 = 6.0;
    const PX_ACROSS: f64 = 0.1;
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
    // Each station's measured kerb: (side, kind, outer, from_photo).
    let mut after = vec![[None; 2]; n];
    for k in &m.kerbs {
        let a = (k.from / ds).round() as usize;
        let len = ((k.to - k.from).rem_euclid(track.length()) / ds).round() as usize;
        for j in 0..=len {
            after[(a + j) % n][k.side] = Some((k.kind, k.width.unwrap_or(track.definition.kerb_width), k.from_photo));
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
                    let px = photo_at(track, photo, origin, i, side, l).unwrap_or([255, 0, 255]);
                    let o = 3 * (y_of(l) * w + x);
                    rgb[o..o + 3].copy_from_slice(&px);
                }
                let mut mark = |l: f64, c: [u8; 3]| {
                    let o = 3 * (y_of(l) * w + x);
                    rgb[o..o + 3].copy_from_slice(&c);
                };
                if rule[i][side] {
                    mark(-1.0, [0, 220, 240]);
                }
                if let Some((kind, width, from_photo)) = after[i][side] {
                    let c = match (from_photo, kind) {
                        (false, _) => [255, 255, 255],
                        (true, KerbKind::Flat) => [255, 120, 0],
                        (true, KerbKind::Raised) => [255, 240, 0],
                    };
                    mark(width, c);
                    mark(-1.2, c);
                }
                if let Some(o) = m.outer[i][side] {
                    mark(o - 0.1, [230, 0, 200]);
                }
                if m.unreadable[i][side] {
                    mark(-1.6, [120, 0, 160]);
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

#[cfg(test)]
mod tests {
    use super::*;

    /// Runs round the lap: gaps closed, across the line joined, all or
    /// none.
    #[test]
    fn runs_wrap_and_close_gaps() {
        let on = |s: &str| s.chars().map(|c| c == '#').collect::<Vec<_>>();
        assert_eq!(runs(&on("..##..#..."), 0), vec![(2, 3), (6, 6)]);
        assert_eq!(runs(&on("..##..#..."), 2), vec![(2, 6)]);
        assert_eq!(runs(&on("#..##....#"), 0), vec![(3, 4), (9, 10)]);
        assert_eq!(runs(&on("#.##.....#"), 1), vec![(9, 13)]);
        assert_eq!(runs(&on("....."), 3), vec![]);
        assert_eq!(runs(&on("####"), 0), vec![(0, 3)]);
    }

    /// Paint and white from the 2024 photo at Zandvoort: the narrow kerbs'
    /// red (mixed with white), the flat kerbs' orange, white; not sand,
    /// concrete, grass or asphalt.
    #[test]
    fn tells_kerb_paint_from_sand() {
        for p in [[248, 225, 200], [254, 229, 205], [245, 228, 208], [235, 180, 110], [240, 110, 90]] {
            assert!(paint(p), "{p:?}");
        }
        for p in [[254, 254, 252], [231, 231, 229], [255, 253, 250]] {
            assert!(white(p) && !paint(p), "{p:?}");
        }
        for p in [[205, 199, 187], [213, 201, 189], [191, 182, 173], [210, 204, 190], [121, 139, 115], [158, 160, 159], [78, 92, 108]] {
            assert!(!paint(p) && !white(p), "{p:?}");
        }
    }

    /// The kerbs come out in the track file as they were measured (the
    /// generic rule's without a width), and Zandvoort's file lists them:
    /// both kinds, all from the photo but where it is in shade.
    #[test]
    fn kerbs_pass_through_to_the_track_file() {
        #[derive(serde::Deserialize)]
        struct Kerbs {
            kerb: Vec<apex_track::KerbDefinition>,
        }
        let kerb = |side, from, to, width: Option<f64>, kind, from_photo| Kerb { side, from, to, length: 0.0, width, kind, from_photo, inner: 0.0, color: [0; 3], stripe: 0.0, name: "Tarzanbocht".into() };
        let kerbs = [kerb(1, 383.0, 458.0, Some(2.4), KerbKind::Flat, true), kerb(0, 4200.0, 30.0, None, KerbKind::Raised, false)];
        let back: Kerbs = toml::from_str(&toml(&kerbs)).unwrap();
        assert_eq!(back.kerb, kerbs.iter().map(Kerb::definition).collect::<Vec<_>>());
        assert_eq!(toml(&[]), "");

        let file: apex_track::TrackDefinition = toml::from_str(&std::fs::read_to_string("../../data/tracks/zandvoort.toml").unwrap()).unwrap();
        let photo = file.kerbs.iter().filter(|k| k.width.is_some()).count();
        assert!(photo >= 20 && photo + 3 >= file.kerbs.len(), "{photo} of {} kerbs from the photo", file.kerbs.len());
        for kind in [KerbKind::Raised, KerbKind::Flat] {
            assert!(file.kerbs.iter().any(|k| k.kind == kind), "no {kind:?} kerbs");
        }
    }
}
