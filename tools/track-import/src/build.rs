//! From an outline and LiDAR terrain to a track: centreline, width,
//! elevation, banking and the ground around it.
//!
//! 1. **Outline:** the OpenStreetMap ways in driving order, projected to
//!    the National Grid, resampled every metre and smoothed (Gaussian,
//!    sigma 5 m) to take the corners off the mapped polyline.
//! 2. **Edges:** left and right of every station, the asphalt edge in the
//!    LiDAR intensity where the recipe has it (`intensity_edge`: asphalt
//!    returns little of the laser, grass, paint and kerbs much more), or in
//!    the aerial photo's asphalt-ness band (`photo`, APE-316: the same
//!    search with the band's own levels), else a ray to the nearest mapped
//!    grass edge 3-9 m away. Where both sides are found, the width
//!    is their sum and the centre is shifted to their middle; where one is,
//!    the centre is placed half the typical width from it. The typical
//!    width is the median of the two-sided widths; with fewer than 10 % of
//!    stations mapped on both sides it is the recipe's `width`. Both are
//!    interpolated over the gaps, smoothed over 15 m and limited (shift
//!    3 m, width typical - 1.5 .. + 3.5 m), which also absorbs most of the
//!    few metres of datum-shift error. Hand-drawn edges (the edits file's
//!    `[[edge]]`) go in after, each side on its own and free of those
//!    limits (`hand_edges`, APE-422).
//! 3. **Surface:** at every station a plane is fitted to the LiDAR heights
//!    across the asphalt (0.6 m in from each edge, 1 m either side along
//!    the track, 0.5 m apart): its height on the centreline is the track
//!    height, its cross slope the bank. Where the fit leaves more than
//!    0.2 m RMS (an earth bank or a wall inside the fitted width), it is
//!    redone on the samples on the dominant plane (`robust_line`). Heights are smoothed with sigma
//!    3 m and banks with 8 m: the 1 m composite is accurate to ~0.15 m,
//!    so shorter features are noise (the track file adds its own fine
//!    roughness). What the plane leaves is the **cross-section profile**
//!    (APE-358): the same samples' heights off the plane, fitted with a
//!    line straight between [`apex_track::PROFILE_KNOTS`] places evenly
//!    across the asphalt (its edges extrapolated from the fit 0.6 m in),
//!    smoothed along the lap as the bank is. It carries a banking that
//!    steepens towards the outside (Hugenholtzbocht: 4 deg on the inside,
//!    17 on the outside, which the plane averages to 10) and the crown of
//!    the straights. On **coarse terrain** (cells over a third of the asphalt's
//!    width, e.g. a 5 m DTM under an 11 m track: APE-174) the cross slope
//!    is mostly the ground beside the road, so the bank is not measured
//!    (left level), and the heights are first despiked: a station more
//!    than [`DESPIKE_LIMIT`] off the median of the [`DESPIKE_HALF`] either
//!    side is a spike, and each run of spikes, widened by [`DESPIKE_PAD`],
//!    is bridged by a straight line. Such grids, made from topographic surveys,
//!    keep underpasses cut into a road and bridge decks over it (Monza's
//!    main straight and its old banking); a circuit has no 2 m dip over
//!    30 m. Heights are then smoothed with sigma [`COARSE_SIGMA_CELLS`]
//!    cells: such a grid is stitched from surveys, with steps of a metre
//!    or so at the seams. With the recipe's `despike`, fine terrain's
//!    heights are despiked too, on a shorter window and a smaller limit
//!    ([`FINE_DESPIKE_LIMIT`]), the bank bridged over the same stations:
//!    where the lap crosses a tunnel the ground model has a filled gap
//!    under the deck (Zandvoort's main straight). The edits file's
//!    height and bank edits (`[[elevation]]`, APE-424: see
//!    [`crate::elevation`]) go in last, on the smoothed profile, and the
//!    ground beside the road follows them in step 5.
//! 4. **Knots** every 4 m: [x, y, z, bank, width] in a frame with its
//!    horizontal origin on the start/finish line (x east, y north) and z
//!    up from the lowest ground in the heightmap. The width is the
//!    asphalt's along the banked plane (the measured level width over
//!    cos bank), as the track lays it.
//! 5. **Ground:** the LiDAR resampled every 2 m over the track's extent
//!    plus a margin, faded down to that lowest height (z = 0) over the
//!    outermost 150 m so it meets the flat world beyond. Measuring from the
//!    lowest ground keeps all of it on or above the renderer's z = 0
//!    ground plane, which would otherwise hide whatever lies below it.
//!    Where elevation edits moved the road, the ground beside it moves
//!    with it ([`Built::lift`]; the lowest height is taken after).

use crate::elevation::{self, Lift};
use crate::geotiff::Raster;

/// What the importer needs besides the data files.
#[derive(Debug, Clone)]
pub struct Settings {
    /// Start/finish line: the station nearest this grid point.
    pub start: (f64, f64),
    /// Ground margin around the track's extent [m].
    pub margin: f64,
    /// Ground grid spacing [m].
    pub cell: f64,
    /// Typical asphalt width [m] to use when too few stations have grass
    /// edges mapped on both sides to measure it.
    pub width: Option<f64>,
    /// Bridge dips in fine terrain's heights along the lap (the recipe's
    /// `despike`: a gap in the ground under a deck, filled from a tunnel
    /// below; see [`FINE_DESPIKE_LIMIT`]).
    pub despike: bool,
    /// Asphalt edges drawn by hand (the edits file's `[[edge]]`, APE-413):
    /// where a station's cross-section meets one, it is that side's edge.
    pub forced_edges: Vec<ForcedEdge>,
    /// Height and bank edits along the lap (the edits file's
    /// `[[elevation]]`, APE-424), applied in order to the smoothed profile.
    pub elevation: Vec<elevation::Edit>,
}

/// An asphalt edge drawn by hand on one side: at every station whose
/// cross-section ray (out to [`FORCED_REACH`]) crosses `points`, the
/// crossing is the edge on that side, in place of the photo's, the
/// intensity's or the mapped grass's. It goes in over the measured edges
/// side by side, free of the width limits (see `hand_edges`).
#[derive(Debug, Clone, PartialEq)]
pub struct ForcedEdge {
    /// The left side (in the direction of travel), else the right.
    pub left: bool,
    /// Grid easting, northing [m].
    pub points: Vec<(f64, f64)>,
}

/// A hand-drawn edge counts out to this from the centreline [m].
pub const FORCED_REACH: f64 = 15.0;
/// ... and from this (the ray's start itself is no edge) [m].
const FORCED_MIN: f64 = 0.5;

/// Station spacing [m].
const DS: f64 = 1.0;
/// Outline smoothing [m] (Gaussian sigma).
const OUTLINE_SIGMA: f64 = 5.0;
/// A grass edge counts between these distances from the outline [m].
const EDGE_MIN: f64 = 3.0;
const EDGE_MAX: f64 = 9.0;
/// An intensity edge counts between these distances from the outline [m].
const INTENSITY_MIN: f64 = 2.0;
const INTENSITY_MAX: f64 = 9.0;
/// LiDAR intensity edge detection (see `intensity_edge`): asphalt reads at
/// most this, and grass is brighter by this factor or this much (whichever
/// is more). Surveys differ in scale: asphalt ~40 and grass 150-500 in the
/// 2018 Brands Hatch tile, asphalt ~15 and grass 40-130 in the 2021 ones;
/// the factor does the work, the margin only guards a near-black asphalt
/// level against noise.
const ASPHALT_MAX: f64 = 120.0;
const BRIGHTER_FACTOR: f64 = 2.5;
const BRIGHTER_BY: f64 = 25.0;

/// The levels `intensity_edge` tells asphalt from its border by, in a band
/// where asphalt reads low: the asphalt level at most `asphalt_max`, the
/// border brighter by `brighter_factor` times it or `brighter_by` more,
/// whichever is more.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeTuning {
    pub asphalt_max: f64,
    pub brighter_factor: f64,
    pub brighter_by: f64,
}

impl EdgeTuning {
    /// The Environment Agency's LiDAR intensity.
    pub const LIDAR: Self = Self { asphalt_max: ASPHALT_MAX, brighter_factor: BRIGHTER_FACTOR, brighter_by: BRIGHTER_BY };
}

/// What the asphalt edges are measured in besides the mapped grass: bands
/// where asphalt reads low (LiDAR intensity tiles, or the aerial photo's
/// `photo::asphaltness`), with their own levels.
#[derive(Debug, Clone, Copy)]
pub struct EdgeSource<'a> {
    pub rasters: &'a [Raster],
    pub tuning: EdgeTuning,
    /// What they are, for the report ("LiDAR intensity").
    pub what: &'static str,
}

impl EdgeSource<'_> {
    /// Nothing: the mapped grass alone.
    pub const NONE: EdgeSource<'static> = EdgeSource { rasters: &[], tuning: EdgeTuning::LIDAR, what: "nothing" };

    pub fn is_empty(&self) -> bool {
        self.rasters.is_empty()
    }
}

/// Width and centre-shift smoothing [m].
const EDGE_SIGMA: f64 = 15.0;
/// Largest centre shift [m].
const SHIFT_LIMIT: f64 = 3.0;
/// Widths are kept within this much of the typical width [m].
const WIDTH_BELOW: f64 = 1.5;
const WIDTH_ABOVE: f64 = 3.5;
/// Final centreline smoothing [m].
const CENTRE_SIGMA: f64 = 4.0;
/// The surface fit stays this far inside the edges [m].
const FIT_INSET: f64 = 0.6;
/// A station whose surface fit leaves an RMS residual above this [m] is
/// refitted robustly (see `robust_line`).
const ROBUST_ABOVE: f64 = 0.2;
/// Height and bank smoothing [m] (the bank's for the profile too).
const HEIGHT_SIGMA: f64 = 3.0;
const BANK_SIGMA: f64 = 8.0;
/// Places across the asphalt the profile is measured at.
const PROFILE: usize = apex_track::PROFILE_KNOTS;
/// Where the robust refit leaves samples off the plane, the profile is
/// fitted on those within this of it [m].
const PROFILE_KEEP: f64 = 0.15;
/// Terrain is coarse when its cell is over this fraction of the typical width.
const COARSE_CELL: f64 = 1.0 / 3.0;
/// Coarse terrain's height despike: the window either side [m] and how far
/// a station may stand off its median [m].
/// The window is over twice the artefacts' 30 m, so they never make its
/// median; a crest or dip of radius R stands c = 1/R off it by about
/// (half/2)^2 / (2R), so curves tighter than ~400 m (none on such a flat
/// circuit) would be clipped too.
const DESPIKE_HALF: f64 = 40.0;
const DESPIKE_LIMIT: f64 = 0.5;
/// A spike's flanks lie under the limit; each run is widened by this
/// either side before it is bridged [m].
const DESPIKE_PAD: f64 = 10.0;
/// Fine terrain's despike, when the recipe asks for it (`despike`): the
/// same, on a shorter window and a smaller limit. A LiDAR ground model
/// leaves out bridge decks, so where the lap crosses a tunnel the ground
/// under it is a gap, filled from round about (and from the tunnel's
/// floor): a dip of a few decimetres over ten metres at Zandvoort, which
/// throws a car at 170 km/h into the air. A crest or dip of radius R
/// stands about (half/2)^2 / (2R) off the median: 0.05 m at 500 m, so
/// real road profiles are kept. The bank is bridged over the same
/// stations.
const FINE_DESPIKE_HALF: f64 = 20.0;
const FINE_DESPIKE_LIMIT: f64 = 0.2;
const FINE_DESPIKE_PAD: f64 = 5.0;
/// Coarse terrain's height smoothing, in cells (sigma).
const COARSE_SIGMA_CELLS: f64 = 2.0;
/// One knot every this many stations.
const KNOT_EVERY: usize = 4;
/// Ground fades to z = 0 over this distance inside its border [m]: the
/// track crate's, whose far land (`apex_track::horizon`) covers that rim.
const FADE: f64 = apex_track::HEIGHTMAP_FADE;
/// Heightmap resolution [m per stored unit].
pub const HEIGHT_SCALE: f64 = 0.01;

type P = (f64, f64);
/// Per station [left, right]: an edge's distance along the ray, if any [m].
type Sides = [Option<f64>; 2];

/// The result: the track's knots, the ground and a report.
#[derive(Debug, Clone)]
pub struct Built {
    /// [x, y, z, bank_deg, width] in the local frame.
    pub knots: Vec<[f64; 5]>,
    /// Each knot's cross-section profile: heights above its banked plane
    /// [m] at [`PROFILE`] places across, right edge to left. Empty on
    /// coarse terrain (not measured).
    pub profile: Vec<[f64; PROFILE]>,
    /// Typical asphalt width [m] (median where both edges are mapped).
    pub width: f64,
    /// Fraction of stations with grass edges mapped on both sides (width
    /// measured) and on one side only (centre placed, width filled in).
    pub width_measured: (f64, f64),
    /// The typical width is the recipe's, not measured.
    pub width_from_recipe: bool,
    /// Fraction of station sides whose edge came from the edge source
    /// (LiDAR intensity or the photo), and with any edge found.
    pub edges_from_intensity: f64,
    pub edges_found: f64,
    /// What the edge source is ("LiDAR intensity"), and the fraction of
    /// sides the mapped grass alone finds (the build without it).
    pub edges_what: &'static str,
    pub edges_from_grass_alone: Option<f64>,
    /// Local frame origin: grid easting, northing and height [m].
    pub origin: (f64, f64, f64),
    pub heightmap: Heightmap,
    pub report: Vec<String>,
    /// Every station (1 m apart) from the start/finish line, for the
    /// diagnostics: grid easting, northing, height above Ordnance Datum
    /// [m], bank [deg] and width [m].
    pub stations: Vec<[f64; 5]>,
    /// Start/finish line's distance from the requested point [m].
    pub start_miss: f64,
    /// Steepest grade along the lap (rise over run).
    pub max_grade: f64,
    /// Largest RMS residual of the surface plane fit [m].
    pub fit_residual: f64,
    /// Ground samples outside the LiDAR tile.
    pub missing_ground: usize,
    /// Per hand-drawn edge (`Settings::forced_edges`), the stations it set
    /// (in the last edge pass).
    pub forced_edges_set: Vec<usize>,
    /// Where each station's numbers came from (the diagnostics'
    /// `stations.csv`).
    pub provenance: Provenance,
    /// Per height and bank edit (`Settings::elevation`), what it did.
    pub elevation: Vec<elevation::Applied>,
    /// The ground's change beside the road those edits moved (empty
    /// without): the heightmap has it; whatever else stands on the ground
    /// (the pit lane) adds it to the terrain's heights.
    pub lift: Lift,
}

#[derive(Debug, Clone)]
pub struct Heightmap {
    /// South-west sample, local frame [m].
    pub origin: (f64, f64),
    pub cell: f64,
    pub cols: usize,
    pub rows: usize,
    /// Row by row from the south-west, in units of [`HEIGHT_SCALE`].
    pub z: Vec<i16>,
}

impl Heightmap {
    pub fn bytes(&self) -> Vec<u8> {
        self.z.iter().flat_map(|v| v.to_le_bytes()).collect()
    }
}

pub fn build(outline: &[P], edges: &[(P, P)], intensity: &EdgeSource, dtm: &Raster, settings: &Settings) -> Result<Built, String> {
    let mut report = Vec::new();
    let raw_length: f64 = (0..outline.len()).map(|i| dist(outline[i], outline[(i + 1) % outline.len()])).sum();

    // 1. Outline.
    let pts = resample(&smooth_points(&resample(outline, DS), OUTLINE_SIGMA / DS), DS);
    let n = pts.len();
    let lefts = left_normals(&pts);

    // 2. Edges. With LiDAR intensity, measured twice: from the outline, then
    // again from the centre moved onto the middle of the asphalt (where the
    // mapped outline runs metres off-centre, the near edge is too close to
    // find from it).
    // The hand-drawn edges are looked for in the last pass only, from its
    // base; they go in after the measurement (`hand_edges`).
    let forced = &settings.forced_edges;
    let first = edge_pass(&pts, &lefts, edges, intensity, if intensity.is_empty() { forced } else { &[] }, settings.width, n)?;
    let (pass, mut shift, pass_base) = if intensity.is_empty() {
        let shift = first.shift.clone();
        (first, shift, (pts.clone(), lefts.clone()))
    } else {
        let base: Vec<P> = (0..n).map(|i| (pts[i].0 + first.shift[i] * lefts[i].0, pts[i].1 + first.shift[i] * lefts[i].1)).collect();
        let base_lefts = left_normals(&base);
        let mut second = edge_pass(&base, &base_lefts, edges, intensity, forced, settings.width, n)?;
        let shift: Vec<f64> = (0..n)
            .map(|i| {
                let sum = first.shift[i] + second.shift[i];
                let held = sum.clamp(-SHIFT_LIMIT, SHIFT_LIMIT);
                if held != sum {
                    second.limits[i].add(Limits::SHIFT);
                }
                held
            })
            .collect();
        (second, shift, (base, base_lefts))
    };
    let EdgePass { mut width, mut limits, measured_hits, hand, typical, measured, both, one_side, from_intensity, found, width_10_90, forced_set, hits, sources, .. } = pass;
    // The hand edges, each side over its measured edge (no edits: none).
    let hand_weight = hand_edges(&pts, &lefts, &pass_base, (&measured_hits, &hand), typical, (&mut shift, &mut width, &mut limits));
    // Against the mapped grass alone (the first pass without the edge
    // source; None if that could not measure a width).
    let grass_alone = if intensity.is_empty() { None } else { edge_pass(&pts, &lefts, edges, &EdgeSource::NONE, &[], settings.width, n).ok().map(|g| g.found) };
    for (f, set) in forced.iter().zip(&forced_set) {
        report.push(format!("edge drawn by hand on the {}: {set} stations", if f.left { "left" } else { "right" }));
    }
    if !intensity.is_empty() {
        report.push(format!(
            "edges from {} at {:.0} % of station sides, from mapped grass at {:.0} %, none at {:.0} % (mapped grass alone: {})",
            intensity.what,
            100.0 * from_intensity,
            100.0 * (found - from_intensity),
            100.0 * (1.0 - found),
            grass_alone.map_or("too few to measure".to_string(), |g| format!("{:.0} %", 100.0 * g))
        ));
    }
    if measured {
        report.push(format!(
            "outline {raw_length:.0} m; edges mapped both sides at {:.0} % of stations, one side {:.0} %; width there {:.1} / {typical:.1} / {:.1} m (10/50/90 %)",
            100.0 * both,
            100.0 * one_side,
            width_10_90.0,
            width_10_90.1
        ));
    } else {
        report.push(format!(
            "outline {raw_length:.0} m; edges mapped both sides at {:.0} % of stations, one side {:.0} %: too few to measure, so the recipe's width {typical:.1} m",
            100.0 * both,
            100.0 * one_side
        ));
    }
    let width_measured = (both, one_side);
    let (s_lo, s_hi) = min_max(&shift);
    report.push(format!("centre moved {s_lo:+.1} .. {s_hi:+.1} m (positive left) onto the middle of the asphalt"));

    // Shifted centreline, resampled; width carried by fraction of the lap.
    // Where hand edges set a width the bend cannot take (the fold limit,
    // `fit_tight_bends`), the inside gives way, not both edges: the centre
    // moves out with it, which eases the bend, so it is done again on the
    // new centre (without edits: once, as before).
    let mut tries = 0;
    let mut gave = vec![0.0f64; n];
    let (centre, width, narrowed, bent) = loop {
        let moved: Vec<P> = (0..n).map(|i| (pts[i].0 + shift[i] * lefts[i].0, pts[i].1 + shift[i] * lefts[i].1)).collect();
        let centre = resample(&smooth_points(&resample(&moved, DS), CENTRE_SIGMA / DS), DS);
        let m = centre.len();
        let wide: Vec<f64> = (0..m).map(|j| interp_closed(&width, j as f64 * n as f64 / m as f64)).collect();
        // Where a hand edge has a say in the width (none without edits).
        let by_hand: Vec<bool> = if hand_weight.is_empty() { vec![false; m] } else { (0..m).map(|j| interp_closed(&hand_weight, j as f64 * n as f64 / m as f64) > 0.0).collect() };
        let (capped, line, held) = fit_tight_bends(&centre, wide.clone(), &by_hand);
        tries += 1;
        if tries > FOLD_TRIES || !held.iter().any(|h| h.has(Limits::FOLD)) {
            break (centre, capped, line, held);
        }
        for i in (0..n).filter(|&i| hand_weight[i] > 0.0) {
            let j = ((i as f64 * m as f64 / n as f64).round() as usize) % m;
            if !held[j].has(Limits::FOLD) {
                continue;
            }
            // For a round bend the inside giving way by x moves the centre
            // out by x / 2 and the cap by BEND_SHARE x / 2 per side.
            let x = (wide[j] - capped[j]) / (1.0 + BEND_SHARE);
            let (a, b, c) = (centre[(j + m - 3) % m], centre[j], centre[(j + 3) % m]);
            let inside_left = (b.0 - a.0) * (c.1 - b.1) - (b.1 - a.1) * (c.0 - b.0) > 0.0;
            width[i] -= x;
            shift[i] += if inside_left { -0.5 * x } else { 0.5 * x };
            gave[i] += x;
            limits[i].add(Limits::FOLD);
        }
    };
    let m = centre.len();
    let given = gave.iter().filter(|&&x| x > 0.0).count();
    if given > 0 {
        report.push(format!(
            "the inside gave way at {given} stations (up to {:.1} m) where hand edges set a width the bend could not take (it would fold), the hand line kept",
            gave.iter().fold(0.0f64, |a, &x| a.max(x))
        ));
    }
    report.extend(narrowed);
    let lefts = left_normals(&centre);

    // Start/finish line.
    let start = (0..m).min_by(|&a, &b| dist(centre[a], settings.start).total_cmp(&dist(centre[b], settings.start))).unwrap_or(0);
    let start_miss = dist(centre[start], settings.start);
    report.push(format!("start/finish line {start_miss:.1} m from the requested point"));
    let rot = |v: &[f64]| -> Vec<f64> { (0..m).map(|j| v[(j + start) % m]).collect() };
    let centre: Vec<P> = (0..m).map(|j| centre[(j + start) % m]).collect();
    let lefts: Vec<P> = (0..m).map(|j| lefts[(j + start) % m]).collect();
    let width = rot(&width);

    // 3. Surface fit.
    let mut height = Vec::with_capacity(m);
    let mut slope = Vec::with_capacity(m);
    let mut residual: f64 = 0.0;
    let mut refitted = 0usize;
    let mut fit_rms = Vec::with_capacity(m);
    let mut refit = Vec::with_capacity(m);
    let mut profile: Vec<Option<[f64; PROFILE]>> = Vec::with_capacity(m);
    for j in 0..m {
        let (p, l, half) = (centre[j], lefts[j], 0.5 * width[j] - FIT_INSET);
        let t = (l.1, -l.0); // forward
        let steps = (half / 0.5).floor() as i32;
        let (mut sum, mut sum_d, mut sum_dd, mut count) = (0.0, 0.0, 0.0, 0.0);
        let mut samples = Vec::new();
        for a in [-1.0, 0.0, 1.0] {
            for k in -steps..=steps {
                let d = 0.5 * f64::from(k);
                let q = (p.0 + t.0 * a + l.0 * d, p.1 + t.1 * a + l.1 * d);
                let z = dtm.sample(q.0, q.1).ok_or(format!("no LiDAR height at grid ({:.1}, {:.1})", q.0, q.1))?;
                sum += z;
                sum_d += d * z;
                sum_dd += d * d;
                count += 1.0;
                samples.push((d, z));
            }
        }
        let (mut z0, mut g) = (sum / count, sum_d / sum_dd.max(1e-9));
        let mut rms = (samples.iter().map(|(d, z)| (z - z0 - g * d).powi(2)).sum::<f64>() / count).sqrt();
        let mut keep = f64::INFINITY;
        let mut redone = false;
        if rms > ROBUST_ABOVE {
            // Something other than the road is under the fit (an earth bank,
            // a wall, a pit lane at another height): refit on the samples that
            // lie on the dominant plane, keeping at least half of them.
            if let Some((z, gr, r)) = robust_line(&samples) {
                (z0, g, rms) = (z, gr, r);
                refitted += 1;
                keep = PROFILE_KEEP;
                redone = true;
            }
        }
        residual = residual.max(rms);
        fit_rms.push(rms);
        refit.push(redone);
        let off: Vec<(f64, f64)> = samples.iter().map(|&(d, z)| (d / (0.5 * width[j]), z - z0 - g * d)).filter(|o| o.1.abs() <= keep).collect();
        profile.push(fit_profile(&off));
        height.push(z0);
        slope.push(g);
    }
    if refitted > 0 {
        report.push(format!("surface fit: {refitted} stations refitted without outlying ground (residual over {:.0} mm)", 1e3 * ROBUST_ABOVE));
    }
    let coarse = dtm.pixel.0.max(dtm.pixel.1) > COARSE_CELL * typical;
    let mut despiked = vec![false; m];
    let (height, bank, profile) = if coarse {
        despiked = spikes_closed(&height, (DESPIKE_HALF / DS).round() as usize, DESPIKE_LIMIT, (DESPIKE_PAD / DS).round() as usize);
        let (height, replaced) = (bridge_closed(&height, &despiked), despiked.iter().filter(|&&s| s).count());
        report.push(format!(
            "coarse terrain ({:.0} m cells under {typical:.1} m of asphalt): bank not measured (level); {replaced} stations bridged (spikes over {DESPIKE_LIMIT} m off the median of {DESPIKE_HALF:.0} m either side, and {DESPIKE_PAD:.0} m round them); heights smoothed over {:.0} m",
            dtm.pixel.0,
            COARSE_SIGMA_CELLS * dtm.pixel.0
        ));
        (smooth_closed(&height, HEIGHT_SIGMA.max(COARSE_SIGMA_CELLS * dtm.pixel.0) / DS), vec![0.0; m], Vec::new())
    } else {
        // The profile per place across, over the stations it could not be
        // fitted at (too few samples) too.
        let mut across: Vec<Vec<f64>> = (0..PROFILE).map(|k| fill_gaps(&profile.iter().map(|p| p.map(|p| p[k])).collect::<Vec<_>>(), 0.0)).collect();
        let (height, slope) = if settings.despike {
            let mask = spikes_closed(&height, (FINE_DESPIKE_HALF / DS).round() as usize, FINE_DESPIKE_LIMIT, (FINE_DESPIKE_PAD / DS).round() as usize);
            let replaced = mask.iter().filter(|&&s| s).count();
            report.push(format!(
                "despike: {replaced} stations bridged in height and bank (over {FINE_DESPIKE_LIMIT} m off the median of {FINE_DESPIKE_HALF:.0} m either side, and {FINE_DESPIKE_PAD:.0} m round them)"
            ));
            for v in &mut across {
                *v = bridge_closed(v, &mask);
            }
            let out = (bridge_closed(&height, &mask), bridge_closed(&slope, &mask));
            despiked = mask;
            out
        } else {
            (height, slope)
        };
        let across: Vec<Vec<f64>> = across.iter().map(|v| smooth_closed(v, BANK_SIGMA / DS)).collect();
        let profile: Vec<[f64; PROFILE]> = (0..m).map(|j| std::array::from_fn(|k| across[k][j])).collect();
        let bank: Vec<f64> = smooth_closed(&slope, BANK_SIGMA / DS).into_iter().map(|g| g.atan().to_degrees()).collect();
        report.extend(profile_report(&profile, &bank, &width, &centre));
        (smooth_closed(&height, HEIGHT_SIGMA / DS), bank, profile)
    };
    let (z_measured, bank_measured) = (height.clone(), bank.clone());
    let (mut height, mut bank) = (height, bank);

    // The height and bank edits (APE-424), on the smoothed profile; the
    // ground beside the road follows (step 5). Without any: nothing.
    let (applied, edited_by, lift) = if settings.elevation.is_empty() {
        (Vec::new(), vec![Vec::new(); m], Lift::none())
    } else {
        let mut s = vec![0.0; m];
        for j in 1..m {
            s[j] = s[j - 1] + dist(centre[j - 1], centre[j]);
        }
        let length = s[m - 1] + dist(centre[m - 1], centre[0]);
        let lap = elevation::Lap { centre: &centre, lefts: &lefts, s: &s, length };
        let (applied, by, verge) = elevation::apply(&settings.elevation, &lap, &mut height, &mut bank);
        let dz: Vec<f64> = (0..m).map(|j| height[j] - z_measured[j]).collect();
        let dt: Vec<f64> = (0..m).map(|j| bank[j].to_radians().tan() - bank_measured[j].to_radians().tan()).collect();
        let lift = Lift::new(&centre, &lefts, &width, &dz, &dt, &verge);
        let changed = by.iter().filter(|b| !b.is_empty()).count();
        let worst = |v: &[f64]| v.iter().fold(0.0f64, |a, &x| if x.abs() > a.abs() { x } else { a });
        let dbank: Vec<f64> = (0..m).map(|j| bank[j] - bank_measured[j]).collect();
        report.push(format!(
            "elevation edits: {} of {} applied, {changed} stations changed (height up to {:+.2} m, bank up to {:+.2} deg); the ground beside follows",
            applied.iter().filter(|a| a.result.is_ok()).count(),
            applied.len(),
            worst(&dz),
            worst(&dbank)
        ));
        (applied, by, lift)
    };

    // Ground box and its raw heights; the lowest is the frame's z = 0.
    let (x_lo, x_hi) = min_max(&centre.iter().map(|p| p.0).collect::<Vec<_>>());
    let (y_lo, y_hi) = min_max(&centre.iter().map(|p| p.1).collect::<Vec<_>>());
    let cell = settings.cell;
    let (e0, n0) = (((x_lo - settings.margin) / cell).floor() * cell, ((y_lo - settings.margin) / cell).floor() * cell);
    let cols = ((x_hi + settings.margin - e0) / cell).ceil() as usize + 1;
    let rows = ((y_hi + settings.margin - n0) / cell).ceil() as usize + 1;
    let ground: Vec<Option<f64>> = (0..rows)
        .flat_map(|iy| (0..cols).map(move |ix| (ix, iy)))
        .map(|(ix, iy)| {
            let (e, n) = (e0 + ix as f64 * cell, n0 + iy as f64 * cell);
            dtm.sample(e, n).map(|h| match lift.at(e, n) {
                Some(d) => h + d,
                None => h,
            })
        })
        .collect();
    let datum = ground.iter().flatten().copied().fold(f64::MAX, f64::min);
    if datum == f64::MAX {
        return Err("no LiDAR heights under the ground box".into());
    }
    let origin = (centre[0].0, centre[0].1, datum);
    let (z_lo, z_hi) = min_max(&height);
    let (b_lo, b_hi) = min_max(&bank);
    let (w_lo, w_hi) = min_max(&width);
    let grade = (0..m).map(|j| (height[(j + 1) % m] - height[j]) / DS).fold(0.0f64, |a, g| a.max(g.abs()));
    report.push(format!(
        "elevation {:.1} .. {:.1} m from the start line ({:.1} m range), steepest grade {:.1} %; bank {b_lo:+.1} .. {b_hi:+.1} deg; width {w_lo:.1} .. {w_hi:.1} m; plane fit residual up to {:.0} mm",
        z_lo - height[0],
        z_hi - height[0],
        z_hi - z_lo,
        100.0 * grade,
        1e3 * residual
    ));

    // 4. Knots. The width was measured level (seen from above); the track
    // lays it along the banked plane, so it is written as that slant width,
    // which seen from above is the measured one (APE-366: on Arie
    // Luyendykbocht's 17 deg the level width put each edge 0.28 m inside).
    let knots: Vec<[f64; 5]> = (0..m)
        .step_by(KNOT_EVERY)
        .map(|j| [centre[j].0 - origin.0, centre[j].1 - origin.1, height[j] - origin.2, bank[j], width[j] / bank[j].to_radians().cos()])
        .collect();
    let profile: Vec<[f64; PROFILE]> = profile.iter().step_by(KNOT_EVERY).copied().collect();

    // 5. Ground.
    let mut z = Vec::with_capacity(cols * rows);
    for (k, h) in ground.iter().enumerate() {
        let (ix, iy) = (k % cols, k / cols);
        let border = (ix.min(cols - 1 - ix) as f64).min(iy.min(rows - 1 - iy) as f64) * cell;
        let t = (border / FADE).clamp(0.0, 1.0);
        let v = (h.map_or(0.0, |h| h - datum) * t * t * (3.0 - 2.0 * t) / HEIGHT_SCALE).round();
        z.push(v.clamp(0.0, f64::from(i16::MAX)) as i16);
    }
    let missing = ground.iter().filter(|h| h.is_none()).count();
    if missing > 0 {
        report.push(format!("ground: {missing} samples outside the LiDAR tile set to the lowest height"));
    }
    report.push(format!("ground {cols} x {rows} samples every {cell} m ({:.0} x {:.0} m), faded to z = 0 over the outer {FADE:.0} m", (cols - 1) as f64 * cell, (rows - 1) as f64 * cell));
    let heightmap = Heightmap { origin: (e0 - origin.0, n0 - origin.1), cell, cols, rows, z };
    let stations: Vec<[f64; 5]> = (0..m).map(|j| [centre[j].0, centre[j].1, height[j], bank[j], width[j]]).collect();
    let fits = FitColumns { rms: fit_rms, refit, despiked };
    let mut provenance = provenance(&centre, &lefts, start, &pass_base, (&hits, &sources), &shift, (&limits, &bent), fits);
    (provenance.z_measured, provenance.bank_measured, provenance.elevation) = (z_measured, bank_measured, edited_by);
    Ok(Built {
        knots,
        profile,
        width: typical,
        width_measured,
        width_from_recipe: !measured,
        edges_from_intensity: from_intensity,
        edges_found: found,
        edges_what: intensity.what,
        edges_from_grass_alone: grass_alone,
        origin,
        heightmap,
        report,
        stations,
        start_miss,
        max_grade: grade,
        fit_residual: residual,
        missing_ground: missing,
        forced_edges_set: forced_set,
        provenance,
        elevation: applied,
        lift,
    })
}

/// The surface fit's per-station columns, from the start line.
struct FitColumns {
    rms: Vec<f64>,
    refit: Vec<bool>,
    despiked: Vec<bool>,
}

/// Each final station's provenance (see [`Provenance`]): the edge pass's
/// station at the same fraction of the lap (`base`: its points and left
/// normals; `hits` with their sources per side; `shift` the centre shift,
/// per pass station), its measured edge points measured again from the
/// final centreline (`centre`, `lefts`, from the start line: the
/// unrotated order's station `start` first), and the surface fit's columns.
#[allow(clippy::too_many_arguments)]
fn provenance(centre: &[P], lefts: &[P], start: usize, base: &(Vec<P>, Vec<P>), (hits, sources): (&[[Option<f64>; 2]], &[[EdgeFrom; 2]]), shift: &[f64], (limits, bent): (&[Limits], &[Limits]), fits: FitColumns) -> Provenance {
    let (m, n) = (centre.len(), hits.len());
    let mut p = Provenance { fit_rms: fits.rms, refit: fits.refit, despiked: fits.despiked, ..Provenance::default() };
    let mut s = 0.0;
    for j in 0..m {
        if j > 0 {
            s += dist(centre[j - 1], centre[j]);
        }
        p.s.push(s);
        let u = ((j + start) % m) as f64 * n as f64 / m as f64;
        let i = (u.round() as usize) % n;
        let (b, l) = (base.0[i], base.1[i]);
        let offset: [Option<f64>; 2] = std::array::from_fn(|side| {
            let sign = if side == 0 { 1.0 } else { -1.0 };
            hits[i][side].map(|t| {
                let q = (b.0 + sign * t * l.0, b.1 + sign * t * l.1);
                sign * ((q.0 - centre[j].0) * lefts[j].0 + (q.1 - centre[j].1) * lefts[j].1)
            })
        });
        p.source.push(sources[i]);
        p.raw.push(hits[i]);
        p.raw_offset.push(offset);
        p.shift.push(interp_closed(shift, u));
        let mut limit = limits[i];
        limit.add(bent[(j + start) % m]);
        p.limit.push(limit);
    }
    p
}

/// A closed series with the values more than `limit` off the median of
/// the `half` values either side found as spikes, each run of them widened
/// by `pad` either side and replaced by the straight line between its good
/// neighbours (the median itself leans toward a spike that fills part of
/// its window); and how many were replaced.
#[cfg(test)]
fn despike_closed(v: &[f64], half: usize, limit: f64, pad: usize) -> (Vec<f64>, usize) {
    let spike = spikes_closed(v, half, limit, pad);
    (bridge_closed(v, &spike), spike.iter().filter(|&&s| s).count())
}

/// Where a closed series has spikes (see `despike_closed`), each run
/// widened by `pad` either side.
fn spikes_closed(v: &[f64], half: usize, limit: f64, pad: usize) -> Vec<bool> {
    let n = v.len();
    let mut window = Vec::with_capacity(2 * half + 1);
    let spike: Vec<bool> = (0..n)
        .map(|i| {
            window.clear();
            window.extend((0..=2 * half).map(|k| v[(i + n * (half / n + 1) + k - half) % n]));
            window.sort_by(f64::total_cmp);
            (v[i] - window[half]).abs() > limit
        })
        .collect();
    (0..n).map(|i| (0..=2 * pad).any(|k| spike[(i + n * (pad / n + 1) + k - pad) % n])).collect()
}

/// A closed series with each run of `spike` replaced by the straight line
/// between its good neighbours (unchanged when none or all are spikes).
fn bridge_closed(v: &[f64], spike: &[bool]) -> Vec<f64> {
    let n = v.len();
    let replaced = spike.iter().filter(|&&s| s).count();
    let mut out = v.to_vec();
    if replaced == 0 || replaced == n {
        return out;
    }
    // Walk from a good value round the loop, filling each run of spikes.
    let first = spike.iter().position(|&s| !s).unwrap_or(0);
    let mut last_good = first;
    for step in 1..=n {
        let i = (first + step) % n;
        if spike[i] {
            continue;
        }
        let gap = (i + n - last_good) % n;
        let gap = if gap == 0 { n } else { gap };
        for k in 1..gap {
            let t = k as f64 / gap as f64;
            out[(last_good + k) % n] = v[last_good] + t * (v[i] - v[last_good]);
        }
        last_good = i;
    }
    out
}

fn dist(a: P, b: P) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

fn min_max(v: &[f64]) -> (f64, f64) {
    v.iter().fold((f64::MAX, f64::MIN), |(lo, hi), &x| (lo.min(x), hi.max(x)))
}

/// A closed polyline resampled `ds` apart (adjusted to a whole number).
fn resample(poly: &[P], ds: f64) -> Vec<P> {
    let n = poly.len();
    let mut cumulative = vec![0.0; n + 1];
    for i in 0..n {
        cumulative[i + 1] = cumulative[i] + dist(poly[i], poly[(i + 1) % n]);
    }
    let length = cumulative[n];
    let count = (length / ds).round().max(3.0) as usize;
    let step = length / count as f64;
    let mut out = Vec::with_capacity(count);
    let mut i = 0;
    for k in 0..count {
        let s = k as f64 * step;
        while cumulative[i + 1] < s {
            i += 1;
        }
        let f = (s - cumulative[i]) / (cumulative[i + 1] - cumulative[i]).max(1e-12);
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        out.push((a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f));
    }
    out
}

/// Gaussian smoothing of a closed sequence, sigma in samples.
fn smooth_closed(v: &[f64], sigma: f64) -> Vec<f64> {
    let n = v.len() as isize;
    let r = (3.0 * sigma).ceil() as isize;
    let weights: Vec<f64> = (-r..=r).map(|k| (-0.5 * (k as f64 / sigma).powi(2)).exp()).collect();
    let total: f64 = weights.iter().sum();
    (0..n).map(|i| (-r..=r).zip(&weights).map(|(k, w)| w * v[(i + k).rem_euclid(n) as usize]).sum::<f64>() / total).collect()
}

fn smooth_points(p: &[P], sigma: f64) -> Vec<P> {
    let x = smooth_closed(&p.iter().map(|q| q.0).collect::<Vec<_>>(), sigma);
    let y = smooth_closed(&p.iter().map(|q| q.1).collect::<Vec<_>>(), sigma);
    x.into_iter().zip(y).collect()
}

/// Unit normals to the left of the direction of travel (central
/// differences 3 samples either side).
fn left_normals(p: &[P]) -> Vec<P> {
    let n = p.len();
    (0..n)
        .map(|i| {
            let (a, b) = (p[(i + n - 3) % n], p[(i + 3) % n]);
            let (tx, ty) = (b.0 - a.0, b.1 - a.1);
            let len = tx.hypot(ty).max(1e-12);
            (-ty / len, tx / len)
        })
        .collect()
}

/// Nearest crossing of the ray `p + t dir` with any edge segment, if it is
/// between `EDGE_MIN` and `EDGE_MAX`.
fn nearest_edge(p: P, dir: P, edges: &[(P, P)]) -> Option<f64> {
    let mut best = f64::MAX;
    for &(a, b) in edges {
        let (ex, ey) = (b.0 - a.0, b.1 - a.1);
        let den = dir.0 * ey - dir.1 * ex;
        if den.abs() < 1e-12 {
            continue;
        }
        let (wx, wy) = (a.0 - p.0, a.1 - p.1);
        let t = (wx * ey - wy * ex) / den;
        let u = (wx * dir.1 - wy * dir.0) / den;
        if t > 0.0 && (0.0..=1.0).contains(&u) {
            best = best.min(t);
        }
    }
    (EDGE_MIN..=EDGE_MAX).contains(&best).then_some(best)
}



/// One measurement of the asphalt edges along `base` (normals `lefts`).
struct EdgePass {
    /// Smoothed width and centre shift (positive left) per station [m].
    width: Vec<f64>,
    shift: Vec<f64>,
    /// Per station, the limits that held the width or the shift.
    limits: Vec<Limits>,
    /// Per station [left, right]: what the measurement found and the
    /// hand-drawn edge, if one meets it (distances along the ray from the
    /// pass's base point [m]).
    measured_hits: Vec<[Option<f64>; 2]>,
    hand: Vec<[Option<f64>; 2]>,
    /// Median width where both edges are found, or the recipe's.
    typical: f64,
    /// Enough stations have both edges for `typical` to be measured.
    measured: bool,
    /// Fractions of stations with both edges and with one, and of station
    /// sides whose edge came from intensity and with any edge.
    both: f64,
    one_side: f64,
    from_intensity: f64,
    found: f64,
    /// 10th and 90th percentile of the measured widths [m].
    width_10_90: (f64, f64),
    /// Per hand-drawn edge, the stations it set.
    forced_set: Vec<usize>,
    /// Per station [left, right]: the edge used (distance along the ray
    /// from the pass's base point [m]) and where it came from.
    hits: Vec<[Option<f64>; 2]>,
    sources: Vec<[EdgeFrom; 2]>,
}

/// Where a station side's edge came from, for the diagnostics'
/// `stations.csv` (see `provenance`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdgeFrom {
    /// The edge source's band (the aerial photo or LiDAR intensity).
    Band,
    /// The mapped grass.
    Grass,
    /// A hand-drawn edge (the edits file).
    Hand,
    /// Nothing found: interpolated over the gap.
    Filled,
}

/// The limits that held a station's width or centre (`stations.csv`'s
/// `limit`): a set of the flags below.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Limits(u8);

impl Limits {
    pub const NONE: Self = Self(0);
    /// The measured width held to the typical + [`WIDTH_ABOVE`].
    pub const BAND_MAX: Self = Self(1);
    /// ... to the typical - [`WIDTH_BELOW`].
    pub const BAND_MIN: Self = Self(2);
    /// The measured centre shift held to [`SHIFT_LIMIT`].
    pub const SHIFT: Self = Self(4);
    /// The hairpin cap (`fit_tight_bends`: a bend whose outer edge was
    /// not found).
    pub const BEND: Self = Self(8);
    /// Where a hand edge sets the width: the same cap, the inside having
    /// given way first (the hand line kept; see `build`).
    pub const FOLD: Self = Self(16);
    /// Where a hand edge sets the width: held to [`HAND_MIN_WIDTH`].
    pub const HAND_MIN: Self = Self(32);
    const NAMES: [(Self, &'static str); 6] = [
        (Self::BAND_MAX, "band_max"),
        (Self::BAND_MIN, "band_min"),
        (Self::SHIFT, "shift"),
        (Self::BEND, "bend"),
        (Self::FOLD, "fold"),
        (Self::HAND_MIN, "hand_min"),
    ];

    pub fn add(&mut self, other: Self) {
        self.0 |= other.0;
    }

    fn without(self, other: Self) -> Self {
        Self(self.0 & !other.0)
    }

    pub fn has(self, other: Self) -> bool {
        self.0 & other.0 == other.0 && other.0 != 0
    }

    /// The flags' names joined by `+` (empty for none).
    pub fn names(self) -> String {
        Self::NAMES.iter().filter(|(f, _)| self.has(*f)).map(|(_, name)| *name).collect::<Vec<_>>().join("+")
    }
}

/// What the build measured at each station of the lap (1 m apart, from
/// the start line, as `Built::stations`), for the diagnostics'
/// `stations.csv` (APE-412): where the numbers came from, before smoothing.
#[derive(Debug, Clone, Default)]
pub struct Provenance {
    /// Distance along the built centreline from the start line [m].
    pub s: Vec<f64>,
    /// Per station [left, right]: the edge's source.
    pub source: Vec<[EdgeFrom; 2]>,
    /// The edge as measured: its distance along the cross-section ray from
    /// the search's base point [m] (None where nothing was found).
    pub raw: Vec<[Option<f64>; 2]>,
    /// The measured edge point's distance from the final centreline,
    /// outwards on its side [m] (None where nothing was found): what the
    /// final half-width smoothed it to.
    pub raw_offset: Vec<[Option<f64>; 2]>,
    /// The centre shift applied (positive left) [m].
    pub shift: Vec<f64>,
    /// The limits that held the width or the centre there.
    pub limit: Vec<Limits>,
    /// The surface plane fit's RMS residual [m], and whether it was redone
    /// robustly.
    pub fit_rms: Vec<f64>,
    pub refit: Vec<bool>,
    /// The height (and bank) bridged over a spike.
    pub despiked: Vec<bool>,
    /// The height (in the terrain's datum [m]) and bank [deg] as measured
    /// and smoothed, before the elevation edits.
    pub z_measured: Vec<f64>,
    pub bank_measured: Vec<f64>,
    /// The elevation edits that changed the station's height or bank.
    pub elevation: Vec<Vec<String>>,
}

/// The nearest crossing of the ray `p + t dir` (t in [`FORCED_MIN`],
/// [`FORCED_REACH`]) with the open polyline `line`.
fn ray_crossing(p: P, dir: P, line: &[P]) -> Option<f64> {
    let mut best: Option<f64> = None;
    for w in line.windows(2) {
        let (a, b) = (w[0], w[1]);
        let (ex, ey) = (b.0 - a.0, b.1 - a.1);
        let den = dir.0 * ey - dir.1 * ex;
        if den.abs() < 1e-12 {
            continue;
        }
        let (wx, wy) = (a.0 - p.0, a.1 - p.1);
        let t = (wx * ey - wy * ex) / den;
        let u = (wx * dir.1 - wy * dir.0) / den;
        if (FORCED_MIN..=FORCED_REACH).contains(&t) && (0.0..=1.0).contains(&u) && best.is_none_or(|b| t < b) {
            best = Some(t);
        }
    }
    best
}

/// Each side of each station: the LiDAR intensity edge where there is one,
/// else the mapped grass edge. Width is the sum where both are found; the
/// centre shift moves the station to their middle (or half the typical
/// width from the one found); both are interpolated over gaps, smoothed
/// and limited. Hand-drawn edges (`forced`) are found where they meet a
/// station's cross-section (`hand`, and in place of the measurement in
/// `hits` and `sources`, the provenance), but the width, the shift and the
/// typical width are the measurement's alone: `hand_edges` puts the hand
/// edges in afterwards.
fn edge_pass(base: &[P], lefts: &[P], edges: &[(P, P)], intensity: &EdgeSource, forced: &[ForcedEdge], width_setting: Option<f64>, n: usize) -> Result<EdgePass, String> {
    let mut from_intensity = 0usize;
    let mut forced_set = vec![0usize; forced.len()];
    // Per station side: what the measurement finds, and the hand-drawn
    // edge there (the nearest it meets), if any.
    let mut hand: Vec<[Option<f64>; 2]> = vec![[None; 2]; n];
    let mut band = vec![[false; 2]; n];
    let measured_hits: Vec<[Option<f64>; 2]> = (0..n)
        .map(|i| {
            let (l, p) = (lefts[i], base[i]);
            [(0, l), (1, (-l.0, -l.1))].map(|(side, d)| {
                let drawn = forced.iter().enumerate().filter(|(_, f)| f.left == (side == 0)).filter_map(|(k, f)| ray_crossing(p, d, &f.points).map(|t| (k, t))).min_by(|a, b| a.1.total_cmp(&b.1));
                if let Some((k, t)) = drawn {
                    forced_set[k] += 1;
                    hand[i][side] = Some(t);
                }
                if let Some(e) = intensity_edge(p, d, intensity) {
                    if drawn.is_none() {
                        from_intensity += 1;
                    }
                    band[i][side] = true;
                    Some(e)
                } else {
                    nearest_edge(p, d, edges)
                }
            })
        })
        .collect();
    let hits: Vec<[Option<f64>; 2]> = measured_hits.iter().zip(&hand).map(|(m, h)| [h[0].or(m[0]), h[1].or(m[1])]).collect();
    let sources: Vec<[EdgeFrom; 2]> = (0..n)
        .map(|i| {
            std::array::from_fn(|side| match (hand[i][side], measured_hits[i][side]) {
                (Some(_), _) => EdgeFrom::Hand,
                (None, Some(_)) if band[i][side] => EdgeFrom::Band,
                (None, Some(_)) => EdgeFrom::Grass,
                (None, None) => EdgeFrom::Filled,
            })
        })
        .collect();
    let mut both: Vec<f64> = measured_hits.iter().filter_map(|h| Some(h[0]? + h[1]?)).collect();
    both.sort_by(f64::total_cmp);
    let one_side = hits.iter().filter(|h| h[0].is_some() != h[1].is_some()).count();
    let found = hits.iter().flatten().filter(|h| h.is_some()).count();
    let measured = both.len() >= n / 10;
    let typical = match (measured, width_setting) {
        (true, _) => both[both.len() / 2],
        (false, Some(w)) => w,
        (false, None) => return Err(format!("only {} of {n} stations have mapped edges on both sides; set `width` in the recipe", both.len())),
    };
    let width_10_90 = if both.is_empty() { (typical, typical) } else { (both[both.len() / 10], both[both.len() * 9 / 10]) };
    // The width and shift are the measurement's alone: the hand edges go
    // in afterwards, edge by edge (`hand_edges`), so they neither move the
    // other side nor meet the limits.
    let width_raw: Vec<Option<f64>> = measured_hits.iter().map(|h| Some(h[0]? + h[1]?)).collect();
    let shift_raw: Vec<Option<f64>> = measured_hits
        .iter()
        .map(|h| match *h {
            [Some(l), Some(r)] => Some(0.5 * (l - r)),
            [Some(l), None] => Some(l - 0.5 * typical),
            [None, Some(r)] => Some(0.5 * typical - r),
            [None, None] => None,
        })
        .collect();
    let mut limits = vec![Limits::NONE; n];
    let width: Vec<f64> = smooth_closed(&fill_gaps(&width_raw, typical), EDGE_SIGMA / DS)
        .into_iter()
        .zip(&mut limits)
        .map(|(w, lim)| {
            let held = w.clamp(typical - WIDTH_BELOW, typical + WIDTH_ABOVE);
            if held < w {
                lim.add(Limits::BAND_MAX);
            } else if held > w {
                lim.add(Limits::BAND_MIN);
            }
            held
        })
        .collect();
    let shift: Vec<f64> = smooth_closed(&fill_gaps(&shift_raw, 0.0), EDGE_SIGMA / DS)
        .into_iter()
        .zip(&mut limits)
        .map(|(c, lim)| {
            let held = c.clamp(-SHIFT_LIMIT, SHIFT_LIMIT);
            if held != c {
                lim.add(Limits::SHIFT);
            }
            held
        })
        .collect();
    Ok(EdgePass {
        width,
        shift,
        limits,
        measured_hits,
        hand,
        typical,
        measured,
        both: both.len() as f64 / n as f64,
        one_side: one_side as f64 / n as f64,
        from_intensity: 0.5 * from_intensity as f64 / n as f64,
        found: 0.5 * found as f64 / n as f64,
        width_10_90,
        forced_set,
        hits,
        sources,
    })
}

/// A hand edge eases into the measured edge over this either side of the
/// stations it sets [m].
const HAND_EASE: f64 = 15.0;
/// The hand line's own smoothing [m] (sigma): it is drawn, not measured,
/// so it only loses the corners between its points.
const HAND_SIGMA: f64 = 2.0;
/// The narrowest asphalt hand edges may make [m].
const HAND_MIN_WIDTH: f64 = 4.0;

/// Puts the hand-drawn edges over the measured ones, each side on its own
/// (APE-422). `shift` and `width` (relative to `pts`, along its normals
/// `lefts`) are the measurement's, smoothed and limited; `hits` are what
/// the last pass measured and the hand edges it met, per station [left,
/// right] along the rays from its `base`.
///
/// Near a hand edge (within [`HAND_EASE`] of a station it sets) each side's
/// edge is its own: the hand line where one is drawn (smoothed over
/// [`HAND_SIGMA`]), else that side's measured edge (its gaps filled and
/// smoothed over [`EDGE_SIGMA`] by itself, not from the width and the
/// shift, and held to half the width band from the measurement's centre),
/// so a hand edge does not move the other side. The width and shift there
/// are the two edges' sum and middle: a hand edge is free of the width
/// band and the shift limit (at least [`HAND_MIN_WIDTH`] wide). Over the
/// ease they blend back into the measurement's, which is left exactly as
/// it was everywhere else. The hairpin cap still holds where the bend
/// would fold (`build` lets the inside give way first).
///
/// Returns each station's weight of the hand edges (0: the measurement's
/// alone, 1: each side its own), empty when no hand edge meets the lap.
fn hand_edges(pts: &[P], lefts: &[P], base: &(Vec<P>, Vec<P>), (measured, hand): (&[Sides], &[Sides]), typical: f64, (shift, width, limits): (&mut [f64], &mut [f64], &mut [Limits])) -> Vec<f64> {
    let n = pts.len();
    if hand.iter().all(|h| h[0].is_none() && h[1].is_none()) {
        return Vec::new();
    }
    // A distance along `base`'s ray as an outward offset from `pts`.
    let offset = |i: usize, side: usize, t: f64| {
        let sign = if side == 0 { 1.0 } else { -1.0 };
        let (b, l) = (base.0[i], base.1[i]);
        let q = (b.0 + sign * t * l.0, b.1 + sign * t * l.1);
        sign * ((q.0 - pts[i].0) * lefts[i].0 + (q.1 - pts[i].1) * lefts[i].1)
    };
    let reach = (HAND_EASE / DS).round() as isize;
    let mut weight = vec![[0.0f64; 2]; n];
    let mut line: [Vec<f64>; 2] = [Vec::new(), Vec::new()];
    for side in 0..2 {
        let drawn: Vec<Option<f64>> = (0..n).map(|i| hand[i][side].map(|t| offset(i, side, t))).collect();
        if drawn.iter().all(Option::is_none) {
            continue;
        }
        for i in (0..n).filter(|&i| drawn[i].is_some()) {
            for k in -reach..=reach {
                let t = 1.0 - k.unsigned_abs() as f64 / (reach + 1) as f64;
                let j = (i as isize + k).rem_euclid(n as isize) as usize;
                weight[j][side] = weight[j][side].max(t * t * (3.0 - 2.0 * t));
            }
        }
        line[side] = smooth_closed(&fill_gaps(&drawn, 0.0), HAND_SIGMA / DS);
    }
    let own: [Vec<f64>; 2] = std::array::from_fn(|side| {
        let found: Vec<Option<f64>> = (0..n).map(|i| measured[i][side].map(|t| offset(i, side, t))).collect();
        smooth_closed(&fill_gaps(&found, 0.5 * typical), EDGE_SIGMA / DS)
    });
    let (half_min, half_max) = (0.5 * (typical - WIDTH_BELOW), 0.5 * (typical + WIDTH_ABOVE));
    let mut out = vec![0.0; n];
    for i in 0..n {
        let a = weight[i][0].max(weight[i][1]);
        if a == 0.0 {
            continue;
        }
        out[i] = a;
        if a >= 1.0 {
            limits[i] = limits[i].without(Limits::BAND_MAX).without(Limits::BAND_MIN).without(Limits::SHIFT);
        }
        let limited = [shift[i] + 0.5 * width[i], 0.5 * width[i] - shift[i]];
        let edge: [f64; 2] = std::array::from_fn(|side| {
            // A measured edge keeps half the band, from the measurement's
            // centre: one side's stray measurement (a shadow, a paved
            // strip) is held as the width band held it.
            let centre = if side == 0 { shift[i] } else { -shift[i] };
            let found = own[side][i] - centre;
            let held = found.clamp(half_min, half_max);
            if held != found && weight[i][side] < 1.0 {
                limits[i].add(if held > found { Limits::BAND_MIN } else { Limits::BAND_MAX });
            }
            let measured = centre + held;
            let free = if line[side].is_empty() { measured } else { measured + weight[i][side] * (line[side][i] - measured) };
            limited[side] + a * (free - limited[side])
        });
        let (mut w, c) = (edge[0] + edge[1], 0.5 * (edge[0] - edge[1]));
        if w < HAND_MIN_WIDTH {
            w = HAND_MIN_WIDTH;
            limits[i].add(Limits::HAND_MIN);
        }
        (width[i], shift[i]) = (w, c);
    }
    out
}

/// The asphalt edge along `dir` from `p` in LiDAR intensity (or another
/// band where asphalt reads low, with its own levels) [m], if clear.
/// The asphalt level is the median over the first 2 m (at most
/// `asphalt_max`); the first point beyond 1.5 m that stays clearly
/// brighter (`brighter_factor` times the level, or `brighter_by` more) for
/// 1.25 m is the step to grass, paint or kerb; the grass level is the median 1.5-4 m beyond it; and the edge is
/// where the profile crosses half-way between the two levels, searched back
/// from the step (a blurred step's middle: the 1 m pixels smear it).
pub(crate) fn intensity_edge(p: P, dir: P, source: &EdgeSource) -> Option<f64> {
    let (rasters, t) = (source.rasters, source.tuning);
    if rasters.is_empty() {
        return None;
    }
    const STEP: f64 = 0.25;
    let sample = |d: f64| rasters.iter().find_map(|r| r.sample(p.0 + dir.0 * d, p.1 + dir.1 * d));
    let prof: Vec<f64> = (0..=72).map(|k| sample(k as f64 * STEP)).collect::<Option<_>>()?;
    let median = |v: &[f64]| {
        let mut v = v.to_vec();
        v.sort_by(f64::total_cmp);
        v[v.len() / 2]
    };
    let level = median(&prof[..9]);
    if level > t.asphalt_max {
        return None;
    }
    let bright = (t.brighter_factor * level).max(level + t.brighter_by);
    let step = (6..prof.len() - 16).find(|&k| prof[k..k + 5].iter().all(|&v| v > bright))?;
    let half = 0.5 * (level + median(&prof[step + 6..step + 16]));
    let mut j = step;
    while j > 1 && prof[j - 1] > half {
        j -= 1;
    }
    let (a, b) = (prof[j - 1], prof[j]);
    let f = if b > a { ((half - a) / (b - a)).clamp(0.0, 1.0) } else { 0.0 };
    let edge = (j as f64 - 1.0 + f) * STEP;
    (INTENSITY_MIN..=INTENSITY_MAX).contains(&edge).then_some(edge)
}

/// Linear interpolation over the gaps of a closed sequence (all `default`
/// if nothing is known).
fn fill_gaps(v: &[Option<f64>], default: f64) -> Vec<f64> {
    let n = v.len();
    let known: Vec<usize> = (0..n).filter(|&i| v[i].is_some()).collect();
    if known.is_empty() {
        return vec![default; n];
    }
    let mut out = vec![0.0; n];
    for (k, &i) in known.iter().enumerate() {
        let j = known[(k + 1) % known.len()];
        let (a, b) = (v[i].unwrap_or(default), v[j].unwrap_or(default));
        let gap = (j + n - i) % n;
        let gap = if gap == 0 { n } else { gap };
        for step in 0..gap {
            out[(i + step) % n] = a + (b - a) * step as f64 / gap as f64;
        }
    }
    out
}

/// The cross-section profile through `samples` (place across the asphalt,
/// -1 at its right edge to 1 at its left; height off the plane [m]): the
/// least-squares line straight between [`PROFILE`] places evenly across
/// (hat functions), or None with too few samples to fix each place. The
/// samples stop short of the edges, so the edges' heights carry on the
/// slope of the quarter next to them.
fn fit_profile(samples: &[(f64, f64)]) -> Option<[f64; PROFILE]> {
    let step = 2.0 / (PROFILE - 1) as f64;
    let mut a = [[0.0; PROFILE]; PROFILE];
    let mut b = [0.0; PROFILE];
    let mut support = [0usize; PROFILE - 1];
    for &(f, z) in samples {
        let x = ((f.clamp(-1.0, 1.0) + 1.0) / step).min((PROFILE - 1) as f64 - 1e-9);
        let k = x.floor() as usize;
        let t = x - k as f64;
        support[k] += 1;
        for (p, wp) in [(k, 1.0 - t), (k + 1, t)] {
            b[p] += wp * z;
            for (q, wq) in [(k, 1.0 - t), (k + 1, t)] {
                a[p][q] += wp * wq;
            }
        }
    }
    if support.iter().any(|&c| c < 3) {
        return None;
    }
    // Gaussian elimination (the matrix is tridiagonal and well conditioned
    // with every quarter sampled).
    for c in 0..PROFILE {
        let pivot = a[c][c];
        if pivot.abs() < 1e-9 {
            return None;
        }
        for r in c + 1..PROFILE {
            let f = a[r][c] / pivot;
            for k in c..PROFILE {
                a[r][k] -= f * a[c][k];
            }
            b[r] -= f * b[c];
        }
    }
    let mut out = [0.0; PROFILE];
    for r in (0..PROFILE).rev() {
        out[r] = (b[r] - (r + 1..PROFILE).map(|k| a[r][k] * out[k]).sum::<f64>()) / a[r][r];
    }
    Some(out)
}

/// The surface's height above the centre [m] at `f` across the asphalt
/// (-1 right edge .. 1 left), half-width `half`: the plane of `bank_deg`
/// and the profile.
pub fn surface_at(profile: &[f64; PROFILE], bank_deg: f64, half: f64, f: f64) -> f64 {
    let x = (f.clamp(-1.0, 1.0) + 1.0) * 0.5 * (PROFILE - 1) as f64;
    let k = (x.floor() as usize).min(PROFILE - 2);
    let h = profile[k] + (profile[k + 1] - profile[k]) * (x - k as f64);
    f * half * bank_deg.to_radians().tan() + h
}

/// What the profile adds, for the report: how far it stands off the plane,
/// and the crown on the straights (stations bending less than 1/500 m and
/// banked less than 3 deg): each half's cross fall from the centreline
/// to its edge (positive falling away), and the centre above the edges'
/// mean, median over those stations.
fn profile_report(profile: &[[f64; PROFILE]], bank: &[f64], width: &[f64], centre: &[P]) -> Vec<String> {
    let m = profile.len();
    let off = profile.iter().flatten().fold(0.0f64, |a, h| a.max(h.abs()));
    let mut lines = vec![format!("cross-section profile: {PROFILE} places across, up to {:.0} mm off the plane", 1e3 * off)];
    let heading = |j: usize| {
        let (a, b) = (centre[(j + m - 1) % m], centre[(j + 1) % m]);
        (b.1 - a.1).atan2(b.0 - a.0)
    };
    let (mut right, mut left, mut crown) = (Vec::new(), Vec::new(), Vec::new());
    for j in 0..m {
        let turn = ((heading((j + 5) % m) - heading((j + m - 5) % m) + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI) / 10.0;
        if turn.abs() > 1.0 / 500.0 || bank[j].abs() > 3.0 {
            continue;
        }
        let half = 0.5 * width[j];
        let z = |f: f64| surface_at(&profile[j], bank[j], half, f);
        right.push((z(0.0) - z(-1.0)) / half);
        left.push((z(0.0) - z(1.0)) / half);
        crown.push(z(0.0) - 0.5 * (z(-1.0) + z(1.0)));
    }
    if right.is_empty() {
        return lines;
    }
    let median = |v: &mut Vec<f64>| {
        v.sort_by(f64::total_cmp);
        v[v.len() / 2]
    };
    let steep: Vec<f64> = right.iter().chain(&left).map(|f| f.abs()).collect();
    let crowned = (0..right.len()).filter(|&k| right[k] > 0.0 && left[k] > 0.0).count();
    let n = right.len();
    lines.push(format!(
        "crown on the straights ({n} m): typical cross fall {:.1} % (median of each half's, either way; 90 % under {:.1} %); a crown (both halves falling away from the centreline) at {:.0} % of them, elsewhere one-way; centre {:.0} mm above the edges' mean (median); median fall to the right edge {:.1} %, to the left {:.1} %",
        100.0 * percentile(&steep, 0.5),
        100.0 * percentile(&steep, 0.9),
        100.0 * crowned as f64 / n as f64,
        1e3 * median(&mut crown),
        100.0 * median(&mut right),
        100.0 * median(&mut left),
    ));
    lines
}

/// A corner is banked where the track's plane leans more than this [deg].
const BANKED: f64 = 8.0;
/// Its cross-sections are compared where the plane leans at least this
/// share of the corner's most.
const BANKED_CORE: f64 = 0.85;

/// The banked corners' cross-sections, the LiDAR against the loaded
/// track (APE-358), for the report: per corner (named after the nearest
/// mapped way), the bank rising to the outside [deg] over the inside,
/// middle and outside thirds of the asphalt (0.6 m in from each edge) and
/// over its outer 3 m, in the LiDAR (heights averaged over 1 m either
/// side along the lap) and in the track's surface (the mesh the tires and
/// the renderer use) at the same places, and the plane's alone; the
/// median over the stations where the plane leans at least
/// [`BANKED_CORE`] of the corner's most.
pub fn banked_corners(track: &apex_track::Track, dtm: &Raster, origin: (f64, f64), names: &[(String, Vec<P>)], measured: &[[f64; 5]]) -> Vec<String> {
    let st = track.stations();
    let n = st.len();
    let banked: Vec<bool> = st.iter().map(|s| s.bank.to_degrees().abs() > BANKED).collect();
    let Some(start) = (0..n).find(|&i| !banked[i]) else { return Vec::new() };
    // Runs of banked stations, from an unbanked one round the lap.
    let mut runs: Vec<Vec<usize>> = Vec::new();
    for k in 1..=n {
        let i = (start + k) % n;
        if banked[i] {
            if !banked[(i + n - 1) % n] {
                runs.push(Vec::new());
            }
            if let Some(r) = runs.last_mut() {
                r.push(i);
            }
        }
    }
    let mut lines = Vec::new();
    for run in runs {
        let most = run.iter().map(|&i| st[i].bank.abs()).fold(0.0, f64::max);
        let core: Vec<usize> = run.iter().copied().filter(|&i| st[i].bank.abs() >= BANKED_CORE * most).collect();
        // Per station: [inside, middle, outside, outer 3 m] for the LiDAR,
        // the track, and the plane.
        let mut rows: Vec<[[f64; 4]; 3]> = Vec::new();
        // The asphalt's width seen from above, the track's against the
        // width measured at the nearest station (APE-366), and the most
        // either edge lies inside or outside the measured one [m].
        let (mut track_w, mut measured_w, mut gap) = (0.0, 0.0, 0.0f64);
        for &i in &core {
            let s = &st[i];
            let at = (origin.0 + s.centre.x, origin.1 + s.centre.y);
            if let Some(m) = measured.iter().min_by(|a, b| dist(at, (a[0], a[1])).total_cmp(&dist(at, (b[0], b[1])))) {
                let half = s.half_width * s.bank.cos();
                track_w += 2.0 * half;
                measured_w += m[4];
                gap = gap.max((half - 0.5 * m[4]).abs());
            }
        }
        let width_note = format!(
            "; asphalt from above {:.2} m wide against {:.2} m measured, edges within {:.2} m of it",
            track_w / core.len() as f64,
            measured_w / core.len() as f64,
            gap
        );
        for &i in &core {
            let s = &st[i];
            // The corner's outside: away from the way it bends (the plane
            // leans up to it; positive left).
            let out = if s.curvature > 0.0 { -1.0 } else { 1.0 };
            let edge = s.half_width * s.bank.cos() - FIT_INSET;
            let lidar = |o: f64| {
                let p = s.centre + s.left * o;
                let z: Option<f64> = [-1.0, -0.5, 0.0, 0.5, 1.0].iter().map(|a| dtm.sample(origin.0 + p.x + s.tangent.x * a, origin.1 + p.y + s.tangent.y * a)).sum();
                z.map(|z| z / 5.0)
            };
            let mesh = |o: f64| {
                let p = s.centre + s.left * o;
                track.render_surface(apex_core::math::Vec3::new(p.x, p.y, s.centre.z + 5.0)).map(|(z, _)| z)
            };
            let plane = |o: f64| Some(s.centre.z + o * s.bank.tan());
            // Bands as [from, to] in distance towards the outside [m].
            let third = 2.0 * edge / 3.0;
            let bands = [[-edge, -edge + third], [-edge + third, edge - third], [edge - third, edge], [edge - 3.0, edge]];
            let slope = |f: &dyn Fn(f64) -> Option<f64>, [a, b]: [f64; 2]| -> Option<f64> {
                let pts: Vec<(f64, f64)> = (0..=((b - a) / 0.25).round() as usize).map(|k| a + 0.25 * k as f64).map(|x| f(out * x).map(|z| (x, z))).collect::<Option<_>>()?;
                let (mx, mz) = (pts.iter().map(|p| p.0).sum::<f64>() / pts.len() as f64, pts.iter().map(|p| p.1).sum::<f64>() / pts.len() as f64);
                let g = pts.iter().map(|p| (p.0 - mx) * (p.1 - mz)).sum::<f64>() / pts.iter().map(|p| (p.0 - mx).powi(2)).sum::<f64>().max(1e-9);
                Some(g.atan().to_degrees())
            };
            let row = |f: &dyn Fn(f64) -> Option<f64>| -> Option<[f64; 4]> {
                let v: Vec<f64> = bands.iter().map(|&b| slope(f, b)).collect::<Option<_>>()?;
                Some([v[0], v[1], v[2], v[3]])
            };
            if let (Some(l), Some(m), Some(p)) = (row(&lidar), row(&mesh), row(&plane)) {
                rows.push([l, m, p]);
            }
        }
        if rows.is_empty() {
            continue;
        }
        let med = |src: usize, k: usize| {
            let mut v: Vec<f64> = rows.iter().map(|r| r[src][k]).collect();
            v.sort_by(f64::total_cmp);
            v[v.len() / 2]
        };
        let fmt = |src: usize| format!("{:.1} / {:.1} / {:.1} / {:.1}", med(src, 0), med(src, 1), med(src, 2), med(src, 3));
        let most_outer = |src: usize| rows.iter().map(|r| r[src][3]).fold(f64::MIN, f64::max);
        let mid = &st[core[core.len() / 2]];
        let at = (origin.0 + mid.centre.x, origin.1 + mid.centre.y);
        let name = names
            .iter()
            .map(|(name, pts)| (name, pts.windows(2).map(|w| segment_distance(at, w[0], w[1])).fold(f64::MAX, f64::min)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map_or("a banked corner", |(name, _)| name.as_str());
        lines.push(format!(
            "{name} (s {:.0}..{:.0} m, {} cross-sections where the plane leans {:.1} deg or more): bank rising outwards over the inside / middle / outside third and the outer 3 m: LiDAR {}, track {} deg (the plane alone {:.1}); the outer 3 m up to {:.1} in the LiDAR, {:.1} in the track{width_note}",
            st[core[0]].s,
            st[core[core.len() - 1]].s,
            rows.len(),
            BANKED_CORE * most.to_degrees(),
            fmt(0),
            fmt(1),
            med(2, 1),
            most_outer(0),
            most_outer(1)
        ));
    }
    lines
}

/// Distance from `p` to the segment a-b.
fn segment_distance(p: P, a: P, b: P) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / (dx * dx + dy * dy).max(1e-12)).clamp(0.0, 1.0);
    (p.0 - a.0 - t * dx).hypot(p.1 - a.1 - t * dy)
}

fn percentile(v: &[f64], q: f64) -> f64 {
    let mut s = v.to_vec();
    s.sort_by(f64::total_cmp);
    s[((s.len() - 1) as f64 * q).round() as usize]
}

/// Linear interpolation in a closed sequence at fractional index `u`.
fn interp_closed(v: &[f64], u: f64) -> f64 {
    let n = v.len();
    let u = u.rem_euclid(n as f64);
    let i = u.floor() as usize % n;
    let f = u - u.floor();
    v[i] * (1.0 - f) + v[(i + 1) % n] * f
}

/// `fit_tight_bends`: the share of a bend's radius the inside may take
/// (`apex_track` refuses past 0.8: the mesh would fold), the room kept for
/// a kerb's strip beyond the edge [m], how far along either side of the
/// tightest point the cap holds [m, at DS], and the cap's easing [m].
const BEND_SHARE: f64 = 0.75;
const BEND_ROOM: f64 = 1.5;
const BEND_REACH: isize = 30;
const BEND_EASE: f64 = 5.0;
/// How many times the inside gives way to the fold limit before the cap
/// takes both edges in (see `build`).
const FOLD_TRIES: usize = 4;

/// Caps the width where the centre bends so tight that the inside (half
/// the width and a kerb) would reach past `BEND_SHARE` of the radius, which
/// `apex_track` refuses. That happens at a hairpin whose outer edge the
/// search cannot find (a painted line, then paved run-off: Magny-Cours'
/// Adelaide, APE-417): the centre is then set half the typical width from
/// the inner edge while the width follows the wider neighbours, so the
/// inside overhangs the kerb. Elsewhere the widths are left exactly as
/// they are.
///
/// The cap is the fold itself (with a margin under `apex_track`'s 0.8 for
/// its own curvature, from the 4 m knots, and the kerbs), so where a hand
/// edge has a say in the width (`by_hand`) it holds too: the track must
/// load. There `build` lets the inside give way first, keeping the hand
/// line, and calls this again (APE-422: Magny-Cours' Adelaide with its
/// outer edge drawn). Returns the widths, a report line if any were capped,
/// and per station the cap that held it (none, [`Limits::BEND`], or
/// [`Limits::FOLD`] where `by_hand`).
fn fit_tight_bends(centre: &[P], width: Vec<f64>, by_hand: &[bool]) -> (Vec<f64>, Option<String>, Vec<Limits>) {
    let m = centre.len();
    let radius: Vec<f64> = (0..m)
        .map(|j| {
            let (a, b, c) = (centre[(j + m - 3) % m], centre[j], centre[(j + 3) % m]);
            let cross = (b.0 - a.0) * (c.1 - b.1) - (b.1 - a.1) * (c.0 - b.0);
            let k = 2.0 * cross.abs() / (dist(a, b) * dist(b, c) * dist(a, c)).max(1e-12);
            if k > 1e-9 { 1.0 / k } else { f64::INFINITY }
        })
        .collect();
    let cap: Vec<f64> = (0..m as isize)
        .map(|j| {
            let r = (-BEND_REACH..=BEND_REACH).map(|k| radius[(j + k).rem_euclid(m as isize) as usize]).fold(f64::INFINITY, f64::min);
            2.0 * (BEND_SHARE * r - BEND_ROOM)
        })
        .collect();
    let over: Vec<bool> = (0..m).map(|j| width[j] > cap[j]).collect();
    let count = over.iter().filter(|&&o| o).count();
    if count == 0 {
        return (width, None, vec![Limits::NONE; m]);
    }
    let capped: Vec<f64> = (0..m).map(|j| width[j].min(cap[j])).collect();
    let eased = smooth_closed(&capped, BEND_EASE / DS);
    let near = |j: usize| (-BEND_REACH..=BEND_REACH).any(|k| over[(j as isize + k).rem_euclid(m as isize) as usize]);
    let out: Vec<f64> = (0..m).map(|j| if near(j) { capped[j].min(eased[j]) } else { width[j] }).collect();
    let held: Vec<Limits> = (0..m).map(|j| if out[j] >= width[j] { Limits::NONE } else if by_hand[j] { Limits::FOLD } else { Limits::BEND }).collect();
    let least = (0..m).filter(|&j| over[j]).map(|j| out[j]).fold(f64::INFINITY, f64::min);
    let tightest = radius.iter().copied().fold(f64::INFINITY, f64::min);
    let hand = (0..m).filter(|&j| over[j] && by_hand[j]).count();
    let line = if hand == 0 {
        format!("width capped at {count} stations (to {least:.1} m at the least) where the centre bends as tight as {tightest:.1} m: the inside would fold (a hairpin whose outer edge was not found)")
    } else {
        format!(
            "width capped at {count} stations (to {least:.1} m at the least) where the centre bends as tight as {tightest:.1} m: the inside would fold ({hand} of them where hand edges set the width)"
        )
    };
    (out, Some(line), held)
}


/// Least-squares line z = z0 + g d through the samples that agree with the
/// dominant plane: from a least-median-of-squares start, keep the samples
/// within 2.5 x the median absolute residual (at least 0.05 m) of the
/// current fit and refit until the kept set settles. Returns the
/// height at d = 0, the slope and the RMS residual of the kept samples, or
/// None when fewer than half the samples would be kept.
fn robust_line(samples: &[(f64, f64)]) -> Option<(f64, f64, f64)> {
    let fit = |kept: &[(f64, f64)]| -> (f64, f64) {
        let n = kept.len() as f64;
        let (md, mz) = (kept.iter().map(|s| s.0).sum::<f64>() / n, kept.iter().map(|s| s.1).sum::<f64>() / n);
        let var = kept.iter().map(|s| (s.0 - md).powi(2)).sum::<f64>();
        let g = if var > 1e-9 { kept.iter().map(|s| (s.0 - md) * (s.1 - mz)).sum::<f64>() / var } else { 0.0 };
        (mz - g * md, g)
    };
    // Start from the least-median-of-squares line through two samples, which
    // stands up to almost half the samples being off the road.
    let median_res = |z0: f64, g: f64| {
        let mut r: Vec<f64> = samples.iter().map(|(d, z)| (z - z0 - g * d).abs()).collect();
        r.sort_by(f64::total_cmp);
        r[r.len() / 2]
    };
    let (mut z0, mut g, mut best) = (0.0, 0.0, f64::MAX);
    for (i, a) in samples.iter().enumerate() {
        for b in &samples[i + 1..] {
            if (b.0 - a.0).abs() < 0.25 {
                continue;
            }
            let gg = (b.1 - a.1) / (b.0 - a.0);
            let zz = a.1 - gg * a.0;
            let m = median_res(zz, gg);
            if m < best {
                (z0, g, best) = (zz, gg, m);
            }
        }
    }
    if best == f64::MAX {
        return None;
    }
    let mut kept: Vec<(f64, f64)> = Vec::new();
    for _ in 0..8 {
        let mut res: Vec<f64> = samples.iter().map(|(d, z)| (z - z0 - g * d).abs()).collect();
        res.sort_by(f64::total_cmp);
        let limit = (2.5 * res[res.len() / 2]).max(0.05);
        let next: Vec<(f64, f64)> = samples.iter().copied().filter(|(d, z)| (z - z0 - g * d).abs() <= limit).collect();
        if 2 * next.len() < samples.len() {
            return None;
        }
        let done = next.len() == kept.len();
        kept = next;
        (z0, g) = fit(&kept);
        if done {
            break;
        }
    }
    let rms = (kept.iter().map(|(d, z)| (z - z0 - g * d).powi(2)).sum::<f64>() / kept.len() as f64).sqrt();
    Some((z0, g, rms))
}

#[cfg(test)]
mod tests {

    /// A stadium (two 200 m straights joined by hairpins of 10 m radius)
    /// 14 m wide: the hairpins' widths are capped so the inside (half the
    /// width and a kerb's room) stays within `BEND_SHARE` of the radius;
    /// the straights keep theirs, exactly. A circle of 60 m is left alone.
    #[test]
    fn caps_the_width_only_where_a_bend_would_fold() {
        use super::*;
        let mut pts = Vec::new();
        for k in 0..200 {
            pts.push((f64::from(k), 0.0));
        }
        for k in 0..32 {
            let a = -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * f64::from(k) / 32.0;
            pts.push((200.0 + 10.0 * a.cos(), 10.0 + 10.0 * a.sin()));
        }
        for k in 0..200 {
            pts.push((200.0 - f64::from(k), 20.0));
        }
        for k in 0..32 {
            let a = std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * f64::from(k) / 32.0;
            pts.push((10.0 * a.cos(), 10.0 + 10.0 * a.sin()));
        }
        let centre = resample(&pts, DS);
        let m = centre.len();
        let (width, line, held) = fit_tight_bends(&centre, vec![14.0; m], &vec![false; m]);
        let line = line.expect("the hairpins are capped");
        assert!(line.contains("width capped"), "{line}");
        let cap = 2.0 * (BEND_SHARE * 10.0 - BEND_ROOM);
        let apex = (0..m).min_by(|&a, &b| dist(centre[a], (210.0, 10.0)).total_cmp(&dist(centre[b], (210.0, 10.0)))).unwrap();
        assert!(width[apex] <= cap + 0.3, "{} at the apex, cap {cap}", width[apex]);
        let mid = (0..m).min_by(|&a, &b| dist(centre[a], (100.0, 0.0)).total_cmp(&dist(centre[b], (100.0, 0.0)))).unwrap();
        assert_eq!(width[mid], 14.0);
        assert!(held[apex] == Limits::BEND && held[mid] == Limits::NONE);
        assert!(width.iter().all(|&w| w > 0.0 && w <= 14.0));
        let circle: Vec<P> = (0..377).map(|k| (60.0 * (f64::from(k) / 60.0).cos(), 60.0 * (f64::from(k) / 60.0).sin())).collect();
        let (same, none, _) = fit_tight_bends(&circle, vec![14.0; 377], &[false; 377]);
        assert!(none.is_none() && same.iter().all(|&w| w == 14.0));
    }

    #[test]
    fn despike_takes_out_a_dip_and_keeps_a_slope() {
        // Rolling ground round a 2 km loop (grades to 3 %, crests of
        // ~2 km radius), with a 2 m deep, 30 m long dip cut into it (an
        // underpass under the road) and a 3 m deck over it.
        let n = 2000;
        let base: Vec<f64> = (0..n).map(|i| 10.0 * (std::f64::consts::TAU * i as f64 / n as f64).sin()).collect();
        let mut v = base.clone();
        for z in &mut v[400..430] {
            *z -= 2.0;
        }
        for z in &mut v[1500..1508] {
            *z += 3.0;
        }
        let (out, replaced) = despike_closed(&v, 40, 0.5, 5);
        assert_eq!(replaced, 38 + 4 * 5);
        assert!(out.iter().zip(&base).all(|(a, b)| (a - b).abs() < 0.05), "{:?}", &out[395..435]);
        // The plain rolling ground is left alone.
        assert_eq!(despike_closed(&base, 40, 0.5, 5), (base.clone(), 0));
    }

    /// The fine despike (`Settings::despike`) takes out a Zandvoort-sized
    /// dip (0.4 m over 10 m, a filled gap over a tunnel) and bridges the
    /// bank over the same stations, but keeps a 7 % climb into a 500 m
    /// crest, as steep and tight as a circuit's.
    #[test]
    fn fine_despike_takes_out_a_tunnel_dip_and_keeps_a_crest() {
        let half = FINE_DESPIKE_HALF.round() as usize;
        let pad = FINE_DESPIKE_PAD.round() as usize;
        let n = 1000;
        // Into a 7 % climb and out of a 7 % descent through sags of
        // 500 m radius, over a crest of 500 m between them, then level:
        // the grade, piecewise linear, summed metre by metre.
        let grade = |s: f64| match s {
            s if s < 35.0 => 0.002 * s,
            s if s < 235.0 => 0.07,
            s if s < 305.0 => 0.07 - 0.002 * (s - 235.0),
            s if s < 505.0 => -0.07,
            s if s < 540.0 => -0.07 + 0.002 * (s - 505.0),
            _ => 0.0,
        };
        let base: Vec<f64> = (0..n).scan(0.0, |z, i| {
            let here = *z;
            *z += grade(i as f64 + 0.5);
            Some(here)
        }).collect();
        assert!(spikes_closed(&base, half, FINE_DESPIKE_LIMIT, pad).iter().all(|&s| !s));
        let mut v = base.clone();
        let mut bank = vec![0.02; n];
        for k in 600..610 {
            let t = (std::f64::consts::PI * (k - 600) as f64 / 10.0).sin();
            v[k] -= 0.4 * t;
            bank[k] = 0.15 * t;
        }
        let mask = spikes_closed(&v, half, FINE_DESPIKE_LIMIT, pad);
        assert!(mask[603] && mask[606] && !mask[580] && !mask[630]);
        let out = bridge_closed(&v, &mask);
        assert!(out.iter().zip(&base).all(|(a, b)| (a - b).abs() < 0.02));
        assert!(bridge_closed(&bank, &mask).iter().all(|&b| (b - 0.02).abs() < 1e-12));
    }

    #[test]
    fn robust_line_ignores_a_bank_beside_the_road() {
        // Flat road at 95.6 m from d = -1 to 3.5; an earth bank rising 1 m
        // per metre on the right (d < -1).
        let samples: Vec<(f64, f64)> = (-7..=7)
            .flat_map(|k| {
                let d = 0.5 * f64::from(k);
                let z = if d < -1.0 { 95.6 + (-1.0 - d) } else { 95.6 + 0.01 * d };
                [(d, z), (d, z + 0.02)]
            })
            .collect();
        let (z0, g, rms) = robust_line(&samples).unwrap();
        assert!((z0 - 95.61).abs() < 0.03, "z0 {z0}");
        assert!(g.abs() < 0.02, "slope {g}");
        assert!(rms < 0.02, "rms {rms}");
    }
    use super::*;
    use std::f64::consts::TAU;

    /// A raster of `f(x, y)` over [0, 400] x [0, 400] at 1 m.
    fn raster(f: impl Fn(f64, f64) -> f64) -> Raster {
        let (cols, rows) = (400, 400);
        let data = (0..rows).flat_map(|r| (0..cols).map(move |c| (c, r))).map(|(c, r)| f(c as f64 + 0.5, 400.0 - r as f64 - 0.5) as f32).collect();
        Raster { cols, rows, origin: (0.0, 400.0), pixel: (1.0, 1.0), data, nodata: None, epsg: Some(27700) }
    }

    /// An anticlockwise circle of radius 100 round (200, 200).
    fn circle(r: f64, k: usize) -> Vec<P> {
        (0..k).map(|i| TAU * i as f64 / k as f64).map(|a| (200.0 + r * a.cos(), 200.0 + r * a.sin())).collect()
    }

    fn ring_edges(r: f64) -> Vec<(P, P)> {
        let c = circle(r, 360);
        (0..c.len()).map(|i| (c[i], c[(i + 1) % c.len()])).collect()
    }

    /// The outline drawn 2 m off the asphalt's middle (grass edges at radii
    /// 93 and 105: 12 m wide, centre on radius 99) on a plane that rises
    /// 5 % to the east: the centre moves onto the asphalt's middle, the
    /// width is measured, heights follow the plane and the bank is its
    /// cross slope.
    #[test]
    fn centre_width_height_and_bank_from_synthetic_data() {
        let dtm = raster(|x, _| 100.0 + 0.05 * x);
        let edges: Vec<(P, P)> = ring_edges(93.0).into_iter().chain(ring_edges(105.0)).collect();
        let settings = Settings { start: (301.0, 200.0), margin: 40.0, cell: 2.0, width: None, despike: false, forced_edges: Vec::new(), elevation: Vec::new() };
        let b = build(&circle(101.0, 64), &edges, &EdgeSource::NONE, &dtm, &settings).unwrap();
        assert!((b.width - 12.0).abs() < 0.1, "width {}", b.width);
        // Start line on the east of the circle; z = 0 is the lowest ground,
        // on the west border of the heightmap.
        assert!((b.origin.0 - 299.0).abs() < 0.5 && (b.origin.1 - 200.0).abs() < 0.5, "{:?}", b.origin);
        let west = b.heightmap.origin.0 + b.origin.0;
        assert!((b.origin.2 - (100.0 + 0.05 * west)).abs() < 1e-6, "{:?} west {west}", b.origin);
        assert!(b.heightmap.z.iter().all(|&v| v >= 0));
        for k in &b.knots {
            let (x, y) = (k[0] + b.origin.0 - 200.0, k[1] + b.origin.1 - 200.0);
            let r = x.hypot(y);
            assert!((r - 99.0).abs() < 0.3, "knot at radius {r}");
            assert!((k[4] - 12.0).abs() < 0.2, "width {}", k[4]);
            // Height of the plane at the knot.
            assert!((k[2] + b.origin.2 - (100.0 + 0.05 * (x + 200.0))).abs() < 0.05, "z {} at x {x}", k[2]);
            // Left is towards the centre (anticlockwise): the plane rises
            // to the east, so the left edge is higher where the centre is
            // east of the point (west side of the circle).
            let expected = (-0.05 * x / r).atan().to_degrees();
            assert!((k[3] - expected).abs() < 0.3, "bank {} vs {expected} at ({x:.0}, {y:.0})", k[3]);
        }
        // Provenance: every side from the mapped grass, the measured edges
        // 6 m out from the final centreline (as the smoothed half-width), a
        // plane leaves only the 1 m pixels' steps (5 cm on the 5 % slope),
        // the centre moved 2 m in (left) from the outline.
        let p = &b.provenance;
        assert_eq!(p.s.len(), b.stations.len());
        assert!(p.source.iter().all(|s| *s == [EdgeFrom::Grass; 2]));
        for (j, off) in p.raw_offset.iter().enumerate() {
            for o in off {
                let o = o.expect("measured");
                assert!((o - 6.0).abs() < 0.2 && (o - 0.5 * b.stations[j][4]).abs() < 0.2, "edge {o} at {j}");
            }
        }
        assert!(p.fit_rms.iter().all(|&r| r < 0.06), "{:?}", p.fit_rms.iter().fold(0.0f64, |a, &r| a.max(r)));
        assert!(!p.refit.iter().any(|&r| r) && !p.despiked.iter().any(|&d| d));
        assert!((p.s[1] - 1.0).abs() < 0.05 && p.shift.iter().all(|s| (s - 2.0).abs() < 0.3), "{:?}", &p.shift[..3]);
        // A plane leaves no profile.
        assert_eq!(b.profile.len(), b.knots.len());
        assert!(b.profile.iter().flatten().all(|h| h.abs() < 0.01), "{:?}", b.profile.iter().flatten().fold(0.0f64, |a, h| a.max(h.abs())));
        // Ground: faded to zero at the border, the plane inside.
        let h = &b.heightmap;
        assert!(h.z[0] == 0 && h.z[h.z.len() - 1] == 0);
        let mid = (h.rows / 2) * h.cols + h.cols / 2;
        let (x, y) = (h.origin.0 + (h.cols / 2) as f64 * h.cell + b.origin.0, h.origin.1 + (h.rows / 2) as f64 * h.cell + b.origin.1);
        assert!(((y - 200.0).abs()) < 2.0);
        let fade = {
            let t = ((h.cols / 2) as f64 * h.cell / FADE).min(1.0);
            t * t * (3.0 - 2.0 * t)
        };
        assert!((f64::from(h.z[mid]) * HEIGHT_SCALE - fade * (100.0 + 0.05 * x - b.origin.2)).abs() < 0.02);
    }

    /// On a bowl banked 17 deg (Arie Luyendykbocht's) the knots' width is
    /// the asphalt's along the bank, so the track, which lays it along the
    /// banked plane, is as wide from above as the edges measured (APE-366).
    #[test]
    fn banked_width_is_written_along_the_bank() {
        let bank = 17.0f64.to_radians();
        let dtm = raster(|x, y| 100.0 + bank.tan() * ((x - 200.0).hypot(y - 200.0) - 99.0));
        let edges: Vec<(P, P)> = ring_edges(93.0).into_iter().chain(ring_edges(105.0)).collect();
        let settings = Settings { start: (301.0, 200.0), margin: 40.0, cell: 2.0, width: None, despike: false, forced_edges: Vec::new(), elevation: Vec::new() };
        let b = build(&circle(101.0, 64), &edges, &EdgeSource::NONE, &dtm, &settings).unwrap();
        for k in &b.knots {
            assert!((k[3].abs() - 17.0).abs() < 0.3, "bank {}", k[3]);
            assert!((k[4] - 12.0 / bank.cos()).abs() < 0.1, "width along the bank {}", k[4]);
            assert!((k[4] * k[3].to_radians().cos() - 12.0).abs() < 0.05, "width from above {}", k[4] * k[3].to_radians().cos());
        }
        // The stations (diagnostics, the pit lane) keep the level width.
        assert!(b.stations.iter().all(|s| (s[4] - 12.0).abs() < 0.1));
    }

    /// Elevation edits (APE-424) on the level ring: a height set at two
    /// points (north and west) and a bank set at one (south) reach the
    /// knots at their points and nowhere far from them, the ground beside
    /// the raised road comes up with it out over the verge, and
    /// `stations.csv`'s columns name the edits.
    #[test]
    fn elevation_edits_reach_the_knots_and_the_ground() {
        let dtm = raster(|_, _| 100.0);
        let edges: Vec<(P, P)> = ring_edges(93.0).into_iter().chain(ring_edges(105.0)).collect();
        let edit = |id: &str, what, points: Vec<[f64; 3]>| elevation::Edit { id: id.into(), what, mode: elevation::Mode::Set, points, blend: 30.0, verge: 15.0 };
        let elevation = vec![
            edit("z1", elevation::What::Height, vec![[200.0, 299.0, 103.0], [101.0, 200.0, 102.0]]),
            edit("z2", elevation::What::Bank, vec![[200.0, 101.0, 6.0]]),
        ];
        let settings = Settings { start: (301.0, 200.0), margin: 40.0, cell: 2.0, width: None, despike: false, forced_edges: Vec::new(), elevation };
        let b = build(&circle(101.0, 64), &edges, &EdgeSource::NONE, &dtm, &settings).unwrap();
        assert!(b.elevation.iter().all(|a| a.result.is_ok()), "{:?}", b.elevation);
        let near = |g: (f64, f64)| b.knots.iter().min_by(|p, q| (p[0] + b.origin.0 - g.0).hypot(p[1] + b.origin.1 - g.1).total_cmp(&(q[0] + b.origin.0 - g.0).hypot(q[1] + b.origin.1 - g.1))).unwrap();
        // The bank lowers the ground on its outside: the lowest ground,
        // the frame's z = 0, is that now (a set height is in the terrain's
        // datum, so it does not care).
        let low = 100.0 - 6f64.to_radians().tan() * (0.5 * b.stations[0][4] + elevation::FULL_BEYOND);
        assert!((b.origin.2 - low).abs() < 0.02, "datum {} against {low}", b.origin.2);
        assert!((near((200.0, 299.0))[2] + b.origin.2 - 103.0).abs() < 0.02, "{:?}", near((200.0, 299.0)));
        assert!((near((101.0, 200.0))[2] + b.origin.2 - 102.0).abs() < 0.02, "{:?}", near((101.0, 200.0)));
        assert!((near((200.0, 101.0))[3] - 6.0).abs() < 0.02 && (near((200.0, 101.0))[2] + b.origin.2 - 100.0).abs() < 1e-9, "{:?}", near((200.0, 101.0)));
        // Far from the points (the start line, east): as measured.
        assert!((near((299.0, 200.0))[2] + b.origin.2 - 100.0).abs() < 1e-9 && near((299.0, 200.0))[3].abs() < 0.01);
        // The ground: under and beside the raised road up 3 m, fading out
        // over the verge beyond the banked verge, none at the ring's middle.
        let lift = |e: f64, n: f64| b.lift.at(e, n).unwrap_or(0.0);
        assert!((lift(200.0, 299.0) - 3.0).abs() < 0.02, "{}", lift(200.0, 299.0));
        let edge = 99.0 + 0.5 * b.stations[0][4] + elevation::FULL_BEYOND;
        assert!((lift(200.0, 200.0 + edge - 0.1) - 3.0).abs() < 0.05);
        let mid = lift(200.0, 200.0 + edge + 7.5);
        assert!(mid > 1.0 && mid < 2.0, "{mid}");
        assert_eq!(lift(200.0, 200.0 + edge + 15.5), 0.0);
        assert_eq!(lift(200.0, 200.0), 0.0);
        // The banked road's ground: the outside (right, away from the
        // ring's middle) down, the inside up by the tilt.
        let tilt = 6f64.to_radians().tan() * (0.5 * b.stations[0][4]);
        assert!((lift(200.0, 101.0 + 0.5 * b.stations[0][4]) - tilt).abs() < 0.03 && (lift(200.0, 101.0 - 0.5 * b.stations[0][4]) + tilt).abs() < 0.03);
        let h = &b.heightmap;
        // The heightmap: the ground as lifted, over the new datum, faded
        // towards its border as ever.
        let ground = |e: f64, n: f64| {
            let (ix, iy) = (((e - b.origin.0 - h.origin.0) / h.cell).round() as usize, ((n - b.origin.1 - h.origin.1) / h.cell).round() as usize);
            let border = (ix.min(h.cols - 1 - ix) as f64).min(iy.min(h.rows - 1 - iy) as f64) * h.cell;
            let t = (border / FADE).clamp(0.0, 1.0);
            (f64::from(h.z[iy * h.cols + ix]) * HEIGHT_SCALE, t * t * (3.0 - 2.0 * t))
        };
        for (e, n, want) in [(200.0, 299.0, 103.0), (200.0, 200.0, 100.0), (299.0, 200.0, 100.0)] {
            let (z, f) = ground(e, n);
            assert!((z - (want - b.origin.2) * f).abs() < 0.02, "ground at ({e}, {n}): {z} against {}", (want - b.origin.2) * f);
        }
        // stations.csv: the measured height and the edits per station.
        let p = &b.provenance;
        let j = (0..b.stations.len()).min_by(|&a, &c| (b.stations[a][0] - 200.0).hypot(b.stations[a][1] - 299.0).total_cmp(&(b.stations[c][0] - 200.0).hypot(b.stations[c][1] - 299.0))).unwrap();
        assert!(p.elevation[j] == ["z1"] && (p.z_measured[j] - 100.0).abs() < 1e-6 && (b.stations[j][2] - 103.0).abs() < 0.01);
        assert!(p.elevation[0].is_empty());
        let csv = crate::provenance::csv(&b);
        assert!(csv.lines().nth(j + 1).unwrap().ends_with(",z1"));
    }

    /// A cross-section straight between the profile's places is found
    /// exactly from samples that stop short of the edges; too few samples
    /// in a quarter give none.
    #[test]
    fn the_profile_fits_a_cross_section() {
        let truth = [0.3, 0.0, -0.1, 0.05, 0.2];
        let samples: Vec<(f64, f64)> = (-18..=18).map(|k| 0.05 * f64::from(k)).map(|f| (f, surface_at(&truth, 0.0, 6.0, f))).collect();
        let fit = fit_profile(&samples).unwrap();
        assert!(fit.iter().zip(truth).all(|(a, b)| (a - b).abs() < 1e-9), "{fit:?}");
        // Banked: the plane's part is the bank's, the profile's on top.
        assert!((surface_at(&truth, 10.0, 6.0, 1.0) - (6.0 * 10f64.to_radians().tan() + 0.2)).abs() < 1e-12);
        assert!(fit_profile(&samples[..20]).is_none());
    }

    #[test]
    fn gaps_are_interpolated_round_the_loop() {
        let v = [None, Some(1.0), None, None, Some(4.0), None];
        assert_eq!(fill_gaps(&v, 0.0), vec![2.0, 1.0, 2.0, 3.0, 4.0, 3.0]);
        assert_eq!(fill_gaps(&[None, None], 7.0), vec![7.0, 7.0]);
        let s = smooth_closed(&[1.0, 1.0, 1.0, 1.0], 1.0);
        assert!(s.iter().all(|x| (x - 1.0).abs() < 1e-12));
    }

    /// `hand_edges` on synthetic stations: a straight 400 m along x, the
    /// measurement 10 m wide and centred (both edges 5 m out), typical
    /// 10 m. Returns the shift, width, limits and weights after putting in
    /// `hand` (left, right) at stations 150..250.
    fn with_hand(hand: [Option<f64>; 2], right_measured: impl Fn(usize) -> Option<f64>) -> (Vec<f64>, Vec<f64>, Vec<Limits>, Vec<f64>) {
        let n = 400;
        let pts: Vec<P> = (0..n).map(|i| (i as f64, 0.0)).collect();
        let lefts = vec![(0.0, 1.0); n];
        let base = (pts.clone(), lefts.clone());
        let measured: Vec<[Option<f64>; 2]> = (0..n).map(|i| [Some(5.0), right_measured(i)]).collect();
        let drawn: Vec<[Option<f64>; 2]> = (0..n).map(|i| if (150..250).contains(&i) { hand } else { [None, None] }).collect();
        let (mut shift, mut width, mut limits) = (vec![0.0; n], vec![10.0; n], vec![Limits::NONE; n]);
        let weight = hand_edges(&pts, &lefts, &base, (&measured, &drawn), 10.0, (&mut shift, &mut width, &mut limits));
        (shift, width, limits, weight)
    }

    /// A hand edge sets its side free of the width band (above and below)
    /// and leaves the other side's measured edge where it was; past its
    /// ease the measurement's numbers are untouched, bit for bit.
    #[test]
    fn a_hand_edge_escapes_the_band_and_leaves_the_other_side() {
        // 9 m out on the left: 14 m wide, over the band's 13.5 m.
        let (shift, width, limits, weight) = with_hand([Some(9.0), None], |_| Some(5.0));
        let edges = |i: usize| (shift[i] + 0.5 * width[i], 0.5 * width[i] - shift[i]);
        let (l, r) = edges(200);
        assert!((l - 9.0).abs() < 1e-9 && (r - 5.0).abs() < 1e-9, "{l} {r}");
        assert!((width[200] - 14.0).abs() < 1e-9 && limits[200] == Limits::NONE && weight[200] == 1.0);
        // The right edge stays at 5 m through the ease, the left eases in.
        assert!((150 - HAND_EASE as usize..250 + HAND_EASE as usize).all(|i| (edges(i).1 - 5.0).abs() < 1e-9));
        assert!(edges(140).0 > 5.0 && edges(140).0 < 9.0);
        for i in (0..150 - HAND_EASE as usize).chain(250 + HAND_EASE as usize..400) {
            assert!(shift[i] == 0.0 && width[i] == 10.0 && weight[i] == 0.0, "station {i}");
        }
        // 3 m out: 8 m wide, under the band's 8.5 m.
        let (shift, width, _, _) = with_hand([Some(3.0), None], |_| Some(5.0));
        assert!((width[200] - 8.0).abs() < 1e-9 && (0.5 * width[200] - shift[200] - 5.0).abs() < 1e-9);
        // Both sides by hand, 1.5 + 1.5 m: held at the
        // narrowest the hand edges may make.
        let (_, width, limits, _) = with_hand([Some(1.5), Some(1.5)], |_| Some(5.0));
        assert!(width[200] == HAND_MIN_WIDTH && limits[200].has(Limits::HAND_MIN));
        // No hand edge: nothing changes and no weights.
        let (shift, width, limits, weight) = with_hand([None, None], |_| Some(5.0));
        assert!(weight.is_empty() && shift.iter().all(|&s| s == 0.0) && width.iter().all(|&w| w == 10.0) && limits.iter().all(|&l| l == Limits::NONE));
    }

    /// Beside a hand edge the other side's own measurement is held to half
    /// the band from the measurement's centre, as the width band held it:
    /// a stray 3 m edge (a shadow) on the right stays at 4.25 m, and
    /// `stations.csv` says so.
    #[test]
    fn the_other_side_keeps_half_the_band() {
        let (shift, width, limits, _) = with_hand([Some(7.0), None], |i| if (190..210).contains(&i) { Some(3.0) } else { Some(5.0) });
        let right = 0.5 * width[200] - shift[200];
        assert!((right - 0.5 * (10.0 - WIDTH_BELOW)).abs() < 1e-9, "{right}");
        assert!(limits[200].has(Limits::BAND_MIN) && limits[200].names() == "band_min");
        // Further off the stray edge it is the measurement's.
        assert!((0.5 * width[160] - shift[160] - 5.0).abs() < 0.05);
    }

    /// The limits' names in `stations.csv`.
    #[test]
    fn limits_are_named() {
        let mut l = Limits::BAND_MAX;
        l.add(Limits::SHIFT);
        l.add(Limits::FOLD);
        assert_eq!(l.names(), "band_max+shift+fold");
        assert_eq!(Limits::NONE.names(), "");
        assert_eq!(l.without(Limits::SHIFT).names(), "band_max+fold");
        assert!(!Limits::NONE.has(Limits::NONE));
    }

    /// A stadium (two 200 m straights joined by hairpins of 10 m radius),
    /// its grass edges 6 m either side (12 m wide), with the east hairpin's
    /// outside drawn by hand 9 m out (15 m wide): the bend cannot take
    /// that (the inside would fold), so the inside gives way and the hand
    /// line is kept, the stations say `fold`; the west hairpin, with no
    /// hand edge, is built as without it.
    #[test]
    fn a_folding_hand_edge_keeps_its_line_and_the_inside_gives_way() {
        let dtm = raster(|_, _| 100.0);
        // Anticlockwise: east along y = 180, round (300, 190), west along
        // y = 200, round (100, 190). Left is the inside.
        let stadium = |off: f64| -> Vec<P> {
            let mut p: Vec<P> = (0..200).map(|k| (100.0 + f64::from(k), 180.0 - off)).collect();
            p.extend((0..64).map(|k| -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * f64::from(k) / 64.0).map(|a| (300.0 + (10.0 + off) * a.cos(), 190.0 + (10.0 + off) * a.sin())));
            p.extend((0..200).map(|k| (300.0 - f64::from(k), 200.0 + off)));
            p.extend((0..64).map(|k| std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * f64::from(k) / 64.0).map(|a| (100.0 + (10.0 + off) * a.cos(), 190.0 + (10.0 + off) * a.sin())));
            p
        };
        let ring = |p: Vec<P>| -> Vec<(P, P)> { (0..p.len()).map(|i| (p[i], p[(i + 1) % p.len()])).collect() };
        let edges: Vec<(P, P)> = ring(stadium(-6.0)).into_iter().chain(ring(stadium(6.0))).collect();
        let outline = stadium(0.0);
        // The hand line: 9 m out round the east hairpin and 25 m either side.
        let mut line: Vec<P> = (0..6).map(|k| (275.0 + 5.0 * f64::from(k), 171.0)).collect();
        line.extend((1..32).map(|k| -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * f64::from(k) / 32.0).map(|a| (300.0 + 19.0 * a.cos(), 190.0 + 19.0 * a.sin())));
        line.extend((0..6).map(|k| (300.0 - 5.0 * f64::from(k), 209.0)));
        let plain = Settings { start: (200.0, 180.0), margin: 40.0, cell: 2.0, width: None, despike: false, forced_edges: Vec::new(), elevation: Vec::new() };
        let drawn = Settings { forced_edges: vec![ForcedEdge { left: false, points: line }], ..plain.clone() };
        let a = build(&outline, &edges, &EdgeSource::NONE, &dtm, &plain).unwrap();
        let b = build(&outline, &edges, &EdgeSource::NONE, &dtm, &drawn).unwrap();
        assert!(b.forced_edges_set[0] > 50, "{:?}", b.forced_edges_set);
        // The east apex: the station nearest (310, 190).
        let near = |st: &[[f64; 5]], q: P| (0..st.len()).min_by(|&i, &j| dist((st[i][0], st[i][1]), q).total_cmp(&dist((st[j][0], st[j][1]), q))).unwrap();
        let apex = near(&b.stations, (311.0, 190.0));
        let st = b.stations[apex];
        let r = dist((st[0], st[1]), (300.0, 190.0));
        let outer = r + 0.5 * st[4];
        let inner = r - 0.5 * st[4];
        // On the line but for the centreline's own smoothing (sigma 4 m),
        // which pulls a bend of radius R in by about sigma^2 / 2R (0.7 m).
        assert!((outer - 19.0).abs() < 0.8, "outer edge at radius {outer:.2} (centre {r:.2}, width {:.2})", st[4]);
        assert!(inner > 4.5 && st[4] < 15.0, "inner edge at radius {inner:.2}, width {:.2}", st[4]);
        assert!(b.provenance.limit[apex].has(Limits::FOLD), "{:?}", b.provenance.limit[apex]);
        assert!(b.report.iter().any(|l| l.starts_with("the inside gave way at")), "{:?}", b.report);
        // Without the hand edge: the measured hairpin, 12 m (the cap's
        // margin holds it at 12 m or a little under).
        let plain_apex = near(&a.stations, (311.0, 190.0));
        assert!(a.stations[plain_apex][4] <= 12.05 && !a.provenance.limit[plain_apex].has(Limits::FOLD));
        // The west hairpin is the same in both builds.
        let (wa, wb) = (near(&a.stations, (89.0, 190.0)), near(&b.stations, (89.0, 190.0)));
        assert!((a.stations[wa][4] - b.stations[wb][4]).abs() < 0.02, "{} vs {}", a.stations[wa][4], b.stations[wb][4]);
        assert!(dist((a.stations[wa][0], a.stations[wa][1]), (b.stations[wb][0], b.stations[wb][1])) < 0.6);
    }
}
