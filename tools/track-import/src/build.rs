use crate::elevation::{self, Lift};
use crate::geotiff::Raster;

#[derive(Debug, Clone)]
pub struct Settings {
    pub start: (f64, f64),
    pub margin: f64,
    pub cell: f64,
    pub width: Option<f64>,
    pub despike: bool,
    pub forced_edges: Vec<ForcedEdge>,
    pub elevation: Vec<elevation::Edit>,
    pub barrier_caps: Vec<Vec<(f64, f64)>>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ForcedEdge {
    pub left: bool,
    pub points: Vec<(f64, f64)>,
}

pub const FORCED_REACH: f64 = 15.0;
const FORCED_MIN: f64 = 0.5;
const FACE_BEFORE: f64 = 2.0;
const FACE_AFTER: f64 = 0.5;
const FACE_SETBACK: f64 = 0.4;
const FACE_LEVEL: f64 = 1.0;

const DS: f64 = 1.0;
const OUTLINE_SIGMA: f64 = 5.0;
const EDGE_MIN: f64 = 3.0;
const EDGE_MAX: f64 = 9.0;
const INTENSITY_MIN: f64 = 2.0;
const INTENSITY_MAX: f64 = 9.0;
const ASPHALT_MAX: f64 = 120.0;
const BRIGHTER_FACTOR: f64 = 2.5;
const BRIGHTER_BY: f64 = 25.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeTuning {
    pub asphalt_max: f64,
    pub brighter_factor: f64,
    pub brighter_by: f64,
}

impl EdgeTuning {
    pub const LIDAR: Self = Self { asphalt_max: ASPHALT_MAX, brighter_factor: BRIGHTER_FACTOR, brighter_by: BRIGHTER_BY };
}

#[derive(Debug, Clone, Copy)]
pub struct EdgeSource<'a> {
    pub rasters: &'a [Raster],
    pub tuning: EdgeTuning,
    pub what: &'static str,
}

impl EdgeSource<'_> {
    pub const NONE: EdgeSource<'static> = EdgeSource { rasters: &[], tuning: EdgeTuning::LIDAR, what: "nothing" };

    pub fn is_empty(&self) -> bool {
        self.rasters.is_empty()
    }
}

const EDGE_SIGMA: f64 = 15.0;
const SHIFT_LIMIT: f64 = 3.0;
const WIDTH_BELOW: f64 = 1.5;
const WIDTH_ABOVE: f64 = 3.5;
const WIDTH_BELOW_MEASURED: f64 = 3.5;
const FLOOR_RUN: f64 = 25.0;
const FLOOR_SHARE: f64 = 0.9;
const FLOOR_EASE: f64 = 10.0;
const CENTRE_SIGMA: f64 = 4.0;
const FIT_INSET: f64 = 0.6;
const ROBUST_ABOVE: f64 = 0.2;
const HEIGHT_SIGMA: f64 = 3.0;
const BANK_SIGMA: f64 = 8.0;
const PROFILE: usize = apex_track::PROFILE_KNOTS;
const PROFILE_KEEP: f64 = 0.15;
const COARSE_CELL: f64 = 1.0 / 3.0;
const DESPIKE_HALF: f64 = 40.0;
const DESPIKE_LIMIT: f64 = 0.5;
const DESPIKE_PAD: f64 = 10.0;
const FINE_DESPIKE_HALF: f64 = 20.0;
const FINE_DESPIKE_LIMIT: f64 = 0.2;
const FINE_DESPIKE_PAD: f64 = 5.0;
const COARSE_SIGMA_CELLS: f64 = 2.0;
const KNOT_EVERY: usize = 4;
const FADE: f64 = apex_track::HEIGHTMAP_FADE;
pub const HEIGHT_SCALE: f64 = 0.01;

type P = (f64, f64);
type Sides = [Option<f64>; 2];

#[derive(Debug, Clone)]
pub struct Built {
    pub knots: Vec<[f64; 5]>,
    pub profile: Vec<[f64; PROFILE]>,
    pub width: f64,
    pub width_measured: (f64, f64),
    pub width_from_recipe: bool,
    pub edges_from_intensity: f64,
    pub edges_found: f64,
    pub edges_what: &'static str,
    pub edges_from_grass_alone: Option<f64>,
    pub origin: (f64, f64, f64),
    pub heightmap: Heightmap,
    pub report: Vec<String>,
    pub stations: Vec<[f64; 5]>,
    pub start_miss: f64,
    pub max_grade: f64,
    pub fit_residual: f64,
    pub missing_ground: usize,
    pub forced_edges_set: Vec<usize>,
    pub provenance: Provenance,
    pub elevation: Vec<elevation::Applied>,
    pub lift: Lift,
}

#[derive(Debug, Clone)]
pub struct Heightmap {
    pub origin: (f64, f64),
    pub cell: f64,
    pub cols: usize,
    pub rows: usize,
    pub z: Vec<i16>,
}

impl Heightmap {
    pub fn bytes(&self) -> Vec<u8> {
        self.z.iter().flat_map(|v| v.to_le_bytes()).collect()
    }

    pub fn fade(&self, k: usize) -> f64 {
        let (ix, iy) = (k % self.cols, k / self.cols);
        let border = (ix.min(self.cols - 1 - ix) as f64).min(iy.min(self.rows - 1 - iy) as f64) * self.cell;
        let t = (border / FADE).clamp(0.0, 1.0);
        t * t * (3.0 - 2.0 * t)
    }
}

pub fn build(outline: &[P], edges: &[(P, P)], intensity: &EdgeSource, dtm: &Raster, settings: &Settings) -> Result<Built, String> {
    let mut report = Vec::new();
    let raw_length: f64 = (0..outline.len()).map(|i| dist(outline[i], outline[(i + 1) % outline.len()])).sum();

    let pts = resample(&smooth_points(&resample(outline, DS), OUTLINE_SIGMA / DS), DS);
    let n = pts.len();
    let lefts = left_normals(&pts);

    let forced = &settings.forced_edges;
    let caps = &settings.barrier_caps;
    let ceilings = asphalt_ceilings(&pts, &lefts, intensity);
    let first = edge_pass(&pts, &lefts, (edges, caps), (intensity, &ceilings), if intensity.is_empty() { forced } else { &[] }, settings.width, n)?;
    let (pass, mut shift, pass_base) = if intensity.is_empty() {
        let shift = first.shift.clone();
        (first, shift, (pts.clone(), lefts.clone()))
    } else {
        let base: Vec<P> = (0..n).map(|i| (pts[i].0 + first.shift[i] * lefts[i].0, pts[i].1 + first.shift[i] * lefts[i].1)).collect();
        let base_lefts = left_normals(&base);
        let mut second = edge_pass(&base, &base_lefts, (edges, caps), (intensity, &ceilings), forced, settings.width, n)?;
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
    let EdgePass { mut width, floor, mut limits, measured_hits, hand, typical, measured, both, one_side, from_intensity, found, width_10_90, forced_set, hits, sources, cuts, .. } = pass;
    report.extend(straighten(&pts, &pass_base, &measured_hits, (typical, &floor, settings.start), (&mut shift, &mut width, &mut limits)));
    let hand_weight = hand_edges(&pts, &lefts, &pass_base, (&measured_hits, &hand), (typical, &floor), (&mut shift, &mut width, &mut limits));
    let grass_alone = if intensity.is_empty() { None } else { edge_pass(&pts, &lefts, (edges, &[]), (&EdgeSource::NONE, &[]), &[], settings.width, n).ok().map(|g| g.found) };
    for (f, set) in forced.iter().zip(&forced_set) {
        report.push(format!("edge drawn by hand on the {}: {set} stations", if f.left { "left" } else { "right" }));
    }
    if !caps.is_empty() {
        report.extend(cut_report(&cuts, caps.len(), &pts, settings.start));
    }
    if let Some(line) = ceiling_report(&ceilings, intensity) {
        report.push(line);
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

    let mut tries = 0;
    let mut gave = vec![0.0f64; n];
    let (centre, width, narrowed, bent) = loop {
        let moved: Vec<P> = (0..n).map(|i| (pts[i].0 + shift[i] * lefts[i].0, pts[i].1 + shift[i] * lefts[i].1)).collect();
        let centre = resample(&smooth_points(&resample(&moved, DS), CENTRE_SIGMA / DS), DS);
        let m = centre.len();
        let wide: Vec<f64> = (0..m).map(|j| interp_closed(&width, j as f64 * n as f64 / m as f64)).collect();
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

    let start = (0..m).min_by(|&a, &b| dist(centre[a], settings.start).total_cmp(&dist(centre[b], settings.start))).unwrap_or(0);
    let start_miss = dist(centre[start], settings.start);
    report.push(format!("start/finish line {start_miss:.1} m from the requested point"));
    let rot = |v: &[f64]| -> Vec<f64> { (0..m).map(|j| v[(j + start) % m]).collect() };
    let centre: Vec<P> = (0..m).map(|j| centre[(j + start) % m]).collect();
    let lefts: Vec<P> = (0..m).map(|j| lefts[(j + start) % m]).collect();
    let width = rot(&width);

    let mut height = Vec::with_capacity(m);
    let mut slope = Vec::with_capacity(m);
    let mut residual: f64 = 0.0;
    let mut refitted = 0usize;
    let mut fit_rms = Vec::with_capacity(m);
    let mut refit = Vec::with_capacity(m);
    let mut profile: Vec<Option<[f64; PROFILE]>> = Vec::with_capacity(m);
    for j in 0..m {
        let (p, l, half) = (centre[j], lefts[j], 0.5 * width[j] - FIT_INSET);
        let t = (l.1, -l.0);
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
        if rms > ROBUST_ABOVE && let Some((z, gr, r)) = robust_line(&samples) {
            (z0, g, rms) = (z, gr, r);
            refitted += 1;
            keep = PROFILE_KEEP;
            redone = true;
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

    let knots: Vec<[f64; 5]> = (0..m)
        .step_by(KNOT_EVERY)
        .map(|j| [centre[j].0 - origin.0, centre[j].1 - origin.1, height[j] - origin.2, bank[j], width[j] / bank[j].to_radians().cos()])
        .collect();
    let profile: Vec<[f64; PROFILE]> = profile.iter().step_by(KNOT_EVERY).copied().collect();

    let mut heightmap = Heightmap { origin: (e0 - origin.0, n0 - origin.1), cell, cols, rows, z: vec![0; cols * rows] };
    for (k, h) in ground.iter().enumerate() {
        let v = (h.map_or(0.0, |h| h - datum) * heightmap.fade(k) / HEIGHT_SCALE).round();
        heightmap.z[k] = v.clamp(0.0, f64::from(i16::MAX)) as i16;
    }
    let missing = ground.iter().filter(|h| h.is_none()).count();
    if missing > 0 {
        report.push(format!("ground: {missing} samples outside the LiDAR tile set to the lowest height"));
    }
    report.push(format!("ground {cols} x {rows} samples every {cell} m ({:.0} x {:.0} m), faded to z = 0 over the outer {FADE:.0} m", (cols - 1) as f64 * cell, (rows - 1) as f64 * cell));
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

struct FitColumns {
    rms: Vec<f64>,
    refit: Vec<bool>,
    despiked: Vec<bool>,
}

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

#[cfg(test)]
fn despike_closed(v: &[f64], half: usize, limit: f64, pad: usize) -> (Vec<f64>, usize) {
    let spike = spikes_closed(v, half, limit, pad);
    (bridge_closed(v, &spike), spike.iter().filter(|&&s| s).count())
}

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

fn bridge_closed(v: &[f64], spike: &[bool]) -> Vec<f64> {
    let n = v.len();
    let replaced = spike.iter().filter(|&&s| s).count();
    let mut out = v.to_vec();
    if replaced == 0 || replaced == n {
        return out;
    }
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



struct EdgePass {
    width: Vec<f64>,
    floor: Vec<f64>,
    shift: Vec<f64>,
    limits: Vec<Limits>,
    measured_hits: Vec<[Option<f64>; 2]>,
    hand: Vec<[Option<f64>; 2]>,
    typical: f64,
    measured: bool,
    both: f64,
    one_side: f64,
    from_intensity: f64,
    found: f64,
    width_10_90: (f64, f64),
    forced_set: Vec<usize>,
    hits: Vec<[Option<f64>; 2]>,
    sources: Vec<[EdgeFrom; 2]>,
    cuts: Vec<Cut>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Cut {
    station: usize,
    left: bool,
    by: f64,
    on_photo: bool,
}

const CUT_RUN_GAP: usize = 5;

fn cut_report(cuts: &[Cut], lines: usize, pts: &[P], start: P) -> Vec<String> {
    if cuts.is_empty() {
        return vec![format!("edges at a barrier's inner face: none ({lines} solid barriers by the asphalt in the surface model, none inside the edges found)")];
    }
    let n = pts.len();
    let first = (0..n).min_by(|&a, &b| dist(pts[a], start).total_cmp(&dist(pts[b], start))).unwrap_or(0);
    let lap_s = |i: usize| ((i + n - first) % n) as f64 * DS;
    let on_photo = cuts.iter().filter(|c| c.on_photo).count();
    let mut out = vec![format!(
        "edges at a barrier's inner face: {} station sides, the face found on the photo (asphalt up to it) at {on_photo}, else cut {FACE_SETBACK} m inside the barrier's line ({lines} solid barriers by the asphalt in the surface model):",
        cuts.len()
    )];
    for left in [true, false] {
        let mut mine: Vec<&Cut> = cuts.iter().filter(|c| c.left == left).collect();
        mine.sort_by(|a, b| lap_s(a.station).total_cmp(&lap_s(b.station)));
        let mut k = 0;
        while k < mine.len() {
            let a = k;
            while k + 1 < mine.len() && lap_s(mine[k + 1].station) - lap_s(mine[k].station) <= CUT_RUN_GAP as f64 * DS {
                k += 1;
            }
            let run = &mine[a..=k];
            let mut by: Vec<f64> = run.iter().map(|c| c.by).filter(|v| v.is_finite()).collect();
            by.sort_by(f64::total_cmp);
            let moved = match (by.first(), by.last()) {
                (Some(lo), Some(hi)) => format!("the edge found moved in by {:+.2} m (median), {lo:+.2} .. {hi:+.2} m", by[by.len() / 2]),
                _ => "no edge found, set at the face".to_string(),
            };
            let unfound = run.len() - by.len();
            out.push(format!(
                "  {} s {:.0}..{:.0} m: {} stations, {moved}{}",
                if left { "left" } else { "right" },
                lap_s(run[0].station),
                lap_s(run[run.len() - 1].station),
                run.len(),
                if unfound > 0 && !by.is_empty() { format!("; {unfound} with no edge found set at the face") } else { String::new() }
            ));
            k += 1;
        }
    }
    out
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdgeFrom {
    Band,
    Grass,
    Hand,
    Barrier,
    Filled,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Limits(u8);

impl Limits {
    pub const NONE: Self = Self(0);
    pub const BAND_MAX: Self = Self(1);
    pub const BAND_MIN: Self = Self(2);
    pub const SHIFT: Self = Self(4);
    pub const BEND: Self = Self(8);
    pub const FOLD: Self = Self(16);
    pub const HAND_MIN: Self = Self(32);
    pub const STRAIGHT: Self = Self(64);
    const NAMES: [(Self, &'static str); 7] = [
        (Self::BAND_MAX, "band_max"),
        (Self::BAND_MIN, "band_min"),
        (Self::SHIFT, "shift"),
        (Self::BEND, "bend"),
        (Self::FOLD, "fold"),
        (Self::HAND_MIN, "hand_min"),
        (Self::STRAIGHT, "straight"),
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

    pub fn names(self) -> String {
        Self::NAMES.iter().filter(|(f, _)| self.has(*f)).map(|(_, name)| *name).collect::<Vec<_>>().join("+")
    }
}

#[derive(Debug, Clone, Default)]
pub struct Provenance {
    pub s: Vec<f64>,
    pub source: Vec<[EdgeFrom; 2]>,
    pub raw: Vec<[Option<f64>; 2]>,
    pub raw_offset: Vec<[Option<f64>; 2]>,
    pub shift: Vec<f64>,
    pub limit: Vec<Limits>,
    pub fit_rms: Vec<f64>,
    pub refit: Vec<bool>,
    pub despiked: Vec<bool>,
    pub z_measured: Vec<f64>,
    pub bank_measured: Vec<f64>,
    pub elevation: Vec<Vec<String>>,
}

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

fn barrier_face(p: P, dir: P, line: f64, source: &EdgeSource) -> Option<f64> {
    const STEP: f64 = 0.25;
    let sample = |d: f64| source.rasters.iter().find_map(|r| r.sample(p.0 + dir.0 * d, p.1 + dir.1 * d));
    let from = line - FACE_BEFORE;
    if from - FACE_LEVEL < INTENSITY_MIN {
        return None;
    }
    let mut before: Vec<f64> = (1..=(FACE_LEVEL / STEP) as usize).map(|k| sample(from - k as f64 * STEP)).collect::<Option<_>>()?;
    before.sort_by(f64::total_cmp);
    let level = before[before.len() / 2];
    let t = source.tuning;
    if level > t.asphalt_max {
        return None;
    }
    let bright = (t.brighter_factor * level).max(level + t.brighter_by);
    let steps = ((FACE_BEFORE + FACE_AFTER) / STEP).ceil() as usize;
    let prof: Vec<(f64, f64)> = (0..=steps).map(|k| from + k as f64 * STEP).map(|d| Some((d, sample(d)?))).collect::<Option<_>>()?;
    let k = (1..prof.len() - 1).find(|&k| prof[k].1 > bright && prof[k + 1].1 > bright)?;
    if prof[..k].iter().any(|v| v.1 > bright) {
        return None;
    }
    let half = 0.5 * (level + prof[k].1.min(prof[k + 1].1));
    let ((d0, a), (d1, b)) = (prof[k - 1], prof[k]);
    let f = if b > a { ((half - a) / (b - a)).clamp(0.0, 1.0) } else { 1.0 };
    Some(d0 + f * (d1 - d0))
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Face {
    at: f64,
    on_photo: bool,
    cap: usize,
}

fn face_on_ray(p: P, dir: P, caps: &[Vec<P>], source: &EdgeSource) -> Option<Face> {
    let (cap, line) = caps.iter().enumerate().filter_map(|(k, c)| ray_crossing(p, dir, c).map(|t| (k, t))).min_by(|a, b| a.1.total_cmp(&b.1))?;
    if line < INTENSITY_MIN {
        return None;
    }
    Some(match barrier_face(p, dir, line, source) {
        Some(at) => Face { at, on_photo: true, cap },
        None => Face { at: line - FACE_SETBACK, on_photo: false, cap },
    })
}

fn caps_at_the_edge(looked: &[[(Option<f64>, Option<Face>); 2]], caps: usize) -> Vec<bool> {
    let mut votes = vec![[0usize; 2]; caps];
    for (found, face) in looked.iter().flatten() {
        if let (Some(e), Some(f)) = (found, face) {
            votes[f.cap][usize::from(*e > f.at)] += 1;
        }
    }
    votes.iter().map(|[short, past]| past > short).collect()
}

fn at_barrier(found: Option<f64>, face: Option<Face>, edge: bool) -> Option<f64> {
    let face = face?;
    match found {
        Some(e) if e > face.at => Some(face.at),
        _ if face.on_photo && edge => Some(face.at),
        _ => None,
    }
}

fn edge_pass(base: &[P], lefts: &[P], (edges, caps): (&[(P, P)], &[Vec<P>]), (lap_source, ceilings): (&EdgeSource, &[f64]), forced: &[ForcedEdge], width_setting: Option<f64>, n: usize) -> Result<EdgePass, String> {
    let mut from_intensity = 0usize;
    let mut forced_set = vec![0usize; forced.len()];
    let mut hand: Vec<[Option<f64>; 2]> = vec![[None; 2]; n];
    let mut band = vec![[false; 2]; n];
    let mut cut = vec![[false; 2]; n];
    let mut cuts = Vec::new();
    let looked: Vec<[(Option<f64>, Option<Face>); 2]> = (0..n)
        .map(|i| {
            let (l, p) = (lefts[i], base[i]);
            let intensity = &lap_source.with_ceiling(ceilings.get(i).copied());
            [(0, l), (1, (-l.0, -l.1))].map(|(side, d)| {
                let drawn = forced.iter().enumerate().filter(|(_, f)| f.left == (side == 0)).filter_map(|(k, f)| ray_crossing(p, d, &f.points).map(|t| (k, t))).min_by(|a, b| a.1.total_cmp(&b.1));
                if let Some((k, t)) = drawn {
                    forced_set[k] += 1;
                    hand[i][side] = Some(t);
                }
                let found = if let Some(e) = intensity_edge(p, d, intensity) {
                    if drawn.is_none() {
                        from_intensity += 1;
                    }
                    band[i][side] = true;
                    Some(e)
                } else {
                    nearest_edge(p, d, edges)
                };
                (found, face_on_ray(p, d, caps, intensity))
            })
        })
        .collect();
    let edge_caps = caps_at_the_edge(&looked, caps.len());
    let measured_hits: Vec<[Option<f64>; 2]> = (0..n)
        .map(|i| {
            std::array::from_fn(|side| {
                let (found, face) = looked[i][side];
                match at_barrier(found, face, face.is_some_and(|f| edge_caps[f.cap])) {
                    Some(at) => {
                        cut[i][side] = true;
                        cuts.push(Cut { station: i, left: side == 0, by: found.map_or(f64::NAN, |e| e - at), on_photo: face.is_some_and(|f| f.on_photo) });
                        Some(at)
                    }
                    None => found,
                }
            })
        })
        .collect();
    let hits: Vec<[Option<f64>; 2]> = measured_hits.iter().zip(&hand).map(|(m, h)| [h[0].or(m[0]), h[1].or(m[1])]).collect();
    let sources: Vec<[EdgeFrom; 2]> = (0..n)
        .map(|i| {
            std::array::from_fn(|side| match (hand[i][side], measured_hits[i][side]) {
                (Some(_), _) => EdgeFrom::Hand,
                (None, Some(_)) if cut[i][side] => EdgeFrom::Barrier,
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
    let photo_both: Vec<bool> = (0..n).map(|i| (0..2).all(|side| band[i][side] && !cut[i][side] && measured_hits[i][side].is_some())).collect();
    let floor = width_floors(&photo_both, typical);
    let mut limits = vec![Limits::NONE; n];
    let width: Vec<f64> = smooth_closed(&fill_gaps(&width_raw, typical), EDGE_SIGMA / DS)
        .into_iter()
        .zip(&floor)
        .zip(&mut limits)
        .map(|((w, &low), lim)| {
            let held = w.clamp(low, typical + WIDTH_ABOVE);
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
        floor,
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
        cuts,
    })
}

fn width_floors(photo_both: &[bool], typical: f64) -> Vec<f64> {
    let n = photo_both.len();
    let reach = (FLOOR_RUN / DS).round() as isize;
    let need = FLOOR_SHARE * (2 * reach + 1) as f64;
    let lowered: Vec<f64> = (0..n)
        .map(|i| {
            let seen = (-reach..=reach).filter(|&k| photo_both[(i as isize + k).rem_euclid(n as isize) as usize]).count();
            f64::from(u8::from(seen as f64 >= need))
        })
        .collect();
    smooth_closed(&lowered, FLOOR_EASE / DS).into_iter().map(|x| typical - WIDTH_BELOW - (WIDTH_BELOW_MEASURED - WIDTH_BELOW) * x.clamp(0.0, 1.0)).collect()
}

const HAND_EASE: f64 = 15.0;
const HAND_SIGMA: f64 = 2.0;
const HAND_MIN_WIDTH: f64 = 4.0;

fn hand_edges(pts: &[P], lefts: &[P], base: &(Vec<P>, Vec<P>), (measured, hand): (&[Sides], &[Sides]), (typical, floor): (f64, &[f64]), (shift, width, limits): (&mut [f64], &mut [f64], &mut [Limits])) -> Vec<f64> {
    let n = pts.len();
    if hand.iter().all(|h| h[0].is_none() && h[1].is_none()) {
        return Vec::new();
    }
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
    let half_max = 0.5 * (typical + WIDTH_ABOVE);
    let mut out = vec![0.0; n];
    for i in 0..n {
        let a = weight[i][0].max(weight[i][1]);
        if a == 0.0 {
            continue;
        }
        let half_min = 0.5 * floor[i];
        out[i] = a;
        if a >= 1.0 {
            limits[i] = limits[i].without(Limits::BAND_MAX).without(Limits::BAND_MIN).without(Limits::SHIFT);
        }
        let limited = [shift[i] + 0.5 * width[i], 0.5 * width[i] - shift[i]];
        let edge: [f64; 2] = std::array::from_fn(|side| {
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

const STRAIGHT_TOL: f64 = 0.3;
const STRAIGHT_RUN_TOL: f64 = 0.5;
const STRAIGHT_WINDOW: f64 = 50.0;
const STRAIGHT_MIN: f64 = 300.0;
const STRAIGHT_EASE: f64 = 40.0;
const STRAIGHT_SHARE: f64 = 0.3;
const STRAIGHT_CUT: f64 = 2.5;
const STRAIGHT_FLOOR: f64 = 0.15;
const MAD_TO_SIGMA: f64 = 1.4826;

fn chord_miss(p: &[P], a: usize, len: usize) -> f64 {
    let n = p.len();
    let (o, e) = (p[a % n], p[(a + len) % n]);
    let (tx, ty) = (e.0 - o.0, e.1 - o.1);
    let l = tx.hypot(ty).max(1e-12);
    (0..=len).map(|k| p[(a + k) % n]).map(|q| ((q.1 - o.1) * tx - (q.0 - o.0) * ty).abs() / l).fold(0.0, f64::max)
}

fn straight_runs(p: &[P]) -> Vec<(usize, usize)> {
    let n = p.len();
    let half = (STRAIGHT_WINDOW / DS).round() as usize;
    if n < 4 * half {
        return Vec::new();
    }
    let marked: Vec<bool> = (0..n).map(|i| chord_miss(p, i + n - half, 2 * half) <= STRAIGHT_TOL).collect();
    let Some(gap) = marked.iter().position(|&m| !m) else {
        return Vec::new();
    };
    let mut runs = Vec::new();
    let mut k = 0;
    while k < n {
        if !marked[(gap + k) % n] {
            k += 1;
            continue;
        }
        let mut len = 0;
        while k + len < n && marked[(gap + k + len) % n] {
            len += 1;
        }
        let (start, span) = ((gap + k + n - half) % n, len - 1 + 2 * half);
        if span as f64 * DS >= STRAIGHT_MIN && chord_miss(p, start, span) <= STRAIGHT_RUN_TOL {
            runs.push((start, span));
        }
        k += len;
    }
    runs
}

struct EdgeLine {
    at: f64,
    slope: f64,
    kept: usize,
    rms: f64,
}

fn robust_edge_line(samples: &[(f64, f64)]) -> Option<EdgeLine> {
    let mut v: Vec<f64> = samples.iter().map(|s| s.1).collect();
    v.sort_by(f64::total_cmp);
    let (mut at, mut slope) = (*v.get(v.len() / 2)?, 0.0);
    let mut kept: Vec<(f64, f64)> = Vec::new();
    for _ in 0..10 {
        let mut res: Vec<f64> = samples.iter().map(|(u, v)| (v - at - slope * u).abs()).collect();
        res.sort_by(f64::total_cmp);
        let limit = (STRAIGHT_CUT * MAD_TO_SIGMA * res[res.len() / 2]).max(STRAIGHT_FLOOR);
        let next: Vec<(f64, f64)> = samples.iter().copied().filter(|(u, v)| (v - at - slope * u).abs() <= limit).collect();
        if 2 * next.len() < samples.len() {
            return None;
        }
        let done = next == kept;
        kept = next;
        (at, slope) = least_squares(&kept);
        if done {
            break;
        }
    }
    let rms = (kept.iter().map(|(u, v)| (v - at - slope * u).powi(2)).sum::<f64>() / kept.len() as f64).sqrt();
    Some(EdgeLine { at, slope, kept: kept.len(), rms })
}

fn straighten(pts: &[P], base: &(Vec<P>, Vec<P>), measured: &[Sides], (typical, floor, start): (f64, &[f64], P), (shift, width, limits): (&mut [f64], &mut [f64], &mut [Limits])) -> Vec<String> {
    let n = pts.len();
    let first = (0..n).min_by(|&a, &b| dist(pts[a], start).total_cmp(&dist(pts[b], start))).unwrap_or(0);
    let lap_s = |i: usize| {
        let s = ((i + n - first) % n) as f64 * DS;
        if s > 0.5 * n as f64 * DS { s - n as f64 * DS } else { s }
    };
    let mut report = Vec::new();
    for (a, len) in straight_runs(pts) {
        let (o, e) = (pts[a], pts[(a + len) % n]);
        let l = dist(o, e);
        let t = ((e.0 - o.0) / l, (e.1 - o.1) / l);
        let frame = |q: P| ((q.0 - o.0) * t.0 + (q.1 - o.1) * t.1, (q.1 - o.1) * t.0 - (q.0 - o.0) * t.1);
        let sides: [Vec<(f64, f64)>; 2] = std::array::from_fn(|side| {
            let sign = if side == 0 { 1.0 } else { -1.0 };
            (0..=len)
                .map(|k| (a + k) % n)
                .filter_map(|i| measured[i][side].map(|d| frame((base.0[i].0 + sign * d * base.1[i].0, base.0[i].1 + sign * d * base.1[i].1))))
                .collect()
        });
        let enough = |s: &Vec<(f64, f64)>| s.len() as f64 >= STRAIGHT_SHARE * (len + 1) as f64;
        let named = format!("straight of {len} m from s {:.0} to {:.0} m", lap_s(a), lap_s((a + len) % n));
        let (Some(left), Some(right)) = (enough(&sides[0]).then(|| robust_edge_line(&sides[0])).flatten(), enough(&sides[1]).then(|| robust_edge_line(&sides[1])).flatten()) else {
            report.push(format!("{named}: too few edges found ({} left, {} right) to fit straight lines, edges kept as measured", sides[0].len(), sides[1].len()));
            continue;
        };
        let fitted: Vec<(f64, f64, Limits)> = (0..=len)
            .map(|k| {
                let i = (a + k) % n;
                let (u, v) = frame(pts[i]);
                let (l_edge, r_edge) = (left.at + left.slope * u, right.at + right.slope * u);
                let mut held = Limits::STRAIGHT;
                let line_shift = 0.5 * (l_edge + r_edge) - v;
                let fit_shift = line_shift.clamp(-SHIFT_LIMIT, SHIFT_LIMIT);
                if fit_shift != line_shift {
                    held.add(Limits::SHIFT);
                }
                let line_width = l_edge - r_edge;
                let fit_width = line_width.clamp(floor[i], typical + WIDTH_ABOVE);
                if fit_width != line_width {
                    held.add(if fit_width > line_width { Limits::BAND_MIN } else { Limits::BAND_MAX });
                }
                (fit_shift, fit_width, held)
            })
            .collect();
        let step_at = |k: usize| (shift[(a + k) % n] - fitted[k].0, width[(a + k) % n] - fitted[k].1);
        let (step_in, step_out) = (step_at(0), step_at(len));
        let (mut moved, mut widths) = (0.0f64, (f64::MAX, f64::MIN));
        for (k, &(fit_shift, fit_width, fit_held)) in fitted.iter().enumerate() {
            let i = (a + k) % n;
            let x = (k.min(len - k) as f64 * DS / STRAIGHT_EASE).min(1.0);
            let w = x * x * (3.0 - 2.0 * x);
            if w <= 0.0 {
                continue;
            }
            let mut held = if w >= 1.0 { limits[i].without(Limits::BAND_MAX).without(Limits::BAND_MIN).without(Limits::SHIFT) } else { limits[i] };
            held.add(fit_held);
            let step = if 2 * k < len { step_in } else { step_out };
            let next = (fit_shift + (1.0 - w) * step.0, fit_width + (1.0 - w) * step.1);
            moved = moved.max((next.0 - shift[i]).abs());
            widths = (widths.0.min(next.1), widths.1.max(next.1));
            (shift[i], width[i], limits[i]) = (next.0, next.1, held);
        }
        report.push(format!(
            "{named}: edges fitted with straight lines ({} of {} left hits kept, rms {:.2} m; {} of {} right, rms {:.2} m), eased in over {STRAIGHT_EASE:.0} m at its ends; centre moved up to {moved:.2} m, width {:.1} .. {:.1} m",
            left.kept,
            sides[0].len(),
            left.rms,
            right.kept,
            sides[1].len(),
            right.rms,
            widths.0,
            widths.1
        ));
    }
    report
}

const PROFILE_STEP: f64 = 0.25;
const PROFILE_SAMPLES: usize = 73;
const LEVEL_SAMPLES: usize = 9;
const CEILING_REACH: usize = 40;
const CEILING_ABOVE: f64 = 6.0;

fn profile(p: P, dir: P, rasters: &[Raster], samples: usize) -> Option<Vec<f64>> {
    (0..samples).map(|k| rasters.iter().find_map(|r| r.sample(p.0 + dir.0 * k as f64 * PROFILE_STEP, p.1 + dir.1 * k as f64 * PROFILE_STEP))).collect()
}

fn median(v: &[f64]) -> f64 {
    let mut v = v.to_vec();
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

impl EdgeSource<'_> {
    fn with_ceiling(&self, ceiling: Option<f64>) -> Self {
        let asphalt_max = ceiling.unwrap_or(self.tuning.asphalt_max);
        Self { tuning: EdgeTuning { asphalt_max, ..self.tuning }, ..*self }
    }
}

fn asphalt_ceilings(base: &[P], lefts: &[P], source: &EdgeSource) -> Vec<f64> {
    if source.is_empty() {
        return Vec::new();
    }
    let n = base.len();
    let levels: Vec<Option<f64>> = (0..n)
        .map(|i| {
            let l = lefts[i];
            let sides: Vec<f64> = [l, (-l.0, -l.1)].iter().filter_map(|&d| profile(base[i], d, source.rasters, LEVEL_SAMPLES)).map(|p| median(&p)).collect();
            (!sides.is_empty()).then(|| sides.iter().copied().fold(f64::INFINITY, f64::min))
        })
        .collect();
    (0..n)
        .map(|i| {
            let near: Vec<f64> = (0..=2 * CEILING_REACH).filter_map(|k| levels[(i as isize + k as isize - CEILING_REACH as isize).rem_euclid(n as isize) as usize]).collect();
            if near.is_empty() { source.tuning.asphalt_max } else { source.tuning.asphalt_max.max(median(&near) + CEILING_ABOVE) }
        })
        .collect()
}

fn ceiling_report(ceilings: &[f64], source: &EdgeSource) -> Option<String> {
    let raised: Vec<f64> = ceilings.iter().copied().filter(|&c| c > source.tuning.asphalt_max).collect();
    let top = raised.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    (!raised.is_empty()).then(|| {
        format!(
            "the asphalt reads brighter in {} than its usual {:.0} at {:.0} % of the lap: taken as asphalt there up to {CEILING_ABOVE:.0} above the lap's own level within {CEILING_REACH} m (up to {top:.0})",
            source.what,
            source.tuning.asphalt_max,
            100.0 * raised.len() as f64 / ceilings.len() as f64
        )
    })
}

pub(crate) fn intensity_edge(p: P, dir: P, source: &EdgeSource) -> Option<f64> {
    let (rasters, t) = (source.rasters, source.tuning);
    if rasters.is_empty() {
        return None;
    }
    const STEP: f64 = PROFILE_STEP;
    let prof = profile(p, dir, rasters, PROFILE_SAMPLES)?;
    let level = median(&prof[..LEVEL_SAMPLES]);
    if level > t.asphalt_max {
        return None;
    }
    let bright = (t.brighter_factor * level).max(level + t.brighter_by);
    let step = (6..prof.len() - 16).find(|&k| prof[k..k + 5].iter().all(|&v| v > bright))?;
    let beyond = median(&prof[step + 6..step + 16]);
    let (start, top) = if beyond > bright { (step, beyond) } else { bright_mark(&prof, bright, STEP)? };
    let half = 0.5 * (level + top);
    let mut j = start;
    while j > 1 && prof[j - 1] > half {
        j -= 1;
    }
    let (a, b) = (prof[j - 1], prof[j]);
    let f = if b > a { ((half - a) / (b - a)).clamp(0.0, 1.0) } else { 0.0 };
    let edge = (j as f64 - 1.0 + f) * STEP;
    (INTENSITY_MIN..=INTENSITY_MAX).contains(&edge).then_some(edge)
}

const MARK_MIN_SAMPLES: usize = 2;
const MARK_NEAREST: f64 = 3.0;

fn bright_mark(prof: &[f64], bright: f64, step: f64) -> Option<(usize, f64)> {
    let start = (6..prof.len()).find(|&k| prof[k..].iter().take(MARK_MIN_SAMPLES).filter(|&&v| v > bright).count() == MARK_MIN_SAMPLES)?;
    let mut mark: Vec<f64> = prof[start..].iter().copied().take_while(|&v| v > bright).collect();
    mark.sort_by(f64::total_cmp);
    (start as f64 * step >= MARK_NEAREST).then_some((start, mark[mark.len() / 2]))
}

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

pub fn surface_at(profile: &[f64; PROFILE], bank_deg: f64, half: f64, f: f64) -> f64 {
    let x = (f.clamp(-1.0, 1.0) + 1.0) * 0.5 * (PROFILE - 1) as f64;
    let k = (x.floor() as usize).min(PROFILE - 2);
    let h = profile[k] + (profile[k + 1] - profile[k]) * (x - k as f64);
    f * half * bank_deg.to_radians().tan() + h
}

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

const BANKED: f64 = 8.0;
const BANKED_CORE: f64 = 0.85;

pub fn banked_corners(track: &apex_track::Track, dtm: &Raster, origin: (f64, f64), names: &[(String, Vec<P>)], measured: &[[f64; 5]]) -> Vec<String> {
    let st = track.stations();
    let n = st.len();
    let banked: Vec<bool> = st.iter().map(|s| s.bank.to_degrees().abs() > BANKED).collect();
    let Some(start) = (0..n).find(|&i| !banked[i]) else { return Vec::new() };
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
        let mut rows: Vec<[[f64; 4]; 3]> = Vec::new();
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

fn interp_closed(v: &[f64], u: f64) -> f64 {
    let n = v.len();
    let u = u.rem_euclid(n as f64);
    let i = u.floor() as usize % n;
    let f = u - u.floor();
    v[i] * (1.0 - f) + v[(i + 1) % n] * f
}

const BEND_SHARE: f64 = 0.85;
const BEND_ROOM: f64 = 1.5;
const BEND_REACH: isize = 30;
const BEND_EASE: f64 = 5.0;
const FOLD_TRIES: usize = 4;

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
    let tightest = radius.iter().copied().fold(f64::INFINITY, f64::min);
    let hand = (0..m).filter(|&j| over[j] && by_hand[j]).count();
    if hand == count && fans_round_the_inside(centre, &width) {
        let line = format!(
            "width kept at {count} stations where the centre bends as tight as {tightest:.1} m: hand edges set it, and the inside fans round the bend where straight cross-sections would fold"
        );
        return (width, Some(line), vec![Limits::NONE; m]);
    }
    let capped: Vec<f64> = (0..m).map(|j| width[j].min(cap[j])).collect();
    let eased = smooth_closed(&capped, BEND_EASE / DS);
    let near = |j: usize| (-BEND_REACH..=BEND_REACH).any(|k| over[(j as isize + k).rem_euclid(m as isize) as usize]);
    let out: Vec<f64> = (0..m).map(|j| if near(j) { capped[j].min(eased[j]) } else { width[j] }).collect();
    let held: Vec<Limits> = (0..m).map(|j| if out[j] >= width[j] { Limits::NONE } else if by_hand[j] { Limits::FOLD } else { Limits::BEND }).collect();
    let least = (0..m).filter(|&j| over[j]).map(|j| out[j]).fold(f64::INFINITY, f64::min);
    let line = if hand == 0 {
        format!("width capped at {count} stations (to {least:.1} m at the least) where the centre bends as tight as {tightest:.1} m: the inside would fold (a hairpin whose outer edge was not found)")
    } else {
        format!(
            "width capped at {count} stations (to {least:.1} m at the least) where the centre bends as tight as {tightest:.1} m: the inside would fold ({hand} of them where hand edges set the width)"
        )
    };
    (out, Some(line), held)
}

const FAN_VERGE: f64 = 5.0;

fn fans_round_the_inside(centre: &[P], width: &[f64]) -> bool {
    let plan = |p: &P| [p.0, p.1];
    let centres: Vec<_> = centre.iter().map(plan).collect();
    let lefts: Vec<_> = left_normals(centre).iter().map(plan).collect();
    let reach: Vec<f64> = width.iter().map(|w| 0.5 * w + BEND_ROOM).collect();
    let window = (4.0 * (reach.iter().fold(0.0f64, |a, &b| a.max(b)) + FAN_VERGE) / DS).ceil() as usize;
    [-1.0, 1.0].into_iter().all(|sign| apex_track::bends::fan_inside(&centres, &lefts, &reach, sign, window).is_ok())
}


fn least_squares(kept: &[(f64, f64)]) -> (f64, f64) {
    let n = kept.len() as f64;
    let (md, mz) = (kept.iter().map(|s| s.0).sum::<f64>() / n, kept.iter().map(|s| s.1).sum::<f64>() / n);
    let var = kept.iter().map(|s| (s.0 - md).powi(2)).sum::<f64>();
    let g = if var > 1e-9 { kept.iter().map(|s| (s.0 - md) * (s.1 - mz)).sum::<f64>() / var } else { 0.0 };
    (mz - g * md, g)
}

fn robust_line(samples: &[(f64, f64)]) -> Option<(f64, f64, f64)> {
    let fit = least_squares;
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

    #[test]
    fn keeps_a_hand_width_whose_inside_fans_round_a_hairpin() {
        let r = 9.0;
        let half_turn = 70f64.to_radians();
        let t = r * half_turn.tan();
        let (u_in, u_out) = ((-(20f64.to_radians()).sin(), (20f64.to_radians()).cos()), (-(20f64.to_radians()).sin(), -(20f64.to_radians()).cos()));
        let mut pts: Vec<P> = (0..=150).rev().map(|k| (-u_in.0 * (t + f64::from(k)), -u_in.1 * (t + f64::from(k)))).collect();
        let start = (-u_in.0 * t, -u_in.1 * t);
        let centre = (start.0 - u_in.1 * r, start.1 + u_in.0 * r);
        let a0 = (start.1 - centre.1).atan2(start.0 - centre.0);
        pts.extend((1..32).map(|k| a0 + 2.0 * half_turn * f64::from(k) / 32.0).map(|a| (centre.0 + r * a.cos(), centre.1 + r * a.sin())));
        pts.extend((0..=150).map(|k| (u_out.0 * (t + f64::from(k)), u_out.1 * (t + f64::from(k)))));
        let centre = resample(&pts, DS);
        let m = centre.len();
        let (kept, line, held) = fit_tight_bends(&centre, vec![20.0; m], &vec![true; m]);
        let line = line.expect("the hairpin is reported");
        assert!(line.starts_with("width kept at"), "{line}");
        assert!(kept.iter().all(|&w| w == 20.0) && held.iter().all(|&h| h == Limits::NONE));
        let (capped, line, _) = fit_tight_bends(&centre, vec![20.0; m], &vec![false; m]);
        assert!(line.is_some_and(|l| l.starts_with("width capped")) && capped.iter().any(|&w| w < 20.0));
    }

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
        assert_eq!(despike_closed(&base, 40, 0.5, 5), (base.clone(), 0));
    }

    #[test]
    fn fine_despike_takes_out_a_tunnel_dip_and_keeps_a_crest() {
        let half = FINE_DESPIKE_HALF.round() as usize;
        let pad = FINE_DESPIKE_PAD.round() as usize;
        let n = 1000;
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

    fn raster(f: impl Fn(f64, f64) -> f64) -> Raster {
        let (cols, rows) = (400, 400);
        let data = (0..rows).flat_map(|r| (0..cols).map(move |c| (c, r))).map(|(c, r)| f(c as f64 + 0.5, 400.0 - r as f64 - 0.5) as f32).collect();
        Raster { cols, rows, origin: (0.0, 400.0), pixel: (1.0, 1.0), data, nodata: None, epsg: Some(27700) }
    }

    fn circle(r: f64, k: usize) -> Vec<P> {
        (0..k).map(|i| TAU * i as f64 / k as f64).map(|a| (200.0 + r * a.cos(), 200.0 + r * a.sin())).collect()
    }

    fn ring_edges(r: f64) -> Vec<(P, P)> {
        let c = circle(r, 360);
        (0..c.len()).map(|i| (c[i], c[(i + 1) % c.len()])).collect()
    }

    #[test]
    fn centre_width_height_and_bank_from_synthetic_data() {
        let dtm = raster(|x, _| 100.0 + 0.05 * x);
        let edges: Vec<(P, P)> = ring_edges(93.0).into_iter().chain(ring_edges(105.0)).collect();
        let settings = Settings { start: (301.0, 200.0), margin: 40.0, cell: 2.0, width: None, despike: false, forced_edges: Vec::new(), elevation: Vec::new(), barrier_caps: Vec::new() };
        let b = build(&circle(101.0, 64), &edges, &EdgeSource::NONE, &dtm, &settings).unwrap();
        assert!((b.width - 12.0).abs() < 0.1, "width {}", b.width);
        assert!((b.origin.0 - 299.0).abs() < 0.5 && (b.origin.1 - 200.0).abs() < 0.5, "{:?}", b.origin);
        let west = b.heightmap.origin.0 + b.origin.0;
        assert!((b.origin.2 - (100.0 + 0.05 * west)).abs() < 1e-6, "{:?} west {west}", b.origin);
        assert!(b.heightmap.z.iter().all(|&v| v >= 0));
        for k in &b.knots {
            let (x, y) = (k[0] + b.origin.0 - 200.0, k[1] + b.origin.1 - 200.0);
            let r = x.hypot(y);
            assert!((r - 99.0).abs() < 0.3, "knot at radius {r}");
            assert!((k[4] - 12.0).abs() < 0.2, "width {}", k[4]);
            assert!((k[2] + b.origin.2 - (100.0 + 0.05 * (x + 200.0))).abs() < 0.05, "z {} at x {x}", k[2]);
            let expected = (-0.05 * x / r).atan().to_degrees();
            assert!((k[3] - expected).abs() < 0.3, "bank {} vs {expected} at ({x:.0}, {y:.0})", k[3]);
        }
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
        assert_eq!(b.profile.len(), b.knots.len());
        assert!(b.profile.iter().flatten().all(|h| h.abs() < 0.01), "{:?}", b.profile.iter().flatten().fold(0.0f64, |a, h| a.max(h.abs())));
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

    #[test]
    fn banked_width_is_written_along_the_bank() {
        let bank = 17.0f64.to_radians();
        let dtm = raster(|x, y| 100.0 + bank.tan() * ((x - 200.0).hypot(y - 200.0) - 99.0));
        let edges: Vec<(P, P)> = ring_edges(93.0).into_iter().chain(ring_edges(105.0)).collect();
        let settings = Settings { start: (301.0, 200.0), margin: 40.0, cell: 2.0, width: None, despike: false, forced_edges: Vec::new(), elevation: Vec::new(), barrier_caps: Vec::new() };
        let b = build(&circle(101.0, 64), &edges, &EdgeSource::NONE, &dtm, &settings).unwrap();
        for k in &b.knots {
            assert!((k[3].abs() - 17.0).abs() < 0.3, "bank {}", k[3]);
            assert!((k[4] - 12.0 / bank.cos()).abs() < 0.1, "width along the bank {}", k[4]);
            assert!((k[4] * k[3].to_radians().cos() - 12.0).abs() < 0.05, "width from above {}", k[4] * k[3].to_radians().cos());
        }
        assert!(b.stations.iter().all(|s| (s[4] - 12.0).abs() < 0.1));
    }

    #[test]
    fn elevation_edits_reach_the_knots_and_the_ground() {
        let dtm = raster(|_, _| 100.0);
        let edges: Vec<(P, P)> = ring_edges(93.0).into_iter().chain(ring_edges(105.0)).collect();
        let edit = |id: &str, what, points: Vec<[f64; 3]>| elevation::Edit { id: id.into(), what, mode: elevation::Mode::Set, points, blend: 30.0, verge: 15.0 };
        let elevation = vec![
            edit("z1", elevation::What::Height, vec![[200.0, 299.0, 103.0], [101.0, 200.0, 102.0]]),
            edit("z2", elevation::What::Bank, vec![[200.0, 101.0, 6.0]]),
        ];
        let settings = Settings { start: (301.0, 200.0), margin: 40.0, cell: 2.0, width: None, despike: false, forced_edges: Vec::new(), elevation, barrier_caps: Vec::new() };
        let b = build(&circle(101.0, 64), &edges, &EdgeSource::NONE, &dtm, &settings).unwrap();
        assert!(b.elevation.iter().all(|a| a.result.is_ok()), "{:?}", b.elevation);
        let near = |g: (f64, f64)| b.knots.iter().min_by(|p, q| (p[0] + b.origin.0 - g.0).hypot(p[1] + b.origin.1 - g.1).total_cmp(&(q[0] + b.origin.0 - g.0).hypot(q[1] + b.origin.1 - g.1))).unwrap();
        let low = 100.0 - 6f64.to_radians().tan() * (0.5 * b.stations[0][4] + elevation::FULL_BEYOND);
        assert!((b.origin.2 - low).abs() < 0.02, "datum {} against {low}", b.origin.2);
        assert!((near((200.0, 299.0))[2] + b.origin.2 - 103.0).abs() < 0.02, "{:?}", near((200.0, 299.0)));
        assert!((near((101.0, 200.0))[2] + b.origin.2 - 102.0).abs() < 0.02, "{:?}", near((101.0, 200.0)));
        assert!((near((200.0, 101.0))[3] - 6.0).abs() < 0.02 && (near((200.0, 101.0))[2] + b.origin.2 - 100.0).abs() < 1e-9, "{:?}", near((200.0, 101.0)));
        assert!((near((299.0, 200.0))[2] + b.origin.2 - 100.0).abs() < 1e-9 && near((299.0, 200.0))[3].abs() < 0.01);
        let lift = |e: f64, n: f64| b.lift.at(e, n).unwrap_or(0.0);
        assert!((lift(200.0, 299.0) - 3.0).abs() < 0.02, "{}", lift(200.0, 299.0));
        let edge = 99.0 + 0.5 * b.stations[0][4] + elevation::FULL_BEYOND;
        assert!((lift(200.0, 200.0 + edge - 0.1) - 3.0).abs() < 0.05);
        let mid = lift(200.0, 200.0 + edge + 7.5);
        assert!(mid > 1.0 && mid < 2.0, "{mid}");
        assert_eq!(lift(200.0, 200.0 + edge + 15.5), 0.0);
        assert_eq!(lift(200.0, 200.0), 0.0);
        let tilt = 6f64.to_radians().tan() * (0.5 * b.stations[0][4]);
        assert!((lift(200.0, 101.0 + 0.5 * b.stations[0][4]) - tilt).abs() < 0.03 && (lift(200.0, 101.0 - 0.5 * b.stations[0][4]) + tilt).abs() < 0.03);
        let h = &b.heightmap;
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
        let p = &b.provenance;
        let j = (0..b.stations.len()).min_by(|&a, &c| (b.stations[a][0] - 200.0).hypot(b.stations[a][1] - 299.0).total_cmp(&(b.stations[c][0] - 200.0).hypot(b.stations[c][1] - 299.0))).unwrap();
        assert!(p.elevation[j] == ["z1"] && (p.z_measured[j] - 100.0).abs() < 1e-6 && (b.stations[j][2] - 103.0).abs() < 0.01);
        assert!(p.elevation[0].is_empty());
        let csv = crate::provenance::csv(&b);
        assert!(csv.lines().nth(j + 1).unwrap().ends_with(",z1"));
    }

    #[test]
    fn the_profile_fits_a_cross_section() {
        let truth = [0.3, 0.0, -0.1, 0.05, 0.2];
        let samples: Vec<(f64, f64)> = (-18..=18).map(|k| 0.05 * f64::from(k)).map(|f| (f, surface_at(&truth, 0.0, 6.0, f))).collect();
        let fit = fit_profile(&samples).unwrap();
        assert!(fit.iter().zip(truth).all(|(a, b)| (a - b).abs() < 1e-9), "{fit:?}");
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

    fn with_hand(hand: [Option<f64>; 2], right_measured: impl Fn(usize) -> Option<f64>) -> (Vec<f64>, Vec<f64>, Vec<Limits>, Vec<f64>) {
        let n = 400;
        let pts: Vec<P> = (0..n).map(|i| (i as f64, 0.0)).collect();
        let lefts = vec![(0.0, 1.0); n];
        let base = (pts.clone(), lefts.clone());
        let measured: Vec<[Option<f64>; 2]> = (0..n).map(|i| [Some(5.0), right_measured(i)]).collect();
        let drawn: Vec<[Option<f64>; 2]> = (0..n).map(|i| if (150..250).contains(&i) { hand } else { [None, None] }).collect();
        let (mut shift, mut width, mut limits) = (vec![0.0; n], vec![10.0; n], vec![Limits::NONE; n]);
        let weight = hand_edges(&pts, &lefts, &base, (&measured, &drawn), (10.0, &vec![10.0 - WIDTH_BELOW; n]), (&mut shift, &mut width, &mut limits));
        (shift, width, limits, weight)
    }

    #[test]
    fn a_hand_edge_escapes_the_band_and_leaves_the_other_side() {
        let (shift, width, limits, weight) = with_hand([Some(9.0), None], |_| Some(5.0));
        let edges = |i: usize| (shift[i] + 0.5 * width[i], 0.5 * width[i] - shift[i]);
        let (l, r) = edges(200);
        assert!((l - 9.0).abs() < 1e-9 && (r - 5.0).abs() < 1e-9, "{l} {r}");
        assert!((width[200] - 14.0).abs() < 1e-9 && limits[200] == Limits::NONE && weight[200] == 1.0);
        assert!((150 - HAND_EASE as usize..250 + HAND_EASE as usize).all(|i| (edges(i).1 - 5.0).abs() < 1e-9));
        assert!(edges(140).0 > 5.0 && edges(140).0 < 9.0);
        for i in (0..150 - HAND_EASE as usize).chain(250 + HAND_EASE as usize..400) {
            assert!(shift[i] == 0.0 && width[i] == 10.0 && weight[i] == 0.0, "station {i}");
        }
        let (shift, width, _, _) = with_hand([Some(3.0), None], |_| Some(5.0));
        assert!((width[200] - 8.0).abs() < 1e-9 && (0.5 * width[200] - shift[200] - 5.0).abs() < 1e-9);
        let (_, width, limits, _) = with_hand([Some(1.5), Some(1.5)], |_| Some(5.0));
        assert!(width[200] == HAND_MIN_WIDTH && limits[200].has(Limits::HAND_MIN));
        let (shift, width, limits, weight) = with_hand([None, None], |_| Some(5.0));
        assert!(weight.is_empty() && shift.iter().all(|&s| s == 0.0) && width.iter().all(|&w| w == 10.0) && limits.iter().all(|&l| l == Limits::NONE));
    }

    #[test]
    fn the_other_side_keeps_half_the_band() {
        let (shift, width, limits, _) = with_hand([Some(7.0), None], |i| if (190..210).contains(&i) { Some(3.0) } else { Some(5.0) });
        let right = 0.5 * width[200] - shift[200];
        assert!((right - 0.5 * (10.0 - WIDTH_BELOW)).abs() < 1e-9, "{right}");
        assert!(limits[200].has(Limits::BAND_MIN) && limits[200].names() == "band_min");
        assert!((0.5 * width[160] - shift[160] - 5.0).abs() < 0.05);
    }

    #[test]
    fn the_width_floor_drops_only_along_a_run_measured_on_both_sides() {
        let n = 600;
        let both: Vec<bool> = (0..n).map(|i| (200..400).contains(&i) && i != 300 && i != 320).collect();
        let floor = width_floors(&both, 11.0);
        let (high, low) = (11.0 - WIDTH_BELOW, 11.0 - WIDTH_BELOW_MEASURED);
        assert!((floor[300] - low).abs() < 1e-6 && (floor[250] - low).abs() < 1e-6, "{} {}", floor[300], floor[250]);
        assert!((floor[100] - high).abs() < 1e-9 && (floor[500] - high).abs() < 1e-9);
        assert!(floor[200] > low + 0.5 && floor[200] < high, "{}", floor[200]);
        assert!(floor.windows(2).all(|w| (w[1] - w[0]).abs() < 0.2));
        let sparse: Vec<bool> = (0..n).map(|i| i % 4 != 0).collect();
        assert!(width_floors(&sparse, 11.0).iter().all(|&f| (f - high).abs() < 1e-9));
    }

    fn stadium_outline(straight: f64, r: f64) -> Vec<P> {
        let bend = |cx: f64, from: f64| (0..64).map(move |k| from + std::f64::consts::PI * f64::from(k) / 64.0).map(move |a| (cx + r * a.cos(), r + r * a.sin()));
        let mut p: Vec<P> = (0..straight as usize).map(|k| (k as f64, 0.0)).collect();
        p.extend(bend(straight, -std::f64::consts::FRAC_PI_2));
        p.extend((0..straight as usize).map(|k| (straight - k as f64, 2.0 * r)));
        p.extend(bend(0.0, std::f64::consts::FRAC_PI_2));
        resample(&p, DS)
    }

    #[test]
    fn long_straights_are_found_and_bends_are_not() {
        let runs = straight_runs(&stadium_outline(500.0, 50.0));
        assert_eq!(runs.len(), 2, "{runs:?}");
        assert!(runs.iter().all(|&(_, len)| (490..=520).contains(&len)), "{runs:?}");
        assert!(straight_runs(&stadium_outline(250.0, 50.0)).is_empty());
        assert!(straight_runs(&circle(1500.0, 9425)).is_empty());
    }

    #[test]
    fn a_straight_gets_straight_edges_through_noisy_hits() {
        let pts = stadium_outline(500.0, 50.0);
        let n = pts.len();
        let lefts = left_normals(&pts);
        let on_straight = |i: usize| pts[i].1.abs() < 1e-6 && (60.0..440.0).contains(&pts[i].0);
        let measured: Vec<Sides> = (0..n)
            .map(|i| match i % 7 {
                0 if on_straight(i) => [Some(3.0), Some(5.0)],
                3 if on_straight(i) => [Some(6.0), Some(2.0)],
                5 => [None, None],
                _ => [Some(6.0), Some(5.0)],
            })
            .collect();
        let wave: Vec<f64> = (0..n).map(|i| if pts[i].1.abs() < 1e-6 { 0.8 * (pts[i].0 / 15.0).sin() } else { 0.5 }).collect();
        let (mut shift, mut width, mut limits) = (wave.clone(), vec![10.0; n], vec![Limits::NONE; n]);
        let report = straighten(&pts, &(pts.clone(), lefts), &measured, (10.0, &vec![10.0 - WIDTH_BELOW; n], (250.0, 0.0)), (&mut shift, &mut width, &mut limits));
        assert_eq!(report.len(), 2, "{report:?}");
        assert!(report[0].contains("edges fitted with straight lines"), "{report:?}");
        for i in (0..n).filter(|&i| on_straight(i)) {
            assert!((shift[i] - 0.5).abs() < 0.01 && (width[i] - 11.0).abs() < 0.01, "station {i}: shift {} width {}", shift[i], width[i]);
            assert!(limits[i].has(Limits::STRAIGHT));
        }
        for i in (0..n).filter(|&i| pts[i].1 > 1.0 && pts[i].1 < 99.0) {
            assert!(shift[i] == wave[i] && width[i] == 10.0 && limits[i] == Limits::NONE, "bend station {i} changed");
        }
    }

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

    #[test]
    fn a_folding_hand_edge_keeps_its_line_and_the_inside_gives_way() {
        let dtm = raster(|_, _| 100.0);
        let stadium = |off: f64| -> Vec<P> {
            let mut p: Vec<P> = (0..200).map(|k| (100.0 + f64::from(k), 182.0 - off)).collect();
            p.extend((0..64).map(|k| -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * f64::from(k) / 64.0).map(|a| (300.0 + (8.0 + off) * a.cos(), 190.0 + (8.0 + off) * a.sin())));
            p.extend((0..200).map(|k| (300.0 - f64::from(k), 198.0 + off)));
            p.extend((0..64).map(|k| std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * f64::from(k) / 64.0).map(|a| (100.0 + (8.0 + off) * a.cos(), 190.0 + (8.0 + off) * a.sin())));
            p
        };
        let ring = |p: Vec<P>| -> Vec<(P, P)> { (0..p.len()).map(|i| (p[i], p[(i + 1) % p.len()])).collect() };
        let edges: Vec<(P, P)> = ring(stadium(-6.0)).into_iter().chain(ring(stadium(6.0))).collect();
        let outline = stadium(0.0);
        let mut line: Vec<P> = (0..6).map(|k| (275.0 + 5.0 * f64::from(k), 174.0)).collect();
        line.extend((1..32).map(|k| -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * f64::from(k) / 32.0).map(|a| (300.0 + 16.0 * a.cos(), 190.0 + 16.0 * a.sin())));
        line.extend((0..6).map(|k| (300.0 - 5.0 * f64::from(k), 206.0)));
        let plain = Settings { start: (200.0, 180.0), margin: 40.0, cell: 2.0, width: None, despike: false, forced_edges: Vec::new(), elevation: Vec::new(), barrier_caps: Vec::new() };
        let drawn = Settings { forced_edges: vec![ForcedEdge { left: false, points: line }], ..plain.clone() };
        let a = build(&outline, &edges, &EdgeSource::NONE, &dtm, &plain).unwrap();
        let b = build(&outline, &edges, &EdgeSource::NONE, &dtm, &drawn).unwrap();
        assert!(b.forced_edges_set[0] > 50, "{:?}", b.forced_edges_set);
        let near = |st: &[[f64; 5]], q: P| (0..st.len()).min_by(|&i, &j| dist((st[i][0], st[i][1]), q).total_cmp(&dist((st[j][0], st[j][1]), q))).unwrap();
        let apex = near(&b.stations, (309.0, 190.0));
        let st = b.stations[apex];
        let r = dist((st[0], st[1]), (300.0, 190.0));
        let outer = r + 0.5 * st[4];
        let inner = r - 0.5 * st[4];
        assert!((outer - 16.0).abs() < 1.0, "outer edge at radius {outer:.2} (centre {r:.2}, width {:.2})", st[4]);
        assert!(inner > 2.5 && st[4] < 14.0, "inner edge at radius {inner:.2}, width {:.2}", st[4]);
        assert!(b.provenance.limit[apex].has(Limits::FOLD), "{:?}", b.provenance.limit[apex]);
        assert!(b.report.iter().any(|l| l.starts_with("the inside gave way at")), "{:?}", b.report);
        let plain_apex = near(&a.stations, (308.0, 190.0));
        assert!(a.stations[plain_apex][4] <= 12.05 && !a.provenance.limit[plain_apex].has(Limits::FOLD));
        let (wa, wb) = (near(&a.stations, (92.0, 190.0)), near(&b.stations, (92.0, 190.0)));
        assert!((a.stations[wa][4] - b.stations[wb][4]).abs() < 0.02, "{} vs {}", a.stations[wa][4], b.stations[wb][4]);
        assert!(dist((a.stations[wa][0], a.stations[wa][1]), (b.stations[wb][0], b.stations[wb][1])) < 0.6);
    }

    fn strip(f: impl Fn(f64) -> f64) -> Raster {
        let (cols, rows, px) = (440, 40, 0.05);
        let data = (0..rows).flat_map(|r| (0..cols).map(move |c| (c, r))).map(|(c, _)| f((c as f64 + 0.5) * px - 1.0) as f32).collect();
        Raster { cols, rows, origin: (-1.0, 1.0), pixel: (px, px), data, nodata: None, epsg: Some(28992) }
    }

    fn photo(r: &Raster) -> EdgeSource<'_> {
        EdgeSource { rasters: std::slice::from_ref(r), tuning: crate::photo::TUNING, what: "the aerial photo" }
    }

    #[test]
    fn a_narrow_wall_is_found_as_the_edge_where_the_search_runs_past_it() {
        let wall = strip(|x| match x {
            x if x < 6.0 => 2.0,
            x if x < 6.6 => 60.0,
            x if x < 7.0 => 1.0,
            _ => 30.0,
        });
        let (p, dir) = ((0.0, 0.0), (1.0, 0.0));
        let found = intensity_edge(p, dir, &photo(&wall)).unwrap();
        assert!(found > 6.6, "the search skips the wall to the grass: {found:.2}");
        let face = barrier_face(p, dir, 6.4, &photo(&wall)).unwrap();
        assert!((face - 6.0).abs() < 0.1, "the wall's inner face: {face:.2}");
        let line = vec![(6.4, -5.0), (6.4, 5.0)];
        assert_eq!(face_on_ray(p, dir, std::slice::from_ref(&line), &photo(&wall)), Some(Face { at: face, on_photo: true, cap: 0 }));
        let grass_first = strip(|x| if x < 3.5 { 2.0 } else if (6.0..6.6).contains(&x) { 60.0 } else { 30.0 });
        assert_eq!(barrier_face(p, dir, 6.4, &photo(&grass_first)), None, "grass before the wall: no asphalt up to its face");
        assert_eq!(face_on_ray(p, dir, std::slice::from_ref(&line), &photo(&grass_first)), Some(Face { at: 6.0, on_photo: false, cap: 0 }));
    }

    #[test]
    fn pale_asphalt_is_measured_against_the_laps_own_level() {
        let pale = strip(|x| match x {
            x if x < 6.0 => 20.0,
            x if x < 7.5 => 50.0,
            _ => 30.0,
        });
        let (p, dir) = ((0.0, 0.0), (1.0, 0.0));
        assert_eq!(intensity_edge(p, dir, &photo(&pale)), None, "brighter than the photo's usual asphalt");
        let base: Vec<P> = (0..9).map(|k| (0.0, 0.1 * k as f64 - 0.4)).collect();
        let lefts = vec![(1.0, 0.0); base.len()];
        let ceilings = asphalt_ceilings(&base, &lefts, &photo(&pale));
        assert!(ceilings.iter().all(|&c| (c - 26.0).abs() < 1e-6), "{ceilings:?}");
        let found = intensity_edge(p, dir, &photo(&pale).with_ceiling(Some(ceilings[0]))).unwrap();
        assert!((found - 6.0).abs() < 0.2, "the paint's inner side: {found:.2}");
        assert!(ceiling_report(&ceilings, &photo(&pale)).is_some_and(|r| r.contains("at 100 % of the lap")));
        let dark = strip(|x| if x < 6.0 { 2.0 } else { 50.0 });
        let usual = asphalt_ceilings(&base, &lefts, &photo(&dark));
        assert!(usual.iter().all(|&c| c == crate::photo::TUNING.asphalt_max), "{usual:?}");
        assert_eq!(ceiling_report(&usual, &photo(&dark)), None);
    }

    #[test]
    fn a_kerb_before_dark_ground_is_measured_against_itself() {
        let kerb = strip(|x| match x {
            x if x < 8.0 => 1.0,
            x if x < 9.5 => 50.0,
            _ => 0.0,
        });
        let (p, dir) = ((0.0, 0.0), (1.0, 0.0));
        let found = intensity_edge(p, dir, &photo(&kerb)).unwrap();
        assert!((found - 8.0).abs() < 0.15, "the kerb's inner side: {found:.2}");
        let roof = strip(|x| match x {
            x if x < 2.0 => 1.0,
            x if x < 3.5 => 50.0,
            _ => 0.0,
        });
        assert_eq!(intensity_edge(p, dir, &photo(&roof)), None, "a bright roof by the centre, its shadow beyond: no edge");
        let grass = strip(|x| if x < 8.0 { 1.0 } else if x < 9.5 { 50.0 } else { 30.0 });
        let past = intensity_edge(p, dir, &photo(&grass)).unwrap();
        assert!((past - 8.0).abs() < 0.15, "bright ground beyond: the step as before: {past:.2}");
    }

    #[test]
    fn a_barrier_is_the_edge_where_most_edges_run_past_it() {
        let face = |cap: usize| Some(Face { at: 6.0, on_photo: true, cap });
        let looked: Vec<[(Option<f64>, Option<Face>); 2]> = (0..10)
            .map(|i| {
                let wall = if i < 7 { Some(7.5) } else { Some(4.0) };
                let runoff = if i < 2 { Some(7.0) } else { Some(5.0) };
                [(wall, face(0)), (runoff, face(1))]
            })
            .collect();
        assert_eq!(caps_at_the_edge(&looked, 2), [true, false]);
        assert_eq!(at_barrier(Some(7.5), face(0), true), Some(6.0), "cut back to the face");
        assert_eq!(at_barrier(Some(4.0), face(0), true), Some(6.0), "out to the face where the barrier is the edge");
        assert_eq!(at_barrier(None, face(0), true), Some(6.0));
        assert_eq!(at_barrier(Some(5.0), face(1), false), None, "paved run-off before it: the edge stays");
        assert_eq!(at_barrier(Some(7.0), face(1), false), Some(6.0), "but never past it");
        let unseen = Some(Face { at: 6.0, on_photo: false, cap: 0 });
        assert_eq!(at_barrier(Some(4.0), unseen, true), None, "not out to a face the photo does not show");
        assert_eq!(at_barrier(Some(5.0), None, true), None);
    }
}
