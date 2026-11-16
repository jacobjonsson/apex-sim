//! Fitting the brush to a tire's `[targets]` (APE-198), or to its Magic
//! Formula when it has none (`brush_fit::fit`).
//!
//! Sequential, not a global optimiser: each target pins one parameter
//! (given the others), and the passes repeat because they interact. The
//! mapping, in the order of a pass:
//!
//! | target                         | parameter                                     |
//! |--------------------------------|-----------------------------------------------|
//! | `working_range_c` (centre), else `warm_up_c` | the law's `glass_temperature_c` (the window moves with T_g) |
//! | `mu_loss_per_doubling`, else the fall of `peak_mu_y` over its loads | the law's `pressure_sensitivity` n in (p / p_ref)^-n |
//! | `peak_mu_y`, `peak_mu_x`       | `friction_y`, `friction_x` (mu, or the law's scale) |
//! | `trail`                        | `patch_length_factor` (trail grows with a)     |
//! | `cornering_stiffness`, `slip_stiffness` | `stiffness_y` / `_x` (c_p) and, over 2+ loads, `bending_stiffness_y` / `_x`: the APE-195 stiffness law fitted to them, as from the MF's Ky, Kx |
//! | else `peak_slip_angle_deg`, `peak_slip_ratio` | the same, from the slip stiffness each peak slip implies (C ~ 3 mu Fz / slip, repeated, bounded) |
//! | `camber_thrust_per_deg`        | `camber_factor` (thrust linear in it)          |
//! | `relaxation_length_y`          | `structure.lateral_carcass_stiffness`: suggested, set only with `fit_carcass = true` |
//! | `locked_mu`, the width of `working_range_c` | none: checked only. Constant mu: locked mu is mu_x; with a law its speed curve sets it (APE-207), and its shape the window's width |
//!
//! Peak slip pins the stiffness only where the peak is full sliding: a
//! constant-mu brush, or a law whose mu falls with sliding speed there. A
//! law whose mu still rises (the FF1600's, APE-168: a flat top, the peak at
//! the sliding speed where its mu peaks) places the peak itself, whatever
//! the stiffness; give `cornering_stiffness` / `slip_stiffness` then, and
//! the peak slips are checked only.
//!
//! Not pinned by any target, kept from the file's `[brush]` (or defaults
//! for a tire without one): `elements`, `pressure_exponent`, the share of
//! the linear modes (twist, stretch) in the stiffness's saturation, and the
//! friction law's shape. A tire without `[brush]` starts from its MF fit
//! when it has an MF, else from [`default_brush`].

use crate::brush::Brush;
use crate::brush_fit::{self, AxisStiffness};
use crate::friction::FrictionLaw;
use crate::targets::{self, brush_peak, LoadTarget, Targets, TuningTire};

/// Most passes over the targets (until no parameter moves by 1e-3).
const MAX_PASSES: usize = 12;

/// No parameter of `b` moved by more than 1e-3 (relative; T_g 0.05 K) from `a`.
fn settled(a: &Brush, b: &Brush) -> bool {
    let close = |x: f64, y: f64| (x - y).abs() <= 1e-3 * x.abs().max(1e-12);
    let opt = |x: Option<f64>, y: Option<f64>| x.is_some() == y.is_some() && close(x.unwrap_or(0.0), y.unwrap_or(0.0));
    let law = match (a.friction, b.friction) {
        (Some(p), Some(q)) => (p.glass_temperature_c - q.glass_temperature_c).abs() < 0.05 && close(p.pressure_sensitivity.max(1e-3), q.pressure_sensitivity.max(1e-3)),
        (p, q) => p.is_none() && q.is_none(),
    };
    law && [(a.patch_length_factor, b.patch_length_factor), (a.stiffness_x, b.stiffness_x), (a.stiffness_y, b.stiffness_y), (a.friction_x, b.friction_x), (a.friction_y, b.friction_y), (a.camber_factor.max(1e-6), b.camber_factor.max(1e-6))]
        .iter()
        .all(|&(x, y)| close(x, y))
        && [(a.stretch_stiffness, b.stretch_stiffness), (a.twist_stiffness, b.twist_stiffness), (a.bending_stiffness_x, b.bending_stiffness_x), (a.bending_stiffness_y, b.bending_stiffness_y)].iter().all(|&(x, y)| opt(x, y))
}

/// A fitted brush and how it was fitted.
#[derive(Debug, Clone)]
pub struct Fitted {
    pub brush: Brush,
    /// The lateral carcass stiffness the relaxation-length targets ask for
    /// [N/m] (none: no such target, or none reachable).
    pub lateral_carcass_stiffness: Option<f64>,
    /// The target asked the fit to set it (`fit_carcass`); otherwise it is
    /// a suggestion and `[structure]` stays as it is.
    pub carcass_fitted: bool,
    /// Which target set which parameter, one line each.
    pub mapping: Vec<String>,
}

impl Fitted {
    /// `t` with the fitted carcass stiffness, if the targets asked for it.
    pub fn tire(&self, t: &TuningTire) -> TuningTire {
        let mut out = t.clone();
        if let (true, Some(k)) = (self.carcass_fitted, self.lateral_carcass_stiffness) {
            out.structure.lateral_carcass_stiffness = k;
        }
        out
    }
}

/// The start of a tire with no `[brush]` and no MF: 30 cells, the
/// geometric patch, a pressure exponent of 3 and the base modes of the
/// FF1600 fit (APE-195: linear share 0.1 in x, 0.2 in y, no bending until
/// two loads pin it), a stiffness of 25 Fz0 per unit slip, mu 1, and the
/// friction law given alone, if any.
pub fn default_brush(t: &TuningTire) -> Brush {
    let mut b = Brush {
        elements: t.elements.unwrap_or(30),
        patch_length_factor: 1.0,
        pressure_exponent: 3.0,
        stiffness_x: 1.0,
        stiffness_y: 1.0,
        friction_x: 1.0,
        friction_y: 1.0,
        stretch_stiffness: None,
        twist_stiffness: None,
        bending_stiffness_x: None,
        bending_stiffness_y: None,
        camber_factor: 0.0,
        friction: t.friction,
    };
    let fz0 = t.nominal_load;
    let a = |b: &Brush, fz: f64| t.half_length(b, fz);
    for (axis, share) in [(0, 0.1), (1, 0.2)] {
        let s = brush_fit::fit_stiffness(&|_| 25.0 * fz0, &|fz| a(&b, fz), fz0, &[fz0], b.elements, share);
        brush_fit::set_axis(&mut b, axis, s);
    }
    b
}

/// Fit the brush of `t` to its targets, or to its Magic Formula over 0.5
/// to `max_load_factor` x Fz0 when it has none (module docs).
pub fn fit(t: &TuningTire, max_load_factor: f64) -> Result<Fitted, String> {
    let Some(targets) = t.targets.as_ref().filter(|tg| !tg.is_empty()) else {
        let tire = t.tire.as_ref().ok_or("the tire has no [targets] and no Magic Formula to fit the brush to")?;
        let (c, elements) = t.brush.map_or((1.0, 30), |b| (b.patch_length_factor, b.elements));
        let brush = brush_fit::fit(tire, c, elements, max_load_factor);
        let mapping = vec![format!(
            "no [targets]: everything fitted to the Magic Formula from 0.5 to {max_load_factor} x Fz0 (as fit-brush, then fit-friction with a law)"
        )];
        return Ok(Fitted { brush, lateral_carcass_stiffness: None, carcass_fitted: false, mapping });
    };
    let start = match (t.brush, &t.tire) {
        (Some(b), _) => b,
        (None, Some(tire)) => Brush { friction: t.friction, ..brush_fit::fit_geometry(tire, 1.0, t.elements.unwrap_or(30), max_load_factor) },
        (None, None) => default_brush(t),
    };
    let mut b = start;
    for _ in 0..MAX_PASSES {
        let before = b;
        window(t, &mut b, targets);
        friction(t, &mut b, targets);
        patch(t, &mut b, targets);
        for axis in 0..2 {
            stiffness(t, &mut b, targets, axis, &start);
        }
        camber(t, &mut b, targets);
        if settled(&before, &b) {
            break;
        }
    }
    friction(t, &mut b, targets);
    let (k, carcass_fitted) = carcass(t, &b, targets);
    let mapping = mapping(t, &b, targets, k, carcass_fitted);
    b.validate()?;
    Ok(Fitted { brush: b, lateral_carcass_stiffness: k, carcass_fitted, mapping })
}

/// Geometric mean of `ratios`, 1 when empty.
fn geometric_mean(ratios: impl Iterator<Item = f64>) -> f64 {
    let logs: Vec<f64> = ratios.map(f64::ln).collect();
    if logs.is_empty() { 1.0 } else { (logs.iter().sum::<f64>() / logs.len() as f64).exp() }
}

/// T_g: the centre of the working range on the target's (else the warm-up
/// temperature on its target). The WLF shift moves the whole window with
/// T_g, so the offset is added to it; the mu scale is recalibrated each time
/// (the flash temperature depends on it).
fn window(t: &TuningTire, b: &mut Brush, tg: &Targets) {
    let Some(mut law) = b.friction else { return };
    if tg.working_range_c.is_none() && tg.warm_up_c.is_none() {
        return;
    }
    for _ in 0..6 {
        let curve = targets::brush_temperature_curve(t, b);
        let off = if let Some(r) = &tg.working_range_c {
            let (_, lo, hi) = brush_fit::working_range(&curve);
            0.5 * (r.value[0] + r.value[1] - lo - hi)
        } else {
            let want = tg.warm_up_c.as_ref().map_or(0.0, |w| w.value);
            targets::warm_up(&curve).map_or(0.0, |w| want - w)
        };
        if off.abs() < 0.05 {
            break;
        }
        // Keep T_g below the reference temperature (the law's validity).
        law.glass_temperature_c = (law.glass_temperature_c + off).min(law.reference_temperature_c - 1.0);
        b.friction = Some(law);
        scale_friction(t, b, tg);
    }
}

/// The friction law's pressure sensitivity to the loss per doubling, then
/// the mu scale to the peak mu.
fn friction(t: &TuningTire, b: &mut Brush, tg: &Targets) {
    if let (Some(law), Some((lo, hi, want))) = (b.friction, loss_target(tg)) {
        let loss = |n: f64| {
            let trial = Brush { friction: Some(FrictionLaw { pressure_sensitivity: n, ..law }), ..*b };
            let mu = |fz: f64| brush_peak(t, &trial, fz, true).1 / fz;
            targets::loss_per_doubling(lo, mu(lo), hi, mu(hi)) - want
        };
        // Secant (the loss is close to linear in n), keeping the best n.
        let n0 = law.pressure_sensitivity;
        let e0 = loss(n0);
        let mut best = (n0, e0);
        if e0.abs() >= 1e-4 {
            let (mut p, mut q) = ((n0, e0), (n0 + 0.05, loss(n0 + 0.05)));
            for _ in 0..8 {
                if q.1.abs() < best.1.abs() {
                    best = q;
                }
                if q.1.abs() < 1e-4 || q.1 == p.1 {
                    break;
                }
                let n = (q.0 - q.1 * (q.0 - p.0) / (q.1 - p.1)).clamp(0.0, 3.0);
                (p, q) = (q, (n, loss(n)));
            }
            if q.1.abs() < best.1.abs() {
                best = q;
            }
        }
        b.friction = Some(FrictionLaw { pressure_sensitivity: best.0, ..law });
    }
    scale_friction(t, b, tg);
}

/// The loss per doubling wanted: (low load, high load, loss), from its
/// target or else from the peak mu_y targets' lowest and highest loads.
fn loss_target(tg: &Targets) -> Option<(f64, f64, f64)> {
    if let Some(l) = &tg.mu_loss_per_doubling {
        return Some((l.loads[0], l.loads[1], l.value));
    }
    let lo = tg.peak_mu_y.iter().min_by(|a, b| a.load.total_cmp(&b.load))?;
    let hi = tg.peak_mu_y.iter().max_by(|a, b| a.load.total_cmp(&b.load))?;
    (hi.load > lo.load).then(|| (lo.load, hi.load, targets::loss_per_doubling(lo.load, lo.value, hi.load, hi.value)))
}

/// mu_x, mu_y so the peak mu meets its targets (geometric mean over their
/// loads); iterated with a law, whose flash heating depends on the scale.
fn scale_friction(t: &TuningTire, b: &mut Brush, tg: &Targets) {
    for _ in 0..6 {
        let ratio = |list: &[LoadTarget], b: &Brush, lateral: bool| geometric_mean(list.iter().map(|e| e.value * e.load / brush_peak(t, b, e.load, lateral).1));
        let (rx, ry) = (ratio(&tg.peak_mu_x, b, false), ratio(&tg.peak_mu_y, b, true));
        b.friction_x *= rx;
        b.friction_y *= ry;
        if b.friction.is_none() || ((rx - 1.0).abs() < 1e-4 && (ry - 1.0).abs() < 1e-4) {
            break;
        }
    }
}

/// The patch length factor to the trail: trail grows about as a.
fn patch(t: &TuningTire, b: &mut Brush, tg: &Targets) {
    for _ in 0..4 {
        let r = geometric_mean(tg.trail.iter().map(|e| e.value / targets::brush_trail(t, b, e.load)));
        b.patch_length_factor *= r;
        if (r - 1.0).abs() < 1e-4 {
            break;
        }
    }
}

/// One axis's stiffness (0: x, 1: y). From `slip_stiffness` /
/// `cornering_stiffness` when given: the APE-195 stiffness law fitted to
/// them. Else from `peak_slip_ratio` / `peak_slip_angle_deg`: the peak sits
/// near full sliding, theoretical slip ~ 3 mu Fz / C, so each target
/// implies the slip stiffness C' times (brush's slip / target slip); the
/// law is fitted to those, and repeated while the peak slips improve. The
/// linear mode's share at Fz0 is `start`'s; the bending's too unless two
/// loads or more pin it. Without targets the axis keeps `start`'s slip
/// stiffness over load (its c_p and modes follow a change of the patch).
fn stiffness(t: &TuningTire, b: &mut Brush, tg: &Targets, axis: usize, start: &Brush) {
    let fz0 = t.nominal_load;
    let [beta_l0, beta_b0] = start.shape_compliance(t.half_length(start, fz0))[axis];
    let stiffnesses = if axis == 1 { &tg.cornering_stiffness } else { &tg.slip_stiffness };
    if !stiffnesses.is_empty() {
        let mut table: Vec<(f64, f64)> = stiffnesses.iter().map(|e| (e.load, e.value)).collect();
        table.sort_by(|p, q| p.0.total_cmp(&q.0));
        let mut loads: Vec<f64> = table.iter().map(|p| p.0).collect();
        loads.dedup();
        let geometry = *b;
        let (target, a) = (|fz: f64| log_interpolate(&table, fz), |fz: f64| t.half_length(&geometry, fz));
        let s = if loads.len() == 1 {
            brush_fit::stiffness_with(&target, &a, fz0, &loads, b.elements, beta_l0, beta_b0)
        } else {
            brush_fit::fit_stiffness(&target, &a, fz0, &loads, b.elements, beta_l0)
        };
        brush_fit::set_axis(b, axis, s);
        return;
    }
    let list = if axis == 1 { &tg.peak_slip_angle_deg } else { &tg.peak_slip_ratio };
    if list.is_empty() {
        let geometry = *b;
        let target = |fz: f64| start.effective_slip_stiffness(t.half_length(start, fz))[axis];
        let s = brush_fit::stiffness_with(&target, &|fz| t.half_length(&geometry, fz), fz0, &[fz0], b.elements, beta_l0, beta_b0);
        brush_fit::set_axis(b, axis, s);
        return;
    }
    // Theoretical slip (brush module docs) of a target value.
    let theoretical = |v: f64| if axis == 1 { v.to_radians().tan() } else { v / (1.0 + v) };
    let mut loads: Vec<f64> = list.iter().map(|e| e.load).collect();
    loads.sort_by(f64::total_cmp);
    loads.dedup();
    // The worst relative error of the peak slips, and the slip stiffness
    // each implies.
    let measure = |b: &Brush| {
        let mut implied: Vec<(f64, f64)> = Vec::new();
        let mut worst: f64 = 0.0;
        for e in list {
            let slip = brush_peak(t, b, e.load, axis == 1).0;
            let now = if axis == 1 { slip.tan() } else { slip / (1.0 + slip) };
            let c = b.effective_slip_stiffness(t.half_length(b, e.load))[axis];
            // Bounded: with a friction law whose mu still rises with the
            // sliding speed past full sliding, the law, not C, places the peak.
            implied.push((e.load, c * (now / theoretical(e.value)).clamp(0.8, 1.25)));
            worst = worst.max((now / theoretical(e.value) - 1.0).abs());
        }
        implied.sort_by(|p, q| p.0.total_cmp(&q.0));
        (worst, implied)
    };
    let (mut best_error, mut implied) = measure(b);
    let mut best = *b;
    for _ in 0..8 {
        if best_error < 2e-3 {
            break;
        }
        let target = |fz: f64| log_interpolate(&implied, fz);
        let a = |fz: f64| t.half_length(&best, fz);
        let s = if loads.len() == 1 {
            // One load pins the level only: the saturation stays start's.
            brush_fit::stiffness_with(&target, &a, fz0, &loads, best.elements, beta_l0, beta_b0)
        } else {
            brush_fit::fit_stiffness(&target, &a, fz0, &loads, best.elements, beta_l0)
        };
        let mut trial = best;
        brush_fit::set_axis(&mut trial, axis, s);
        let (error, next) = measure(&trial);
        if error >= best_error {
            // No better: the law, not the stiffness, holds the peak there.
            break;
        }
        (best_error, implied, best) = (error, next, trial);
    }
    *b = best;
}

fn current_axis(b: &Brush, axis: usize) -> AxisStiffness {
    if axis == 0 {
        AxisStiffness { c_p: b.stiffness_x, linear: b.stretch_stiffness, bending: b.bending_stiffness_x }
    } else {
        AxisStiffness { c_p: b.stiffness_y, linear: b.twist_stiffness, bending: b.bending_stiffness_y }
    }
}

/// Interpolation in log-log in a table of (x, y), x ascending, held at the
/// ends.
fn log_interpolate(table: &[(f64, f64)], x: f64) -> f64 {
    let logs: Vec<(f64, f64)> = table.iter().map(|p| (p.0.ln(), p.1.ln())).collect();
    brush_fit::interpolate(&logs, x.ln()).exp()
}

/// The camber factor to the camber thrust: linear in it while the patch
/// adheres, so from a small factor's thrust, then corrected for the
/// trailing cells' sliding.
fn camber(t: &TuningTire, b: &mut Brush, tg: &Targets) {
    if tg.camber_thrust_per_deg.is_empty() {
        return;
    }
    const SMALL: f64 = 1e-3;
    let unit = Brush { camber_factor: SMALL, ..*b };
    b.camber_factor = SMALL * geometric_mean(tg.camber_thrust_per_deg.iter().map(|e| e.value / targets::brush_camber_per_deg(t, &unit, e.load)));
    for _ in 0..4 {
        let r = geometric_mean(tg.camber_thrust_per_deg.iter().map(|e| e.value / targets::brush_camber_per_deg(t, b, e.load)));
        b.camber_factor *= r;
        if (r - 1.0).abs() < 1e-4 {
            break;
        }
    }
}

/// The lateral carcass stiffness the relaxation-length targets ask for:
/// sigma = sigma(rigid carcass) + C' / k, so k = C' / (sigma - sigma_rigid)
/// per target, the geometric mean over them. Whether the targets let the
/// fit set it.
fn carcass(t: &TuningTire, b: &Brush, tg: &Targets) -> (Option<f64>, bool) {
    let mut rigid = t.clone();
    rigid.structure.lateral_carcass_stiffness = f64::INFINITY;
    let ks: Vec<f64> = tg
        .relaxation_length_y
        .iter()
        .filter_map(|e| {
            let gap = e.value - targets::brush_relaxation_y(&rigid, b, e.load);
            (gap > 0.0).then(|| b.effective_slip_stiffness(t.half_length(b, e.load))[1] / gap)
        })
        .collect();
    let k = (!ks.is_empty()).then(|| geometric_mean(ks.iter().copied()));
    (k, k.is_some() && tg.relaxation_length_y.iter().any(|e| e.fit_carcass))
}

/// One line per target kind present: the parameter it set and its value.
fn mapping(t: &TuningTire, b: &Brush, tg: &Targets, k: Option<f64>, carcass_fitted: bool) -> Vec<String> {
    let mut m = Vec::new();
    let n = |l: usize| format!("{l} load{}", if l == 1 { "" } else { "s" });
    let law = b.friction;
    if let Some(law) = law.filter(|_| tg.working_range_c.is_some() || tg.warm_up_c.is_some()) {
        let which = if tg.working_range_c.is_some() { "working_range_c (its centre)" } else { "warm_up_c" };
        m.push(format!("{which} -> brush.friction.glass_temperature_c = {:.1}", law.glass_temperature_c));
    }
    if let Some(law) = law.filter(|_| loss_target(tg).is_some()) {
        let which = if tg.mu_loss_per_doubling.is_some() { "mu_loss_per_doubling" } else { "peak_mu_y's fall over its loads" };
        m.push(format!("{which} -> brush.friction.pressure_sensitivity = {:.3}", law.pressure_sensitivity));
    } else if tg.mu_loss_per_doubling.is_some() {
        m.push("mu_loss_per_doubling -> nothing: a constant-mu brush has no load sensitivity of mu (needs [brush.friction])".into());
    }
    let what = if law.is_some() { "the friction law's scale" } else { "constant mu" };
    for (list, name, value, key) in [(&tg.peak_mu_y, "peak_mu_y", b.friction_y, "friction_y"), (&tg.peak_mu_x, "peak_mu_x", b.friction_x, "friction_x")] {
        if !list.is_empty() {
            m.push(format!("{name} ({}) -> brush.{key} = {value:.3} ({what})", n(list.len())));
        }
    }
    if !tg.trail.is_empty() {
        m.push(format!("trail ({}) -> brush.patch_length_factor = {:.3}", n(tg.trail.len()), b.patch_length_factor));
    }
    let fz0 = t.nominal_load;
    let beta = b.shape_compliance(t.half_length(b, fz0));
    for (axis, stiffness, peak, c_p, linear, bending) in [
        (1, (&tg.cornering_stiffness, "cornering_stiffness"), (&tg.peak_slip_angle_deg, "peak_slip_angle_deg"), "stiffness_y", "twist", "bending_stiffness_y"),
        (0, (&tg.slip_stiffness, "slip_stiffness"), (&tg.peak_slip_ratio, "peak_slip_ratio"), "stiffness_x", "stretch", "bending_stiffness_x"),
    ] {
        let (list, name) = if stiffness.0.is_empty() { peak } else { stiffness };
        if list.is_empty() {
            continue;
        }
        if !stiffness.0.is_empty() && !peak.0.is_empty() {
            m.push(format!("{} -> nothing, checked only: {} sets the stiffness", peak.1, stiffness.1));
        }
        let s = current_axis(b, axis);
        let load = if list.len() > 1 { format!(" and its load sensitivity -> {bending} = {} (beta_b {:.3} at Fz0)", s.bending.map_or("none".into(), |k| format!("{k:.1}")), beta[axis][1]) } else { " (one load: the modes scaled with it)".into() };
        m.push(format!(
            "{name} ({}) -> slip stiffness: brush.{c_p} = {:.4e}{load}; {linear} share kept (beta_l {:.3} at Fz0)",
            n(list.len()),
            s.c_p,
            beta[axis][0]
        ));
    }
    if !tg.camber_thrust_per_deg.is_empty() {
        m.push(format!("camber_thrust_per_deg ({}) -> brush.camber_factor = {:.4}", n(tg.camber_thrust_per_deg.len()), b.camber_factor));
    }
    if !tg.relaxation_length_y.is_empty() {
        let file = t.structure.lateral_carcass_stiffness;
        m.push(match (k, carcass_fitted) {
            (Some(k), true) => format!("relaxation_length_y -> structure.lateral_carcass_stiffness = {k:.0} N/m (fit_carcass; file {file:.0})"),
            (Some(k), false) => format!("relaxation_length_y -> suggests structure.lateral_carcass_stiffness = {k:.0} N/m (file {file:.0}, kept: fit_carcass not set)"),
            (None, _) => "relaxation_length_y -> nothing: shorter than the brush on a rigid carcass".into(),
        });
    }
    if !tg.locked_mu.is_empty() {
        let why = if law.is_some() { "the friction law's speed curve sets it (APE-207)" } else { "constant mu: it is mu_x" };
        m.push(format!("locked_mu -> nothing, checked only: {why}"));
    }
    m.push(format!(
        "not pinned by a target, kept: elements {}, pressure_exponent {:.2}, the linear modes' share, the friction law's shape",
        b.elements, b.pressure_exponent
    ));
    m
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::targets::report;
    use crate::tire::Tire;

    /// A tire defined by nothing but its patch geometry, structure and
    /// targets: no Magic Formula, no [brush]. Values picked to differ from
    /// the FF1600's (a stiffer, grippier, heavier-loaded tire).
    const TARGET_ONLY: &str = r#"
nominal_load = 2000.0
unloaded_radius = 0.28

[structure]
vertical_stiffness = 200000.0
longitudinal_carcass_stiffness = 400000.0
lateral_carcass_stiffness = 150000.0
rolling_resistance = 0.012
torsional_stiffness = 2000.0
torsional_damping = 50.0
patch_radius = 0.04

[targets]
peak_mu_y = [{ load = 2000.0, value = 1.55, tolerance = 0.02, source = "synthetic" }]
peak_mu_x = [{ load = 2000.0, value = 1.6, tolerance = 0.02, source = "synthetic" }]
peak_slip_angle_deg = [
  { load = 1000.0, value = 4.0, tolerance = 0.3, source = "synthetic" },
  { load = 2000.0, value = 5.0, tolerance = 0.3, source = "synthetic" },
  { load = 4000.0, value = 6.5, tolerance = 0.3, source = "synthetic" },
]
peak_slip_ratio = [
  { load = 1000.0, value = 0.06, tolerance = 0.006, source = "synthetic" },
  { load = 4000.0, value = 0.09, tolerance = 0.006, source = "synthetic" },
]
trail = [{ load = 2000.0, value = 0.024, tolerance = 0.001, source = "synthetic" }]
relaxation_length_y = [{ load = 2000.0, value = 0.45, tolerance = 0.01, source = "synthetic", fit_carcass = true }]
camber_thrust_per_deg = [{ load = 2000.0, value = 6.0, tolerance = 0.3, source = "synthetic" }]
locked_mu = [{ load = 2000.0, value = 1.6, tolerance = 0.02, source = "synthetic: constant mu, mu_x" }]
"#;

    /// A new tire tuned from its targets alone: the file parses without a
    /// Magic Formula or a [brush], the fit sets every parameter a target
    /// pins, and the fitted brush passes the report.
    #[test]
    fn a_tire_is_tuned_from_targets_alone() {
        let t = TuningTire::from_toml_str(TARGET_ONLY).unwrap();
        assert!(t.tire.is_none() && t.brush.is_none());
        let fitted = fit(&t, 2.0).unwrap();
        assert!(fitted.carcass_fitted, "fit_carcass: the fit sets the carcass");
        let tuned = fitted.tire(&t);
        let r = report(&tuned, &fitted.brush, t.targets.as_ref().unwrap());
        assert!(r.passed(), "{}\n{}", fitted.mapping.join("\n"), r.to_text());
        // Two loads or more pin the stiffness's saturation: the bending.
        assert!(fitted.brush.bending_stiffness_x.is_some() && fitted.brush.bending_stiffness_y.is_some());
        // The carcass suggestion is kept out of [structure] without fit_carcass.
        let asked = TuningTire::from_toml_str(&TARGET_ONLY.replace(", fit_carcass = true", "")).unwrap();
        let suggested = fit(&asked, 2.0).unwrap();
        assert!(!suggested.carcass_fitted && suggested.lateral_carcass_stiffness.is_some());
        assert_eq!(suggested.tire(&asked).structure.lateral_carcass_stiffness, 150000.0);
    }

    /// The FF1600 front cut down to what a new tire would have: its patch
    /// geometry, `[structure]`, the friction law's shape alone (T_g 20 K
    /// off, no pressure term) and its `[targets]`; no MF, no brush geometry.
    fn ff1600_front_from_targets() -> TuningTire {
        let file: toml::Table = include_str!("../../../data/tires/ff1600_front_placeholder.toml").parse().unwrap();
        let mut law = file["brush"]["friction"].as_table().unwrap().clone();
        let tg = law["glass_temperature_c"].as_float().unwrap();
        law.insert("glass_temperature_c".into(), (tg - 20.0).into());
        law.insert("pressure_sensitivity".into(), 0.0.into());
        let mut cut = toml::Table::new();
        for key in ["nominal_load", "unloaded_radius", "structure", "targets"] {
            cut.insert(key.into(), file[key].clone());
        }
        cut.insert("brush".into(), toml::Value::Table(toml::Table::from_iter([("friction".to_owned(), toml::Value::Table(law))])));
        TuningTire::from_toml_str(&cut.to_string()).unwrap()
    }

    /// The FF1600 front's targets are enough to tune its brush from scratch,
    /// friction law included: every target passes and the fit lands on the
    /// file's brush (fitted to the MF, APE-195 / APE-168) within 2 %, the
    /// bending within 5 % (measured 2.8 %: the targets are the MF's Ky, not
    /// the brush's own), T_g within 0.5 K; the pressure exponent stays the
    /// default 3 (the file's 2.85: no target pins it).
    /// About 5 s in a release build, minutes in debug: `cargo test
    /// --release -p apex-tire`.
    #[test]
    #[cfg_attr(debug_assertions, ignore = "slow in debug builds: run with --release")]
    fn the_ff1600_front_is_tuned_from_its_targets() {
        let t = ff1600_front_from_targets();
        assert!(t.tire.is_none() && t.brush.is_none() && t.friction.is_some());
        let fitted = fit(&t, 2.0).unwrap();
        let r = report(&fitted.tire(&t), &fitted.brush, t.targets.as_ref().unwrap());
        assert!(r.passed(), "{}\n{}", fitted.mapping.join("\n"), r.to_text());
        let file = Tire::from_toml_str(include_str!("../../../data/tires/ff1600_front_placeholder.toml")).unwrap().brush.unwrap();
        let b = fitted.brush;
        for (got, want, within) in [
            (b.stiffness_x, file.stiffness_x, 0.02),
            (b.stiffness_y, file.stiffness_y, 0.02),
            (b.friction_x, file.friction_x, 0.02),
            (b.friction_y, file.friction_y, 0.02),
            (b.patch_length_factor, file.patch_length_factor, 0.02),
            (b.camber_factor, file.camber_factor, 0.02),
            (b.bending_stiffness_x.unwrap(), file.bending_stiffness_x.unwrap(), 0.05),
            (b.bending_stiffness_y.unwrap(), file.bending_stiffness_y.unwrap(), 0.05),
        ] {
            assert!((got / want - 1.0).abs() < within, "{got} vs the file's {want}");
        }
        let (law, file_law) = (b.friction.unwrap(), file.friction.unwrap());
        assert!((law.glass_temperature_c - file_law.glass_temperature_c).abs() < 0.5, "T_g {} vs {}", law.glass_temperature_c, file_law.glass_temperature_c);
        assert!((law.pressure_sensitivity - file_law.pressure_sensitivity).abs() < 0.02);
    }

    /// Unknown keys and Magic Formula sections: a target-only file is
    /// checked as strictly as a full one.
    #[test]
    fn target_only_files_are_checked() {
        assert!(TuningTire::from_toml_str(&TARGET_ONLY.replace("[structure]", "[structur]")).is_err());
        assert!(TuningTire::from_toml_str(&format!("{TARGET_ONLY}\n[thermal]\n")).is_err());
        // An MF section makes it a full tire file, which then needs all of them.
        assert!(TuningTire::from_toml_str(&format!("{TARGET_ONLY}\n[lateral]\npcy1 = 1.4\n")).is_err());
    }
}
