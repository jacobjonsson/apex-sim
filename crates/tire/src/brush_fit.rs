//! Tuning the brush to the Magic Formula, which stays the regression oracle
//! until the brush has measured data of its own.
//!
//! Over a range of loads (`fit_loads`):
//!
//! - the slip stiffnesses: per axis, c_p and the base's linear mode
//!   (stretch / twist) and bending (`brush` module docs) so that
//!   C / ((1 + beta_l)(1 + beta_b)), with a growing as the patch does,
//!   follows the MF's Kx(Fz) and Ky(Fz) (least squares on the log of their
//!   ratio). The stiffness law fixes all but the mix of the two modes,
//!   which shapes the knee of the curve: the mix is chosen from
//!   `LINEAR_SHARES` by the curves' shape;
//! - friction: mu is the MF peak over Fz at the nominal load; the geometry
//!   is fitted on the constant-mu brush (the tire's friction law, if any,
//!   left out), judging the curves' *shape* with the brush's mu scaled to
//!   the MF peak at each load ([`compare_shape`]; [`compare`] reports the
//!   brush as it is);
//! - the pressure exponent, which shapes the curve between, to the MF
//!   curves from zero slip to their peaks over all the loads;
//! - the camber factor to the MF's camber thrust at zero slip, 1 to 3 deg.
//!
//! Shape errors are judged against the APE-167 tolerance (RMS 5 %, max 8 %
//! of the peak force), minimising (RMS / 5 %)^2 + (max / 8 %)^2.
//!
//! Then, with a friction law (`[brush.friction]`, APE-168), the law shapes
//! the friction against sliding speed, temperature and load, and mu_x, mu_y
//! become its scale: T_g is set to centre the lateral working range on the
//! law's reference temperature ([`centre_window`]) and mu_x, mu_y so that
//! the brush's peak forces at the nominal load, reference speed and
//! temperature are the MF peaks ([`calibrate_friction`]; the grip of the
//! warm, validated tire is kept). The law's own shape (its speed and
//! temperature curves, the pressure exponent of mu) is set by hand in the
//! tire file. Without a law the brush stays at mu Fz past the peak where
//! the MF falls.

use crate::brush::{Brush, BrushInput};
use crate::thermal::ZERO_CELSIUS;
use crate::tire::Tire;

/// Samples per curve.
const SAMPLES: usize = 60;

/// Camber angles the camber factor is fitted at [deg].
pub const FIT_CAMBERS_DEG: [f64; 3] = [1.0, 2.0, 3.0];

/// Brush against MF over one load, as fractions of the MF peak force.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FitError {
    /// RMS of (brush - MF) / MF peak, lateral, 0 to the MF peak slip angle.
    pub rms_y: f64,
    /// Largest |brush - MF| / MF peak there.
    pub max_y: f64,
    /// RMS, longitudinal, from the braking peak to the driving peak.
    pub rms_x: f64,
    pub max_x: f64,
    /// Pneumatic trail at zero slip [m]: brush and MF.
    pub trail: f64,
    pub trail_mf: f64,
    /// Slip stiffness at zero slip over the MF's, less one [-].
    pub stiffness_x: f64,
    pub stiffness_y: f64,
    /// The brush's friction limit (mu Fz, as compared) over the MF peak
    /// force, less one [-]: the friction level.
    pub peak_x: f64,
    pub peak_y: f64,
}

impl FitError {
    pub fn rms(&self) -> f64 {
        (0.5 * (self.rms_x * self.rms_x + self.rms_y * self.rms_y)).sqrt()
    }

    pub fn max(&self) -> f64 {
        self.max_x.max(self.max_y)
    }
}

/// Where a pure-slip MF curve peaks, scanning `0..=limit`.
pub(crate) fn peak_slip(f: impl Fn(f64) -> f64, limit: f64) -> f64 {
    let n = 2000;
    (1..=n).map(|i| limit * i as f64 / n as f64).fold((0.0, 0.0), |best, s| if f(s).abs() > best.1 { (s, f(s).abs()) } else { best }).0
}

/// Loads the fit covers: 0.5 to `max_load_factor` x Fz0 in steps of 0.25 Fz0.
pub fn fit_loads(tire: &Tire, max_load_factor: f64) -> Vec<f64> {
    let steps = ((max_load_factor - 0.5) / 0.25).round().max(0.0) as usize;
    (0..=steps).map(|i| (0.5 + 0.25 * i as f64) * tire.mf.nominal_load).collect()
}

/// Compare `brush` (on `tire`'s patch) with `tire`'s MF at load `fz` as it
/// is: no camber, full grip.
pub fn compare(tire: &Tire, brush: &Brush, fz: f64) -> FitError {
    compare_with(tire, brush, fz, false)
}

/// The shape and stiffness only: as [`compare`], but with the brush's
/// friction scaled to the MF peak at this load (with a friction law, its
/// own peak at the reference speed and temperature scaled to it), so its
/// curves are compared with the MF's at the same peak. `peak_x` and
/// `peak_y` still report the brush's own friction level.
pub fn compare_shape(tire: &Tire, brush: &Brush, fz: f64) -> FitError {
    compare_with(tire, brush, fz, true)
}

fn compare_with(tire: &Tire, brush: &Brush, fz: f64, match_peaks: bool) -> FitError {
    let mf = &tire.mf;
    let a = brush.patch_length_factor * tire.contact_half_length(fz);
    let y = axis_error(tire, brush, fz, 1, match_peaks);
    let x = axis_error(tire, brush, fz, 0, match_peaks);
    let c = brush.effective_slip_stiffness(a);
    let alpha = 1e-4;
    let f = brush.steady_state(fz, a, 0.0, alpha, 1.0).forces;
    FitError {
        rms_y: y.rms,
        max_y: y.max,
        rms_x: x.rms,
        max_x: x.max,
        trail: -f.mz / f.fy,
        trail_mf: mf.pneumatic_trail(fz, 0.0, 0.0),
        stiffness_x: c[0] / mf.slip_stiffness(fz) - 1.0,
        stiffness_y: c[1] / mf.cornering_stiffness(fz, 0.0) - 1.0,
        peak_x: x.peak,
        peak_y: y.peak,
    }
}

/// One axis's curve error (`axis` 0: Fx from the braking to the driving
/// peak; 1: Fy from 0 to its peak).
struct AxisError {
    rms: f64,
    max: f64,
    /// The brush's peak force (its friction limit mu Fz, or with a friction
    /// law its peak at the reference speed and temperature) over the MF
    /// peak, less one.
    peak: f64,
}

fn axis_error(tire: &Tire, brush: &Brush, fz: f64, axis: usize, match_peaks: bool) -> AxisError {
    let mf = &tire.mf;
    let a = brush.patch_length_factor * tire.contact_half_length(fz);
    let (slips, peak, mu): (Vec<f64>, f64, f64) = if axis == 1 {
        let alpha_peak = peak_slip(|al| mf.pure_lateral(fz, al, 0.0), 30f64.to_radians());
        ((1..=SAMPLES).map(|i| alpha_peak * i as f64 / SAMPLES as f64).collect(), mf.pure_lateral(fz, alpha_peak, 0.0).abs(), brush.friction_y)
    } else {
        let drive = peak_slip(|k| mf.pure_longitudinal(fz, k, 0.0), 0.8);
        let brake = -peak_slip(|k| mf.pure_longitudinal(fz, -k, 0.0), 0.8);
        let slips = (0..=2 * SAMPLES).map(|i| brake + (drive - brake) * i as f64 / (2 * SAMPLES) as f64).collect();
        (slips, mf.pure_longitudinal(fz, drive, 0.0).abs(), brush.friction_x)
    };
    let level = if brush.friction.is_some() { brush_peak(brush, a, fz, axis == 1, brush.reference_speed(), brush.reference_temperature()).1 } else { mu * fz };
    let grip = if match_peaks { peak / level } else { 1.0 };
    let (mut sum, mut max): (f64, f64) = (0.0, 0.0);
    for &s in &slips {
        let (b, m) = if axis == 1 {
            (brush.steady_state(fz, a, 0.0, s, grip).forces.fy, mf.pure_lateral(fz, s, 0.0))
        } else {
            (brush.steady_state(fz, a, s, 0.0, grip).forces.fx, mf.pure_longitudinal(fz, s, 0.0))
        };
        let e = (b - m) / peak;
        sum += e * e;
        max = max.max(e.abs());
    }
    AxisError { rms: (sum / slips.len() as f64).sqrt(), max, peak: level / peak - 1.0 }
}

/// Lateral force at zero slip and camber `gamma` [rad], steady state (the
/// reference speed and temperature): (brush, MF) [N].
pub fn camber_thrust(tire: &Tire, brush: &Brush, fz: f64, gamma: f64) -> (f64, f64) {
    let a = brush.patch_length_factor * tire.contact_half_length(fz);
    let input = BrushInput { camber: gamma, radius: tire.mf.unloaded_radius, ..brush.reference_input(fz, a, 0.0, 0.0, 1.0) };
    (brush.steady(&input).forces.fy, tire.mf.pure_lateral(fz, 0.0, gamma))
}

/// Shape and stiffness error over `loads`: the RMS of the per-load RMS, and
/// the largest error anywhere.
pub fn shape_error(tire: &Tire, brush: &Brush, loads: &[f64]) -> (f64, f64) {
    let errors: Vec<FitError> = loads.iter().map(|&fz| compare_shape(tire, brush, fz)).collect();
    let rms = (errors.iter().map(|e| e.rms().powi(2)).sum::<f64>() / errors.len() as f64).sqrt();
    (rms, errors.iter().map(FitError::max).fold(0.0, f64::max))
}

/// The fit's tolerance on the shape error, in fractions of the peak force
/// (APE-167): RMS and largest error up to the peaks.
pub const TOLERANCE_RMS: f64 = 0.05;
pub const TOLERANCE_MAX: f64 = 0.08;

/// What the fit minimises: the RMS and largest errors, each over its
/// tolerance, squared.
fn fit_cost(rms: f64, max: f64) -> f64 {
    (rms / TOLERANCE_RMS).powi(2) + (max / TOLERANCE_MAX).powi(2)
}

/// One axis's fit cost over `loads` (RMS of the per-load RMS, and the
/// largest error).
fn axis_cost(tire: &Tire, brush: &Brush, loads: &[f64], axis: usize) -> f64 {
    let errors: Vec<AxisError> = loads.iter().map(|&fz| axis_error(tire, brush, fz, axis, true)).collect();
    let rms = (errors.iter().map(|e| e.rms.powi(2)).sum::<f64>() / errors.len() as f64).sqrt();
    fit_cost(rms, errors.iter().map(|e| e.max).fold(0.0, f64::max))
}

/// One axis's stiffness parameters: c_p [N/m^2] and the linear mode's
/// (stretch / twist) and the bending's stiffness (none: rigid).
#[derive(Debug, Clone, Copy)]
pub(crate) struct AxisStiffness {
    pub(crate) c_p: f64,
    pub(crate) linear: Option<f64>,
    pub(crate) bending: Option<f64>,
}

/// c_p and the bending stiffness fitting C / ((1 + beta_l)(1 + beta_b)) to
/// `target(fz)` over `loads`, for half-lengths `a(fz)`, with the linear
/// mode's beta at the nominal load given (`beta_l0`): beta_b there on a
/// grid, the scale by least squares on the log. beta_l grows as a^3,
/// beta_b as a^2.
pub(crate) fn fit_stiffness(target: &dyn Fn(f64) -> f64, a: &dyn Fn(f64) -> f64, fz0: f64, loads: &[f64], elements: usize, beta_l0: f64) -> AxisStiffness {
    let mut best = (f64::INFINITY, 0.0);
    for i in 0..=800 {
        let beta_b0 = 0.005 * i as f64;
        let (cost, _) = stiffness_scale(target, a, fz0, loads, beta_l0, beta_b0);
        if cost < best.0 {
            best = (cost, beta_b0);
        }
    }
    stiffness_with(target, a, fz0, loads, elements, beta_l0, best.1)
}

/// For betas (linear, bending) at fz0: the least-squares cost of the
/// stiffness law's shape against `target` over `loads` (on the log), and
/// the log of its scale.
fn stiffness_scale(target: &dyn Fn(f64) -> f64, a: &dyn Fn(f64) -> f64, fz0: f64, loads: &[f64], beta_l0: f64, beta_b0: f64) -> (f64, f64) {
    let a0 = a(fz0);
    // C(fz) / C(fz0).
    let law = |fz: f64| {
        let r = a(fz) / a0;
        r * r * (1.0 + beta_l0) * (1.0 + beta_b0) / ((1.0 + beta_l0 * r.powi(3)) * (1.0 + beta_b0 * r * r))
    };
    let k0 = target(fz0);
    let logs: Vec<f64> = loads.iter().map(|&fz| (target(fz) / (k0 * law(fz))).ln()).collect();
    let scale = logs.iter().sum::<f64>() / logs.len() as f64;
    (logs.iter().map(|l| (l - scale).powi(2)).sum(), scale)
}

/// [`fit_stiffness`] with both betas at fz0 given: c_p by least squares on
/// the log, the modes' stiffnesses from the betas.
pub(crate) fn stiffness_with(target: &dyn Fn(f64) -> f64, a: &dyn Fn(f64) -> f64, fz0: f64, loads: &[f64], elements: usize, beta_l0: f64, beta_b0: f64) -> AxisStiffness {
    let n = elements as f64;
    let linear = |a: f64| 2.0 / 3.0 * a.powi(3) * (1.0 - 1.0 / (n * n));
    let bending = |a: f64| a * a * (2.0 / 3.0 + 1.0 / (3.0 * n * n));
    let a0 = a(fz0);
    let k0 = target(fz0);
    let (_, scale) = stiffness_scale(target, a, fz0, loads, beta_l0, beta_b0);
    let c_p = k0 * scale.exp() * (1.0 + beta_l0) * (1.0 + beta_b0) / (2.0 * a0 * a0);
    AxisStiffness {
        c_p,
        linear: (beta_l0 > 0.0).then(|| c_p * linear(a0) / beta_l0),
        bending: (beta_b0 > 0.0).then(|| c_p * bending(a0) / beta_b0),
    }
}

/// Shares of the linear mode (beta_l at Fz0) the fit tries per axis.
const LINEAR_SHARES: [f64; 14] = [0.0, 0.025, 0.05, 0.075, 0.1, 0.125, 0.15, 0.175, 0.2, 0.25, 0.3, 0.35, 0.4, 0.5];

/// The brush matching `tire`'s MF from 0.5 to `max_load_factor` x its
/// nominal load (module docs), for a given patch length factor and cell
/// count: its geometry on constant mu ([`fit_geometry`]), then the friction
/// law of `tire`'s brush, if it has one, placed and scaled
/// ([`centre_window`]).
pub fn fit(tire: &Tire, patch_length_factor: f64, elements: usize, max_load_factor: f64) -> Brush {
    let brush = fit_geometry(tire, patch_length_factor, elements, max_load_factor);
    match tire.brush.and_then(|b| b.friction) {
        Some(law) => centre_window(tire, &Brush { friction: Some(law), ..brush }),
        None => brush,
    }
}

/// The geometry part of [`fit`]: stiffnesses, base modes, pressure
/// exponent and camber factor, on a constant-mu brush (no friction law).
pub fn fit_geometry(tire: &Tire, patch_length_factor: f64, elements: usize, max_load_factor: f64) -> Brush {
    let mf = &tire.mf;
    let fz0 = mf.nominal_load;
    let loads = fit_loads(tire, max_load_factor);
    let mut brush = Brush {
        elements,
        patch_length_factor,
        pressure_exponent: 3.0,
        stiffness_x: 0.0,
        stiffness_y: 0.0,
        friction_x: mf.peak_longitudinal(fz0, 0.0) / fz0,
        friction_y: mf.peak_lateral(fz0, 0.0) / fz0,
        stretch_stiffness: None,
        twist_stiffness: None,
        bending_stiffness_x: None,
        bending_stiffness_y: None,
        camber_factor: 0.0,
        friction: None,
    };
    for axis in 0..2 {
        let s = axis_stiffness(tire, &brush, &loads, axis, 0.0);
        set_axis(&mut brush, axis, s);
    }
    // The mix of linear mode and bending per axis (the stiffness law fixes
    // the rest), then the pressure exponent over 1 ..= 8 (coarse, then fine
    // around the best); twice, as they interact.
    for _ in 0..2 {
        for axis in 0..2 {
            let mut best = (f64::INFINITY, brush);
            for share in LINEAR_SHARES {
                let mut b = brush;
                set_axis(&mut b, axis, axis_stiffness(tire, &brush, &loads, axis, share));
                let e = axis_cost(tire, &b, &loads, axis);
                if e < best.0 {
                    best = (e, b);
                }
            }
            brush = best.1;
        }
        let search = |values: &mut dyn Iterator<Item = f64>| {
            values.map(|n| (n, exponent_cost(tire, &brush, &loads, n))).fold((2.0, f64::INFINITY), |b, x| if x.1 < b.1 { x } else { b }).0
        };
        let coarse = search(&mut (0..=28).map(|i| 1.0 + 0.25 * i as f64));
        brush.pressure_exponent = search(&mut (0..=50).map(|i| coarse - 0.25 + 0.01 * i as f64).filter(|&n| n >= 1.0));
    }
    brush.camber_factor = camber_factor(tire, &brush, &loads);
    brush
}

/// One axis's stiffness parameters for `brush`'s patch and cells over
/// `loads`, with the linear mode taking `share` (beta_l at Fz0).
fn axis_stiffness(tire: &Tire, brush: &Brush, loads: &[f64], axis: usize, share: f64) -> AxisStiffness {
    let mf = &tire.mf;
    let a = |fz: f64| brush.patch_length_factor * tire.contact_half_length(fz);
    let target = |fz: f64| if axis == 0 { mf.slip_stiffness(fz) } else { mf.cornering_stiffness(fz, 0.0) };
    fit_stiffness(&target, &a, mf.nominal_load, loads, brush.elements, share)
}

pub(crate) fn set_axis(b: &mut Brush, axis: usize, s: AxisStiffness) {
    if axis == 0 {
        (b.stiffness_x, b.stretch_stiffness, b.bending_stiffness_x) = (s.c_p, s.linear, s.bending);
    } else {
        (b.stiffness_y, b.twist_stiffness, b.bending_stiffness_y) = (s.c_p, s.linear, s.bending);
    }
}

/// The fit's cost of `brush` with pressure exponent `n` over `loads`.
fn exponent_cost(tire: &Tire, brush: &Brush, loads: &[f64], n: f64) -> f64 {
    let (rms, max) = shape_error(tire, &Brush { pressure_exponent: n, ..*brush }, loads);
    fit_cost(rms, max)
}

/// The camber factor matching the MF's camber thrust at zero slip over
/// `loads` and `FIT_CAMBERS_DEG`: the brush's thrust is linear in it
/// (adhesion), so the geometric mean of the MF's over the brush's at a
/// factor of one (0 when the MF has no camber thrust).
fn camber_factor(tire: &Tire, brush: &Brush, loads: &[f64]) -> f64 {
    let unit = Brush { camber_factor: 1.0, ..*brush };
    let mut logs = Vec::new();
    for &fz in loads {
        for deg in FIT_CAMBERS_DEG {
            let (brush_fy, mf_fy) = camber_thrust(tire, &unit, fz, deg.to_radians());
            if brush_fy > 0.0 && mf_fy > 0.0 {
                logs.push((mf_fy / brush_fy).ln());
            }
        }
    }
    if logs.is_empty() { 0.0 } else { (logs.iter().sum::<f64>() / logs.len() as f64).exp() }
}

/// `brush` without its friction law: constant mu_x, mu_y (what the
/// geometry is fitted on).
pub fn constant_mu(brush: &Brush) -> Brush {
    Brush { friction: None, ..*brush }
}

/// Peak of the brush's steady-state force in pure slip at road speed
/// `speed` [m/s] and surface temperature `temperature` [K]: lateral (over
/// slip angle) or longitudinal (over driving slip ratio). Returns (slip,
/// force).
pub fn brush_peak(brush: &Brush, half_length: f64, fz: f64, lateral: bool, speed: f64, temperature: f64) -> (f64, f64) {
    let force = |slip: f64| {
        if lateral {
            brush.steady_state_at(fz, half_length, 0.0, slip, 1.0, speed, temperature).forces.fy
        } else {
            brush.steady_state_at(fz, half_length, slip, 0.0, 1.0, speed, temperature).forces.fx
        }
    };
    let (step, steps) = if lateral { (0.5f64.to_radians(), 40) } else { (0.01, 40) };
    let (mut best, mut best_f) = (0.0, 0.0);
    for i in 1..=steps {
        let x = step * i as f64;
        let f = force(x);
        if f > best_f {
            (best, best_f) = (x, f);
        }
    }
    // Golden section in the bracket around the best sample.
    let (mut lo, mut hi) = ((best - step).max(0.0), best + step);
    let g = 0.5 * (5f64.sqrt() - 1.0);
    let (mut x1, mut x2) = (hi - g * (hi - lo), lo + g * (hi - lo));
    let (mut f1, mut f2) = (force(x1), force(x2));
    for _ in 0..16 {
        if f1 > f2 {
            hi = x2;
            (x2, f2) = (x1, f1);
            x1 = hi - g * (hi - lo);
            f1 = force(x1);
        } else {
            lo = x1;
            (x1, f1) = (x2, f2);
            x2 = lo + g * (hi - lo);
            f2 = force(x2);
        }
    }
    let (x, f) = if f1 > f2 { (x1, f1) } else { (x2, f2) };
    if f >= best_f { (x, f) } else { (best, best_f) }
}

/// With a friction law: scale mu_x, mu_y so that the brush's peak forces
/// at the nominal load (reference speed and temperature) are the MF's.
/// The flash temperature depends on the friction, so the scale is iterated.
pub fn calibrate_friction(tire: &Tire, brush: &Brush) -> Brush {
    let Some(law) = brush.friction else { return *brush };
    let mf = &tire.mf;
    let fz = mf.nominal_load;
    let a = brush.patch_length_factor * tire.contact_half_length(fz);
    let (speed, temperature) = (law.reference_speed, law.reference_temperature());
    let targets = (mf.peak_longitudinal(fz, 0.0), mf.peak_lateral(fz, 0.0));
    let mut b = *brush;
    for _ in 0..6 {
        let fx = brush_peak(&b, a, fz, false, speed, temperature).1;
        let fy = brush_peak(&b, a, fz, true, speed, temperature).1;
        b.friction_x *= targets.0 / fx;
        b.friction_y *= targets.1 / fy;
        if (targets.0 / fx - 1.0).abs() < 1e-4 && (targets.1 / fy - 1.0).abs() < 1e-4 {
            break;
        }
    }
    b
}

/// Peak force of the brush at load `fz` against surface temperature
/// (`temperatures` in degC): (temperature, peak force), lateral or
/// longitudinal, at road speed `speed`.
pub fn temperature_curve(tire: &Tire, brush: &Brush, fz: f64, lateral: bool, speed: f64, temperatures: &[f64]) -> Vec<(f64, f64)> {
    let a = brush.patch_length_factor * tire.contact_half_length(fz);
    temperatures.iter().map(|&tc| (tc, brush_peak(brush, a, fz, lateral, speed, tc + ZERO_CELSIUS).1)).collect()
}

/// Linear interpolation in a table of (x, y), x ascending, held at the ends.
pub fn interpolate(table: &[(f64, f64)], x: f64) -> f64 {
    let i = table.partition_point(|p| p.0 < x);
    if i == 0 {
        return table[0].1;
    }
    if i == table.len() {
        return table[i - 1].1;
    }
    let (a, b) = (table[i - 1], table[i]);
    a.1 + (b.1 - a.1) * (x - a.0) / (b.0 - a.0)
}

/// The working range of a curve of (temperature, peak force): where the
/// force is within 3 % of its peak (Pirelli's definition). Returns (peak
/// temperature, low end, high end), the ends interpolated; an end that does
/// not fall off within the curve is its first or last temperature.
pub fn working_range(curve: &[(f64, f64)]) -> (f64, f64, f64) {
    let i = (0..curve.len()).fold(0, |b, j| if curve[j].1 > curve[b].1 { j } else { b });
    let floor = 0.97 * curve[i].1;
    let crossing = |j: usize, inner: usize| {
        let (a, b) = (curve[j], curve[inner]);
        a.0 + (b.0 - a.0) * (floor - a.1) / (b.1 - a.1)
    };
    let lo = (0..i).rev().find(|&j| curve[j].1 < floor).map_or(curve[0].0, |j| crossing(j, j + 1));
    let hi = (i + 1..curve.len()).find(|&j| curve[j].1 < floor).map_or(curve[curve.len() - 1].0, |j| crossing(j, j - 1));
    (curve[i].0, lo, hi)
}

/// Temperatures [degC] a working range is looked for in, around `centre`.
pub fn sweep_temperatures(centre: f64) -> Vec<f64> {
    (0..=50).map(|i| centre - 50.0 + 2.0 * i as f64).collect()
}

/// The lateral working range (`working_range`) of `brush` at the nominal
/// load and the law's reference speed, searched around its reference
/// temperature.
pub fn lateral_working_range(tire: &Tire, brush: &Brush) -> (f64, f64, f64) {
    let law = brush.friction.expect("a friction law");
    let temps = sweep_temperatures(law.reference_temperature_c);
    working_range(&temperature_curve(tire, brush, tire.mf.nominal_load, true, law.reference_speed, &temps))
}

/// With a friction law: the glass transition temperature that centres the
/// lateral working range on the law's reference temperature (the WLF shift
/// moves the whole window with T_g), with mu_x, mu_y calibrated to the MF
/// peaks there.
pub fn centre_window(tire: &Tire, brush: &Brush) -> Brush {
    let Some(mut law) = brush.friction else { return *brush };
    let mut b = calibrate_friction(tire, brush);
    for _ in 0..6 {
        let (_, lo, hi) = lateral_working_range(tire, &b);
        let off = law.reference_temperature_c - 0.5 * (lo + hi);
        if off.abs() < 0.05 {
            break;
        }
        law.glass_temperature_c += off;
        b = calibrate_friction(tire, &Brush { friction: Some(law), ..b });
    }
    b
}

#[cfg(test)]
mod tests {
    use super::*;

    const FRONT: &str = include_str!("../../../data/tires/ff1600_front_placeholder.toml");
    const REAR: &str = include_str!("../../../data/tires/ff1600_rear_placeholder.toml");
    const AV21_FRONT: &str = include_str!("../../../data/tires/av21_front.toml");
    const AV21_REAR: &str = include_str!("../../../data/tires/av21_rear.toml");

    /// Each tire with the top of its fitted load range: the FF1600's 2 x
    /// Fz0, the AV-21's (downforce) 3 x.
    const TIRES: [(&str, f64); 4] = [(FRONT, 2.0), (REAR, 2.0), (AV21_FRONT, 3.0), (AV21_REAR, 3.0)];

    /// The tires' `[brush]` sections match their MF curves' shape and
    /// stiffness up to the peaks at every load of their range: RMS within
    /// 5 % and every point within 8 % of the peak force, with the brush's
    /// peak scaled to the MF's at each load (measured, worst load: FF1600 on
    /// its friction law 3.1 % / 6.0 %, on constant mu 3.2 % / 5.7 %; AV-21,
    /// constant mu, 3.9 % / 7.2 %). The friction law's load dependence is
    /// deliberately steeper than the MF's (APE-168): absolute errors are
    /// reported by the tire rig.
    #[test]
    fn brushes_match_their_magic_formula_over_their_loads() {
        for (data, max_load) in TIRES {
            let tire = Tire::from_toml_str(data).unwrap();
            let brush = tire.brush.expect("a [brush] section");
            for fz in fit_loads(&tire, max_load) {
                let e = compare_shape(&tire, &brush, fz);
                assert!(e.rms() < TOLERANCE_RMS && e.max() < TOLERANCE_MAX, "{fz} N: {e:?}");
            }
        }
    }

    /// The files hold the fit (rounded), checked piece by piece: the mix of
    /// the base modes is one the fit tries and the stiffness law gives the
    /// rest, friction is the MF peak at Fz0 (with a friction law: its scale
    /// calibrated to it), the pressure exponent is a minimum of the fit's
    /// cost, and the camber factor its own fit (the geometry on constant mu).
    /// `refit_reproduces_the_files` runs the whole fit.
    #[test]
    fn tire_files_hold_the_fit() {
        let close = |file: f64, fit: f64| (file - fit).abs() <= 0.01 * fit.abs();
        for (data, max_load) in TIRES {
            let tire = Tire::from_toml_str(data).unwrap();
            let with_law = tire.brush.unwrap();
            let fz0 = tire.mf.nominal_load;
            if with_law.friction.is_some() {
                let calibrated = calibrate_friction(&tire, &with_law);
                assert!((calibrated.friction_x / with_law.friction_x - 1.0).abs() < 0.005, "{} vs {}", calibrated.friction_x, with_law.friction_x);
                assert!((calibrated.friction_y / with_law.friction_y - 1.0).abs() < 0.005, "{} vs {}", calibrated.friction_y, with_law.friction_y);
            } else {
                assert!(close(with_law.friction_x, tire.mf.peak_longitudinal(fz0, 0.0) / fz0));
                assert!(close(with_law.friction_y, tire.mf.peak_lateral(fz0, 0.0) / fz0));
            }
            // The geometry, as fitted: constant mu at the MF peaks.
            let brush = Brush {
                friction_x: tire.mf.peak_longitudinal(fz0, 0.0) / fz0,
                friction_y: tire.mf.peak_lateral(fz0, 0.0) / fz0,
                ..constant_mu(&with_law)
            };
            let loads = fit_loads(&tire, max_load);
            let beta = brush.shape_compliance(tire.brush_half_length(fz0));
            for (axis, b) in beta.iter().enumerate() {
                let share = LINEAR_SHARES.into_iter().find(|s| (s - b[0]).abs() < 0.005).expect("a share the fit tries");
                let s = axis_stiffness(&tire, &brush, &loads, axis, share);
                let file = if axis == 0 {
                    (brush.stiffness_x, brush.stretch_stiffness, brush.bending_stiffness_x)
                } else {
                    (brush.stiffness_y, brush.twist_stiffness, brush.bending_stiffness_y)
                };
                assert!(close(file.0, s.c_p), "axis {axis}: c_p {} vs {}", file.0, s.c_p);
                for (f, k) in [(file.1, s.linear), (file.2, s.bending)] {
                    assert!(f.is_some() == k.is_some() && close(f.unwrap_or(0.0), k.unwrap_or(0.0)), "axis {axis}: {f:?} vs {k:?}");
                }
            }
            let n = brush.pressure_exponent;
            let at = exponent_cost(&tire, &brush, &loads, n);
            for other in [n - 0.03, n + 0.03] {
                assert!(at <= exponent_cost(&tire, &brush, &loads, other) * 1.001, "pressure exponent {n} not a minimum");
            }
            assert!(close(brush.camber_factor, camber_factor(&tire, &brush, &loads)));
        }
    }

    /// The whole fit reproduces the files. About a second per tire in a
    /// release build, minutes in debug: `cargo test --release -p apex-tire`.
    #[test]
    #[cfg_attr(debug_assertions, ignore = "slow in debug builds: run with --release")]
    fn refit_reproduces_the_files() {
        for (data, max_load) in TIRES {
            let tire = Tire::from_toml_str(data).unwrap();
            let brush = tire.brush.unwrap();
            let fitted = fit(&tire, brush.patch_length_factor, brush.elements, max_load);
            let pairs = [
                (brush.stiffness_x, fitted.stiffness_x),
                (brush.stiffness_y, fitted.stiffness_y),
                (brush.friction_x, fitted.friction_x),
                (brush.friction_y, fitted.friction_y),
                (brush.pressure_exponent, fitted.pressure_exponent),
                (brush.stretch_stiffness.unwrap_or(0.0), fitted.stretch_stiffness.unwrap_or(0.0)),
                (brush.twist_stiffness.unwrap_or(0.0), fitted.twist_stiffness.unwrap_or(0.0)),
                (brush.bending_stiffness_x.unwrap_or(0.0), fitted.bending_stiffness_x.unwrap_or(0.0)),
                (brush.bending_stiffness_y.unwrap_or(0.0), fitted.bending_stiffness_y.unwrap_or(0.0)),
                (brush.camber_factor, fitted.camber_factor),
            ];
            for (file, fit) in pairs {
                assert!((file - fit).abs() <= 0.01 * fit.abs(), "file {file} vs fit {fit}");
            }
            // The friction law's T_g, to the 0.1 K the file holds it to.
            if let (Some(file), Some(fit)) = (brush.friction, fitted.friction) {
                assert!((file.glass_temperature_c - fit.glass_temperature_c).abs() < 0.1, "T_g {} vs fit {}", file.glass_temperature_c, fit.glass_temperature_c);
            }
        }
    }

    /// The fitted law follows the MF's Kx(Fz) and Ky(Fz), which saturate
    /// (Ky peaks at 2 x Fz0 here), within 5 % from 0.5 to 2 x Fz0 (measured
    /// within 2.6 %), where the rigid-base brush (C linear in Fz, the
    /// APE-167 model) is 60 % off at 2 x Fz0. C per newton of load falls,
    /// and C_y peaks.
    #[test]
    fn slip_stiffness_saturates_with_load_like_the_magic_formula() {
        for data in [FRONT, REAR] {
            let tire = Tire::from_toml_str(data).unwrap();
            let brush = tire.brush.unwrap();
            for fz in fit_loads(&tire, 2.0) {
                let e = compare(&tire, &brush, fz);
                assert!(e.stiffness_x.abs() < 0.05 && e.stiffness_y.abs() < 0.05, "{fz} N: {e:?}");
            }
            // The APE-167 fit: rigid base, C = 2 c_p a^2 the MF's at Fz0.
            let fz0 = tire.mf.nominal_load;
            let a0 = tire.brush_half_length(fz0);
            let rigid = Brush {
                stiffness_x: tire.mf.slip_stiffness(fz0) / (2.0 * a0 * a0),
                stiffness_y: tire.mf.cornering_stiffness(fz0, 0.0) / (2.0 * a0 * a0),
                stretch_stiffness: None,
                twist_stiffness: None,
                bending_stiffness_x: None,
                bending_stiffness_y: None,
                ..brush
            };
            assert!(compare(&tire, &rigid, 2.0 * fz0).stiffness_y > 0.5, "rigid base: C_y linear in Fz");
            let c = |fz: f64| brush.effective_slip_stiffness(tire.brush_half_length(fz));
            for ax in 0..2 {
                assert!(c(2.0 * fz0)[ax] / (2.0 * fz0) < c(fz0)[ax] / fz0 && c(fz0)[ax] / fz0 < c(0.5 * fz0)[ax] / (0.5 * fz0));
            }
            assert!(c(4.0 * fz0)[1] < c(2.5 * fz0)[1], "C_y peaks");
        }
    }

    /// Camber thrust at zero slip leans with the wheel (the MF's sign) from
    /// 1 to 3 deg either way at every load, matches the MF's within 5 % at
    /// the FF1600's nominal load (10 % for the AV-21, whose fit centres on
    /// 1.2 x Fz0), and within 30 % over the load range: the brush's grows
    /// as a^3 / (1 + beta_b) (about Fz^1.3), the MF's as Fz (pvy3 only).
    #[test]
    fn camber_thrust_follows_the_magic_formula() {
        for (data, max_load, at_nominal) in [(FRONT, 2.0, 0.05), (AV21_FRONT, 3.0, 0.1)] {
            let tire = Tire::from_toml_str(data).unwrap();
            let brush = tire.brush.unwrap();
            for fz in fit_loads(&tire, max_load) {
                for deg in [-3.0, -2.0, -1.0, 1.0, 2.0, 3.0] {
                    let (b, m) = camber_thrust(&tire, &brush, fz, f64::to_radians(deg));
                    assert!(b * m > 0.0 && b * deg > 0.0, "{fz} N {deg} deg: brush {b} MF {m}");
                    let limit = if fz == tire.mf.nominal_load { at_nominal } else { 0.3 };
                    assert!((b / m - 1.0).abs() < limit, "{fz} N {deg} deg: brush {b} MF {m}");
                }
            }
        }
    }

    /// The friction law's temperature window and load sensitivity (APE-168):
    /// the peak force within 3 % of its peak over a 25 - 30 K working range
    /// centred on the validated optimum (Pirelli's definition), falling off
    /// more steeply on the cold side; the peak mu at the optimum the MF's;
    /// peak mu falling ~12 % per doubling of load (the literature's, more
    /// than the MF placeholder's ~6 %).
    #[test]
    fn ff1600_friction_law_window_and_load() {
        for data in [FRONT, REAR] {
            let tire = Tire::from_toml_str(data).unwrap();
            let brush = tire.brush.expect("a [brush] section");
            let law = brush.friction.expect("a friction law");
            let fz = tire.mf.nominal_load;
            let temps = sweep_temperatures(law.reference_temperature_c);
            let curve = temperature_curve(&tire, &brush, fz, true, law.reference_speed, &temps);
            let (peak, lo, hi) = working_range(&curve);
            let centre = 0.5 * (lo + hi);
            assert!((25.0..=30.0).contains(&(hi - lo)), "working range {lo:.1} - {hi:.1} degC");
            assert!((centre - law.reference_temperature_c).abs() < 1.0, "centred at {centre:.1} degC");
            let rel = |d: f64| interpolate(&curve, centre + d) / interpolate(&curve, peak);
            assert!(rel(-25.0) < rel(25.0) && rel(-45.0) < rel(45.0), "cold side {} {} vs hot {} {}", rel(-25.0), rel(-45.0), rel(25.0), rel(45.0));
            // Not a cliff: a tire at 20 degC still grips.
            assert!(rel(20.0 - centre) > 0.6, "{} at 20 degC", rel(20.0 - centre));
            let mu = |f: f64| brush_peak(&brush, tire.brush_half_length(f * fz), f * fz, true, law.reference_speed, law.reference_temperature()).1 / (f * fz);
            let (m0, m1, m2) = (mu(0.5), mu(1.0), mu(2.0));
            assert!((m1 / tire.mf.peak_lateral(fz, 0.0) * fz - 1.0).abs() < 0.005, "peak mu {m1} at Fz0");
            for fall in [1.0 - m1 / m0, 1.0 - m2 / m1] {
                assert!((0.10..0.14).contains(&fall), "{m0} {m1} {m2}: {fall} per doubling");
            }
        }
    }
}
