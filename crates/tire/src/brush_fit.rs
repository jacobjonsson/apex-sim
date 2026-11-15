//! Tuning the brush to the Magic Formula, which stays the regression oracle
//! until the brush has measured data of its own.
//!
//! The brush's slip stiffnesses and friction are fixed by the MF at the
//! nominal load (C = 2 c_p a^2 is the MF slip / cornering stiffness, mu is
//! the MF peak over Fz); the pressure exponent, which shapes the curve
//! between, is searched to fit the MF curves from zero slip to their peaks.
//! Past the peak the constant-mu brush cannot follow: the MF force falls
//! there and the brush's stays at mu Fz (a sliding-speed dependent friction
//! is APE-168).

use crate::brush::Brush;
use crate::mf::MagicFormula;
use crate::tire::Tire;

/// Samples per curve.
const SAMPLES: usize = 60;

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
fn peak_slip(f: impl Fn(f64) -> f64, limit: f64) -> f64 {
    let n = 2000;
    (1..=n).map(|i| limit * i as f64 / n as f64).fold((0.0, 0.0), |best, s| if f(s).abs() > best.1 { (s, f(s).abs()) } else { best }).0
}

/// Compare `brush` (on `tire`'s patch) with `tire`'s MF at load `fz`, no
/// camber, full grip.
pub fn compare(tire: &Tire, brush: &Brush, fz: f64) -> FitError {
    let mf = &tire.mf;
    let a = brush.patch_length_factor * tire.contact_half_length(fz);
    let mut out = FitError::default();

    let alpha_peak = peak_slip(|al| mf.pure_lateral(fz, al, 0.0), 30f64.to_radians());
    let dy = mf.pure_lateral(fz, alpha_peak, 0.0).abs();
    let (mut sum, mut max): (f64, f64) = (0.0, 0.0);
    for i in 1..=SAMPLES {
        let alpha = alpha_peak * i as f64 / SAMPLES as f64;
        let e = (brush.steady_state(fz, a, 0.0, alpha, 1.0).forces.fy - mf.pure_lateral(fz, alpha, 0.0)) / dy;
        sum += e * e;
        max = max.max(e.abs());
    }
    out.rms_y = (sum / SAMPLES as f64).sqrt();
    out.max_y = max;

    let drive = peak_slip(|k| mf.pure_longitudinal(fz, k, 0.0), 0.8);
    let brake = -peak_slip(|k| mf.pure_longitudinal(fz, -k, 0.0), 0.8);
    let dx = mf.pure_longitudinal(fz, drive, 0.0).abs();
    let (mut sum, mut max): (f64, f64) = (0.0, 0.0);
    for i in 0..=2 * SAMPLES {
        let kappa = brake + (drive - brake) * i as f64 / (2 * SAMPLES) as f64;
        let e = (brush.steady_state(fz, a, kappa, 0.0, 1.0).forces.fx - mf.pure_longitudinal(fz, kappa, 0.0)) / dx;
        sum += e * e;
        max = max.max(e.abs());
    }
    out.rms_x = (sum / (2 * SAMPLES + 1) as f64).sqrt();
    out.max_x = max;

    let alpha = 1e-4;
    let f = brush.steady_state(fz, a, 0.0, alpha, 1.0).forces;
    out.trail = -f.mz / f.fy;
    out.trail_mf = mf.pneumatic_trail(fz, 0.0, 0.0);
    out
}

/// The brush matching `tire`'s MF at its nominal load, for a given patch
/// length factor and cell count, with the pressure exponent searched over
/// 1 ..= 8. Returns it with its error at the nominal load.
pub fn fit(tire: &Tire, patch_length_factor: f64, elements: usize) -> (Brush, FitError) {
    let mf: &MagicFormula = &tire.mf;
    let fz = mf.nominal_load;
    let a = patch_length_factor * tire.contact_half_length(fz);
    let base = Brush {
        elements,
        patch_length_factor,
        pressure_exponent: 2.0,
        stiffness_x: mf.slip_stiffness(fz) / (2.0 * a * a),
        stiffness_y: mf.cornering_stiffness(fz, 0.0) / (2.0 * a * a),
        friction_x: mf.peak_longitudinal(fz, 0.0) / fz,
        friction_y: mf.peak_lateral(fz, 0.0) / fz,
    };
    let mut best = (base, compare(tire, &base, fz));
    for i in 0..=140 {
        let b = Brush { pressure_exponent: 1.0 + 0.05 * i as f64, ..base };
        let e = compare(tire, &b, fz);
        if e.rms() < best.1.rms() {
            best = (b, e);
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    const FRONT: &str = include_str!("../../../data/tires/ff1600_front_placeholder.toml");
    const REAR: &str = include_str!("../../../data/tires/ff1600_rear_placeholder.toml");

    /// The FF1600 tires' `[brush]` sections match their MF curves at the
    /// nominal load up to the peaks: RMS within 5 % and every point within
    /// 8 % of the peak force (measured 4.5 % and 7.2 %: the brush rounds the
    /// approach to the peak more than the MF). Other loads are reported by
    /// the tire rig; the brush's linear load scaling misses the MF's there.
    #[test]
    fn ff1600_brushes_match_their_magic_formula() {
        for data in [FRONT, REAR] {
            let tire = Tire::from_toml_str(data).unwrap();
            let brush = tire.brush.expect("a [brush] section");
            let e = compare(&tire, &brush, tire.mf.nominal_load);
            assert!(e.rms() < 0.05 && e.max() < 0.08, "{e:?}");
            // The file holds the fit (rounded).
            let (fitted, _) = fit(&tire, brush.patch_length_factor, brush.elements);
            for (file, fit) in [
                (brush.stiffness_x, fitted.stiffness_x),
                (brush.stiffness_y, fitted.stiffness_y),
                (brush.friction_x, fitted.friction_x),
                (brush.friction_y, fitted.friction_y),
                (brush.pressure_exponent, fitted.pressure_exponent),
            ] {
                assert!((file / fit - 1.0).abs() < 0.01, "file {file} vs fit {fit}");
            }
        }
    }
}
