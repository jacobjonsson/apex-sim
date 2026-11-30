#![deny(clippy::disallowed_types)]

use apex_core::fmath::PortableMath;
use serde::Deserialize;
use std::f64::consts::FRAC_2_PI;
use std::fmt;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MagicFormula {
    pub nominal_load: f64,
    pub unloaded_radius: f64,
    pub lateral: LateralCoeffs,
    pub longitudinal: LongitudinalCoeffs,
    pub aligning: AligningCoeffs,
    pub combined: CombinedCoeffs,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LateralCoeffs {
    pub pcy1: f64,
    pub pdy1: f64,
    pub pdy2: f64,
    pub pdy3: f64,
    pub pey1: f64,
    pub pey2: f64,
    pub pey3: f64,
    pub pey4: f64,
    pub pky1: f64,
    pub pky2: f64,
    pub pky3: f64,
    pub phy1: f64,
    pub phy2: f64,
    pub phy3: f64,
    pub pvy1: f64,
    pub pvy2: f64,
    pub pvy3: f64,
    pub pvy4: f64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LongitudinalCoeffs {
    pub pcx1: f64,
    pub pdx1: f64,
    pub pdx2: f64,
    pub pdx3: f64,
    pub pex1: f64,
    pub pex2: f64,
    pub pex3: f64,
    pub pex4: f64,
    pub pkx1: f64,
    pub pkx2: f64,
    pub pkx3: f64,
    pub phx1: f64,
    pub phx2: f64,
    pub pvx1: f64,
    pub pvx2: f64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AligningCoeffs {
    pub qbz1: f64,
    pub qbz2: f64,
    pub qbz3: f64,
    pub qbz4: f64,
    pub qbz5: f64,
    pub qbz9: f64,
    pub qbz10: f64,
    pub qcz1: f64,
    pub qdz1: f64,
    pub qdz2: f64,
    pub qdz3: f64,
    pub qdz4: f64,
    pub qdz6: f64,
    pub qdz7: f64,
    pub qdz8: f64,
    pub qdz9: f64,
    pub qez1: f64,
    pub qez2: f64,
    pub qez3: f64,
    pub qez4: f64,
    pub qez5: f64,
    pub qhz1: f64,
    pub qhz2: f64,
    pub qhz3: f64,
    pub qhz4: f64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CombinedCoeffs {
    pub rbx1: f64,
    pub rbx2: f64,
    pub rcx1: f64,
    pub rhx1: f64,
    pub rby1: f64,
    pub rby2: f64,
    pub rby3: f64,
    pub rcy1: f64,
    pub rhy1: f64,
    pub ssz1: f64,
    pub ssz2: f64,
    pub ssz3: f64,
    pub ssz4: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TireInput {
    pub fz: f64,
    pub slip_angle: f64,
    pub slip_ratio: f64,
    pub camber: f64,
    pub grip: f64,
}

impl Default for TireInput {
    fn default() -> Self {
        Self { fz: 0.0, slip_angle: 0.0, slip_ratio: 0.0, camber: 0.0, grip: 1.0 }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TireForces {
    pub fx: f64,
    pub fy: f64,
    pub mz: f64,
}

#[derive(Debug)]
pub enum ParamError {
    Parse(toml::de::Error),
    Invalid(String),
}

impl fmt::Display for ParamError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Parse(e) => write!(f, "tire parameter file: {e}"),
            Self::Invalid(msg) => write!(f, "invalid tire parameters: {msg}"),
        }
    }
}

impl std::error::Error for ParamError {}

#[inline]
fn magic(b: f64, c: f64, d: f64, e: f64, x: f64) -> f64 {
    let bx = b * x;
    d * (c * (bx - e * (bx - bx.patan())).patan()).psin()
}

const EPS: f64 = 1e-9;

#[derive(Debug, Clone, Copy)]
struct LateralEval {
    fy: f64,
    by: f64,
    cy: f64,
    ky: f64,
    shy: f64,
    svy: f64,
}

impl MagicFormula {
    pub fn from_toml_str(s: &str) -> Result<Self, ParamError> {
        let mf: Self = toml::from_str(s).map_err(ParamError::Parse)?;
        mf.validate()?;
        Ok(mf)
    }

    pub fn validate(&self) -> Result<(), ParamError> {
        let checks = [
            (self.nominal_load > 0.0, "nominal_load must be > 0"),
            (self.unloaded_radius > 0.0, "unloaded_radius must be > 0"),
            (self.lateral.pcy1 > 0.0, "lateral.pcy1 must be > 0"),
            (self.lateral.pdy1 > 0.0, "lateral.pdy1 must be > 0"),
            (self.lateral.pky1 > 0.0, "lateral.pky1 must be > 0 (sign convention: positive)"),
            (self.lateral.pky2 > 0.0, "lateral.pky2 must be > 0"),
            (self.longitudinal.pcx1 > 0.0, "longitudinal.pcx1 must be > 0"),
            (self.longitudinal.pdx1 > 0.0, "longitudinal.pdx1 must be > 0"),
            (self.longitudinal.pkx1 > 0.0, "longitudinal.pkx1 must be > 0"),
            (self.aligning.qcz1 > 0.0, "aligning.qcz1 must be > 0"),
            (self.aligning.qdz1 > 0.0, "aligning.qdz1 must be > 0 (positive trail)"),
        ];
        for (ok, msg) in checks {
            if !ok {
                return Err(ParamError::Invalid(msg.to_owned()));
            }
        }
        Ok(())
    }

    #[inline]
    fn dfz(&self, fz: f64) -> f64 {
        (fz - self.nominal_load) / self.nominal_load
    }

    pub fn cornering_stiffness(&self, fz: f64, camber: f64) -> f64 {
        let p = &self.lateral;
        let fz0 = self.nominal_load;
        p.pky1 * fz0 * (2.0 * (fz / (p.pky2 * fz0)).patan()).psin() * (1.0 - p.pky3 * camber.abs())
    }

    pub fn slip_stiffness(&self, fz: f64) -> f64 {
        let p = &self.longitudinal;
        let dfz = self.dfz(fz);
        fz * (p.pkx1 + p.pkx2 * dfz) * (p.pkx3 * dfz).pexp()
    }

    pub fn peak_lateral(&self, fz: f64, gamma: f64) -> f64 {
        let p = &self.lateral;
        ((p.pdy1 + p.pdy2 * self.dfz(fz)) * (1.0 - p.pdy3 * gamma * gamma) * fz).max(0.0)
    }

    pub fn peak_longitudinal(&self, fz: f64, gamma: f64) -> f64 {
        let p = &self.longitudinal;
        ((p.pdx1 + p.pdx2 * self.dfz(fz)) * (1.0 - p.pdx3 * gamma * gamma) * fz).max(0.0)
    }

    fn lateral_eval(&self, fz: f64, alpha: f64, gamma: f64, grip: f64) -> LateralEval {
        let p = &self.lateral;
        let dfz = self.dfz(fz);

        let shy = p.phy1 + p.phy2 * dfz + p.phy3 * gamma;
        let svy = fz * (p.pvy1 + p.pvy2 * dfz + (p.pvy3 + p.pvy4 * dfz) * gamma);
        let alpha_y = alpha + shy;

        let cy = p.pcy1;
        let dy = (p.pdy1 + p.pdy2 * dfz) * (1.0 - p.pdy3 * gamma * gamma) * fz * grip;
        let ey = ((p.pey1 + p.pey2 * dfz) * (1.0 - (p.pey3 + p.pey4 * gamma) * alpha_y.signum()))
            .min(1.0);
        let ky = self.cornering_stiffness(fz, gamma);
        let by = ky / (cy * dy + EPS);

        LateralEval { fy: magic(by, cy, dy, ey, alpha_y) + svy, by, cy, ky, shy, svy }
    }

    pub fn pure_lateral(&self, fz: f64, alpha: f64, gamma: f64) -> f64 {
        if fz <= 0.0 {
            return 0.0;
        }
        self.lateral_eval(fz, alpha, gamma, 1.0).fy
    }

    pub fn pure_longitudinal(&self, fz: f64, kappa: f64, gamma: f64) -> f64 {
        self.longitudinal_eval(fz, kappa, gamma, 1.0)
    }

    fn longitudinal_eval(&self, fz: f64, kappa: f64, gamma: f64, grip: f64) -> f64 {
        if fz <= 0.0 {
            return 0.0;
        }
        let p = &self.longitudinal;
        let dfz = self.dfz(fz);

        let shx = p.phx1 + p.phx2 * dfz;
        let svx = fz * (p.pvx1 + p.pvx2 * dfz);
        let kappa_x = kappa + shx;

        let cx = p.pcx1;
        let dx = (p.pdx1 + p.pdx2 * dfz) * (1.0 - p.pdx3 * gamma * gamma) * fz * grip;
        let ex = ((p.pex1 + p.pex2 * dfz + p.pex3 * dfz * dfz) * (1.0 - p.pex4 * kappa_x.signum()))
            .min(1.0);
        let bx = self.slip_stiffness(fz) / (cx * dx + EPS);

        magic(bx, cx, dx, ex, kappa_x) + svx
    }

    fn trail_shift(&self, dfz: f64, gamma: f64) -> f64 {
        let q = &self.aligning;
        q.qhz1 + q.qhz2 * dfz + (q.qhz3 + q.qhz4 * dfz) * gamma
    }

    fn trail_at(&self, fz: f64, alpha_t: f64, cos_alpha: f64, gamma: f64) -> f64 {
        let q = &self.aligning;
        let dfz = self.dfz(fz);
        let bt = (q.qbz1 + q.qbz2 * dfz + q.qbz3 * dfz * dfz) * (1.0 + q.qbz4 * gamma + q.qbz5 * gamma.abs());
        let ct = q.qcz1;
        let dt = fz
            * (self.unloaded_radius / self.nominal_load)
            * (q.qdz1 + q.qdz2 * dfz)
            * (1.0 + q.qdz3 * gamma + q.qdz4 * gamma * gamma);
        let et = ((q.qez1 + q.qez2 * dfz + q.qez3 * dfz * dfz)
            * (1.0 + (q.qez4 + q.qez5 * gamma) * FRAC_2_PI * (bt * ct * alpha_t).patan()))
        .min(1.0);
        let x = bt * alpha_t;
        dt * (ct * (x - et * (x - x.patan())).patan()).pcos() * cos_alpha
    }

    fn residual_at(&self, fz: f64, alpha_r: f64, cos_alpha: f64, gamma: f64, lat: &LateralEval) -> f64 {
        let q = &self.aligning;
        let dfz = self.dfz(fz);
        let br = q.qbz9 + q.qbz10 * lat.by * lat.cy;
        let dr = fz * self.unloaded_radius * ((q.qdz6 + q.qdz7 * dfz) + (q.qdz8 + q.qdz9 * dfz) * gamma);
        dr * (br * alpha_r).patan().pcos() * cos_alpha
    }

    fn residual_alpha(alpha: f64, lat: &LateralEval) -> f64 {
        alpha + lat.shy + lat.svy / (lat.ky + EPS)
    }

    pub fn pneumatic_trail(&self, fz: f64, alpha: f64, gamma: f64) -> f64 {
        if fz <= 0.0 {
            return 0.0;
        }
        let alpha_t = alpha + self.trail_shift(self.dfz(fz), gamma);
        self.trail_at(fz, alpha_t, alpha.pcos(), gamma)
    }

    pub fn pure_aligning(&self, fz: f64, alpha: f64, gamma: f64) -> f64 {
        if fz <= 0.0 {
            return 0.0;
        }
        let lat = self.lateral_eval(fz, alpha, gamma, 1.0);
        let cos_a = alpha.pcos();
        let alpha_t = alpha + self.trail_shift(self.dfz(fz), gamma);
        -self.trail_at(fz, alpha_t, cos_a, gamma) * lat.fy
            + self.residual_at(fz, Self::residual_alpha(alpha, &lat), cos_a, gamma, &lat)
    }

    pub fn forces(&self, input: &TireInput) -> TireForces {
        apex_core::profile_scope!("tire mf forces");
        let TireInput { fz, slip_angle: alpha, slip_ratio: kappa, camber: gamma, grip } = *input;
        if fz <= 0.0 {
            return TireForces::default();
        }
        let r = &self.combined;
        let dfz = self.dfz(fz);

        let bxa = r.rbx1 * (r.rbx2 * kappa).patan().pcos();
        let gxa = (r.rcx1 * (bxa * (alpha + r.rhx1)).patan()).pcos()
            / (r.rcx1 * (bxa * r.rhx1).patan()).pcos();

        let byk = r.rby1 * (r.rby2 * (alpha - r.rby3)).patan().pcos();
        let gyk = (r.rcy1 * (byk * (kappa + r.rhy1)).patan()).pcos()
            / (r.rcy1 * (byk * r.rhy1).patan()).pcos();

        let lat = self.lateral_eval(fz, alpha, gamma, grip);
        let fx = gxa * self.longitudinal_eval(fz, kappa, gamma, grip);
        let fy = gyk * lat.fy;

        let k2 = (self.slip_stiffness(fz) / (lat.ky + EPS) * kappa).powi(2);
        let alpha_t = alpha + self.trail_shift(dfz, gamma);
        let alpha_r = Self::residual_alpha(alpha, &lat);
        let alpha_t_eq = (alpha_t * alpha_t + k2).sqrt() * alpha_t.signum();
        let alpha_r_eq = (alpha_r * alpha_r + k2).sqrt() * alpha_r.signum();

        let cos_a = alpha.pcos();
        let s = self.unloaded_radius
            * (r.ssz1 + r.ssz2 * (fy / self.nominal_load) + (r.ssz3 + r.ssz4 * dfz) * gamma);
        let mz = -self.trail_at(fz, alpha_t_eq, cos_a, gamma) * fy
            + self.residual_at(fz, alpha_r_eq, cos_a, gamma, &lat)
            + s * fx;

        TireForces { fx, fy, mz }
    }

    pub fn combined_envelope(&self, fz: f64, rays: usize) -> CombinedEnvelope {
        const ALPHA_STEPS: usize = 300;
        const KAPPA_STEPS: usize = 400;
        let alpha_max = 30f64.to_radians();
        let rays = rays.max(1);
        let (dx, dy) = (self.peak_longitudinal(fz, 0.0), self.peak_lateral(fz, 0.0));
        let mut out = CombinedEnvelope {
            fz,
            dx,
            dy,
            rays: (0..rays)
                .map(|i| EnvelopeRay {
                    direction: (i as f64 + 0.5) / rays as f64 * std::f64::consts::PI,
                    ratio: 0.0,
                    force: (0.0, 0.0),
                    slip_angle: 0.0,
                    slip_ratio: 0.0,
                })
                .collect(),
            max_ratio: 0.0,
        };
        if dx <= 0.0 || dy <= 0.0 {
            return out;
        }
        for i in 0..=ALPHA_STEPS {
            let alpha = alpha_max * (i as f64 / ALPHA_STEPS as f64).powi(2);
            for j in 0..=2 * KAPPA_STEPS {
                let u = (j as f64 - KAPPA_STEPS as f64) / KAPPA_STEPS as f64;
                let kappa = u * u.abs();
                let f = self.forces(&TireInput { fz, slip_angle: alpha, slip_ratio: kappa, ..Default::default() });
                let (nx, ny) = (f.fx / dx, f.fy / dy);
                let r = nx.phypot(ny);
                let phi = ny.max(0.0).patan2(nx);
                let k = ((phi / std::f64::consts::PI * rays as f64) as usize).min(rays - 1);
                let ray = &mut out.rays[k];
                if r > ray.ratio {
                    *ray = EnvelopeRay { ratio: r, force: (nx, ny), slip_angle: alpha, slip_ratio: kappa, ..*ray };
                }
                out.max_ratio = out.max_ratio.max(r);
            }
        }
        out
    }
}

#[derive(Debug, Clone)]
pub struct CombinedEnvelope {
    pub fz: f64,
    pub dx: f64,
    pub dy: f64,
    pub rays: Vec<EnvelopeRay>,
    pub max_ratio: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EnvelopeRay {
    pub direction: f64,
    pub ratio: f64,
    pub force: (f64, f64),
    pub slip_angle: f64,
    pub slip_ratio: f64,
}

impl CombinedEnvelope {
    pub fn min_ratio(&self) -> f64 {
        self.rays.iter().map(|r| r.ratio).fold(f64::INFINITY, f64::min)
    }

    pub fn lateral_share_at(&self, fx_share: f64) -> f64 {
        self.rays
            .windows(2)
            .filter_map(|w| {
                let ((x0, y0), (x1, y1)) = (w[0].force, w[1].force);
                let (lo, hi) = (x0.min(x1), x0.max(x1));
                (lo <= fx_share && fx_share <= hi && hi > lo).then(|| y0 + (y1 - y0) * (fx_share - x0) / (x1 - x0))
            })
            .fold(0.0, f64::max)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DATA: &str = include_str!("../../../data/tires/ff1600_front_placeholder.toml");

    fn tire() -> MagicFormula {
        crate::Tire::from_toml_str(DATA).expect("bundled tire data must parse").mf
    }

    fn deg(d: f64) -> f64 {
        d.to_radians()
    }

    fn peak_lateral_mu(t: &MagicFormula, fz: f64) -> f64 {
        (0..=3000).map(|i| t.pure_lateral(fz, deg(i as f64 * 0.01), 0.0).abs() / fz).fold(0.0, f64::max)
    }

    fn argmax_deg(f: impl Fn(f64) -> f64) -> f64 {
        (0..=3000)
            .map(|i| i as f64 * 0.01)
            .map(|a| (a, f(deg(a)).abs()))
            .fold((0.0, 0.0), |best, x| if x.1 > best.1 { x } else { best })
            .0
    }

    #[test]
    fn zero_slip_gives_zero_force_and_moment() {
        let t = tire();
        let f = t.forces(&TireInput { fz: t.nominal_load, ..Default::default() });
        assert!(f.fx.abs() < 1e-9 && f.fy.abs() < 1e-9 && f.mz.abs() < 1e-9, "{f:?}");
    }

    #[test]
    fn grip_scales_peak_but_not_stiffness() {
        let t = tire();
        let fz = t.nominal_load;
        let at = |alpha: f64, grip: f64| t.forces(&TireInput { fz, slip_angle: alpha, grip, ..Default::default() }).fy;
        let peak = |grip: f64| (0..=3000).map(|i| at(deg(i as f64 * 0.01), grip).abs()).fold(0.0, f64::max);
        let ratio = peak(0.6) / peak(1.0);
        assert!((ratio - 0.6).abs() < 0.01, "peak ratio {ratio}");
        let a = deg(0.05);
        let stiffness = |grip: f64| at(a, grip) / a;
        assert!((stiffness(0.6) / stiffness(1.0) - 1.0).abs() < 0.01);
        let px = |grip: f64| {
            (0..=300).map(|i| t.forces(&TireInput { fz, slip_ratio: i as f64 * 0.001, grip, ..Default::default() }).fx).fold(0.0, f64::max)
        };
        assert!((px(0.6) / px(1.0) - 0.6).abs() < 0.01);
    }

    #[test]
    fn no_load_no_force() {
        let t = tire();
        for fz in [0.0, -100.0] {
            let f = t.forces(&TireInput { fz, slip_angle: 0.1, slip_ratio: 0.1, camber: 0.0, grip: 1.0 });
            assert_eq!(f, TireForces::default());
            assert_eq!(t.pure_aligning(fz, 0.1, 0.0), 0.0);
        }
    }

    #[test]
    fn lateral_force_is_odd_without_shifts() {
        let t = tire();
        for a in [1.0, 4.0, 8.0, 20.0] {
            let fz = t.nominal_load;
            let pos = t.pure_lateral(fz, deg(a), 0.0);
            assert!(pos > 0.0, "positive slip angle must give positive Fy");
            assert!((pos + t.pure_lateral(fz, deg(-a), 0.0)).abs() < 1e-9);
        }
    }

    #[test]
    fn peak_friction_matches_d_coefficient_at_nominal_load() {
        let t = tire();
        let mu = peak_lateral_mu(&t, t.nominal_load);
        assert!((mu - t.lateral.pdy1).abs() < 1e-4, "mu = {mu}");
    }

    #[test]
    fn friction_falls_with_load() {
        let t = tire();
        assert!(peak_lateral_mu(&t, 2.0 * t.nominal_load) < peak_lateral_mu(&t, t.nominal_load));
    }

    #[test]
    fn initial_slope_is_cornering_stiffness() {
        let t = tire();
        let fz = 1.3 * t.nominal_load;
        let h = 1e-7;
        let slope = (t.pure_lateral(fz, h, 0.0) - t.pure_lateral(fz, -h, 0.0)) / (2.0 * h);
        let ky = t.cornering_stiffness(fz, 0.0);
        assert!((slope / ky - 1.0).abs() < 1e-5, "slope {slope} vs Ky {ky}");

        let slope_x = (t.pure_longitudinal(fz, h, 0.0) - t.pure_longitudinal(fz, -h, 0.0)) / (2.0 * h);
        let kx = t.slip_stiffness(fz);
        assert!((slope_x / kx - 1.0).abs() < 1e-5, "slope {slope_x} vs Kx {kx}");
    }

    #[test]
    fn combined_slip_reduces_both_forces() {
        let t = tire();
        let fz = t.nominal_load;
        let at = |alpha: f64, kappa: f64| {
            t.forces(&TireInput { fz, slip_angle: alpha, slip_ratio: kappa, camber: 0.0, grip: 1.0 })
        };
        assert!(at(deg(4.0), 0.1).fy < at(deg(4.0), 0.0).fy);
        assert!(at(deg(4.0), 0.1).fx < at(0.0, 0.1).fx);
    }

    #[test]
    fn aligning_moment_is_restoring_and_odd() {
        let t = tire();
        let fz = t.nominal_load;
        for a in [0.5, 2.0, 4.0] {
            let mz = t.pure_aligning(fz, deg(a), 0.0);
            assert!(mz < 0.0, "Mz must oppose positive slip angle, got {mz} at {a} deg");
            assert!((mz + t.pure_aligning(fz, deg(-a), 0.0)).abs() < 1e-9);
        }
    }

    #[test]
    fn initial_aligning_stiffness_is_trail_times_cornering_stiffness() {
        let t = tire();
        let fz = t.nominal_load;
        let h = 1e-7;
        let slope = (t.pure_aligning(fz, h, 0.0) - t.pure_aligning(fz, -h, 0.0)) / (2.0 * h);
        let expected = -t.pneumatic_trail(fz, 0.0, 0.0) * t.cornering_stiffness(fz, 0.0);
        assert!((slope / expected - 1.0).abs() < 1e-5, "slope {slope} vs {expected}");
    }

    #[test]
    fn trail_collapses_and_mz_peaks_before_fy() {
        let t = tire();
        let fz = t.nominal_load;
        let t0 = t.pneumatic_trail(fz, 0.0, 0.0);
        assert!(t0 > 0.01 && t0 < 0.06, "trail at zero slip {t0} m is implausible");
        assert!(t.pneumatic_trail(fz, deg(8.0), 0.0) < 0.3 * t0);

        let mz_peak = argmax_deg(|a| t.pure_aligning(fz, a, 0.0));
        let fy_peak = argmax_deg(|a| t.pure_lateral(fz, a, 0.0));
        assert!(mz_peak < 0.75 * fy_peak, "Mz peak {mz_peak} deg vs Fy peak {fy_peak} deg");
    }

    #[test]
    fn envelope_measures_against_the_pure_slip_peaks() {
        let mut t = tire();
        (t.combined.rbx1, t.combined.rby1) = (0.0, 0.0);
        let e = t.combined_envelope(t.nominal_load, 90);
        assert!((e.max_ratio - 2f64.sqrt()).abs() < 2e-3, "{}", e.max_ratio);
        let (first, last) = (e.rays[0].ratio, e.rays[89].ratio);
        assert!((first - 1.0).abs() < 5e-3 && (last - 1.0).abs() < 5e-3, "{first} {last}");
        assert!((e.lateral_share_at(-0.7) - 1.0).abs() < 5e-3, "{}", e.lateral_share_at(-0.7));
        let across = e.rays.iter().find(|r| (r.direction - std::f64::consts::FRAC_PI_2).abs() < 0.02).unwrap();
        assert!(across.ratio > 1.0, "{across:?}");
    }

    #[test]
    fn bundled_tires_combine_within_the_friction_ellipse() {
        for (name, data) in [
            ("ff1600 front", DATA),
            ("ff1600 rear", include_str!("../../../data/tires/ff1600_rear_placeholder.toml")),
            ("f4 front", include_str!("../../../data/tires/f4_front.toml")),
            ("f4 rear", include_str!("../../../data/tires/f4_rear.toml")),
        ] {
            let t = crate::Tire::from_toml_str(data).unwrap().mf;
            for load in [0.5, 1.0, 2.0] {
                let e = t.combined_envelope(load * t.nominal_load, 90);
                assert!(
                    e.max_ratio <= 1.03 && e.min_ratio() >= 0.97,
                    "{name} at {load} Fz0: envelope {:.3}..{:.3} x the ellipse",
                    e.min_ratio(),
                    e.max_ratio
                );
                let side = e.lateral_share_at(-0.7);
                assert!((side - 0.714).abs() < 0.04, "{name} at {load} Fz0: {side:.3} Dy braking at 0.7 Dx");
            }
        }
    }

    #[test]
    fn combined_weights_stay_in_range_and_forces_fall_smoothly() {
        let t = tire();
        let fz = t.nominal_load;
        for a in [1.0, 3.0, 6.0, 10.0, 20.0] {
            let (alpha, fy0) = (deg(a), t.pure_lateral(fz, deg(a), 0.0));
            let mut prev = fy0;
            for i in 1..=100 {
                let fy = t.forces(&TireInput { fz, slip_angle: alpha, slip_ratio: -0.01 * i as f64, ..Default::default() }).fy;
                assert!(fy > 0.0 && fy <= prev + 1e-9, "Fy {fy} after {prev} at {a} deg, kappa {}", -0.01 * i as f64);
                prev = fy;
            }
        }
        for k in [0.02, 0.05, 0.1, 0.3] {
            let fx0 = t.pure_longitudinal(fz, -k, 0.0);
            let mut prev = fx0;
            for i in 1..=60 {
                let fx = t.forces(&TireInput { fz, slip_angle: deg(0.5 * i as f64), slip_ratio: -k, ..Default::default() }).fx;
                assert!(fx < 0.0 && fx >= prev - 1e-9, "Fx {fx} after {prev} at kappa {k}");
                prev = fx;
            }
        }
    }

    #[test]
    fn longitudinal_slip_unloads_the_steering() {
        let t = tire();
        let fz = t.nominal_load;
        let mz = |kappa: f64| {
            t.forces(&TireInput { fz, slip_angle: deg(3.0), slip_ratio: kappa, camber: 0.0, grip: 1.0 }).mz.abs()
        };
        assert!(mz(-0.15) < 0.5 * mz(0.0), "heavy braking must lighten the steering");
    }
}
