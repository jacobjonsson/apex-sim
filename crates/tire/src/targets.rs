//! Targets: what a tire is meant to do, stated in its own file (APE-198).
//!
//! The optional `[targets]` section of a tire file lists properties of the
//! steady-state tire, each with the value wanted, a tolerance and a source
//! note. `tire-rig report` measures them on the brush (and, for reference,
//! on the Magic Formula when the file has one) and `tire-rig fit` fits the
//! brush's free parameters to them (`target_fit`). Every target is optional.
//!
//! ```toml
//! [targets]
//! provisional = true  # placeholders until sourced targets replace them
//! peak_mu_y = [       # one entry per load [N]
//!   { load = 750.0, value = 1.58, tolerance = 0.04, source = "..." },
//!   { load = 1500.0, value = 1.40, tolerance = 0.02, source = "..." },
//! ]
//! mu_loss_per_doubling = { loads = [750.0, 3000.0], value = 0.12, tolerance = 0.02, source = "..." }
//! working_range_c = { value = [51.0, 79.0], tolerance = 2.0, source = "..." }
//! ```
//!
//! Per load (`load` [N]):
//!
//! - `peak_mu_y`, `peak_mu_x`: peak Fy / Fz over slip angle, peak Fx / Fz
//!   over driving slip ratio [-];
//! - `peak_slip_angle_deg`, `peak_slip_ratio`: where they peak [deg], [-]
//!   (on a plateau, a constant-mu brush in full sliding, where it starts);
//! - `cornering_stiffness`, `slip_stiffness`: dFy/dalpha [N/rad] and
//!   dFx/dkappa [N] at zero slip;
//! - `trail`: pneumatic trail at zero slip [m];
//! - `relaxation_length_y`: lateral relaxation length in the linear range
//!   [m], on the carcass of `[structure]` (`Brush::relaxation_lengths`).
//!   `fit_carcass = true` lets the fit set `lateral_carcass_stiffness`;
//!   otherwise it only suggests a value;
//! - `camber_thrust_per_deg`: Fy at zero slip per degree of camber [N/deg],
//!   from -2 to +2 deg;
//! - `locked_mu`: -Fx / Fz of a locked wheel (slip ratio -1) [-].
//!
//! Single:
//!
//! - `mu_loss_per_doubling`: the fall of peak mu_y per doubling of load
//!   between `loads` [N], 1 - (mu_hi / mu_lo)^(1 / log2(hi / lo)) [-];
//! - `working_range_c`: the surface temperatures between which peak Fy is
//!   within 3 % of its peak (Pirelli's definition) [degC];
//! - `warm_up_c`: the surface temperature at which peak Fy, warming up,
//!   reaches 90 % of its peak [degC].
//!
//! The temperature targets are at the nominal load and need a friction law
//! (`[brush.friction]`): a constant-mu brush has no window and fails them.
//!
//! Everything is measured in steady state, pure slip and no camber (but the
//! camber target), at the friction law's reference speed and surface
//! temperature (a constant-mu brush does not depend on them). A target
//! passes when |measured - value| <= tolerance, in the value's unit.
//!
//! The report and the fit read a tire file through [`TuningTire`], which
//! needs no Magic Formula: a tire can be defined by its patch geometry
//! (`nominal_load`, `unloaded_radius`, `[structure]`), its targets and,
//! optionally, a `[brush]` to start from or a `[brush.friction]` alone (the
//! law's shape, the rest left to the fit). [`Tire`] itself keeps the MF
//! mandatory: it is every car's default model, and the wheel's transient,
//! bore torque and thermal paths read it whichever model drives.

use crate::brush::{Brush, BrushInput, Carcass};
use crate::brush_fit;
use crate::friction::FrictionLaw;
use crate::mf::{MagicFormula, ParamError};
use crate::thermal::ZERO_CELSIUS;
use crate::tire::{flat_half_length, Structure, Tire};
use serde::Deserialize;
use std::fmt::Write as _;

/// A single target: the value wanted, how far off still passes, and where
/// the value comes from.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Target {
    pub value: f64,
    pub tolerance: f64,
    pub source: String,
}

/// A target at a load [N].
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LoadTarget {
    pub load: f64,
    pub value: f64,
    pub tolerance: f64,
    pub source: String,
}

/// The relaxation length at a load [N], and whether the fit may set the
/// lateral carcass stiffness for it.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RelaxationTarget {
    pub load: f64,
    pub value: f64,
    pub tolerance: f64,
    pub source: String,
    #[serde(default)]
    pub fit_carcass: bool,
}

/// The fall of peak mu per doubling of load between two loads [N].
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LossTarget {
    pub loads: [f64; 2],
    pub value: f64,
    pub tolerance: f64,
    pub source: String,
}

/// A range (low, high), each end within the tolerance.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RangeTarget {
    pub value: [f64; 2],
    pub tolerance: f64,
    pub source: String,
}

/// The `[targets]` section of a tire file (module docs).
#[derive(Debug, Clone, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Targets {
    /// Placeholders until sourced targets replace them.
    pub provisional: bool,
    pub peak_mu_y: Vec<LoadTarget>,
    pub peak_mu_x: Vec<LoadTarget>,
    pub peak_slip_angle_deg: Vec<LoadTarget>,
    pub peak_slip_ratio: Vec<LoadTarget>,
    pub cornering_stiffness: Vec<LoadTarget>,
    pub slip_stiffness: Vec<LoadTarget>,
    pub trail: Vec<LoadTarget>,
    pub relaxation_length_y: Vec<RelaxationTarget>,
    pub camber_thrust_per_deg: Vec<LoadTarget>,
    pub locked_mu: Vec<LoadTarget>,
    pub mu_loss_per_doubling: Option<LossTarget>,
    pub working_range_c: Option<RangeTarget>,
    pub warm_up_c: Option<Target>,
}

impl Targets {
    pub fn from_value(value: toml::Value) -> Result<Self, ParamError> {
        let t: Self = value.try_into().map_err(ParamError::Parse)?;
        t.validate().map_err(ParamError::Invalid)?;
        Ok(t)
    }

    pub fn validate(&self) -> Result<(), String> {
        let ok = |name: &str, load: f64, value: f64, tolerance: f64| {
            if !(load > 0.0 && load.is_finite()) {
                Err(format!("targets.{name}: load must be > 0"))
            } else if !value.is_finite() {
                Err(format!("targets.{name}: value must be finite"))
            } else if !(tolerance > 0.0 && tolerance.is_finite()) {
                Err(format!("targets.{name}: tolerance must be > 0"))
            } else {
                Ok(())
            }
        };
        for (name, list) in self.load_lists() {
            for t in list {
                ok(name, t.load, t.value, t.tolerance)?;
            }
        }
        for t in &self.relaxation_length_y {
            ok("relaxation_length_y", t.load, t.value, t.tolerance)?;
        }
        if let Some(t) = &self.mu_loss_per_doubling {
            ok("mu_loss_per_doubling", t.loads[0], t.value, t.tolerance)?;
            if t.loads[1].partial_cmp(&t.loads[0]) != Some(std::cmp::Ordering::Greater) {
                return Err("targets.mu_loss_per_doubling: loads must be [low, high]".into());
            }
        }
        if let Some(t) = &self.working_range_c {
            ok("working_range_c", 1.0, t.value[0], t.tolerance)?;
            if t.value[1].partial_cmp(&t.value[0]) != Some(std::cmp::Ordering::Greater) {
                return Err("targets.working_range_c: value must be [low, high]".into());
            }
        }
        if let Some(t) = &self.warm_up_c {
            ok("warm_up_c", 1.0, t.value, t.tolerance)?;
        }
        Ok(())
    }

    /// The per-load targets but the relaxation length, by name.
    fn load_lists(&self) -> [(&'static str, &[LoadTarget]); 9] {
        [
            ("peak_mu_y", &self.peak_mu_y),
            ("peak_mu_x", &self.peak_mu_x),
            ("peak_slip_angle_deg", &self.peak_slip_angle_deg),
            ("peak_slip_ratio", &self.peak_slip_ratio),
            ("cornering_stiffness", &self.cornering_stiffness),
            ("slip_stiffness", &self.slip_stiffness),
            ("trail", &self.trail),
            ("camber_thrust_per_deg", &self.camber_thrust_per_deg),
            ("locked_mu", &self.locked_mu),
        ]
    }

    pub fn is_empty(&self) -> bool {
        self.load_lists().iter().all(|(_, l)| l.is_empty())
            && self.relaxation_length_y.is_empty()
            && self.mu_loss_per_doubling.is_none()
            && self.working_range_c.is_none()
            && self.warm_up_c.is_none()
    }
}

/// What the report and the fit need from a tire file, which need not have
/// Magic Formula sections (module docs).
#[derive(Debug, Clone)]
pub struct TuningTire {
    /// Reference load [N] (the temperature targets' load).
    pub nominal_load: f64,
    /// Unloaded radius R0 [m].
    pub unloaded_radius: f64,
    pub structure: Structure,
    /// The file's `[brush]`, complete.
    pub brush: Option<Brush>,
    /// A friction law given without the rest of the brush (a `[brush]`
    /// holding only `[brush.friction]` and, optionally, `elements`).
    pub friction: Option<FrictionLaw>,
    /// Cells of such a partial brush.
    pub elements: Option<usize>,
    pub targets: Option<Targets>,
    /// The whole tire, when the file has its Magic Formula.
    pub tire: Option<Tire>,
}

/// Top-level keys a tire file without a Magic Formula may have.
const TARGET_ONLY_KEYS: [&str; 5] = ["nominal_load", "unloaded_radius", "structure", "brush", "targets"];
/// The Magic Formula's sections.
const MF_SECTIONS: [&str; 4] = ["lateral", "longitudinal", "aligning", "combined"];

impl TuningTire {
    /// Read a tire file, with or without its Magic Formula sections.
    pub fn from_toml_str(s: &str) -> Result<Self, ParamError> {
        let mut table: toml::Table = s.parse().map_err(ParamError::Parse)?;
        if MF_SECTIONS.iter().any(|k| table.contains_key(*k)) {
            return Ok(Self::from_tire(&Tire::from_toml_str(s)?));
        }
        if let Some(k) = table.keys().find(|k| !TARGET_ONLY_KEYS.contains(&k.as_str())) {
            return Err(ParamError::Invalid(format!("unknown key {k:?}: a tire without Magic Formula sections has only {TARGET_ONLY_KEYS:?}")));
        }
        let number = |table: &toml::Table, key: &str| {
            table.get(key).and_then(|v| v.as_float().or_else(|| v.as_integer().map(|i| i as f64))).filter(|v| *v > 0.0).ok_or_else(|| ParamError::Invalid(format!("{key} must be a number > 0")))
        };
        let nominal_load = number(&table, "nominal_load")?;
        let unloaded_radius = number(&table, "unloaded_radius")?;
        let structure: Structure = table.remove("structure").ok_or_else(|| ParamError::Invalid("missing [structure] section".into()))?.try_into().map_err(ParamError::Parse)?;
        structure.validate().map_err(ParamError::Invalid)?;
        let targets = table.remove("targets").map(Targets::from_value).transpose()?;
        let (mut brush, mut friction, mut elements) = (None, None, None);
        if let Some(toml::Value::Table(mut b)) = table.remove("brush") {
            if b.keys().all(|k| k == "friction" || k == "elements") {
                elements = b.remove("elements").map(|e| e.try_into::<usize>().map_err(ParamError::Parse)).transpose()?;
                if let Some(f) = b.remove("friction") {
                    let law: FrictionLaw = f.try_into().map_err(ParamError::Parse)?;
                    law.validate().map_err(ParamError::Invalid)?;
                    friction = Some(law);
                }
            } else {
                let full: Brush = toml::Value::Table(b).try_into().map_err(ParamError::Parse)?;
                full.validate().map_err(ParamError::Invalid)?;
                brush = Some(full);
            }
        }
        Ok(Self { nominal_load, unloaded_radius, structure, brush, friction, elements, targets, tire: None })
    }

    pub fn from_tire(tire: &Tire) -> Self {
        Self {
            nominal_load: tire.mf.nominal_load,
            unloaded_radius: tire.mf.unloaded_radius,
            structure: tire.structure.clone(),
            brush: tire.brush,
            friction: None,
            elements: None,
            targets: tire.targets.clone(),
            tire: Some(tire.clone()),
        }
    }

    pub fn mf(&self) -> Option<&MagicFormula> {
        self.tire.as_ref().map(|t| &t.mf)
    }

    /// The brush's contact half-length at load `fz` [m] (`Tire::brush_half_length`).
    pub fn half_length(&self, brush: &Brush, fz: f64) -> f64 {
        brush.patch_length_factor * flat_half_length(self.unloaded_radius, self.structure.vertical_stiffness, fz)
    }

    /// The carcass translation of `[structure]`.
    pub fn carcass(&self) -> Carcass {
        let s = &self.structure;
        Carcass { stiffness_x: s.longitudinal_carcass_stiffness, stiffness_y: s.lateral_carcass_stiffness, damping_x: 0.0, damping_y: 0.0 }
    }
}

// Measurements on the brush.

/// Peak of the brush's steady force in pure slip at its reference speed
/// and temperature, lateral (over slip angle [rad]) or longitudinal (over
/// driving slip ratio): (slip, force [N]). On a plateau (a constant-mu
/// brush in full sliding) the slip where it is first reached (within 1e-6).
pub fn brush_peak(t: &TuningTire, brush: &Brush, fz: f64, lateral: bool) -> (f64, f64) {
    let a = t.half_length(brush, fz);
    let (speed, temperature) = (brush.reference_speed(), brush.reference_temperature());
    let (at, peak) = brush_fit::brush_peak(brush, a, fz, lateral, speed, temperature);
    let force = |s: f64| {
        let (kappa, alpha) = if lateral { (0.0, s) } else { (s, 0.0) };
        let f = brush.steady_state_at(fz, a, kappa, alpha, 1.0, speed, temperature).forces;
        if lateral { f.fy } else { f.fx }
    };
    let floor = peak * (1.0 - 1e-6);
    let (mut lo, mut hi) = (0.0, at);
    for _ in 0..24 {
        let mid = 0.5 * (lo + hi);
        if force(mid) >= floor {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    (hi, peak)
}

/// Slip stiffnesses at zero slip, measured by a small slip (1e-4):
/// (dFx/dkappa [N], dFy/dalpha [N/rad]).
pub fn brush_slip_stiffness(t: &TuningTire, brush: &Brush, fz: f64) -> [f64; 2] {
    let a = t.half_length(brush, fz);
    const SLIP: f64 = 1e-4;
    [brush.steady_state(fz, a, SLIP, 0.0, 1.0).forces.fx / SLIP, brush.steady_state(fz, a, 0.0, SLIP, 1.0).forces.fy / SLIP]
}

/// Pneumatic trail at zero slip [m].
pub fn brush_trail(t: &TuningTire, brush: &Brush, fz: f64) -> f64 {
    let f = brush.steady_state(fz, t.half_length(brush, fz), 0.0, 1e-4, 1.0).forces;
    -f.mz / f.fy
}

/// Lateral relaxation length in the linear range [m], on `t`'s carcass.
pub fn brush_relaxation_y(t: &TuningTire, brush: &Brush, fz: f64) -> f64 {
    brush.relaxation_lengths(t.half_length(brush, fz), &t.carcass())[1]
}

/// Camber thrust at zero slip per degree [N/deg], from -2 to +2 deg.
pub fn brush_camber_per_deg(t: &TuningTire, brush: &Brush, fz: f64) -> f64 {
    let a = t.half_length(brush, fz);
    let fy = |deg: f64| {
        let input = BrushInput { camber: f64::to_radians(deg), radius: t.unloaded_radius, ..brush.reference_input(fz, a, 0.0, 0.0, 1.0) };
        brush.steady(&input).forces.fy
    };
    (fy(2.0) - fy(-2.0)) / 4.0
}

/// -Fx / Fz of a locked wheel [-].
pub fn brush_locked_mu(t: &TuningTire, brush: &Brush, fz: f64) -> f64 {
    -brush.steady_state(fz, t.half_length(brush, fz), -1.0, 0.0, 1.0).forces.fx / fz
}

/// Peak Fy at the nominal load and the law's reference speed against
/// surface temperature, around its reference temperature: (degC, N). Empty
/// without a friction law.
pub fn brush_temperature_curve(t: &TuningTire, brush: &Brush) -> Vec<(f64, f64)> {
    let Some(law) = brush.friction else { return Vec::new() };
    let fz = t.nominal_load;
    let a = t.half_length(brush, fz);
    brush_fit::sweep_temperatures(law.reference_temperature_c)
        .into_iter()
        .map(|tc| (tc, brush_fit::brush_peak(brush, a, fz, true, law.reference_speed, tc + ZERO_CELSIUS).1))
        .collect()
}

/// The fall per doubling of load from mu `lo` at `fz_lo` to `hi` at `fz_hi`.
pub fn loss_per_doubling(fz_lo: f64, lo: f64, fz_hi: f64, hi: f64) -> f64 {
    1.0 - (hi / lo).powf(1.0 / (fz_hi / fz_lo).log2())
}

/// Where a curve of (temperature, grip) first reaches 90 % of its peak
/// coming from the cold side; none if it starts above that.
pub fn warm_up(curve: &[(f64, f64)]) -> Option<f64> {
    let i = (0..curve.len()).fold(0, |b, j| if curve[j].1 > curve[b].1 { j } else { b });
    let floor = 0.9 * curve[i].1;
    (0..i).rev().find(|&j| curve[j].1 < floor).map(|j| {
        let (a, b) = (curve[j], curve[j + 1]);
        a.0 + (b.0 - a.0) * (floor - a.1) / (b.1 - a.1)
    })
}

/// The working range of a curve (`brush_fit::working_range`), none when it
/// does not fall below 97 % on both sides within the curve.
fn working_range(curve: &[(f64, f64)]) -> Option<(f64, f64)> {
    let (_, lo, hi) = brush_fit::working_range(curve);
    (lo > curve[0].0 && hi < curve[curve.len() - 1].0).then_some((lo, hi))
}

// The same on the Magic Formula.

/// Peak of the MF's pure-slip force: (slip, force).
fn mf_peak(mf: &MagicFormula, fz: f64, lateral: bool) -> (f64, f64) {
    if lateral {
        (brush_fit::peak_slip(|al| mf.pure_lateral(fz, al, 0.0), 30f64.to_radians()), mf.peak_lateral(fz, 0.0))
    } else {
        (brush_fit::peak_slip(|k| mf.pure_longitudinal(fz, k, 0.0), 0.8), mf.peak_longitudinal(fz, 0.0))
    }
}

/// The MF's grip against surface temperature (its thermal window), on the
/// temperatures of `brush_temperature_curve` or around its own optimum.
fn mf_temperature_curve(tire: &Tire, brush: Option<&Brush>) -> Vec<(f64, f64)> {
    let centre = brush.and_then(|b| b.friction).map_or(tire.thermal.optimum_temperature_c, |l| l.reference_temperature_c);
    brush_fit::sweep_temperatures(centre).into_iter().map(|tc| (tc, tire.thermal.temperature_grip(tc + ZERO_CELSIUS))).collect()
}

// The report.

/// One target checked: the brush's value (none: it cannot be measured,
/// which fails) and the MF's, for reference.
#[derive(Debug, Clone)]
pub struct Check {
    /// The target's name in the file (with "low" / "high" for a range).
    pub name: String,
    pub unit: &'static str,
    /// Decimals to print values with.
    pub decimals: usize,
    pub load: Option<f64>,
    pub target: f64,
    pub tolerance: f64,
    pub source: String,
    pub brush: Option<f64>,
    pub mf: Option<f64>,
}

impl Check {
    /// Tolerance less the error: >= 0 passes.
    pub fn margin(&self, value: Option<f64>) -> Option<f64> {
        value.map(|v| self.tolerance - (v - self.target).abs())
    }

    pub fn passes(&self) -> bool {
        self.margin(self.brush).is_some_and(|m| m >= 0.0)
    }
}

/// Every target of a tire checked on a brush.
#[derive(Debug, Clone)]
pub struct Report {
    pub checks: Vec<Check>,
    pub provisional: bool,
    /// The brush's reference road speed [m/s] and surface temperature
    /// [degC] (none: constant mu).
    pub speed: f64,
    pub temperature_c: Option<f64>,
    pub nominal_load: f64,
}

impl Report {
    pub fn passed(&self) -> bool {
        self.checks.iter().all(Check::passes)
    }

    pub fn failures(&self) -> usize {
        self.checks.iter().filter(|c| !c.passes()).count()
    }

    /// The report as a table, then the sources.
    pub fn to_text(&self) -> String {
        let mut s = String::new();
        let conditions = match self.temperature_c {
            Some(tc) => format!("friction law at {:.0} m/s, {tc:.0} degC surface", self.speed),
            None => "constant mu".to_owned(),
        };
        let _ = writeln!(s, "steady state, pure slip, no camber; brush on {conditions}; temperature targets at Fz0 {:.0} N", self.nominal_load);
        if self.provisional {
            let _ = writeln!(s, "targets marked PROVISIONAL (placeholders until sourced targets replace them)");
        }
        let _ = writeln!(s, "margin = tolerance - |value - target|: >= 0 passes. The MF column is for reference (not judged).");
        let _ = writeln!(s, "{:<26} {:>7} {:>10} {:>9} {:>10} {:>9} {:>5}   {:>10} {:>9}", "target", "load N", "value", "tol", "brush", "margin", "", "MF", "MF margin");
        let num = |v: Option<f64>, d: usize| v.map_or_else(|| "n/a".to_owned(), |v| format!("{v:.d$}"));
        let signed = |v: Option<f64>, d: usize| v.map_or_else(|| "n/a".to_owned(), |v| format!("{v:+.d$}"));
        for c in &self.checks {
            let d = c.decimals;
            // A survey's rows have no target: values only.
            let survey = c.target.is_nan();
            let finite = |v: Option<f64>| v.filter(|v| v.is_finite());
            let _ = writeln!(
                s,
                "{:<26} {:>7} {:>10} {:>9} {:>10} {:>9} {:>5}   {:>10} {:>9}",
                format!("{} [{}]", c.name, c.unit),
                c.load.map_or_else(|| "-".to_owned(), |l| format!("{l:.0}")),
                num(finite(Some(c.target)), d),
                num(finite(Some(c.tolerance)), d),
                num(c.brush, d),
                signed(finite(c.margin(c.brush)), d),
                if survey { "" } else if c.passes() { "pass" } else { "FAIL" },
                num(c.mf, d),
                signed(finite(c.margin(c.mf)), d),
            );
        }
        if self.checks.iter().all(|c| c.target.is_nan()) {
            let _ = writeln!(s, "no [targets]: what the brush does, at 0.5, 1 and 2 x Fz0 (a start for a [targets] section)");
            return s;
        }
        let total = self.checks.len();
        let _ = writeln!(s, "{} of {total} targets pass{}", total - self.failures(), if self.passed() { "" } else { ": FAILED" });
        let _ = writeln!(s, "\nsources:");
        let mut seen: Vec<&str> = Vec::new();
        for c in &self.checks {
            if !seen.contains(&c.source.as_str()) {
                seen.push(&c.source);
                let names: Vec<String> = self.checks.iter().filter(|o| o.source == c.source).map(|o| o.load.map_or_else(|| o.name.clone(), |l| format!("{} {l:.0} N", o.name))).collect();
                let _ = writeln!(s, "  {}: {}", names.join(", "), c.source);
            }
        }
        s
    }
}

/// Check `brush` on `t` against `t`'s targets (`brush` need not be the
/// file's: the fit reports its own).
pub fn report(t: &TuningTire, brush: &Brush, targets: &Targets) -> Report {
    let mf = t.mf();
    let mut checks = Vec::new();
    let mut peaks: Vec<(f64, bool, (f64, f64))> = Vec::new();
    let mut peak = |fz: f64, lateral: bool| {
        if let Some(p) = peaks.iter().find(|p| p.0 == fz && p.1 == lateral) {
            return p.2;
        }
        let p = brush_peak(t, brush, fz, lateral);
        peaks.push((fz, lateral, p));
        p
    };
    let row = |name: &str, unit: &'static str, decimals: usize, load: Option<f64>, target: f64, tolerance: f64, source: &str| Check {
        name: name.to_owned(),
        unit,
        decimals,
        load,
        target,
        tolerance,
        source: source.to_owned(),
        brush: None,
        mf: None,
    };
    let per_load = |list: &[LoadTarget], name: &str, unit: &'static str, decimals: usize, brush: &mut dyn FnMut(f64) -> f64, mf_value: &dyn Fn(&MagicFormula, f64) -> f64| -> Vec<Check> {
        list.iter()
            .map(|e| Check { brush: Some(brush(e.load)), mf: mf.map(|m| mf_value(m, e.load)), ..row(name, unit, decimals, Some(e.load), e.value, e.tolerance, &e.source) })
            .collect()
    };
    let tg = targets;
    checks.extend(per_load(&tg.peak_mu_y, "peak_mu_y", "-", 3, &mut |fz| peak(fz, true).1 / fz, &|m, fz| m.peak_lateral(fz, 0.0) / fz));
    checks.extend(per_load(&tg.peak_mu_x, "peak_mu_x", "-", 3, &mut |fz| peak(fz, false).1 / fz, &|m, fz| m.peak_longitudinal(fz, 0.0) / fz));
    if let Some(e) = &tg.mu_loss_per_doubling {
        let [lo, hi] = e.loads;
        let brush_loss = loss_per_doubling(lo, peak(lo, true).1 / lo, hi, peak(hi, true).1 / hi);
        let mf_loss = mf.map(|m| loss_per_doubling(lo, m.peak_lateral(lo, 0.0) / lo, hi, m.peak_lateral(hi, 0.0) / hi));
        let name = format!("mu_loss_per_doubling {lo:.0}-{hi:.0} N");
        checks.push(Check { brush: Some(brush_loss), mf: mf_loss, ..row(&name, "-", 3, None, e.value, e.tolerance, &e.source) });
    }
    checks.extend(per_load(&tg.peak_slip_angle_deg, "peak_slip_angle_deg", "deg", 2, &mut |fz| peak(fz, true).0.to_degrees(), &|m, fz| mf_peak(m, fz, true).0.to_degrees()));
    checks.extend(per_load(&tg.peak_slip_ratio, "peak_slip_ratio", "-", 4, &mut |fz| peak(fz, false).0, &|m, fz| mf_peak(m, fz, false).0));
    checks.extend(per_load(&tg.cornering_stiffness, "cornering_stiffness", "N/rad", 0, &mut |fz| brush_slip_stiffness(t, brush, fz)[1], &|m, fz| m.cornering_stiffness(fz, 0.0)));
    checks.extend(per_load(&tg.slip_stiffness, "slip_stiffness", "N", 0, &mut |fz| brush_slip_stiffness(t, brush, fz)[0], &|m, fz| m.slip_stiffness(fz)));
    checks.extend(per_load(&tg.trail, "trail", "m", 4, &mut |fz| brush_trail(t, brush, fz), &|m, fz| m.pneumatic_trail(fz, 0.0, 0.0)));
    for e in &tg.relaxation_length_y {
        let k = t.structure.lateral_carcass_stiffness;
        let mf_value = mf.map(|m| m.cornering_stiffness(e.load, 0.0) / k);
        checks.push(Check { brush: Some(brush_relaxation_y(t, brush, e.load)), mf: mf_value, ..row("relaxation_length_y", "m", 3, Some(e.load), e.value, e.tolerance, &e.source) });
    }
    let mf_camber = |m: &MagicFormula, fz: f64| (m.pure_lateral(fz, 0.0, 2f64.to_radians()) - m.pure_lateral(fz, 0.0, -2f64.to_radians())) / 4.0;
    checks.extend(per_load(&tg.camber_thrust_per_deg, "camber_thrust_per_deg", "N/deg", 2, &mut |fz| brush_camber_per_deg(t, brush, fz), &mf_camber));
    checks.extend(per_load(&tg.locked_mu, "locked_mu", "-", 3, &mut |fz| brush_locked_mu(t, brush, fz), &|m, fz| -m.pure_longitudinal(fz, -1.0, 0.0) / fz));
    if tg.working_range_c.is_some() || tg.warm_up_c.is_some() {
        let curve = brush_temperature_curve(t, brush);
        let mf_curve = t.tire.as_ref().map(|tire| mf_temperature_curve(tire, Some(brush)));
        let range = (!curve.is_empty()).then(|| working_range(&curve)).flatten();
        let mf_range = mf_curve.as_deref().and_then(working_range);
        if let Some(e) = &tg.working_range_c {
            for (i, end) in ["low", "high"].into_iter().enumerate() {
                let pick = |r: (f64, f64)| if i == 0 { r.0 } else { r.1 };
                checks.push(Check { brush: range.map(pick), mf: mf_range.map(pick), ..row(&format!("working_range_c {end}"), "degC", 1, None, e.value[i], e.tolerance, &e.source) });
            }
        }
        if let Some(e) = &tg.warm_up_c {
            let brush_value = (!curve.is_empty()).then(|| warm_up(&curve)).flatten();
            checks.push(Check { brush: brush_value, mf: mf_curve.as_deref().and_then(warm_up), ..row("warm_up_c", "degC", 1, None, e.value, e.tolerance, &e.source) });
        }
    }
    Report {
        checks,
        provisional: tg.provisional,
        speed: brush.reference_speed(),
        temperature_c: brush.friction.map(|l| l.reference_temperature_c),
        nominal_load: t.nominal_load,
    }
}

/// Targets at 0.5, 1 and 2 x Fz0 with no values, to survey a tire that has
/// none yet (`tire-rig report` prints what its brush does): every value
/// and tolerance NaN, so nothing passes.
pub fn survey(t: &TuningTire, with_law: bool) -> Targets {
    let fz0 = t.nominal_load;
    let at = |f: f64| LoadTarget { load: f * fz0, value: f64::NAN, tolerance: f64::NAN, source: "survey: no [targets]".into() };
    let loads = || vec![at(0.5), at(1.0), at(2.0)];
    Targets {
        provisional: false,
        peak_mu_y: loads(),
        peak_mu_x: loads(),
        peak_slip_angle_deg: loads(),
        peak_slip_ratio: loads(),
        cornering_stiffness: loads(),
        slip_stiffness: loads(),
        trail: loads(),
        relaxation_length_y: vec![RelaxationTarget { load: fz0, value: f64::NAN, tolerance: f64::NAN, source: at(1.0).source, fit_carcass: false }],
        camber_thrust_per_deg: loads(),
        locked_mu: loads(),
        mu_loss_per_doubling: Some(LossTarget { loads: [0.5 * fz0, 2.0 * fz0], value: f64::NAN, tolerance: f64::NAN, source: at(1.0).source }),
        working_range_c: with_law.then(|| RangeTarget { value: [f64::NAN; 2], tolerance: f64::NAN, source: at(1.0).source }),
        warm_up_c: with_law.then(|| Target { value: f64::NAN, tolerance: f64::NAN, source: at(1.0).source }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;
    use std::path::PathBuf;

    fn tire_files() -> Vec<(PathBuf, String)> {
        let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data/tires");
        let mut files: Vec<PathBuf> = fs::read_dir(&dir).expect("data/tires").map(|e| e.expect("entry").path()).filter(|p| p.extension().is_some_and(|e| e == "toml")).collect();
        files.sort();
        files.into_iter().map(|p| (p.clone(), fs::read_to_string(&p).expect("readable"))).collect()
    }

    /// Every tire file in data/tires with `[targets]` passes its own report
    /// (APE-198), as `tire-rig report` judges it. Under a second in a debug
    /// build (the temperature sweep, 51 peak searches on the law, most of it).
    #[test]
    fn tire_files_pass_their_targets() {
        let mut checked = 0;
        for (path, text) in tire_files() {
            let t = TuningTire::from_toml_str(&text).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
            let Some(targets) = t.targets.clone() else { continue };
            let brush = t.brush.unwrap_or_else(|| panic!("{}: [targets] without a [brush]", path.display()));
            let r = report(&t, &brush, &targets);
            assert!(r.passed(), "{}:\n{}", path.display(), r.to_text());
            checked += 1;
        }
        assert!(checked >= 4, "the FF1600 and AV-21 tires carry targets");
    }

    const FRONT: &str = include_str!("../../../data/tires/ff1600_front_placeholder.toml");

    #[test]
    fn targets_parse_and_are_optional() {
        let tire = Tire::from_toml_str(FRONT).unwrap();
        let targets = tire.targets.as_ref().expect("the FF1600 front has [targets]");
        assert!(!targets.peak_mu_y.is_empty() && !targets.peak_mu_y[0].source.is_empty());
        // Without the section, and with an empty one.
        let (head, rest) = FRONT.split_once("[targets]").unwrap();
        let without = format!("{head}{}", &rest[rest.find("\n[").unwrap()..]);
        assert!(Tire::from_toml_str(&without).unwrap().targets.is_none());
        assert!(Tire::from_toml_str(&format!("{without}\n[targets]\n")).unwrap().targets.unwrap().is_empty());
        // Every entry needs a value, a tolerance and a source; no stray keys.
        let entry = "\n[targets]\npeak_mu_y = [{ load = 1500.0, value = 1.4, tolerance = 0.02, source = \"x\" }]\n";
        assert!(Tire::from_toml_str(&format!("{without}{entry}")).is_ok());
        for bad in [entry.replace(", source = \"x\"", ""), entry.replace("tolerance = 0.02", "tolerance = 0.0"), entry.replace("value", "valeu"), entry.replace("peak_mu_y", "peak_my_y")] {
            assert!(Tire::from_toml_str(&format!("{without}{bad}")).is_err(), "{bad}");
        }
    }
}
