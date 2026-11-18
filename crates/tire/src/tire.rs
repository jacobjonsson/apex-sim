//! A complete tire: steady-state force model plus the structural properties
//! (stiffnesses, radii) that the transient and wheel models need.

// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

use crate::brush::Brush;
use crate::mf::{MagicFormula, ParamError};
use crate::targets::Targets;
use crate::thermal::Thermal;
use serde::Deserialize;

/// Structural tire properties, the `[structure]` section of a tire file.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Structure {
    /// Radial stiffness [N/m]: sets loaded and rolling radius.
    pub vertical_stiffness: f64,
    /// Longitudinal carcass stiffness [N/m]: contact patch vs rim.
    pub longitudinal_carcass_stiffness: f64,
    /// Lateral carcass stiffness [N/m].
    pub lateral_carcass_stiffness: f64,
    /// Rolling resistance coefficient [-] (resisting moment / (Fz * R_loaded)),
    /// at a standstill: see [`Self::rolling_resistance_at`].
    pub rolling_resistance: f64,
    /// Growth of the rolling resistance coefficient with speed [s^2/m^2]:
    /// `rolling_resistance + rolling_resistance_speed v^2` (APE-383, the
    /// form of Wong's fits to measured car tires). 0 when absent.
    #[serde(default)]
    pub rolling_resistance_speed: f64,
    /// Carcass hysteresis from the horizontal forces, relative to the
    /// vertical load's [-] (APE-383): the rolling loss works on
    /// `Fz + k (|Fx| + |Fy|)` (Kelly & Sharp's carcass damping heat;
    /// Tremlett & Limebeer's k1 = k2 = 0.1 x k3). 0 when absent.
    #[serde(default)]
    pub hysteresis_force_share: f64,
    /// Torsional stiffness of the contact patch about the vertical [N m/rad].
    pub torsional_stiffness: f64,
    /// Torsional damping of the contact patch [N m s/rad].
    pub torsional_damping: f64,
    /// Equivalent contact-patch radius for bore (twisting) friction [m]:
    /// the patch can resist at most (2/3) mu Fz r before it spins on the spot.
    pub patch_radius: f64,
    /// Tread width [m], for track limits (is any of the tire still on the
    /// track?). Optional: 0 treats the tire as a point at the patch centre.
    #[serde(default)]
    pub tread_width: f64,
}

impl Structure {
    pub fn validate(&self) -> Result<(), String> {
        let checks = [
            (self.vertical_stiffness > 0.0, "structure.vertical_stiffness must be > 0"),
            (self.longitudinal_carcass_stiffness > 0.0, "structure.longitudinal_carcass_stiffness must be > 0"),
            (self.lateral_carcass_stiffness > 0.0, "structure.lateral_carcass_stiffness must be > 0"),
            (self.rolling_resistance >= 0.0, "structure.rolling_resistance must be >= 0"),
            (self.rolling_resistance_speed >= 0.0, "structure.rolling_resistance_speed must be >= 0"),
            (self.hysteresis_force_share >= 0.0, "structure.hysteresis_force_share must be >= 0"),
            (self.torsional_stiffness > 0.0, "structure.torsional_stiffness must be > 0"),
            (self.torsional_damping >= 0.0, "structure.torsional_damping must be >= 0"),
            (self.patch_radius > 0.0, "structure.patch_radius must be > 0"),
            (self.tread_width >= 0.0, "structure.tread_width must be >= 0"),
        ];
        match checks.iter().find(|(ok, _)| !ok) {
            Some((_, msg)) => Err((*msg).to_owned()),
            None => Ok(()),
        }
    }

    /// Rolling resistance coefficient at `speed` over the ground [m/s] [-],
    /// on the vertical load alone.
    pub fn rolling_resistance_at(&self, speed: f64) -> f64 {
        self.rolling_resistance + self.rolling_resistance_speed * speed * speed
    }

    /// The load the rolling hysteresis works on [N]: `Fz + k (|Fx| + |Fy|)`
    /// with `k` = `hysteresis_force_share`, the horizontal part faded in
    /// over the first [`HYSTERESIS_FADE_SPEED`] of rolling (a tire at rest
    /// cycles no rubber); zero off the ground.
    pub fn hysteresis_load(&self, fx: f64, fy: f64, fz: f64, speed: f64) -> f64 {
        if fz <= 0.0 {
            return 0.0;
        }
        let fade = (speed.abs() / HYSTERESIS_FADE_SPEED).min(1.0);
        fz + fade * self.hysteresis_force_share * (fx.abs() + fy.abs())
    }
}

/// Speed over which the horizontal forces' share of the rolling
/// hysteresis fades in from a standstill [m/s] [model].
pub const HYSTERESIS_FADE_SPEED: f64 = 1.0;

/// Axle height above the road [m] of a tire of unloaded radius `r0` on a
/// radial spring `vertical_stiffness` under load `fz`.
pub fn loaded_radius(r0: f64, vertical_stiffness: f64, fz: f64) -> f64 {
    (r0 - fz.max(0.0) / vertical_stiffness).max(0.5 * r0)
}

/// Half the contact-patch length [m] of that tire: a circle pressed flat by
/// its radial deflection, a = sqrt(R0 * deflection).
pub fn flat_half_length(r0: f64, vertical_stiffness: f64, fz: f64) -> f64 {
    (r0 * (r0 - loaded_radius(r0, vertical_stiffness, fz))).max(0.0).sqrt()
}

/// How the tire envelops short road features, the optional `[enveloping]`
/// section of a tire file: Schmeitz's tandem elliptical cams (Pacejka, *Tire
/// and Vehicle Dynamics*, ch. 10). Two cams, `shift` x the contact length
/// apart, slide over the road profile; the effective road height is their
/// mean and the effective slope their difference over the spacing. Each cam
/// is the lower half of a super-ellipse
/// (|x| / a_e)^c_e + (|z| / b_e)^c_e = 1. Names follow the dimensionless
/// TNO .tir `ELLIPS_*` keys (cam lengths relative to the unloaded radius).
/// The defaults are estimates in the range used for car tires, not a fit to
/// the FF1600 tires (that needs cleat or step tests).
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Enveloping {
    /// Cam half-length a_e over the unloaded radius [-] (ELLIPS_LENGTH).
    pub length: f64,
    /// Cam height b_e over the unloaded radius [-] (ELLIPS_HEIGHT).
    pub height: f64,
    /// Super-ellipse exponent c_e [-] (ELLIPS_ORDER); 2 is an ellipse.
    pub order: f64,
    /// Cam spacing l_s over the static contact length 2a [-] (ELLIPS_SHIFT).
    pub shift: f64,
    /// Tallest step the cams are searched for [m] (ELLIPS_MAX_STEP): road
    /// points that could touch a cam only higher up than this are ignored,
    /// which bounds the search length.
    pub max_step: f64,
    /// Target spacing of the road samples along the patch [m] (shrunk so
    /// that both cam centres fall on a sample).
    pub sample_spacing: f64,
}

impl Default for Enveloping {
    fn default() -> Self {
        Self { length: 1.0, height: 1.0, order: 1.8, shift: 0.8, max_step: 0.05, sample_spacing: 0.02 }
    }
}

#[derive(Debug, Clone)]
pub struct Tire {
    pub mf: MagicFormula,
    pub structure: Structure,
    pub enveloping: Enveloping,
    /// Temperatures and pressure (`[thermal]`, optional: defaults are the
    /// FF1600 front tire's estimates).
    pub thermal: Thermal,
    /// Brush model parameters (`[brush]`, optional): tires without it run
    /// on the Magic Formula only.
    pub brush: Option<Brush>,
    /// What the tire is meant to do (`[targets]`, optional; `targets`
    /// module): checked and fitted by the tire rig, not used in driving.
    pub targets: Option<Targets>,
}

/// Floor for relaxation lengths, so zero load never divides by zero.
const MIN_RELAXATION_LENGTH: f64 = 1e-4;

impl Tire {
    /// Parse a tire file: Magic Formula sections plus `[structure]`.
    pub fn from_toml_str(s: &str) -> Result<Self, ParamError> {
        let mut table: toml::Table = s.parse().map_err(ParamError::Parse)?;
        let structure = table
            .remove("structure")
            .ok_or_else(|| ParamError::Invalid("missing [structure] section".into()))?;
        let structure: Structure = structure.try_into().map_err(ParamError::Parse)?;
        let enveloping: Enveloping = match table.remove("enveloping") {
            Some(e) => e.try_into().map_err(ParamError::Parse)?,
            None => Enveloping::default(),
        };
        let thermal: Thermal = match table.remove("thermal") {
            Some(t) => t.try_into().map_err(ParamError::Parse)?,
            None => Thermal::default(),
        };
        thermal.validate().map_err(ParamError::Invalid)?;
        let brush: Option<Brush> = match table.remove("brush") {
            Some(b) => {
                let b: Brush = b.try_into().map_err(ParamError::Parse)?;
                b.validate().map_err(ParamError::Invalid)?;
                Some(b)
            }
            None => None,
        };
        let targets = table.remove("targets").map(Targets::from_value).transpose()?;
        let mf: MagicFormula = toml::Value::Table(table).try_into().map_err(ParamError::Parse)?;
        mf.validate()?;
        let tire = Self { mf, structure, enveloping, thermal, brush, targets };
        tire.validate()?;
        Ok(tire)
    }

    fn validate(&self) -> Result<(), ParamError> {
        self.structure.validate().map_err(ParamError::Invalid)?;
        let checks = [
            (self.enveloping.length > 0.0, "enveloping.length must be > 0"),
            (self.enveloping.height > 0.0, "enveloping.height must be > 0"),
            (self.enveloping.order >= 1.0, "enveloping.order must be >= 1"),
            (self.enveloping.shift >= 0.0, "enveloping.shift must be >= 0"),
            (self.enveloping.max_step > 0.0, "enveloping.max_step must be > 0"),
            (self.enveloping.sample_spacing > 0.0, "enveloping.sample_spacing must be > 0"),
        ];
        for (ok, msg) in checks {
            if !ok {
                return Err(ParamError::Invalid(msg.to_owned()));
            }
        }
        Ok(())
    }

    /// Axle height above the road [m]: unloaded radius minus deflection.
    pub fn loaded_radius(&self, fz: f64) -> f64 {
        loaded_radius(self.mf.unloaded_radius, self.structure.vertical_stiffness, fz)
    }

    /// Effective rolling radius [m]: v = omega * r_e when free rolling. For a
    /// radial-like carcass it sits about a third of the way from the unloaded
    /// to the loaded radius (Pacejka, sec. 9.2).
    pub fn effective_rolling_radius(&self, fz: f64) -> f64 {
        let r0 = self.mf.unloaded_radius;
        r0 - (r0 - self.loaded_radius(fz)) / 3.0
    }

    /// Longitudinal relaxation length [m]: slip stiffness over carcass
    /// stiffness, so it grows with load the way real tires do.
    pub fn relaxation_length_x(&self, fz: f64) -> f64 {
        (self.mf.slip_stiffness(fz) / self.structure.longitudinal_carcass_stiffness).max(MIN_RELAXATION_LENGTH)
    }

    /// Half the contact-patch length [m], from the geometry of a circle
    /// pressed flat by the radial deflection: a = sqrt(R0 * deflection).
    pub fn contact_half_length(&self, fz: f64) -> f64 {
        flat_half_length(self.mf.unloaded_radius, self.structure.vertical_stiffness, fz)
    }

    /// Brush contact-patch half-length [m]: a = c sqrt(R0 delta) with the
    /// `[brush]` patch length factor c (the geometric half-length when the
    /// tire has no brush).
    pub fn brush_half_length(&self, fz: f64) -> f64 {
        self.brush.map_or(1.0, |b| b.patch_length_factor) * self.contact_half_length(fz)
    }

    /// Rolling distance over which contact-patch twist relaxes [m].
    ///
    /// Chosen so the steady moment from turn slip (the wheel heading rotating
    /// while rolling, as in any corner) matches brush theory: moment per unit
    /// path curvature = Ky a^2 / 3. With twist stiffness k and relaxation
    /// length s, the model's steady moment per curvature is k s, hence
    /// s = Ky a^2 / (3 k). That is a couple of centimetres: parking effort
    /// fades within a few cm of rolling and is negligible at speed.
    pub fn twist_relaxation_length(&self, fz: f64, camber: f64) -> f64 {
        let a = self.contact_half_length(fz);
        (self.mf.cornering_stiffness(fz, camber) * a * a / (3.0 * self.structure.torsional_stiffness)).max(1e-4)
    }

    /// Largest moment the contact patch can resist about the vertical before
    /// it slides in rotation (bore torque) [N m]: (2/3) mu Fz r for a disc.
    pub fn max_bore_torque(&self, fz: f64, camber: f64) -> f64 {
        2.0 / 3.0 * self.mf.peak_lateral(fz, camber) * self.structure.patch_radius
    }

    /// Lateral relaxation length [m].
    pub fn relaxation_length_y(&self, fz: f64, camber: f64) -> f64 {
        (self.mf.cornering_stiffness(fz, camber) / self.structure.lateral_carcass_stiffness)
            .max(MIN_RELAXATION_LENGTH)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// APE-383: the rolling loss grows with speed (Wong's v^2 term) and
    /// with the horizontal forces (k (|Fx| + |Fy|) on Fz), the forces'
    /// part only once rolling; nothing off the ground.
    #[test]
    fn rolling_loss_grows_with_speed_and_force() {
        let s = Structure {
            vertical_stiffness: 180e3,
            longitudinal_carcass_stiffness: 350e3,
            lateral_carcass_stiffness: 120e3,
            rolling_resistance: 0.0169,
            rolling_resistance_speed: 2.46e-6,
            hysteresis_force_share: 0.1,
            torsional_stiffness: 1500.0,
            torsional_damping: 50.0,
            patch_radius: 0.035,
            tread_width: 0.15,
        };
        assert_eq!(s.rolling_resistance_at(0.0), 0.0169);
        // Wong: 0.0169 + 0.19e-6 x 150^2 = 0.0212 at 150 km/h.
        assert!((s.rolling_resistance_at(150.0 / 3.6) - 0.0212).abs() < 1e-4);
        assert_eq!(s.hysteresis_load(500.0, -1400.0, 1000.0, 30.0), 1000.0 + 0.1 * 1900.0);
        assert_eq!(s.hysteresis_load(500.0, -1400.0, 1000.0, 0.0), 1000.0);
        assert_eq!(s.hysteresis_load(500.0, -1400.0, 1000.0, 0.5), 1000.0 + 0.05 * 1900.0);
        assert_eq!(s.hysteresis_load(500.0, -1400.0, 0.0, 30.0), 0.0);
    }

    const DATA: &str = include_str!("../../../data/tires/ff1600_front_placeholder.toml");

    #[test]
    fn radii_and_relaxation_lengths_are_plausible() {
        let t = Tire::from_toml_str(DATA).unwrap();
        let fz = t.mf.nominal_load;
        let (r0, rl, re) = (t.mf.unloaded_radius, t.loaded_radius(fz), t.effective_rolling_radius(fz));
        assert!(rl < re && re < r0, "expected R_loaded < R_e < R0: {rl} {re} {r0}");
        let (sx, sy) = (t.relaxation_length_x(fz), t.relaxation_length_y(fz, 0.0));
        assert!((0.05..0.3).contains(&sx), "sigma_x {sx}");
        assert!((0.2..0.6).contains(&sy), "sigma_y {sy}");
        assert!(t.relaxation_length_y(2.0 * fz, 0.0) > sy, "relaxation length grows with load");
    }

    #[test]
    fn enveloping_defaults_and_overrides() {
        // The file spells out the defaults; without the section they apply.
        assert_eq!(Tire::from_toml_str(DATA).unwrap().enveloping, Enveloping::default());
        let (head, rest) = DATA.split_once("[enveloping]").expect("an [enveloping] section");
        let without = format!("{head}{}", &rest[rest.find("\n[").expect("a section after it")..]);
        assert_eq!(Tire::from_toml_str(&without).unwrap().enveloping, Enveloping::default());
        let custom = DATA.replace("shift = 0.8 ", "shift = 0.5 ").replace("order = 1.8 ", "order = 2.0 ");
        let t = Tire::from_toml_str(&custom).unwrap();
        assert_eq!((t.enveloping.shift, t.enveloping.order, t.enveloping.length), (0.5, 2.0, 1.0));
        assert!(Tire::from_toml_str(&DATA.replace("max_step = 0.05 ", "max_step = 0.0 ")).is_err());
        assert!(Tire::from_toml_str(&DATA.replace("shift = 0.8 ", "shfit = 0.8 ")).is_err());
    }

    #[test]
    fn thermal_defaults_and_overrides() {
        // The front file spells out the defaults; without the section they apply.
        assert_eq!(Tire::from_toml_str(DATA).unwrap().thermal, Thermal::default());
        let (head, rest) = DATA.split_once("[thermal]").expect("a [thermal] section");
        let without = format!("{head}{}", &rest[rest.find("\n[").expect("a section after it")..]);
        assert_eq!(Tire::from_toml_str(&without).unwrap().thermal, Thermal::default());
        let custom = DATA.replace("optimum_temperature_c = 65.0", "optimum_temperature_c = 80.0");
        assert_eq!(Tire::from_toml_str(&custom).unwrap().thermal.optimum_temperature_c, 80.0);
        assert!(Tire::from_toml_str(&DATA.replace("slip_heat_share = 0.8", "slip_heat_share = 1.5")).is_err());
        assert!(Tire::from_toml_str(&DATA.replace("hot_window =", "hot_widow =")).is_err());
        let rear = Tire::from_toml_str(include_str!("../../../data/tires/ff1600_rear_placeholder.toml")).unwrap();
        assert!(rear.thermal.carcass_heat_capacity > Thermal::default().carcass_heat_capacity);
    }

    #[test]
    fn missing_structure_is_an_error() {
        let without = DATA.replace("[structure]", "[not_structure]");
        assert!(Tire::from_toml_str(&without).is_err());
    }
}
