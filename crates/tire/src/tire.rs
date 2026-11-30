#![deny(clippy::disallowed_types)]

use crate::brush::Brush;
use crate::mf::{MagicFormula, ParamError};
use crate::targets::Targets;
use crate::thermal::Thermal;
use apex_core::fmath::PortableMath;
use apex_core::surface::SurfaceProperties;
use serde::Deserialize;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Structure {
    pub vertical_stiffness: f64,
    pub longitudinal_carcass_stiffness: f64,
    pub lateral_carcass_stiffness: f64,
    pub rolling_resistance: f64,
    #[serde(default)]
    pub rolling_resistance_speed: f64,
    #[serde(default)]
    pub hysteresis_force_share: f64,
    pub torsional_stiffness: f64,
    pub torsional_damping: f64,
    pub patch_radius: f64,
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

    pub fn rolling_resistance_at(&self, speed: f64) -> f64 {
        self.rolling_resistance + self.rolling_resistance_speed * speed * speed
    }

    pub fn hysteresis_load(&self, fx: f64, fy: f64, fz: f64, speed: f64) -> f64 {
        if fz <= 0.0 {
            return 0.0;
        }
        let fade = (speed.abs() / HYSTERESIS_FADE_SPEED).min(1.0);
        fz + fade * self.hysteresis_force_share * (fx.abs() + fy.abs())
    }
}

pub const HYSTERESIS_FADE_SPEED: f64 = 1.0;

pub fn loaded_radius(r0: f64, vertical_stiffness: f64, fz: f64) -> f64 {
    (r0 - fz.max(0.0) / vertical_stiffness).max(0.5 * r0)
}

pub fn flat_half_length(r0: f64, vertical_stiffness: f64, fz: f64) -> f64 {
    (r0 * (r0 - loaded_radius(r0, vertical_stiffness, fz))).max(0.0).sqrt()
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Enveloping {
    pub length: f64,
    pub height: f64,
    pub order: f64,
    pub shift: f64,
    pub max_step: f64,
    pub sample_spacing: f64,
}

impl Default for Enveloping {
    fn default() -> Self {
        Self { length: 1.0, height: 1.0, order: 1.8, shift: 0.8, max_step: 0.05, sample_spacing: 0.02 }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Wet {
    pub loss_scale: f64,
}

impl Default for Wet {
    fn default() -> Self {
        Self { loss_scale: 1.0 }
    }
}

impl Wet {
    pub fn grip_on(&self, surface: &SurfaceProperties) -> f64 {
        surface.grip * surface.wet_grip.ppowf(self.loss_scale - 1.0)
    }
}

#[derive(Debug, Clone)]
pub struct Tire {
    pub mf: MagicFormula,
    pub structure: Structure,
    pub enveloping: Enveloping,
    pub thermal: Thermal,
    pub wet: Wet,
    pub brush: Option<Brush>,
    pub targets: Option<Targets>,
}

const MIN_RELAXATION_LENGTH: f64 = 1e-4;

impl Tire {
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
        let wet: Wet = match table.remove("wet") {
            Some(w) => w.try_into().map_err(ParamError::Parse)?,
            None => Wet::default(),
        };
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
        let tire = Self { mf, structure, enveloping, thermal, wet, brush, targets };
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
            (self.wet.loss_scale >= 0.0 && self.wet.loss_scale.is_finite(), "wet.loss_scale must be >= 0"),
        ];
        for (ok, msg) in checks {
            if !ok {
                return Err(ParamError::Invalid(msg.to_owned()));
            }
        }
        Ok(())
    }

    pub fn loaded_radius(&self, fz: f64) -> f64 {
        loaded_radius(self.mf.unloaded_radius, self.structure.vertical_stiffness, fz)
    }

    pub fn effective_rolling_radius(&self, fz: f64) -> f64 {
        let r0 = self.mf.unloaded_radius;
        r0 - (r0 - self.loaded_radius(fz)) / 3.0
    }

    pub fn relaxation_length_x(&self, fz: f64) -> f64 {
        (self.mf.slip_stiffness(fz) / self.structure.longitudinal_carcass_stiffness).max(MIN_RELAXATION_LENGTH)
    }

    pub fn contact_half_length(&self, fz: f64) -> f64 {
        flat_half_length(self.mf.unloaded_radius, self.structure.vertical_stiffness, fz)
    }

    pub fn brush_half_length(&self, fz: f64) -> f64 {
        self.brush.map_or(1.0, |b| b.patch_length_factor) * self.contact_half_length(fz)
    }

    pub fn twist_relaxation_length(&self, fz: f64, camber: f64) -> f64 {
        let a = self.contact_half_length(fz);
        (self.mf.cornering_stiffness(fz, camber) * a * a / (3.0 * self.structure.torsional_stiffness)).max(1e-4)
    }

    pub fn max_bore_torque(&self, fz: f64, camber: f64) -> f64 {
        2.0 / 3.0 * self.mf.peak_lateral(fz, camber) * self.structure.patch_radius
    }

    pub fn relaxation_length_y(&self, fz: f64, camber: f64) -> f64 {
        (self.mf.cornering_stiffness(fz, camber) / self.structure.lateral_carcass_stiffness)
            .max(MIN_RELAXATION_LENGTH)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_larger_wet_loss_scale_keeps_less_of_the_dry_grip() {
        let wet_asphalt = SurfaceProperties { grip: 0.70, wet_grip: 0.70, ..SurfaceProperties::ASPHALT };
        let treaded = Wet::default().grip_on(&wet_asphalt);
        let slick = Wet { loss_scale: 2.75 }.grip_on(&wet_asphalt);
        assert_eq!(treaded, 0.70);
        assert!((slick - 0.70f64.ppowf(2.75)).abs() < 1e-12 && slick < 0.38 && slick > 0.35, "{slick}");
        for scale in [0.5, 1.0, 2.75] {
            assert_eq!(Wet { loss_scale: scale }.grip_on(&SurfaceProperties::dry(0.9, 0.0)), 0.9, "dry at {scale}");
        }
    }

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
