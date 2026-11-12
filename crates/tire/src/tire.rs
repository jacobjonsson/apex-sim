//! A complete tire: steady-state force model plus the structural properties
//! (stiffnesses, radii) that the transient and wheel models need.

use crate::mf::{MagicFormula, ParamError};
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
    /// Rolling resistance coefficient [-] (resisting moment / (Fz * R_loaded)).
    pub rolling_resistance: f64,
}

#[derive(Debug, Clone)]
pub struct Tire {
    pub mf: MagicFormula,
    pub structure: Structure,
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
        let mf: MagicFormula = toml::Value::Table(table).try_into().map_err(ParamError::Parse)?;
        mf.validate()?;
        let tire = Self { mf, structure };
        tire.validate()?;
        Ok(tire)
    }

    fn validate(&self) -> Result<(), ParamError> {
        let s = &self.structure;
        let checks = [
            (s.vertical_stiffness > 0.0, "structure.vertical_stiffness must be > 0"),
            (s.longitudinal_carcass_stiffness > 0.0, "structure.longitudinal_carcass_stiffness must be > 0"),
            (s.lateral_carcass_stiffness > 0.0, "structure.lateral_carcass_stiffness must be > 0"),
            (s.rolling_resistance >= 0.0, "structure.rolling_resistance must be >= 0"),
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
        let r0 = self.mf.unloaded_radius;
        (r0 - fz.max(0.0) / self.structure.vertical_stiffness).max(0.5 * r0)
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

    /// Lateral relaxation length [m].
    pub fn relaxation_length_y(&self, fz: f64, camber: f64) -> f64 {
        (self.mf.cornering_stiffness(fz, camber) / self.structure.lateral_carcass_stiffness)
            .max(MIN_RELAXATION_LENGTH)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
    fn missing_structure_is_an_error() {
        let without = DATA.replace("[structure]", "[not_structure]");
        assert!(Tire::from_toml_str(&without).is_err());
    }
}
