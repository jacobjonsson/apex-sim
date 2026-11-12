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
    /// Torsional stiffness of the contact patch about the vertical [N m/rad].
    pub torsional_stiffness: f64,
    /// Torsional damping of the contact patch [N m s/rad].
    pub torsional_damping: f64,
    /// Equivalent contact-patch radius for bore (twisting) friction [m]:
    /// the patch can resist at most (2/3) mu Fz r before it spins on the spot.
    pub patch_radius: f64,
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
            (s.torsional_stiffness > 0.0, "structure.torsional_stiffness must be > 0"),
            (s.torsional_damping >= 0.0, "structure.torsional_damping must be >= 0"),
            (s.patch_radius > 0.0, "structure.patch_radius must be > 0"),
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

    /// Half the contact-patch length [m], from the geometry of a circle
    /// pressed flat by the radial deflection: a = sqrt(R0 * deflection).
    pub fn contact_half_length(&self, fz: f64) -> f64 {
        let r0 = self.mf.unloaded_radius;
        (r0 * (r0 - self.loaded_radius(fz))).max(0.0).sqrt()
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
