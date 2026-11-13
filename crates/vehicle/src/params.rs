//! Car definition files.

use crate::steering::{ColumnParams, KingpinGeometry};
use crate::suspension::AxleGeometry;
use crate::drivetrain::{ClutchParams, DrivelineParams, DrivetrainParams, EngineParams, GearboxParams, LsdParams};
use crate::wheel::WheelParams;
use apex_tire::Tire;
use serde::Deserialize;
use std::fs;
use std::path::Path;
use std::sync::Arc;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CarParams {
    pub mass: MassParams,
    pub geometry: GeometryParams,
    pub front: AxleParams,
    pub rear: AxleParams,
    pub steering: SteeringParams,
    pub brakes: BrakeParams,
    pub engine: EngineParams,
    pub clutch: ClutchParams,
    pub gearbox: GearboxParams,
    pub driveline: DrivelineParams,
    /// Limited-slip differential; absent = open differential.
    #[serde(default)]
    pub lsd: Option<LsdParams>,
    pub aero: AeroParams,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MassParams {
    pub mass: f64,
    pub cg_height: f64,
    pub weight_front: f64,
    /// Principal moments about the CG [kg m^2]: roll, pitch, yaw.
    pub inertia: [f64; 3],
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GeometryParams {
    pub wheelbase: f64,
    pub track_front: f64,
    pub track_rear: f64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AxleParams {
    /// Tire file, relative to the data directory.
    pub tire: String,
    /// Wheel file, relative to the data directory.
    pub wheel: String,
    pub wheel_rate: f64,
    pub bump_damping: f64,
    pub rebound_damping: f64,
    pub anti_roll_rate: f64,
    pub static_camber_deg: f64,
    /// Mass that moves with the wheel per corner [kg]: wheel, tire, upright,
    /// brake, half the links. Part of `mass.mass`.
    pub unsprung_mass: f64,
    /// Kinematics, see [`crate::suspension`].
    pub roll_centre_height: f64,
    pub fv_swing_arm_length: f64,
    pub sv_swing_arm_length: f64,
    pub sv_ic_height: f64,
    /// Toe-in per metre of bump [deg/m].
    pub bump_steer_deg_per_m: f64,
}

impl AxleParams {
    pub fn geometry(&self, track: f64) -> AxleGeometry {
        AxleGeometry {
            track,
            roll_centre_height: self.roll_centre_height,
            fv_swing_arm_length: self.fv_swing_arm_length,
            sv_swing_arm_length: self.sv_swing_arm_length,
            sv_ic_height: self.sv_ic_height,
            bump_steer: self.bump_steer_deg_per_m.to_radians(),
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SteeringParams {
    pub ratio: f64,
    pub max_wheel_angle_deg: f64,
    pub ackermann: f64,
    /// Kingpin geometry, see [`crate::steering`]. Trail and scrub radius are
    /// measured at the ground [m]; positive scrub = axis meets the ground
    /// inboard of the contact patch.
    pub mechanical_trail: f64,
    pub caster_deg: f64,
    pub kpi_deg: f64,
    pub scrub_radius: f64,
    pub column: ColumnParams,
}

impl SteeringParams {
    pub fn kingpin(&self) -> KingpinGeometry {
        KingpinGeometry {
            caster: self.caster_deg.to_radians(),
            kpi: self.kpi_deg.to_radians(),
            trail: self.mechanical_trail,
            scrub: self.scrub_radius,
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BrakeParams {
    pub max_torque: f64,
    pub front_bias: f64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AeroParams {
    pub drag_area: f64,
    pub downforce_area: f64,
}

/// Everything needed to build a [`crate::Car`]: the car file plus the tire
/// and wheel files it references, loaded and validated.
#[derive(Debug, Clone)]
pub struct CarDefinition {
    pub params: CarParams,
    pub front_tire: Arc<Tire>,
    pub rear_tire: Arc<Tire>,
    pub front_wheel: WheelParams,
    pub rear_wheel: WheelParams,
}

impl CarDefinition {
    /// Load `car_file` (relative to `data_dir`) and everything it references.
    pub fn load(data_dir: &Path, car_file: &str) -> Result<Self, String> {
        let read = |rel: &str| {
            let p = data_dir.join(rel);
            fs::read_to_string(&p).map_err(|e| format!("reading {}: {e}", p.display()))
        };
        let params: CarParams = toml::from_str(&read(car_file)?).map_err(|e| format!("{car_file}: {e}"))?;
        params.validate()?;
        let tire = |rel: &str| -> Result<Arc<Tire>, String> {
            Ok(Arc::new(Tire::from_toml_str(&read(rel)?).map_err(|e| format!("{rel}: {e}"))?))
        };
        let wheel = |rel: &str| WheelParams::from_toml_str(&read(rel)?).map_err(|e| format!("{rel}: {e}"));
        Ok(Self {
            front_tire: tire(&params.front.tire)?,
            rear_tire: tire(&params.rear.tire)?,
            front_wheel: wheel(&params.front.wheel)?,
            rear_wheel: wheel(&params.rear.wheel)?,
            params,
        })
    }
}

impl CarParams {
    pub fn drivetrain(&self) -> DrivetrainParams {
        DrivetrainParams {
            engine: self.engine.clone(),
            clutch: self.clutch.clone(),
            gearbox: self.gearbox.clone(),
            driveline: self.driveline.clone(),
            lsd: self.lsd.clone(),
        }
    }

    fn validate(&self) -> Result<(), String> {
        self.drivetrain().validate()?;
        self.steering.column.validate()?;
        let m = &self.mass;
        let checks = [
            (m.mass > 0.0, "mass.mass must be > 0"),
            (m.cg_height > 0.0, "mass.cg_height must be > 0"),
            ((0.0..1.0).contains(&m.weight_front) && m.weight_front > 0.0, "mass.weight_front must be in (0, 1)"),
            (m.inertia.iter().all(|&i| i > 0.0), "mass.inertia must be > 0"),
            (self.geometry.wheelbase > 0.0, "geometry.wheelbase must be > 0"),
            (self.geometry.track_front > 0.0 && self.geometry.track_rear > 0.0, "tracks must be > 0"),
            (self.front.wheel_rate > 0.0 && self.rear.wheel_rate > 0.0, "wheel_rate must be > 0"),
            (
                self.front.unsprung_mass > 0.0 && self.rear.unsprung_mass > 0.0,
                "unsprung_mass must be > 0",
            ),
            (
                2.0 * (self.front.unsprung_mass + self.rear.unsprung_mass) < m.mass,
                "unsprung masses must be less than mass.mass",
            ),
            (
                self.front.fv_swing_arm_length > 0.0 && self.rear.fv_swing_arm_length > 0.0,
                "fv_swing_arm_length must be > 0",
            ),
            (
                self.front.sv_swing_arm_length > 0.0 && self.rear.sv_swing_arm_length > 0.0,
                "sv_swing_arm_length must be > 0",
            ),
            (self.steering.ratio > 0.0, "steering.ratio must be > 0"),
            ((0.0..=1.0).contains(&self.steering.ackermann), "steering.ackermann must be in [0, 1]"),
            (
                self.steering.caster_deg.abs() < 30.0 && self.steering.kpi_deg.abs() < 30.0,
                "steering.caster_deg and kpi_deg must be within +-30",
            ),
            ((0.0..=1.0).contains(&self.brakes.front_bias), "brakes.front_bias must be in [0, 1]"),
        ];
        match checks.iter().find(|(ok, _)| !ok) {
            Some((_, msg)) => Err((*msg).to_owned()),
            None => Ok(()),
        }
    }
}
