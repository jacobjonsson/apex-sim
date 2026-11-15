//! Car definition files.

use crate::aero::{AeroAttitude, AeroCoefficients, AeroMap};
use crate::steering::{ColumnParams, KingpinGeometry};
use crate::GRAVITY;
use crate::suspension::{AxleGeometry, BumpStop, LinkageGeometry};
use crate::drivetrain::{CentreDiffParams, ClutchParams, DriveLayout, DrivelineParams, DrivetrainParams, EngineParams, GearboxParams, LsdParams};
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
    /// Gearbox output to the wheels; `layout` picks the driven axle(s)
    /// (rear by default).
    pub driveline: DrivelineParams,
    /// The rear axle's limited-slip differential (front-wheel drive: the
    /// front's, the only driven axle); absent = open differential.
    #[serde(default)]
    pub lsd: Option<LsdParams>,
    /// All-wheel drive: the front axle's limited-slip differential; absent
    /// = open.
    #[serde(default)]
    pub front_lsd: Option<LsdParams>,
    /// All-wheel drive: the centre differential or coupling (required
    /// there, see [`crate::drivetrain`]).
    #[serde(default)]
    pub centre_diff: Option<CentreDiffParams>,
    pub aero: AeroParams,
    /// How the drive tool's robot drives this car; absent = its defaults.
    #[serde(default)]
    pub robot: Option<RobotParams>,
}

/// What the reference robot driver (tools/drive, `autopilot`) plans for in
/// this car: a tuning value, not physics.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotParams {
    /// Lateral (and braking) acceleration the reference robot plans for
    /// on the racing line, without the downforce [g]; `--ai-level` and the
    /// menu's AI level are shares of it.
    pub pace_g: f64,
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
    /// Front-view wishbone hardpoints; absent = kinematics linearised about
    /// ride height (fixed instant centres).
    #[serde(default)]
    pub linkage: Option<LinkageParams>,
    /// Progressive bump rubber; absent = none.
    #[serde(default)]
    pub bump_stop: Option<BumpStop>,
    /// Rebound travel at which the damper tops out [m]; absent = no limit.
    #[serde(default)]
    pub droop_limit: Option<f64>,
}

/// Front-view hardpoints of one side, see [`crate::suspension`]. The
/// wishbones point from their ball joints at the instant centre the linear
/// parameters give, so at ride height both models agree.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LinkageParams {
    /// Lower and upper ball joint heights above the ground [m].
    pub ball_joint_heights: [f64; 2],
    /// Lower and upper wishbone lengths in the front view [m].
    pub arm_lengths: [f64; 2],
    /// Rear only: inclination of the line through the ball joints (top
    /// inboard) [deg] and where it meets the ground inboard of the contact
    /// patch [m]. The front uses the steering axis (`[steering]` kpi_deg and
    /// scrub_radius).
    #[serde(default)]
    pub kpi_deg: Option<f64>,
    #[serde(default)]
    pub scrub_radius: Option<f64>,
}

impl AxleParams {
    /// The linear kinematics alone (no linkage).
    pub fn geometry(&self, track: f64) -> AxleGeometry {
        AxleGeometry {
            track,
            roll_centre_height: self.roll_centre_height,
            fv_swing_arm_length: self.fv_swing_arm_length,
            sv_swing_arm_length: self.sv_swing_arm_length,
            sv_ic_height: self.sv_ic_height,
            bump_steer: self.bump_steer_deg_per_m.to_radians(),
            linkage: None,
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
    /// Drag coefficient times frontal area [m^2].
    pub drag_area: f64,
    /// Downforce (-lift) coefficient times area at each axle [m^2]:
    /// `0.5 rho v^2 downforce_front` pushes down on the body above the
    /// front axle, along the body's -z. Absent = no downforce.
    #[serde(default)]
    pub downforce_front: f64,
    #[serde(default)]
    pub downforce_rear: f64,
    /// Height above the ground where the drag acts [m] (its line through
    /// the centre of pressure); above the CG it lifts the nose and loads
    /// the rear.
    /// Absent = at the CG (no moment).
    #[serde(default)]
    pub drag_height: Option<f64>,
    /// How the three coefficients above change with ride height, yaw and
    /// roll (see [`crate::aero`]); they are the car at its design ride
    /// height in straight air. Absent = fixed coefficients.
    #[serde(default)]
    pub map: Option<AeroMap>,
}

impl AeroParams {
    /// Total downforce coefficient times area at the design ride height
    /// [m^2].
    pub fn downforce_area(&self) -> f64 {
        self.downforce_front + self.downforce_rear
    }

    /// Share of the downforce on the front axle at the design ride height
    /// (0 with none).
    pub fn front_share(&self) -> f64 {
        self.reference().front_share()
    }

    /// The coefficients at the design ride height in straight air.
    pub fn reference(&self) -> AeroCoefficients {
        AeroCoefficients { front: self.downforce_front, rear: self.downforce_rear, drag: self.drag_area }
    }

    /// The coefficients at `attitude` (the reference ones without a map).
    pub fn coefficients(&self, attitude: &AeroAttitude) -> AeroCoefficients {
        let r = self.reference();
        match &self.map {
            None => r,
            Some(m) => {
                let [f, b, d] = m.factors(attitude);
                AeroCoefficients { front: r.front * f, rear: r.rear * b, drag: r.drag * d }
            }
        }
    }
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
        let def = Self {
            front_tire: tire(&params.front.tire)?,
            rear_tire: tire(&params.rear.tire)?,
            front_wheel: wheel(&params.front.wheel)?,
            rear_wheel: wheel(&params.rear.wheel)?,
            params,
        };
        for (front, name) in [(true, "front"), (false, "rear")] {
            def.axle_geometry(front).validate().map_err(|e| format!("{car_file}: {name}: {e}"))?;
        }
        Ok(def)
    }

    /// The `[centre_diff]` front_ratio that turns both axles together at
    /// the same road speed: the front tire's effective rolling radius over
    /// the rear's, each at its static load.
    pub fn matched_front_ratio(&self) -> f64 {
        self.front_tire.effective_rolling_radius(self.static_load(true))
            / self.rear_tire.effective_rolling_radius(self.static_load(false))
    }

    /// Static vertical load on one tire of the axle [N].
    pub fn static_load(&self, front: bool) -> f64 {
        let m = &self.params.mass;
        m.mass * GRAVITY * if front { m.weight_front } else { 1.0 - m.weight_front } / 2.0
    }

    /// The axle's kinematics, with the linkage if the car file has one.
    pub fn axle_geometry(&self, front: bool) -> AxleGeometry {
        let p = &self.params;
        let (axle, track, tire) = if front {
            (&p.front, p.geometry.track_front, &self.front_tire)
        } else {
            (&p.rear, p.geometry.track_rear, &self.rear_tire)
        };
        let mut g = axle.geometry(track);
        g.linkage = axle.linkage.map(|l| {
            let (kpi_deg, scrub) = if front {
                (p.steering.kpi_deg, p.steering.scrub_radius)
            } else {
                (l.kpi_deg.unwrap_or(0.0), l.scrub_radius.unwrap_or(0.0))
            };
            LinkageGeometry {
                ball_joint_heights: l.ball_joint_heights,
                arm_lengths: l.arm_lengths,
                axis_inclination: kpi_deg.to_radians(),
                axis_offset: scrub,
                static_camber: axle.static_camber_deg.to_radians(),
                wheel_radius: tire.loaded_radius(self.static_load(front)),
            }
        });
        g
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
            front_lsd: self.front_lsd.clone(),
            centre_diff: self.centre_diff.clone(),
        }
    }

    /// Driven axle(s).
    pub fn layout(&self) -> DriveLayout {
        self.driveline.layout
    }

    /// Whether each wheel [FL, FR, RL, RR] is driven.
    pub fn driven_wheels(&self) -> [bool; 4] {
        self.driveline.layout.driven()
    }

    fn validate(&self) -> Result<(), String> {
        self.drivetrain().validate()?;
        self.steering.column.validate()?;
        for (axle, name) in [(&self.front, "front"), (&self.rear, "rear")] {
            if let Some(b) = &axle.bump_stop {
                b.validate().map_err(|e| format!("{name}.{e}"))?;
            }
            if axle.droop_limit.is_some_and(|d| d.is_nan() || d <= 0.0) {
                return Err(format!("{name}.droop_limit must be > 0 (rebound travel, m)"));
            }
            if let Some(l) = &axle.linkage
                && name == "front"
                && (l.kpi_deg.is_some() || l.scrub_radius.is_some())
            {
                return Err("front.linkage: kpi_deg and scrub_radius come from [steering]".into());
            }
        }
        if let Some(map) = &self.aero.map {
            map.validate()?;
        }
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
            (self.aero.drag_area >= 0.0, "aero.drag_area must be >= 0"),
            (
                self.aero.downforce_front >= 0.0 && self.aero.downforce_rear >= 0.0,
                "aero.downforce_front and downforce_rear must be >= 0 (no lift)",
            ),
            (self.aero.drag_height.is_none_or(|h| h >= 0.0), "aero.drag_height must be >= 0"),
            (self.robot.is_none_or(|r| r.pace_g > 0.0), "robot.pace_g must be > 0"),
        ];
        match checks.iter().find(|(ok, _)| !ok) {
            Some((_, msg)) => Err((*msg).to_owned()),
            None => Ok(()),
        }
    }
}
