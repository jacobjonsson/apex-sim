use crate::aero::{AeroAttitude, AeroCoefficients, AeroMap};
pub use crate::brakes::BrakeParams;
use crate::steering::{ackermann_fraction, AssistParams, ColumnParams, KingpinGeometry, ProgressiveRack, Rack, SteeringStiffness};
use crate::GRAVITY;
use crate::suspension::{AxleGeometry, BumpStop, Compliance, Hardpoints, LinkageGeometry, TieRodGeometry, Wishbone};
use crate::drivetrain::{CentreDiffParams, ClutchParams, DriveLayout, DrivelineParams, DrivetrainParams, EngineParams, GearboxParams, LsdParams};
use crate::wheel::WheelParams;
use crate::fuel::TankParams;
use apex_core::math::Vec3;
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
    #[serde(default)]
    pub lsd: Option<LsdParams>,
    #[serde(default)]
    pub front_lsd: Option<LsdParams>,
    #[serde(default)]
    pub centre_diff: Option<CentreDiffParams>,
    pub aero: AeroParams,
    #[serde(default)]
    pub plank: Option<crate::aero::PlankParams>,
    #[serde(default)]
    pub rollover: Option<crate::rollover::RolloverParams>,
    #[serde(default)]
    pub fuel: Option<FuelParams>,
    #[serde(default)]
    pub robot: Option<RobotParams>,
    #[serde(default)]
    pub visual: VisualParams,
    pub sound: apex_audio::EngineVoice,
    #[serde(default)]
    pub traction_control: Option<crate::aids::TractionParams>,
    #[serde(default)]
    pub stability_control: Option<crate::aids::StabilityParams>,
}

#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VisualParams {
    #[serde(default)]
    pub model: Option<String>,
    #[serde(default)]
    pub body: Option<String>,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotParams {
    pub pace_g: f64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MassParams {
    pub mass: f64,
    pub cg_height: f64,
    pub weight_front: f64,
    pub inertia: [f64; 3],
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FuelParams {
    pub capacity_l: f64,
    pub density_kg_per_l: f64,
    pub from_front_axle: f64,
    pub height: f64,
    #[serde(default)]
    pub left: f64,
    pub bsfc_g_per_kwh: f64,
    #[serde(default)]
    pub tank: Option<TankParams>,
    #[serde(default)]
    pub setup_l: f64,
    #[serde(default = "default_refuel_rate")]
    pub refuel_l_per_s: f64,
}

fn default_refuel_rate() -> f64 {
    2.5
}

impl FuelParams {
    pub fn capacity(&self) -> f64 {
        self.capacity_l * self.density_kg_per_l
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MassProperties {
    pub mass: f64,
    pub cg: Vec3,
    pub inertia: Vec3,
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
    pub tire: String,
    pub wheel: String,
    pub wheel_rate: f64,
    pub bump_damping: f64,
    pub rebound_damping: f64,
    pub anti_roll_rate: f64,
    pub static_camber_deg: f64,
    #[serde(default)]
    pub static_toe_deg: f64,
    pub unsprung_mass: f64,
    pub roll_centre_height: f64,
    pub fv_swing_arm_length: f64,
    pub sv_swing_arm_length: f64,
    pub sv_ic_height: f64,
    pub bump_steer_deg_per_m: f64,
    #[serde(default)]
    pub linkage: Option<LinkageParams>,
    #[serde(default)]
    pub hardpoints: Option<HardpointParams>,
    #[serde(default)]
    pub bump_stop: Option<BumpStop>,
    #[serde(default)]
    pub droop_limit: Option<f64>,
    #[serde(default)]
    pub compliance: Option<Compliance>,
    #[serde(default)]
    pub cv_joints: Option<CvJointParams>,
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CvJointParams {
    pub inner: [[f64; 3]; 2],
    pub outer_inboard: f64,
}

impl CvJointParams {
    pub fn lengths(&self, track: f64, radius: f64) -> [f64; 2] {
        std::array::from_fn(|k| {
            let side = if k == 0 { 1.0 } else { -1.0 };
            let [x, y, z] = self.inner[k];
            let outer = Vec3::new(0.0, side * (0.5 * track - self.outer_inboard), radius);
            (outer - Vec3::new(x, y, z)).length()
        })
    }

    pub fn for_lengths(lengths: [f64; 2], track: f64, height: f64, rise: f64, outer_inboard: f64) -> Self {
        let half = 0.5 * track - outer_inboard;
        let inner = |side: f64, l: f64| {
            let across = (l * l - rise * rise).max(0.0).sqrt();
            [0.0, side * (half - across), height + rise]
        };
        Self { inner: [inner(1.0, lengths[0]), inner(-1.0, lengths[1])], outer_inboard }
    }

    pub fn validate(&self, track: f64) -> Result<(), String> {
        let [l, r] = self.inner;
        if !(l.iter().chain(&r).all(|v| v.is_finite()) && l[2] > 0.0 && r[2] > 0.0) {
            return Err("front.cv_joints.inner: each joint [x, y, z] finite, above the ground".into());
        }
        if !(l[1] > r[1] && l[1].abs() < 0.5 * track && r[1].abs() < 0.5 * track) {
            return Err("front.cv_joints.inner: the left joint left of the right, both inside the track".into());
        }
        if !(0.0..0.3).contains(&self.outer_inboard) {
            return Err("front.cv_joints.outer_inboard must be in [0, 0.3) m".into());
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LinkageParams {
    pub ball_joint_heights: [f64; 2],
    pub arm_lengths: [f64; 2],
    #[serde(default)]
    pub kpi_deg: Option<f64>,
    #[serde(default)]
    pub scrub_radius: Option<f64>,
    #[serde(default)]
    pub tie_rod: Option<TieRodParams>,
    #[serde(default)]
    pub sweep_deg: Option<[f64; 2]>,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TieRodParams {
    pub outer: [f64; 3],
    pub inner: [f64; 2],
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HardpointParams {
    pub lower: [[f64; 3]; 3],
    pub upper: [[f64; 3]; 3],
    pub tie_rod: [[f64; 3]; 2],
}

impl AxleParams {
    pub fn make_linear(&mut self) {
        (self.linkage, self.hardpoints, self.bump_stop, self.droop_limit) = (None, None, None, None);
    }

    pub fn geometry(&self, track: f64) -> AxleGeometry {
        AxleGeometry {
            track,
            roll_centre_height: self.roll_centre_height,
            fv_swing_arm_length: self.fv_swing_arm_length,
            sv_swing_arm_length: self.sv_swing_arm_length,
            sv_ic_height: self.sv_ic_height,
            bump_steer: self.bump_steer_deg_per_m.to_radians(),
            linkage: None,
            hardpoints: None,
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SteeringParams {
    pub ratio: f64,
    pub max_wheel_angle_deg: f64,
    pub ackermann: f64,
    #[serde(default)]
    pub rack_travel_per_rev: Option<f64>,
    #[serde(default)]
    pub progressive: Option<ProgressiveRack>,
    pub mechanical_trail: f64,
    pub caster_deg: f64,
    pub kpi_deg: f64,
    pub scrub_radius: f64,
    pub column: ColumnParams,
    #[serde(default)]
    pub stiffness: Option<SteeringStiffness>,
    #[serde(default)]
    pub assist: Option<AssistParams>,
    #[serde(default = "ffb_reference_torque")]
    pub ffb_reference_torque: f64,
}

pub const FFB_REFERENCE_TORQUE_NM: f64 = 9.6;

pub const FFB_CAR_SCALE: [f64; 2] = [0.25, 2.0];

fn ffb_reference_torque() -> f64 {
    FFB_REFERENCE_TORQUE_NM
}

impl SteeringParams {
    pub fn ffb_scale(&self) -> f64 {
        FFB_REFERENCE_TORQUE_NM / self.ffb_reference_torque
    }

    pub fn ffb_scale_text(&self) -> String {
        format!("car FFB scale {:.3} (the {FFB_REFERENCE_TORQUE_NM} N m reference over the car's {} N m)", self.ffb_scale(), self.ffb_reference_torque)
    }

    pub fn felt_column(&self) -> ColumnParams {
        match &self.assist {
            None => self.column,
            Some(a) => ColumnParams {
                inertia: self.column.inertia + a.inertia,
                friction: self.column.friction + a.friction,
                damping: self.column.damping + a.damping,
                ..self.column
            },
        }
    }

    pub fn rack_angle(&self, angle: f64) -> f64 {
        self.progressive.as_ref().map_or(angle, |p| p.travel(angle))
    }

    pub fn rack_angle_deg(&self, angle_deg: f64) -> f64 {
        self.progressive.as_ref().map_or(angle_deg, |p| p.travel(angle_deg.to_radians()).to_degrees())
    }

    pub fn steering_wheel_angle(&self, rack_angle: f64) -> f64 {
        self.progressive.as_ref().map_or(rack_angle, |p| p.angle(rack_angle))
    }

    pub fn pitch(&self, angle: f64) -> f64 {
        self.progressive.as_ref().map_or(1.0, |p| p.gain(angle))
    }

    pub fn gear(&self, angle: f64) -> f64 {
        let lock = self.lock();
        self.ratio / self.pitch(angle.clamp(-lock, lock))
    }

    pub fn lock(&self) -> f64 {
        self.steering_wheel_angle(self.max_wheel_angle_deg.to_radians() * self.ratio)
    }

    pub fn road_wheel(&self, angle: f64) -> f64 {
        self.rack_angle(angle) / self.ratio
    }

    pub fn steering_wheel_for(&self, road_wheel: f64) -> f64 {
        self.steering_wheel_angle(road_wheel * self.ratio)
    }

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
pub struct AeroParams {
    pub drag_area: f64,
    #[serde(default)]
    pub downforce_front: f64,
    #[serde(default)]
    pub downforce_rear: f64,
    #[serde(default)]
    pub drag_height: Option<f64>,
    #[serde(default)]
    pub map: Option<AeroMap>,
}

impl AeroParams {
    pub fn downforce_area(&self) -> f64 {
        self.downforce_front + self.downforce_rear
    }

    pub fn front_share(&self) -> f64 {
        self.reference().front_share()
    }

    pub fn reference(&self) -> AeroCoefficients {
        AeroCoefficients { front: self.downforce_front, rear: self.downforce_rear, drag: self.drag_area }
    }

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

#[derive(Debug, Clone)]
pub struct CarDefinition {
    pub params: CarParams,
    pub front_tire: Arc<Tire>,
    pub rear_tire: Arc<Tire>,
    pub front_wheel: WheelParams,
    pub rear_wheel: WheelParams,
    pub visual_model: Option<std::path::PathBuf>,
    pub visual_body: Option<std::path::PathBuf>,
}

pub fn car_id(car_file: &str) -> &str {
    let name = car_file.rsplit(['/', '\\']).next().unwrap_or(car_file);
    let stem = name.strip_suffix(".toml").unwrap_or(name);
    stem.strip_suffix("_placeholder").unwrap_or(stem)
}

pub fn car_file_for(data_dir: &Path, id: &str) -> Option<String> {
    [format!("cars/{id}.toml"), format!("cars/{id}_placeholder.toml")].into_iter().find(|f| data_dir.join(f).is_file())
}

impl CarDefinition {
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
            visual_model: params.visual.model.as_ref().map(|m| data_dir.join(m)),
            visual_body: params.visual.body.as_ref().map(|b| data_dir.join(b)),
            params,
        };
        for (front, name) in [(true, "front"), (false, "rear")] {
            def.axle_geometry(front).validate(front).map_err(|e| format!("{car_file}: {name}: {e}"))?;
        }
        def.check_steering_axis().map_err(|e| format!("{car_file}: {e}"))?;
        def.check_rack().map_err(|e| format!("{car_file}: steering: {e}"))?;
        Ok(def)
    }

    pub fn rack(&self) -> Option<Rack> {
        let s = &self.params.steering;
        let travel = s.rack_travel_per_rev?;
        let k = self.axle_geometry(true).corner(true, true);
        if !k.is_spatial() {
            return None;
        }
        let sign = k.pose(0.0).steer_per_rack.signum();
        Some(Rack { per_rad: sign * travel / std::f64::consts::TAU, lock: s.lock(), progressive: s.progressive.clone() })
    }

    pub fn rack_steer(&self, angle: f64) -> Option<[(f64, f64); 2]> {
        let rack = self.rack()?;
        let g = self.axle_geometry(true);
        Some([true, false].map(|left| {
            let pose = g.corner(true, left).pose_with_rack(0.0, rack.position(angle));
            (pose.steer, pose.steer_per_rack * rack.rate(angle))
        }))
    }

    pub fn rack_values(&self) -> Option<(f64, f64)> {
        let rack = self.rack()?;
        let [(_, rate), _] = self.rack_steer(0.0)?;
        let [(inner, _), (outer, _)] = self.rack_steer(rack.lock)?;
        let g = &self.params.geometry;
        Some((1.0 / rate, ackermann_fraction(inner, outer, g.wheelbase, g.track_front)))
    }

    pub(crate) fn check_rack(&self) -> Result<(), String> {
        let s = &self.params.steering;
        if let Some(k) = &s.stiffness {
            k.validate()?;
            if s.rack_travel_per_rev.is_none() && !k.is_rigid() {
                return Err("[steering.stiffness] needs rack_travel_per_rev: it yields along the rack".into());
            }
        }
        let Some(travel) = s.rack_travel_per_rev else { return Ok(()) };
        if travel.is_nan() || travel <= 0.0 {
            return Err("rack_travel_per_rev must be > 0".into());
        }
        let k = self.axle_geometry(true).corner(true, true);
        let Some(rack) = self.rack() else {
            return k.check_rack(0.0);
        };
        if k.pose(0.0).steer_per_rack.abs() < 1e-6 {
            return Err("the tie rods do not steer the wheels as the rack moves".into());
        }
        k.check_rack(rack.position(rack.lock).abs())?;
        let (ratio, ackermann) = self.rack_values().expect("a rack");
        if (ratio / s.ratio - 1.0).abs() <= 0.01 && (ackermann - s.ackermann).abs() <= 0.02 {
            return Ok(());
        }
        Err(format!(
            "the rack and tie rods give ratio = {ratio:.3} (on centre) and ackermann = {ackermann:.3} (at the lock); \
             [steering] must match (within 1 %, 0.02)"
        ))
    }

    pub fn matched_front_ratio(&self) -> f64 {
        self.front_tire.effective_rolling_radius(self.static_load(true))
            / self.rear_tire.effective_rolling_radius(self.static_load(false))
    }

    pub fn static_load(&self, front: bool) -> f64 {
        let m = &self.params.mass;
        m.mass * GRAVITY * if front { m.weight_front } else { 1.0 - m.weight_front } / 2.0
    }

    pub fn setup_loads(&self) -> [f64; 4] {
        let p = &self.params;
        let base = [self.static_load(true), self.static_load(true), self.static_load(false), self.static_load(false)];
        let Some(f) = p.fuel.as_ref().filter(|f| f.setup_l > 0.0) else { return base };
        let kg = f.setup_l * f.density_kg_per_l;
        let r = p.fuel_position_at(kg).expect("a tank");
        let (wb, wf) = (p.geometry.wheelbase, p.mass.weight_front);
        let front = (wb * wf + r.x) / wb;
        let corner = |i: usize| {
            let front_axle = i < 2;
            let track = if front_axle { p.geometry.track_front } else { p.geometry.track_rear };
            let side = 0.5 + (if i.is_multiple_of(2) { r.y } else { -r.y }) / track;
            base[i] + (if front_axle { front } else { 1.0 - front }) * side * kg * GRAVITY
        };
        std::array::from_fn(corner)
    }

    pub fn axle_geometry(&self, front: bool) -> AxleGeometry {
        let p = &self.params;
        let (axle, track, tire) = if front {
            (&p.front, p.geometry.track_front, &self.front_tire)
        } else {
            (&p.rear, p.geometry.track_rear, &self.rear_tire)
        };
        let mut g = axle.geometry(track);
        let static_camber = axle.static_camber_deg.to_radians();
        let wheel_radius = tire.loaded_radius(self.static_load(front));
        g.linkage = axle.linkage.map(|l| {
            let (kpi_deg, scrub, caster_deg, trail) = if front {
                let s = &p.steering;
                (s.kpi_deg, s.scrub_radius, s.caster_deg, s.mechanical_trail)
            } else {
                (l.kpi_deg.unwrap_or(0.0), l.scrub_radius.unwrap_or(0.0), 0.0, 0.0)
            };
            LinkageGeometry {
                ball_joint_heights: l.ball_joint_heights,
                arm_lengths: l.arm_lengths,
                axis_inclination: kpi_deg.to_radians(),
                axis_offset: scrub,
                axis_caster: caster_deg.to_radians(),
                axis_trail: trail,
                static_camber,
                wheel_radius,
                tie_rod: l.tie_rod.map(|t| TieRodGeometry {
                    outer: Vec3::new(t.outer[0], -t.outer[1], t.outer[2]),
                    inner: (t.inner[0], -t.inner[1]),
                }),
                pivot_sweep: l.sweep_deg.unwrap_or([0.0; 2]).map(f64::to_radians),
            }
        });
        g.hardpoints = axle.hardpoints.map(|h| {
            let at = |p: [f64; 3]| Vec3::new(p[0], p[1] - 0.5 * track, p[2]);
            let arm = |a: [[f64; 3]; 3]| Wishbone { front: at(a[0]), rear: at(a[1]), ball_joint: at(a[2]) };
            Hardpoints {
                lower: arm(h.lower),
                upper: arm(h.upper),
                tie_rod: h.tie_rod.map(at),
                static_camber,
                wheel_radius,
            }
        });
        g
    }

    pub(crate) fn check_steering_axis(&self) -> Result<(), String> {
        let Some(h) = self.axle_geometry(true).hardpoints else { return Ok(()) };
        let s = &self.params.steering;
        let (caster, kpi, trail, scrub) = h.axis();
        let ok = (caster.to_degrees() - s.caster_deg).abs() <= 0.05
            && (kpi.to_degrees() - s.kpi_deg).abs() <= 0.05
            && (trail - s.mechanical_trail).abs() <= 5e-4
            && (scrub - s.scrub_radius).abs() <= 5e-4;
        if ok {
            return Ok(());
        }
        Err(format!(
            "front.hardpoints: the ball joints give caster_deg = {:.2}, kpi_deg = {:.2}, mechanical_trail = {:.4}, \
             scrub_radius = {:.4}; [steering] must match (within 0.05 deg, 0.5 mm)",
            caster.to_degrees(),
            kpi.to_degrees(),
            trail,
            scrub
        ))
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

    pub fn layout(&self) -> DriveLayout {
        self.driveline.layout
    }

    pub fn fuel_position(&self) -> Option<Vec3> {
        let f = self.fuel.as_ref()?;
        let front_axle = self.geometry.wheelbase * (1.0 - self.mass.weight_front);
        Some(Vec3::new(front_axle - f.from_front_axle, f.left, f.height - self.mass.cg_height))
    }

    pub fn tank_floor(&self) -> Option<Vec3> {
        let f = self.fuel.as_ref()?;
        let t = f.tank.as_ref()?;
        Some(self.fuel_position()? - Vec3::new(0.0, 0.0, 0.5 * t.level(f.capacity_l)))
    }

    pub fn fuel_position_at(&self, fuel: f64) -> Option<Vec3> {
        let f = self.fuel.as_ref()?;
        match (&f.tank, self.tank_floor()) {
            (Some(t), Some(floor)) => Some(floor + Vec3::new(0.0, 0.0, 0.5 * t.level(fuel / f.density_kg_per_l))),
            _ => self.fuel_position(),
        }
    }

    pub fn mass_properties(&self, fuel: f64) -> MassProperties {
        self.mass_properties_at(fuel, self.fuel_position_at(fuel).unwrap_or(Vec3::ZERO))
    }

    pub fn mass_properties_at(&self, fuel: f64, r: Vec3) -> MassProperties {
        let m = &self.mass;
        let inertia = Vec3::new(m.inertia[0], m.inertia[1], m.inertia[2]);
        match self.fuel.as_ref().map(|_| r) {
            Some(r) if fuel > 0.0 => {
                let total = m.mass + fuel;
                let reduced = m.mass * fuel / total;
                MassProperties {
                    mass: total,
                    cg: r * (fuel / total),
                    inertia: inertia + Vec3::new(r.y * r.y + r.z * r.z, r.x * r.x + r.z * r.z, r.x * r.x + r.y * r.y) * reduced,
                }
            }
            _ => MassProperties { mass: m.mass, cg: Vec3::ZERO, inertia },
        }
    }

    pub fn indicated_sfc(&self) -> Option<f64> {
        let f = self.fuel.as_ref()?;
        let d = self.drivetrain();
        let (lo, hi) = (d.engine.torque_curve[0][0], d.engine.torque_curve[d.engine.torque_curve.len() - 1][0]);
        let rpm = (0..=400)
            .map(|k| lo + (hi - lo) * f64::from(k) / 400.0)
            .max_by(|a, b| (a * d.full_throttle_torque(*a)).total_cmp(&(b * d.full_throttle_torque(*b))))
            .unwrap_or(hi);
        let torque = d.full_throttle_torque(rpm);
        Some(f.bsfc_g_per_kwh / 3.6e9 * torque / (torque + d.friction_torque(rpm)))
    }

    pub fn driven_wheels(&self) -> [bool; 4] {
        self.driveline.layout.driven()
    }

    pub(crate) fn validate(&self) -> Result<(), String> {
        self.drivetrain().validate()?;
        self.steering.column.validate()?;
        self.sound.validate()?;
        if let Some(c) = &self.engine.compression
            && c.cylinders as usize != self.sound.cylinders
        {
            return Err(format!("sound.cylinders ({}) must match engine.compression.cylinders ({})", self.sound.cylinders, c.cylinders));
        }
        if let Some(a) = &self.steering.assist {
            a.validate()?;
        }
        if let Some(p) = &self.steering.progressive {
            p.validate(self.steering.ratio)?;
        }
        self.brakes.validate()?;
        if let Some(t) = &self.traction_control {
            t.validate()?;
            if t.brake_gain > 0.0 && self.brakes.abs.is_none() {
                return Err("traction_control.brake_gain needs the hydraulic unit, [brakes.abs]".into());
            }
        }
        if let Some(e) = &self.stability_control {
            e.validate()?;
            if self.brakes.abs.is_none() {
                return Err("stability_control needs the hydraulic unit, [brakes.abs]".into());
            }
        }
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
            if let Some(cv) = &axle.cv_joints {
                if name == "rear" {
                    return Err("rear.cv_joints: only a front axle's joints are modelled (their couple steers)".into());
                }
                cv.validate(self.geometry.track_front)?;
            }
            if axle.linkage.is_some_and(|l| l.sweep_deg.is_some() && l.tie_rod.is_none()) {
                return Err(format!("{name}.linkage: sweep_deg needs a tie_rod (the 3D linkage)"));
            }
            if let Some(c) = &axle.compliance {
                c.validate().map_err(|e| format!("{name}.{e}"))?;
            }
            if axle.linkage.is_some() && axle.hardpoints.is_some() {
                return Err(format!("{name}: give either [{name}.linkage] or [{name}.hardpoints], not both"));
            }
        }
        if let Some(map) = &self.aero.map {
            map.validate()?;
        }
        if let Some(plank) = &self.plank {
            plank.validate()?;
        }
        if let Some(rollover) = &self.rollover {
            rollover.validate()?;
        }
        if let Some(f) = &self.fuel {
            let g = &self.geometry;
            let checks = [
                (f.capacity_l > 0.0, "fuel.capacity_l must be > 0"),
                (f.density_kg_per_l > 0.0 && f.density_kg_per_l < 2.0, "fuel.density_kg_per_l must be in (0, 2)"),
                (f.bsfc_g_per_kwh > 0.0, "fuel.bsfc_g_per_kwh must be > 0"),
                (f.height > 0.0 && f.height < 2.0, "fuel.height must be in (0, 2) m above the ground"),
                (
                    (-1.0..=g.wheelbase + 1.0).contains(&f.from_front_axle),
                    "fuel.from_front_axle must be within 1 m of the axles",
                ),
                (f.left.abs() < 0.5 * g.track_front.min(g.track_rear), "fuel.left must be inside the track"),
                ((0.0..=f.capacity_l).contains(&f.setup_l), "fuel.setup_l must be in [0, capacity_l]"),
                (f.refuel_l_per_s > 0.0, "fuel.refuel_l_per_s must be > 0"),
            ];
            if let Some((_, msg)) = checks.iter().find(|(ok, _)| !ok) {
                return Err((*msg).to_owned());
            }
            if let Some(t) = &f.tank {
                t.validate(f.capacity_l)?;
                if f.height - 0.5 * t.level(f.capacity_l) <= 0.0 {
                    return Err("fuel.tank: the floor (height less half a full tank's level) must be above the ground".into());
                }
            }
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
            (
                (FFB_CAR_SCALE[0]..=FFB_CAR_SCALE[1]).contains(&self.steering.ffb_scale()),
                "steering.ffb_reference_torque must keep the car's FFB scale (9.6 N m over it) within 0.25..=2",
            ),
            ((0.0..=1.0).contains(&self.steering.ackermann), "steering.ackermann must be in [0, 1]"),
            (
                self.steering.caster_deg.abs() < 30.0 && self.steering.kpi_deg.abs() < 30.0,
                "steering.caster_deg and kpi_deg must be within +-30",
            ),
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

#[cfg(test)]
mod tests {
    use super::*;

    const FF1600: &str = include_str!("../../../data/cars/ff1600_placeholder.toml");

    #[test]
    fn the_ff1600_is_the_ffb_reference_and_a_car_file_cannot_scale_far_from_it() {
        let parse = |reference: &str| {
            let text = FF1600.replace("ffb_reference_torque = 9.6", reference);
            toml::from_str::<CarParams>(&text).map_err(|e| e.to_string()).and_then(|p| p.validate().map(|()| p.steering.ffb_scale()))
        };
        assert_eq!(parse("ffb_reference_torque = 9.6"), Ok(1.0), "exactly: the FF1600's wheel output is unchanged");
        assert_eq!(parse(""), Ok(1.0), "a car file without one is scaled as the reference");
        assert_eq!(parse("ffb_reference_torque = 19.2"), Ok(0.5));
        assert_eq!(parse("ffb_reference_torque = 4.8"), Ok(2.0));
        for bad in ["4.7", "38.5", "0.0", "-9.6", "nan"] {
            assert!(parse(&format!("ffb_reference_torque = {bad}")).unwrap_err().contains("ffb_reference_torque"), "{bad}");
        }
        for gain in [0.05, 0.5, 0.65, 1.0, 3.0] {
            assert_eq!((gain * parse("ffb_reference_torque = 9.6").unwrap()).to_bits(), f64::to_bits(gain));
        }
    }

    #[test]
    fn the_engine_voice_has_the_engine_cylinders() {
        let parse = |text: String| toml::from_str::<CarParams>(&text).map_err(|e| e.to_string()).and_then(|p| p.validate());
        let ff1600 = FF1600.replace("\r\n", "\n");
        assert_eq!(parse(ff1600.clone()), Ok(()));
        let six = ff1600.replace("cylinders = 4\nfiring_intervals = [1.0, 1.0, 1.0, 1.0]\ncylinder_trim = [1.0, 0.92, 1.07, 0.96]", "cylinders = 6\nfiring_intervals = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]\ncylinder_trim = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0]");
        assert_ne!(six, ff1600);
        assert!(parse(six).unwrap_err().contains("engine.compression.cylinders"));
        assert!(parse(ff1600.replace("cut_crackle = 0.0", "cut_crackle = 1.5")).unwrap_err().contains("cut_crackle"));
        assert!(parse(ff1600.replace("\n[sound]\n", "\n[unused]\n")).is_err());
    }

    #[test]
    fn cv_joints_load_and_are_checked() {
        let parse = |extra: &str| toml::from_str::<CarParams>(&format!("{FF1600}\n{extra}")).map_err(|e| e.to_string()).and_then(|p| p.validate().map(|()| p));
        let ok = "[front.cv_joints]\ninner = [[0.0, 0.33, 0.30], [0.0, -0.03, 0.30]]\nouter_inboard = 0.03\n";
        let p = parse(ok).unwrap();
        let cv = p.front.cv_joints.unwrap();
        let lengths = cv.lengths(p.geometry.track_front, 0.26);
        assert!((lengths[0] - 0.40).abs() < 0.01 && (lengths[1] - 0.70).abs() < 0.01, "{lengths:?}");
        let built = CvJointParams::for_lengths([0.40, 0.70], p.geometry.track_front, 0.26, 0.04, 0.03);
        let back = built.lengths(p.geometry.track_front, 0.26);
        assert!((back[0] - 0.40).abs() < 1e-12 && (back[1] - 0.70).abs() < 1e-12, "{back:?}");
        assert!(parse(&ok.replace("front.", "rear.")).is_err());
        assert!(parse(&ok.replace("0.03\n", "0.5\n")).is_err());
        assert!(parse(&ok.replace("[0.0, 0.33, 0.30], [0.0, -0.03, 0.30]", "[0.0, -0.03, 0.30], [0.0, 0.33, 0.30]")).is_err());
    }
}
