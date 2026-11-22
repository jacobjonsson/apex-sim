use crate::GRAVITY;
use crate::aids::AidsParams;
use crate::drivetrain::DrivetrainParams;
use crate::envelope::TireEnvelope;
use crate::params::CarDefinition;
use crate::steering::{HalfShaft, KingpinGeometry, Rack};
use crate::suspension::{BumpStop, Compliance, CornerKinematics, DroopLimit};
use crate::wheel::WheelParams;
use apex_core::math::Vec3;
use apex_tire::Tire;
use std::sync::Arc;

#[derive(Debug, Clone, Copy)]
pub(crate) struct CornerParams {
    pub anchor: Vec3,
    pub left: bool,
    pub kinematics: CornerKinematics,
    pub bump_stop: Option<BumpStop>,
    pub droop_limit: Option<DroopLimit>,
    pub static_load: f64,
    pub preload: f64,
    pub wheel_rate: f64,
    pub tire_rate: f64,
    pub unsprung_mass: f64,
    pub bump: f64,
    pub rebound: f64,
    pub anti_roll: f64,
    pub camber: f64,
    pub toe: f64,
    pub radius: f64,
    pub kingpin: Option<KingpinGeometry>,
    pub shaft: Option<HalfShaft>,
    pub compliance: Option<Compliance>,
}

#[derive(Debug)]
pub struct CarModel {
    pub(crate) def: CarDefinition,
    pub(crate) corners: [CornerParams; 4],
    pub(crate) envelopes: [TireEnvelope; 4],
    pub(crate) drivetrain: DrivetrainParams,
    pub(crate) rack: Option<Rack>,
    pub(crate) steer_compliance: Option<(f64, f64)>,
    pub(crate) column_compliance: f64,
    pub(crate) sensor_radius: [f64; 4],
    pub(crate) isfc: f64,
    pub(crate) aids: Option<AidsParams>,
}

impl CarModel {
    pub fn new(def: CarDefinition) -> Self {
        let p = &def.params;
        let m = &p.mass;
        let a = p.geometry.wheelbase * (1.0 - m.weight_front);
        let b = p.geometry.wheelbase * m.weight_front;

        let corner = |front: bool, left: bool| {
            let axle = if front { &p.front } else { &p.rear };
            let tire = if front { &def.front_tire } else { &def.rear_tire };
            let track = if front { p.geometry.track_front } else { p.geometry.track_rear };
            let x = if front { a } else { -b };
            let y = if left { 0.5 * track } else { -0.5 * track };
            let static_load = def.static_load(front);
            let camber = axle.static_camber_deg.to_radians() * if left { 1.0 } else { -1.0 };
            let toe = axle.static_toe_deg.to_radians() * if left { -1.0 } else { 1.0 };
            let radius = tire.loaded_radius(static_load);
            let kingpin = front.then(|| p.steering.kingpin());
            let shaft = axle.cv_joints.filter(|_| front && p.layout().drives(0)).map(|cv| {
                let [jx, jy, jz] = cv.inner[usize::from(!left)];
                HalfShaft { inner: Vec3::new(jx, jy - y, jz), outer_inboard: cv.outer_inboard }
            });
            CornerParams {
                anchor: Vec3::new(x, y, -m.cg_height),
                left,
                kinematics: def.axle_geometry(front).corner(front, left),
                bump_stop: axle.bump_stop,
                droop_limit: axle.droop_limit.map(|droop| DroopLimit { droop }),
                static_load,
                preload: def.setup_loads()[usize::from(!front) * 2 + usize::from(!left)] - axle.unsprung_mass * GRAVITY,
                wheel_rate: axle.wheel_rate,
                tire_rate: tire.structure.vertical_stiffness,
                unsprung_mass: axle.unsprung_mass,
                bump: axle.bump_damping,
                rebound: axle.rebound_damping,
                anti_roll: axle.anti_roll_rate,
                camber,
                toe,
                radius,
                kingpin,
                shaft,
                compliance: axle.compliance.filter(|c| !c.is_zero()),
            }
        };
        let corners = [corner(true, true), corner(true, false), corner(false, true), corner(false, false)];
        let envelopes = std::array::from_fn(|i| {
            let tire = if i < 2 { &def.front_tire } else { &def.rear_tire };
            TireEnvelope::for_tire(tire, corners[i].static_load)
        });
        let rack = def.rack();
        Self {
            corners,
            envelopes,
            drivetrain: p.drivetrain(),
            steer_compliance: rack.as_ref().zip(p.steering.stiffness.filter(|k| !k.is_rigid())).map(|(r, k)| k.compliance(r.per_rad)),
            column_compliance: rack.as_ref().zip(p.steering.stiffness).map_or(0.0, |(r, k)| k.column_compliance(r.per_rad)),
            rack,
            sensor_radius: std::array::from_fn(|i| {
                if i < 2 { def.front_tire.effective_rolling_radius(def.static_load(true)) } else { def.rear_tire.effective_rolling_radius(def.static_load(false)) }
            }),
            isfc: p.indicated_sfc().unwrap_or(0.0),
            aids: AidsParams::new(p.brakes.abs, p.traction_control, p.stability_control),
            def,
        }
    }

    pub fn definition(&self) -> &CarDefinition {
        &self.def
    }

    pub fn drivetrain(&self) -> &DrivetrainParams {
        &self.drivetrain
    }

    pub fn tire(&self, i: usize) -> &Tire {
        if i < 2 { &self.def.front_tire } else { &self.def.rear_tire }
    }

    pub fn wheel_params(&self, i: usize) -> &WheelParams {
        if i < 2 { &self.def.front_wheel } else { &self.def.rear_wheel }
    }
}

#[derive(Debug, Clone)]
pub struct ModelRef(Arc<CarModel>);

impl ModelRef {
    pub fn new(model: CarModel) -> Self {
        Self(Arc::new(model))
    }
}

impl std::ops::Deref for ModelRef {
    type Target = CarModel;

    fn deref(&self) -> &CarModel {
        &self.0
    }
}
