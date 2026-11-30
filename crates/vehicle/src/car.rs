#![deny(clippy::disallowed_types)]

use apex_core::fmath::PortableMath;
use crate::GRAVITY;
use crate::aero::{AeroAttitude, AeroCoefficients, PlankParams};
use crate::aids::{AidsInput, AidsOutput, AidsState, DriverAids};
use crate::brakes::{AxleBrake, BrakeOutput, BrakeTemperatures, PedalSensor};
use crate::drivetrain::{DriveLayout, Drivetrain, DrivetrainOutput};
use apex_core::phase::{self, Phase};
use crate::fuel::FuelInTank;
use crate::params::{CarDefinition, MassProperties};
use crate::rollover::GroundSpring;
use crate::steering::{HalfShaft, KingpinAxis, Rack, ShaftLever, SteeredWheel};
use crate::suspension::{BumpStop, CornerKinematics, CornerPose};
use crate::model::{CarModel, ModelRef};
use crate::wheel::{TireModel, WheelInput, WheelOutput, WheelParams, Wheels};
use apex_tire::Tire;
use apex_core::math::{Mat3, Quat, Transform, Vec3};
use crate::ground::Ground;
use apex_core::surface::{Surface, SurfaceContact};
use apex_core::telemetry::Channel;
use apex_tire::{Ambient, HeatInput, ThermalState};

pub const AIR_DENSITY: f64 = 1.225;
pub const UPRIGHT_COS: f64 = 0.5;

pub const FL: usize = 0;
pub const FR: usize = 1;
pub const RL: usize = 2;
pub const RR: usize = 3;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Controls {
    pub steering_wheel_angle: f64,
    pub throttle: f64,
    pub brake: f64,
    pub clutch: Option<f64>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CornerOutput {
    pub wheel: WheelOutput,
    pub fz: f64,
    pub steer_angle: f64,
    pub travel: f64,
    pub suspension_force: f64,
    pub stop_force: f64,
    pub camber: f64,
    pub kingpin_moment: f64,
    pub kingpin_gear: f64,
    pub rack_yield: f64,
    pub contact: Vec3,
    pub normal: Vec3,
    pub surface_normal: Vec3,
    pub brake: BrakeOutput,
    pub half_shaft: Option<ShaftLever>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CarOutput {
    pub corners: [CornerOutput; 4],
    pub steering_torque: f64,
    pub rack_torque: f64,
    pub assist_torque: f64,
    pub kick_torque: f64,
    pub acceleration: Vec3,
    pub drivetrain: DrivetrainOutput,
    pub aero: AeroOutput,
    pub fuel: f64,
    pub fuel_flow: f64,
    pub fuel_tank: FuelTankOutput,
    pub aids: AidsOutput,
    pub rollover_force: f64,
}

#[derive(Debug, Clone, Copy)]
struct GroundPush {
    force: Vec3,
    torque: Vec3,
    push: f64,
    friction: Vec3,
    slide: Vec3,
    ground: Vec3,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FuelTankOutput {
    pub slosh: [f64; 2],
    pub height: f64,
    pub pickup_depth: f64,
    pub collector: f64,
    pub starved: bool,
    pub dry: bool,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AeroOutput {
    pub attitude: AeroAttitude,
    pub coefficients: AeroCoefficients,
    pub downforce: [f64; 2],
    pub drag: f64,
    pub axle_line_height: [f64; 2],
    pub plank_force: f64,
    pub plank_friction: f64,
    pub plank_skids: u8,
    pub plank_power: f64,
    pub plank_point: Vec3,
    pub plank_slide: Vec3,
    pub plank_wear: f64,
}

impl AeroOutput {
    pub const TELEMETRY_WIDTH: usize = 13;

    pub fn telemetry_channels() -> Vec<Channel> {
        vec![
            Channel::new("ride_height_front", "mm"),
            Channel::new("ride_height_rear", "mm"),
            Channel::new("aero_yaw", "deg"),
            Channel::new("aero_roll", "deg"),
            Channel::new("cla_front", "m^2"),
            Channel::new("cla_rear", "m^2"),
            Channel::new("cda", "m^2"),
            Channel::new("aero_balance", "%"),
            Channel::new("downforce_front", "N"),
            Channel::new("downforce_rear", "N"),
            Channel::new("drag", "N"),
            Channel::new("plank_force", "N"),
            Channel::new("plank_friction", "N"),
        ]
    }

    pub fn telemetry_row(&self) -> [f64; Self::TELEMETRY_WIDTH] {
        let (a, c) = (&self.attitude, &self.coefficients);
        [
            a.ride_height[0] * 1e3,
            a.ride_height[1] * 1e3,
            a.yaw.to_degrees(),
            a.roll.to_degrees(),
            c.front,
            c.rear,
            c.drag,
            c.front_share() * 100.0,
            self.downforce[0],
            self.downforce[1],
            self.drag,
            self.plank_force,
            self.plank_friction,
        ]
    }
}

#[derive(Debug, Clone, Copy)]
struct Corners {
    axis: [Option<KingpinAxis>; 4],
    travel: [f64; 4],
    travel_rate: [f64; 4],
    rubber: [f64; 4],
    yielded: [(f64, f64); 4],
    rack_yield: [f64; 4],
}

const COMPLIANCE_LAG: f64 = 0.005;

const PLACE_PASSES: usize = 4;

const CONTACT_QUERY_ABOVE: f64 = 0.3;

const RESTING_IMBALANCE: f64 = 1e-6;

const REST_LIFT: usize = 0;
const REST_PITCH: usize = 1;
const REST_ROLL: usize = 2;
const REST_TRAVEL: usize = 3;
const REST_UNKNOWNS: usize = REST_TRAVEL + 4;

struct RestOnSprings {
    lift: f64,
    pitch: f64,
    roll: f64,
    travel: [f64; 4],
}

fn solve_linear<const N: usize>(mut a: [[f64; N]; N], mut b: [f64; N]) -> Option<[f64; N]> {
    for col in 0..N {
        let pivot = (col..N).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        if a[pivot][col].abs() < f64::EPSILON {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in col + 1..N {
            let f = a[row][col] / a[col][col];
            for k in col..N {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0; N];
    for row in (0..N).rev() {
        let rest: f64 = (row + 1..N).map(|k| a[row][k] * x[k]).sum();
        x[row] = (b[row] - rest) / a[row][row];
    }
    Some(x)
}

#[derive(Debug, Clone)]
pub struct Car {
    model: ModelRef,
    ground: Ground,
    pub state: CarState,
}

#[derive(Debug, Clone, Copy)]
pub struct CarState {
    corners: Corners,
    wheels: Wheels<4>,
    drivetrain: Drivetrain,
    mass: MassProperties,
    fuel: Option<f64>,
    tank: Option<FuelInTank>,
    cg_rate: Vec3,
    brakes: Option<[BrakeTemperatures; 4]>,
    pads: Option<[f64; 4]>,
    plank_wear: [f64; PlankParams::MAX_SKIDS],
    pedal_sensor: PedalSensor,
    pub position: Vec3,
    pub orientation: Quat,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    prev_steer: Option<[f64; 4]>,
    prev_accel: Vec3,
    enveloping: bool,
    external: (Vec3, Vec3),
    damage: Damage,
    assist: Option<f64>,
    aids: AidsState,
    kingpin_kick: Option<([f64; 2], f64)>,
    steering_wheel_angle: f64,
}

impl CarState {
    fn new(model: &CarModel) -> Self {
        let def = &model.def;
        let p = &def.params;
        Self {
            corners: Corners {
                axis: model.corners.map(|c| c.kingpin.map(|g| KingpinAxis::new(&g, c.left, c.camber, c.radius))),
                travel: [0.0; 4],
                travel_rate: [0.0; 4],
                rubber: [0.0; 4],
                yielded: [(0.0, 0.0); 4],
                rack_yield: [0.0; 4],
            },
            wheels: Wheels::new(std::array::from_fn(|i| model.tire(i))),
            drivetrain: Drivetrain::new(&model.drivetrain),
            mass: p.mass_properties(0.0),
            fuel: None,
            tank: None,
            cg_rate: Vec3::ZERO,
            brakes: p.brakes.has_hardware().then(|| Car::warm_brake_states(def)),
            pads: Car::new_pads(def),
            plank_wear: [0.0; PlankParams::MAX_SKIDS],
            pedal_sensor: PedalSensor::Force,
            position: Vec3::new(0.0, 0.0, p.mass.cg_height),
            orientation: Quat::IDENTITY,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            prev_steer: None,
            prev_accel: Vec3::ZERO,
            enveloping: true,
            external: (Vec3::ZERO, Vec3::ZERO),
            damage: Damage::default(),
            assist: None,
            aids: AidsState::default(),
            kingpin_kick: None,
            steering_wheel_angle: 0.0,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct WheelRef<'a> {
    pub tire: &'a Tire,
    pub params: &'a WheelParams,
    pub wheels: &'a Wheels<4>,
    pub lane: usize,
}

impl WheelRef<'_> {
    pub fn tire(&self) -> &Tire {
        self.tire
    }

    pub fn omega(&self) -> f64 {
        self.wheels.omega(self.lane)
    }

    pub fn thermal(&self) -> &ThermalState {
        self.wheels.thermal(self.lane)
    }

    pub fn ambient(&self) -> &Ambient {
        self.wheels.ambient(self.lane)
    }

    pub fn thermal_grip_enabled(&self) -> bool {
        self.wheels.thermal_grip_enabled(self.lane)
    }

    pub fn tire_model(&self) -> TireModel {
        self.wheels.tire_model(self.lane)
    }

    pub fn brush_state(&self) -> &apex_tire::BrushState {
        self.wheels.brush_state(self.lane)
    }

    pub fn pressure(&self) -> f64 {
        self.wheels.pressure(self.lane, self.tire)
    }

    pub fn thermal_grip(&self) -> f64 {
        self.wheels.thermal_grip(self.lane, self.tire)
    }

    pub fn inertia(&self) -> f64 {
        self.params.inertia
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Damage {
    pub enabled: bool,
    pub toe: [f64; 4],
}

impl Damage {
    pub const MAX_TOE: f64 = 0.08;

    pub fn any(&self) -> bool {
        self.toe.iter().any(|t| *t != 0.0)
    }
}

impl Car {
    pub fn new(def: CarDefinition) -> Self {
        Self::of(ModelRef::new(CarModel::new(def)))
    }

    pub fn of(model: ModelRef) -> Self {
        Self { state: CarState::new(&model), model, ground: Ground::Flat }
    }

    pub fn model(&self) -> &ModelRef {
        &self.model
    }

    pub fn set_surface(&mut self, ground: impl Into<Ground>) {
        self.ground = ground.into();
    }

    pub fn set_tire_enveloping(&mut self, on: bool) {
        self.state.enveloping = on;
    }

    pub fn set_ambient(&mut self, ambient: Ambient) {
        for i in 0..4 {
            self.state.wheels.set_ambient(i, ambient);
        }
        self.state.drivetrain.set_ambient_temperature(ambient.air);
    }

    pub fn set_tire_temperatures(&mut self, temperature: f64) {
        for i in 0..4 {
            self.state.wheels.set_thermal(i, ThermalState::uniform(temperature));
        }
    }

    pub fn warm_tires(&mut self) {
        for i in 0..4 {
            self.state.wheels.set_thermal(i, self.model.tire(i).thermal.warm());
        }
    }

    fn warm_brake_states(def: &CarDefinition) -> [BrakeTemperatures; 4] {
        let b = &def.params.brakes;
        std::array::from_fn(|i| if i < RL { &b.front } else { &b.rear }.as_ref().map_or(BrakeTemperatures::uniform(0.0), |a| a.warm()))
    }

    fn new_pads(def: &CarDefinition) -> Option<[f64; 4]> {
        let b = &def.params.brakes;
        let (front, rear) = (b.front.as_ref()?.pad.thickness()?, b.rear.as_ref()?.pad.thickness()?);
        Some([front, front, rear, rear])
    }

    pub fn pad_thickness(&self) -> Option<[f64; 4]> {
        self.state.pads
    }

    pub fn set_pad_thickness(&mut self, pads: Option<[f64; 4]>) {
        if let (Some(p), Some(s)) = (&mut self.state.pads, pads) {
            *p = s;
        }
    }

    pub fn plank_wear(&self) -> &[f64] {
        &self.state.plank_wear[..self.skids()]
    }

    fn skids(&self) -> usize {
        self.model.def.params.plank.as_ref().map_or(0, |pl| pl.skids.len())
    }

    pub fn set_plank_wear(&mut self, wear: &[f64]) {
        let n = self.skids();
        if wear.len() == n {
            self.state.plank_wear[..n].copy_from_slice(wear);
        }
    }

    pub fn plank_lost(&self) -> f64 {
        let area = self.model.def.params.plank.as_ref().and_then(|pl| pl.skid_area_mm2).unwrap_or(0.0) * 1e-6;
        self.plank_wear().iter().sum::<f64>() * area
    }

    pub fn set_brake_pedal(&mut self, sensor: PedalSensor) {
        self.state.pedal_sensor = sensor;
    }

    pub fn brake_pedal(&self) -> PedalSensor {
        self.state.pedal_sensor
    }

    pub fn set_brake_temperatures(&mut self, temperature: f64) {
        if let Some(b) = &mut self.state.brakes {
            *b = [BrakeTemperatures::uniform(temperature); 4];
        }
    }

    pub fn warm_brakes(&mut self) {
        if self.state.brakes.is_some() {
            self.state.brakes = Some(Self::warm_brake_states(&self.model.def));
        }
    }

    pub fn brake_temperatures(&self) -> Option<[BrakeTemperatures; 4]> {
        self.state.brakes
    }

    pub fn set_brake_states(&mut self, states: Option<[BrakeTemperatures; 4]>) {
        if let (Some(b), Some(s)) = (&mut self.state.brakes, states) {
            *b = s;
        }
    }

    pub fn state_digest(&self) -> u64 {
        let (m, st) = (&*self.model, &self.state);
        let corners: [_; 4] = std::array::from_fn(|i| digest::Corner::of(&m.corners[i], &st.corners, i));
        let wheels: [_; 4] = std::array::from_fn(|i| st.wheels.legacy_debug(i, m.tire(i), m.wheel_params(i)));
        let (params, state) = (digest::Text(m.drivetrain.legacy_debug()), digest::Text(st.drivetrain.legacy_debug(&m.drivetrain)));
        let drivetrain = digest::Owner { name: "Drivetrain", field: ("params", &params), state: (&state, "Drivetrain") };
        let digest = apex_core::digest::debug_digest(&(
            &corners,
            &wheels,
            &drivetrain,
            (st.fuel, st.mass, st.brakes, st.pads, st.pedal_sensor, st.tank, st.cg_rate, self.plank_wear()),
            self.state.position,
            self.state.orientation,
            self.state.velocity,
            self.state.angular_velocity,
            self.state.prev_steer,
            self.state.prev_accel,
            self.state.enveloping,
            self.state.damage,
        ));
        match &m.aids {
            Some(params) => apex_core::digest::debug_digest(&(digest, st.aids.legacy_debug(params))),
            None => digest,
        }
    }

    pub fn set_aids(&mut self, on: DriverAids) {
        self.state.aids.set_on(on);
    }

    pub fn aids(&self) -> Option<(DriverAids, DriverAids)> {
        self.model.aids.as_ref().map(|p| (p.fitted(), self.state.aids.on()))
    }

    pub fn set_fuel(&mut self, fuel: Option<f64>) -> Result<(), String> {
        let p = &self.model.def.params;
        self.state.fuel = match (fuel, &p.fuel) {
            (None, _) => None,
            (Some(_), None) => return Err("the car file has no [fuel] tank".into()),
            (Some(kg), Some(tank)) if kg >= 0.0 => Some(kg.min(tank.capacity())),
            (Some(kg), _) => return Err(format!("fuel load {kg} kg: expected 0 or more")),
        };
        self.state.mass = p.mass_properties(self.state.fuel.unwrap_or(0.0));
        self.state.tank = self.state.fuel.and(p.fuel.as_ref().and_then(|f| f.tank.as_ref())).map(FuelInTank::new);
        self.state.cg_rate = Vec3::ZERO;
        self.state.drivetrain.set_fuel_supply(self.state.fuel.is_none_or(|f| f > 0.0));
        Ok(())
    }

    pub fn refuel(&mut self, target: f64, dt: f64) -> Result<bool, String> {
        let (Some(fuel), Some(tank)) = (self.state.fuel, self.model.def.params.fuel) else {
            return Err("the car carries no fuel to add to".into());
        };
        let target = target.min(tank.capacity());
        let now = (fuel + tank.refuel_l_per_s * tank.density_kg_per_l * dt).min(target).max(fuel);
        self.state.fuel = Some(now);
        if now > 0.0 {
            self.state.drivetrain.set_fuel_supply(true);
            if let Some(t) = &mut self.state.tank {
                t.starved = false;
            }
        }
        Ok(now >= target)
    }

    pub fn fuel(&self) -> Option<f64> {
        self.state.fuel
    }

    pub fn mass_properties(&self) -> &MassProperties {
        &self.state.mass
    }

    pub fn set_damage(&mut self, on: bool) {
        self.state.damage.enabled = on;
    }

    pub fn damage(&self) -> &Damage {
        &self.state.damage
    }

    pub fn bend(&mut self, corner: usize, by: f64) {
        if self.state.damage.enabled {
            let t = &mut self.state.damage.toe[corner];
            *t = (*t + by).clamp(-Damage::MAX_TOE, Damage::MAX_TOE);
        }
    }

    pub fn tire_temperatures(&self) -> [ThermalState; 4] {
        std::array::from_fn(|i| *self.state.wheels.thermal(i))
    }

    pub fn set_tire_states(&mut self, states: [ThermalState; 4]) {
        for (i, s) in states.into_iter().enumerate() {
            self.state.wheels.set_thermal(i, s);
        }
    }

    pub fn set_thermal_grip(&mut self, on: bool) {
        for i in 0..4 {
            self.state.wheels.set_thermal_grip(i, on);
        }
    }

    pub fn set_tire_model(&mut self, model: TireModel) -> Result<(), String> {
        if model == TireModel::Brush && (0..4).any(|i| self.model.tire(i).brush.is_none()) {
            return Err("a tire file of this car has no [brush] section".into());
        }
        for i in 0..4 {
            self.state.wheels.set_tire_model(i, self.model.tire(i), model)?;
        }
        Ok(())
    }

    pub fn tire_model(&self) -> TireModel {
        self.state.wheels.tire_model(0)
    }

    pub fn tire_enveloping(&self) -> bool {
        self.state.enveloping
    }

    pub fn ground(&self) -> &Ground {
        &self.ground
    }

    pub fn place(&mut self, x: f64, y: f64, yaw: f64) {
        let fresh = CarState::new(&self.model);
        let (old, mut new) = (&self.state.wheels, fresh.wheels);
        for i in 0..4 {
            new.set_thermal(i, *old.thermal(i));
            new.set_ambient(i, *old.ambient(i));
            new.set_thermal_grip(i, old.thermal_grip_enabled(i));
            new.set_tire_model(i, self.model.tire(i), old.tire_model(i)).expect("same tire as before");
        }
        self.state.wheels = new;
        self.state.corners = fresh.corners;
        let (auto_start, oil, air) = (self.state.drivetrain.auto_start(), self.state.drivetrain.oil_temperature(), self.state.drivetrain.ambient_temperature());
        let (clutch, lining) = (self.state.drivetrain.clutch_temperature(), self.state.drivetrain.clutch_lining());
        self.state.drivetrain = fresh.drivetrain;
        self.state.drivetrain.set_clutch_temperature(clutch);
        self.state.drivetrain.set_clutch_lining(lining);
        self.state.drivetrain.set_auto_start(auto_start);
        self.state.drivetrain.set_oil_temperature(&self.model.drivetrain, oil);
        self.state.drivetrain.set_ambient_temperature(air);
        self.state.drivetrain.set_fuel_supply(self.state.fuel.is_none_or(|f| f > 0.0));
        if let Some(t) = &mut self.state.tank {
            *t = FuelInTank::new(self.model.def.params.fuel.as_ref().and_then(|f| f.tank.as_ref()).expect("a tank box"));
        }
        self.state.cg_rate = Vec3::ZERO;
        self.state.prev_steer = None;
        self.state.prev_accel = Vec3::ZERO;
        self.state.aids.reset();
        self.state.velocity = Vec3::ZERO;
        self.state.angular_velocity = Vec3::ZERO;
        let heading = Quat::from_axis_angle(Vec3::Z, yaw);
        self.state.orientation = heading;
        for _ in 0..PLACE_PASSES {
            self.settle_on_ground_under_anchors(x, y, heading);
        }
        for _ in 0..PLACE_PASSES {
            let Some(rest) = self.at_rest_on_springs() else { break };
            self.state.position.z += rest.lift;
            self.state.orientation = self.state.orientation * Quat::from_axis_angle(Vec3::Y, -rest.pitch) * Quat::from_axis_angle(Vec3::X, rest.roll);
            self.state.corners.travel = rest.travel;
        }
    }

    fn anchors_over_tire_contacts(&self) -> [f64; 4] {
        let rot = self.state.orientation;
        let anchors = self.model.corners.map(|c| self.state.position + rot.rotate(c.anchor));
        let mut ground = self.ground.contacts(anchors.map(|a| a + Vec3::Z * CONTACT_QUERY_ABOVE));
        let ahead = rot.rotate(Vec3::X);
        if let (true, Some(heading)) = (self.state.enveloping, Vec3::new(ahead.x, ahead.y, 0.0).try_normalize()) {
            for (i, g) in ground.iter_mut().enumerate() {
                *g = self.model.envelopes[i].contact(&self.ground, anchors[i] + Vec3::Z * CONTACT_QUERY_ABOVE, g, heading);
            }
        }
        std::array::from_fn(|i| ground[i].normal.dot(anchors[i] - ground[i].point))
    }

    fn at_rest_on_springs(&self) -> Option<RestOnSprings> {
        let (cs, mass) = (&self.model.corners, &self.state.mass);
        let gravity = self.state.orientation.inverse_rotate(Vec3::new(0.0, 0.0, -GRAVITY));
        let normal_g = -gravity.z;
        let above_ground = self.anchors_over_tire_contacts();
        let arm = cs.each_ref().map(|c| c.anchor - mass.cg);
        let cg_over_ground = -(arm[FL].z + arm[FR].z + arm[RL].z + arm[RR].z) / 4.0;
        let mut a = [[0.0; REST_UNKNOWNS]; REST_UNKNOWNS];
        let mut b = [0.0; REST_UNKNOWNS];
        let whole_car = [
            ([1.0; 4], mass.mass * normal_g),
            (arm.map(|r| r.x), mass.mass * gravity.x * cg_over_ground),
            (arm.map(|r| r.y), mass.mass * gravity.y * cg_over_ground),
        ];
        for (row, (lever, total)) in whole_car.into_iter().enumerate() {
            b[row] = total;
            for (i, c) in cs.iter().enumerate() {
                let w = lever[i] * c.tire_rate;
                b[row] -= lever[i] * (c.static_load - c.tire_rate * above_ground[i]);
                a[row][REST_LIFT] -= w;
                a[row][REST_PITCH] -= w * c.anchor.x;
                a[row][REST_ROLL] -= w * c.anchor.y;
                a[row][REST_TRAVEL + i] -= w;
            }
        }
        for (i, c) in cs.iter().enumerate() {
            let row = REST_TRAVEL + i;
            a[row][REST_LIFT] = -c.tire_rate;
            a[row][REST_PITCH] = -c.tire_rate * c.anchor.x;
            a[row][REST_ROLL] = -c.tire_rate * c.anchor.y;
            a[row][REST_TRAVEL + i] = -(c.tire_rate + c.wheel_rate + c.anti_roll);
            a[row][REST_TRAVEL + (i ^ 1)] = c.anti_roll;
            b[row] = c.preload + c.unsprung_mass * normal_g - (c.static_load - c.tire_rate * above_ground[i]);
        }
        if b.iter().all(|r| r.abs() < RESTING_IMBALANCE) {
            return None;
        }
        let u = solve_linear(a, b)?;
        Some(RestOnSprings { lift: u[REST_LIFT], pitch: u[REST_PITCH], roll: u[REST_ROLL], travel: std::array::from_fn(|i| u[REST_TRAVEL + i]) })
    }

    fn settle_on_ground_under_anchors(&mut self, x: f64, y: f64, heading: Quat) {
        let from_above = Vec3::new(x, y, f64::MAX);
        let a = self.model.corners.map(|c| c.anchor);
        let h = a.map(|a| {
            let under = self.state.orientation.rotate(a);
            self.ground.height(from_above + Vec3::new(under.x, under.y, 0.0))
        });
        let rise_ahead = 0.5 * (h[FL] + h[FR] - h[RL] - h[RR]) / (0.5 * (a[FL].x + a[FR].x - a[RL].x - a[RR].x));
        let rise_left = 0.5 * (h[FL] - h[FR] + h[RL] - h[RR]) / (0.5 * (a[FL].y - a[FR].y + a[RL].y - a[RR].y));
        let mean = (h[FL] + h[FR] + h[RL] + h[RR]) / 4.0;
        if rise_ahead == 0.0 && rise_left == 0.0 {
            self.state.orientation = heading;
            self.state.position = Vec3::new(x, y, mean + self.model.def.params.mass.cg_height);
        } else {
            let pitch = rise_ahead.clamp(-1.0, 1.0).pasin();
            let roll = (rise_left / pitch.pcos()).clamp(-1.0, 1.0).pasin();
            self.state.orientation = heading * Quat::from_axis_angle(Vec3::Y, -pitch) * Quat::from_axis_angle(Vec3::X, roll);
            let centroid = (a[FL] + a[FR] + a[RL] + a[RR]) * 0.25;
            self.state.position = Vec3::new(x, y, mean - self.state.orientation.rotate(centroid).z);
        }
    }

    pub fn definition(&self) -> &CarDefinition {
        &self.model.def
    }

    pub fn kingpin(&self, corner: usize) -> Option<&KingpinAxis> {
        self.state.corners.axis[corner].as_ref()
    }

    pub fn corner_kinematics(&self, corner: usize) -> &CornerKinematics {
        &self.model.corners[corner].kinematics
    }

    pub fn wheel(&self, corner: usize) -> WheelRef<'_> {
        WheelRef { tire: self.model.tire(corner), params: self.model.wheel_params(corner), wheels: &self.state.wheels, lane: corner }
    }

    pub fn drivetrain(&self) -> &Drivetrain {
        &self.state.drivetrain
    }

    pub fn driven_wheels(&self) -> [bool; 4] {
        self.model.def.params.driven_wheels()
    }

    pub fn shift_up(&mut self) {
        self.state.drivetrain.shift_up(&self.model.drivetrain);
    }

    pub fn shift_down(&mut self) {
        self.state.drivetrain.shift_down(&self.model.drivetrain);
    }

    pub fn set_lever(&mut self, lever: Option<i32>) {
        self.state.drivetrain.set_lever(&self.model.drivetrain, lever);
    }

    pub fn set_starter(&mut self, pressed: bool) {
        self.state.drivetrain.set_starter(pressed);
    }

    pub fn set_engine_temperature(&mut self, temperature: f64) {
        self.state.drivetrain.set_oil_temperature(&self.model.drivetrain, temperature);
    }

    pub fn engine_temperature(&self) -> f64 {
        self.state.drivetrain.oil_temperature()
    }

    pub fn set_clutch_temperature(&mut self, temperature: f64) {
        self.state.drivetrain.set_clutch_temperature(temperature);
    }

    pub fn clutch_temperature(&self) -> f64 {
        self.state.drivetrain.clutch_temperature()
    }

    pub fn clutch_lining(&self) -> Option<f64> {
        self.state.drivetrain.clutch_lining()
    }

    pub fn set_clutch_lining(&mut self, lining: Option<f64>) {
        self.state.drivetrain.set_clutch_lining(lining);
    }

    pub fn stop_engine(&mut self) {
        self.state.drivetrain.stop_engine(&self.model.drivetrain);
    }

    pub fn set_auto_start(&mut self, on: bool) {
        self.state.drivetrain.set_auto_start(on);
    }

    pub fn set_speed(&mut self, speed: f64) {
        self.state.velocity = self.state.orientation.rotate(Vec3::X) * speed;
        for i in 0..4 {
            self.state.wheels.set_rolling(i, self.model.tire(i), speed, self.model.corners[i].static_load);
        }
        let axle = |l: usize, r: usize| 0.5 * (self.state.wheels.omega(l) + self.state.wheels.omega(r));
        let p = &self.model.def.params;
        let carrier = match (p.layout(), &p.centre_diff) {
            (DriveLayout::Front, _) => axle(FL, FR),
            (DriveLayout::All, Some(c)) => c.front_share * c.front_ratio * axle(FL, FR) + (1.0 - c.front_share) * axle(RL, RR),
            _ => axle(RL, RR),
        };
        self.state.drivetrain.match_speed(&self.model.drivetrain, carrier);
        self.state.aids.reset();
    }

    pub fn upright(&self) -> bool {
        self.state.orientation.rotate(Vec3::Z).z > UPRIGHT_COS
    }

    pub fn body_velocity(&self) -> Vec3 {
        self.state.orientation.inverse_rotate(self.state.velocity)
    }

    pub fn pose(&self) -> Transform {
        Transform::new(self.state.position, self.state.orientation)
    }

    pub fn steer_angles(&self, steering_wheel_angle: f64) -> [f64; 4] {
        let [l, r] = self.front_steer(steering_wheel_angle).map(|(angle, _)| angle);
        [l, r, 0.0, 0.0]
    }

    pub fn rack(&self) -> Option<&Rack> {
        self.model.rack.as_ref()
    }

    pub fn front_steer(&self, steering_wheel_angle: f64) -> [(f64, f64); 2] {
        if let Some(rack) = &self.model.rack {
            let x = rack.position(steering_wheel_angle);
            return [FL, FR].map(|i| {
                let (c, travel) = (&self.model.corners[i], self.state.corners.travel[i]);
                let pose = c.kinematics.pose_with_rack(travel, x);
                (pose.steer - c.kinematics.pose(travel).steer, pose.steer_per_rack * rack.rate(steering_wheel_angle))
            });
        }
        let p = &self.model.def.params;
        let s = &p.steering;
        let lock = s.max_wheel_angle_deg.to_radians();
        let d = s.road_wheel(steering_wheel_angle).clamp(-lock, lock);
        let pitch = s.pitch(steering_wheel_angle.clamp(-s.lock(), s.lock()));
        let l = p.geometry.wheelbase;
        let t = d.ptan();
        let half = 0.5 * p.geometry.track_front * s.ackermann;
        [half, -half].map(|h| {
            let den = l - h * t;
            let u = l * t / den;
            let rate = l * l / (den * den) * (1.0 + t * t) / (1.0 + u * u) / s.ratio * pitch;
            (u.patan(), rate)
        })
    }

    pub fn apply_external(&mut self, force: Vec3, moment: Vec3) {
        self.state.external.0 += force;
        self.state.external.1 += moment;
    }

    fn floor_point(&self, rot: &Mat3, x: f64, y: f64, height: f64) -> Vec3 {
        let p = &self.model.def.params;
        let front_axle = p.geometry.wheelbase * (1.0 - p.mass.weight_front);
        rot.mul_vec(Vec3::new(front_axle - x, y, height - p.mass.cg_height))
    }

    fn ground_under(&self, point: Vec3) -> SurfaceContact {
        let _phase = phase::enter(Phase::Surface);
        self.ground.contact(point + Vec3::Z * 0.3)
    }

    fn aero_attitude(&self, contact: &[Vec3; 4], normal: &[Vec3; 4]) -> (AeroAttitude, [f64; 2]) {
        let p = &self.model.def.params;
        let Some(map) = &p.aero.map else { return (AeroAttitude::default(), [0.0; 2]) };
        let rot = self.state.orientation.to_mat3();
        let wb = p.geometry.wheelbase;
        let n = (normal[FL] + normal[FR] + normal[RL] + normal[RR]).try_normalize().unwrap_or(Vec3::Z);
        let (mid_front, mid_rear) = ((contact[FL] + contact[FR]) * 0.5, (contact[RL] + contact[RR]) * 0.5);
        let xs = map.reference_x(wb);
        let mut axle_line = [0.0; 2];
        let ride_height = std::array::from_fn(|k| {
            let point = self.state.position + self.floor_point(&rot, xs[k], 0.0, map.ride_height[k]);
            let line = mid_front + (mid_rear - mid_front) * (xs[k] / wb);
            axle_line[k] = (point - line).dot(n);
            let g = self.ground_under(point);
            (point - g.point).dot(g.normal)
        });
        let v = self.body_velocity();
        let attitude = AeroAttitude {
            ride_height,
            yaw: if v.x.abs() + v.y.abs() < 0.5 { 0.0 } else { v.y.abs().patan2(v.x) },
            roll: rot.column(1).dot(n).clamp(-1.0, 1.0).pasin().abs(),
        };
        (attitude, axle_line)
    }

    fn ground_push(&self, omega: Vec3, r: Vec3, spring: GroundSpring) -> Option<GroundPush> {
        const CREEP: f64 = 0.05;
        let point = self.state.position + r;
        let g = self.ground_under(point);
        let n = g.normal;
        let depth = (g.point - point).dot(n);
        if depth <= 0.0 {
            return None;
        }
        let v = self.state.velocity + omega.cross(r);
        let vn = v.dot(n);
        let push = (spring.stiffness * depth - spring.damping * vn).max(0.0);
        let slide = v - n * vn;
        let friction = slide * (-spring.friction * push / (slide.length_squared() + CREEP * CREEP).sqrt());
        let force = n * push + friction;
        Some(GroundPush { force, torque: (r + n * depth).cross(force), push, friction, slide, ground: g.point })
    }

    fn plank_force(&self, out: &mut AeroOutput) -> (Vec3, Vec3, [f64; PlankParams::MAX_SKIDS]) {
        let mut work = [0.0; PlankParams::MAX_SKIDS];
        let Some(plank) = &self.model.def.params.plank else { return (Vec3::ZERO, Vec3::ZERO, work) };
        let spring = GroundSpring { stiffness: plank.stiffness, damping: plank.damping, friction: plank.friction };
        let rot = self.state.orientation.to_mat3();
        let omega = rot.mul_vec(self.state.angular_velocity);
        let (mut force, mut torque) = (Vec3::ZERO, Vec3::ZERO);
        let (mut centre, mut slid) = (Vec3::ZERO, Vec3::ZERO);
        for (k, &[x, y, height]) in plank.skids.iter().enumerate() {
            let r = self.floor_point(&rot, x, y, height + self.state.plank_wear[k]);
            let Some(c) = self.ground_push(omega, r, spring) else { continue };
            force += c.force;
            torque += c.torque;
            out.plank_force += c.push;
            out.plank_friction += c.friction.length();
            out.plank_skids += 1;
            let speed = c.slide.length();
            let power = c.friction.length() * speed;
            out.plank_power += power;
            let weight = power + 1e-3 * c.push + 1e-9;
            centre += (c.ground - self.state.position) * weight;
            slid += c.slide * weight;
            work[k] = c.push * speed;
        }
        if out.plank_skids > 0 {
            let total = out.plank_power + 1e-3 * out.plank_force + 1e-9 * f64::from(out.plank_skids);
            out.plank_point = self.state.position + centre * (1.0 / total);
            out.plank_slide = slid * (1.0 / total);
        }
        (force, torque, work)
    }

    fn rollover_force(&self) -> (Vec3, Vec3, f64) {
        let Some(rollover) = &self.model.def.params.rollover else { return (Vec3::ZERO, Vec3::ZERO, 0.0) };
        let rot = self.state.orientation.to_mat3();
        let omega = rot.mul_vec(self.state.angular_velocity);
        let (mut force, mut torque, mut push) = (Vec3::ZERO, Vec3::ZERO, 0.0);
        for &[x, y, height] in &rollover.points {
            let r = self.floor_point(&rot, x, y, height);
            if let Some(c) = self.ground_push(omega, r, rollover.spring()) {
                force += c.force;
                torque += c.torque;
                push += c.push;
            }
        }
        (force, torque, push)
    }

    pub fn set_kingpin_kick(&mut self, moments: [f64; 2], max_rim: f64) {
        self.state.kingpin_kick = (moments != [0.0; 2]).then_some((moments, max_rim));
    }

    pub fn steering_wheel_angle(&self) -> f64 {
        self.state.steering_wheel_angle
    }

    pub fn step(&mut self, controls: &Controls, dt: f64) -> CarOutput {
        apex_core::profile_scope!("car step");
        let _phase = phase::enter(Phase::Car);
        self.state.steering_wheel_angle = controls.steering_wheel_angle;
        let p = &self.model.def.params;
        let mass = self.state.mass.mass;
        let gravity = Vec3::new(0.0, 0.0, -GRAVITY);
        let rot = self.state.orientation.to_mat3();
        let to_body = rot.transpose();
        let omega_world = rot.mul_vec(self.state.angular_velocity);
        let body_up = rot.column(2);
        let rack = self.model.rack.as_ref().map(|r| (r.position(controls.steering_wheel_angle), r.rate(controls.steering_wheel_angle)));
        let front_steer = if rack.is_some() { [(0.0, 0.0); 2] } else { self.front_steer(controls.steering_wheel_angle) };
        let driver_steer = [front_steer[0].0, front_steer[1].0, 0.0, 0.0];
        let pedal = controls.brake.clamp(0.0, 1.0);
        let axle_brakes = [p.brakes.axle(true), p.brakes.axle(false)];
        let vapour = self.state.brakes.map_or([0.0; 2], |b| [b[FL].vapour + b[FR].vapour, b[RL].vapour + b[RR].vapour]);
        let hydraulics = [p.brakes.hydraulics(true, pedal, vapour[0], self.state.pedal_sensor), p.brakes.hydraulics(false, pedal, vapour[1], self.state.pedal_sensor)];
        let mut throttle = controls.throttle;
        let mut wheel_pedal = [hydraulics[0].0, hydraulics[0].0, hydraulics[1].0, hydraulics[1].0];
        let mut aids_out = AidsOutput::default();
        if let Some(aids) = &self.model.aids {
            let input = AidsInput {
                wheel_speed: std::array::from_fn(|i| self.state.wheels.omega(i) * self.model.sensor_radius[i]),
                pedal: [hydraulics[0].0, hydraulics[1].0],
                driven: p.driven_wheels(),
                steer: {
                    let lock = p.steering.max_wheel_angle_deg.to_radians();
                    p.steering.road_wheel(controls.steering_wheel_angle).clamp(-lock, lock)
                },
                yaw_rate: self.state.angular_velocity.z,
                accel_x: to_body.mul_vec(self.state.prev_accel - gravity).x,
                engine_rpm: self.state.drivetrain.rpm(),
                idle_rpm: p.engine.idle_rpm,
                line_pressure: [p.brakes.line_pressure(true).unwrap_or(0.0), p.brakes.line_pressure(false).unwrap_or(0.0)],
                wheelbase: p.geometry.wheelbase,
            };
            (wheel_pedal, throttle, aids_out) = aids.step(&mut self.state.aids, &input, controls.throttle, dt);
        }

        let mut out = CarOutput { aids: aids_out, ..CarOutput::default() };
        let body = Body { rot, to_body, omega_world };
        let steering = Steering { rack, front: front_steer, driver: driver_steer };
        let brakes = Brakes { axles: axle_brakes, wheel_pedal, hydraulics };
        let mut lanes = Lanes::default();

        let (m, st) = (&*self.model, &mut self.state);
        let kinematics = m.suspension_kinematics(st, &body, &steering, dt, &mut lanes);
        let (ground, surface) = m.ground_contact(st, &self.ground, &body, &kinematics, &lanes.steer);
        let patches = m.contact_patches(st, &body, &kinematics, &ground, &surface, &lanes.steer, &brakes);
        let (mut wheels, heat) = m.tire_forces(st, &patches, dt);
        m.tire_thermal(st, &heat, &mut wheels, dt);
        let mut torque = m.tire_loads(st, &body, &kinematics, &patches, &surface, &wheels, dt, &mut lanes, &mut out);
        st.prev_steer = Some(lanes.steer);
        m.wheel_spin(st, throttle, controls.clutch, &patches, &lanes, dt, &mut out);
        m.brake_heat(st, &patches, dt, &mut out);

        if let Some(fuel) = &mut self.state.fuel {
            out.fuel_flow = self.model.isfc * out.drivetrain.indicated_power;
            *fuel = (*fuel - out.fuel_flow * dt).max(0.0);
            out.fuel = *fuel;
            out.fuel_tank.dry = *fuel == 0.0;
            if *fuel == 0.0 {
                self.state.drivetrain.set_fuel_supply(false);
            }
            if let (Some(t), Some(f)) = (&mut self.state.tank, &p.fuel)
                && let Some(box_) = &f.tank
            {
                let litres = *fuel / f.density_kg_per_l;
                t.feed(box_, litres, out.fuel_flow / f.density_kg_per_l, dt);
                if *fuel > 0.0 {
                    self.state.drivetrain.set_fuel_supply(!t.starved);
                }
                out.fuel_tank.starved = t.starved;
                out.fuel_tank.collector = t.collector;
                out.fuel_tank.pickup_depth = t.pickup_depth(box_, litres);
            }
        }
        if let Some((m, max_rim)) = self.state.kingpin_kick.take() {
            let rim = m[0] * out.corners[FL].kingpin_gear + m[1] * out.corners[FR].kingpin_gear;
            let scale = if rim.abs() > max_rim { max_rim / rim.abs() } else { 1.0 };
            out.kick_torque = rim * scale;
            out.corners[FL].kingpin_moment += m[0] * scale;
            out.corners[FR].kingpin_moment += m[1] * scale;
        }
        out.rack_torque = [FL, FR].iter().map(|&i| out.corners[i].kingpin_moment * out.corners[i].kingpin_gear).sum();
        out.steering_torque = out.rack_torque;
        if let Some(a) = &p.steering.assist {
            let speed = self.body_velocity().x;
            out.assist_torque = a.step(&mut self.state.assist, out.rack_torque, speed, dt);
            out.steering_torque -= out.assist_torque;
        }
        if let (Some((mut shared, rod)), Some(r)) = (self.model.steer_compliance, &self.model.rack) {
            let per_rad = r.rate(controls.steering_wheel_angle);
            let mut column = self.model.column_compliance;
            if r.progressive.is_some() {
                let k = p.steering.stiffness.expect("a compliance");
                (shared, column) = (k.compliance(per_rad).0, k.column_compliance(per_rad));
            }
            let force = [FL, FR].map(|i| out.corners[i].kingpin_moment * out.corners[i].kingpin_gear / per_rad);
            let a = dt / (COMPLIANCE_LAG + dt);
            let assisted = column * out.assist_torque / per_rad;
            for (k, i) in [FL, FR].into_iter().enumerate() {
                let target = shared * (force[0] + force[1]) - assisted + rod * force[k];
                let y = &mut self.state.corners.rack_yield[i];
                *y += a * (target - *y);
            }
        }

        let (suspension, stops) = self.model.suspension_forces(&self.state);
        let on_body = self.model.unsprung(&mut self.state, &patches, &lanes, &suspension, &out.drivetrain.wheel_torques, gravity, dt);
        let mut force = gravity * mass;
        for i in 0..4 {
            force += on_body[i];
            torque += (lanes.contact[i] - self.state.position).cross(on_body[i]);
            out.corners[i].suspension_force = suspension[i];
            out.corners[i].stop_force = stops[i];
        }

        let speed = self.state.velocity.length();
        let (attitude, axle_line) =
            if p.aero.map.is_some() { self.aero_attitude(&lanes.contact, &lanes.normal) } else { (AeroAttitude::default(), [0.0; 2]) };
        let coefficients = p.aero.coefficients(&attitude);
        out.aero.attitude = attitude;
        out.aero.axle_line_height = axle_line;
        out.aero.coefficients = coefficients;
        let drag = self.state.velocity * (-0.5 * AIR_DENSITY * coefficients.drag * speed);
        out.aero.drag = drag.length();
        force += drag;
        if let Some(h) = p.aero.drag_height {
            torque += rot.mul_vec(Vec3::new(0.0, 0.0, h - p.mass.cg_height)).cross(drag);
        }
        if coefficients.total() > 0.0 {
            let q = 0.5 * AIR_DENSITY * speed * speed;
            let wb = p.geometry.wheelbase;
            let wf = p.mass.weight_front;
            for (k, (area, x)) in [(coefficients.front, wb * (1.0 - wf)), (coefficients.rear, -wb * wf)].into_iter().enumerate() {
                let f = body_up * (-q * area);
                out.aero.downforce[k] = q * area;
                force += f;
                torque += rot.mul_vec(Vec3::new(x, 0.0, 0.0)).cross(f);
            }
        }

        let (plank, moment, work) = self.plank_force(&mut out.aero);
        force += plank;
        torque += moment;
        if let Some(rate) = p.plank.as_ref().and_then(PlankParams::wear_depth_per_n_m) {
            let skids = p.plank.as_ref().map_or(0, |pl| pl.skids.len());
            for (w, work) in self.state.plank_wear[..skids].iter_mut().zip(work) {
                *w += rate * work * dt;
            }
        }
        out.aero.plank_wear = self.plank_wear().iter().copied().fold(0.0, f64::max);

        let (structure, moment, push) = self.rollover_force();
        force += structure;
        torque += moment;
        out.rollover_force = push;

        let (outside, moment) = std::mem::replace(&mut self.state.external, (Vec3::ZERO, Vec3::ZERO));
        force += outside;
        torque += moment;

        let lever = (self.state.mass.cg != Vec3::ZERO).then(|| rot.mul_vec(self.state.mass.cg));
        if let Some(l) = lever {
            torque -= l.cross(force - gravity * mass);
            self.state.velocity += omega_world.cross(l);
            if self.state.cg_rate != Vec3::ZERO {
                self.state.velocity += rot.mul_vec(self.state.cg_rate);
            }
            self.state.position += l;
        }
        self.state.prev_accel = force / mass;
        out.acceleration = rot.transpose().mul_vec(self.state.prev_accel - gravity);
        self.state.velocity += self.state.prev_accel * dt;
        self.state.position += self.state.velocity * dt;

        let tau = rot.transpose().mul_vec(torque);
        let w = self.state.angular_velocity;
        let i = self.state.mass.inertia;
        let iw = Vec3::new(i.x * w.x, i.y * w.y, i.z * w.z);
        let net = tau - w.cross(iw);
        self.state.angular_velocity += Vec3::new(net.x / i.x, net.y / i.y, net.z / i.z) * dt;
        self.state.orientation = self.state.orientation.integrate(self.state.angular_velocity, dt);
        let mut cg = self.state.mass.cg;
        let mut slosh_at = None;
        if let (Some(t), Some(fuel), Some(f)) = (&mut self.state.tank, self.state.fuel, &p.fuel)
            && let (Some(box_), Some(floor)) = (&f.tank, p.tank_floor())
        {
            let litres = fuel / f.density_kg_per_l;
            let at = |t: &FuelInTank| t.centre(box_, litres).map(|[x, y, z]| floor + Vec3::new(x, y, z));
            let before = at(t);
            t.slosh(box_, litres, [out.acceleration.x, out.acceleration.y, out.acceleration.z], dt);
            let after = at(t);
            if let (Some(a), Some(b)) = (before, after) {
                let share = (self.state.mass.mass - p.mass.mass) / self.state.mass.mass;
                cg += (b - a) * share;
                self.state.cg_rate = (b - a) * (share / dt);
                let rest = p.fuel_position_at(fuel).expect("a tank");
                out.fuel_tank.slosh = [b.x - rest.x, b.y - rest.y];
                out.fuel_tank.height = b.z - floor.z;
            } else {
                self.state.cg_rate = Vec3::ZERO;
            }
            slosh_at = after;
        }
        if lever.is_some() {
            let l = self.state.orientation.rotate(cg);
            self.state.position -= l;
            self.state.velocity -= self.state.orientation.rotate(self.state.angular_velocity).cross(l);
            if self.state.cg_rate != Vec3::ZERO {
                self.state.velocity -= self.state.orientation.rotate(self.state.cg_rate);
            }
        }
        if let Some(fuel) = self.state.fuel {
            self.state.mass = match slosh_at {
                Some(r) => p.mass_properties_at(fuel, r),
                None => p.mass_properties(fuel),
            };
        }
        if self.state.fuel.is_none_or(|f| f == 0.0) {
            self.state.cg_rate = Vec3::ZERO;
        }

        out
    }
}

#[derive(Debug, Clone, Copy)]
struct Body {
    rot: Mat3,
    to_body: Mat3,
    omega_world: Vec3,
}

#[derive(Debug, Clone, Copy)]
struct Steering {
    rack: Option<(f64, f64)>,
    front: [(f64, f64); 2],
    driver: [f64; 4],
}

type Turned = (KingpinAxis, SteeredWheel, f64);

#[derive(Debug, Clone, Copy)]
struct WheelKinematics {
    rack_yield: f64,
    pose: CornerPose,
    heading_rate: f64,
    travel_camber: f64,
    kingpin: Option<Turned>,
    hub: Vec3,
    spin: Vec3,
    turned: Option<(Turned, Vec3)>,
    query: Vec3,
}

#[derive(Debug, Clone, Copy)]
struct Patch {
    kingpin: Option<Turned>,
    point: Vec3,
    ground: Vec3,
    normal: Vec3,
    hx: Vec3,
    hy: Vec3,
    travel_dir: Vec3,
    brake: BrakeOutput,
    input: WheelInput,
}

#[derive(Debug, Default)]
struct Lanes {
    steer: [f64; 4],
    pitch_rate: [f64; 4],
    column_gear: [f64; 2],
    spin_on_axis: [f64; 2],
    half_shaft: [Option<ShaftLever>; 2],
    tire_force: [Vec3; 4],
    contact: [Vec3; 4],
    normal: [Vec3; 4],
}

impl CarModel {
    fn suspension_kinematics(&self, st: &mut CarState, body: &Body, steering: &Steering, dt: f64, lanes: &mut Lanes) -> [WheelKinematics; 4] {
        std::array::from_fn(|i| {
            let c = &self.corners[i];
            let front = i < 2;
            let (mut rack_at, rack_gear) = steering.rack.filter(|_| front).unwrap_or((0.0, 0.0));
            let rack_yield = if front && self.steer_compliance.is_some() { st.corners.rack_yield[i] } else { 0.0 };
            if rack_yield != 0.0 {
                rack_at += rack_yield;
            }
            let mut pose = c.kinematics.pose_with_rack(st.corners.travel[i], rack_at);
            lanes.pitch_rate[i] = pose.pitch_rate;

            lanes.steer[i] = steering.driver[i] + c.toe + pose.steer + st.damage.toe[i];
            if c.compliance.is_some() {
                lanes.steer[i] += st.corners.yielded[i].0;
                pose.camber += st.corners.yielded[i].1;
            }
            let steer = lanes.steer[i];
            let heading_rate = st.prev_steer.map_or(0.0, |prev| (steer - prev[i]) / dt);

            let travel_camber = c.camber + pose.camber;
            let kingpin = c.kingpin.map(|g| {
                let axis = KingpinAxis::new(&g.moved(c.left, c.camber, c.radius, &pose), c.left, travel_camber, c.radius);
                let (delta, rate) = axis.solve(steer);
                lanes.column_gear[i] = rate * (steering.front[i].1 + pose.steer_per_rack * rack_gear);
                let wheel = axis.steer(delta);
                lanes.half_shaft[i] = c.shaft.map(|s| axis.shaft_lever(&wheel, c.left, &HalfShaft { inner: s.inner - pose.contact, ..s }));
                lanes.spin_on_axis[i] = lanes.half_shaft[i].map_or_else(|| axis.drive_lever(&wheel), |s| s.lever);
                (axis, wheel, rate)
            });

            let upright = Quat::from_axis_angle(Vec3::Y, pose.pitch) * Quat::from_axis_angle(Vec3::X, -pose.camber);
            let (sg, cg) = c.camber.psin_cos();
            let hub = upright.rotate(Vec3::new(0.0, sg, cg) * c.radius);
            let (stc, ctc) = travel_camber.psin_cos();
            let lowest = hub - Vec3::new(0.0, stc, ctc) * c.radius;
            let spin = upright.rotate(Vec3::new(0.0, cg, -sg));

            let toe = pose.toe_axis.filter(|_| kingpin.is_none()).map(|a| {
                let axis = KingpinAxis::through(a.point, a.direction, hub, spin, c.radius);
                let (delta, rate) = axis.solve(steer);
                (axis, axis.steer(delta), rate)
            });
            let turned = kingpin.map(|k| (k, lowest)).or(toe.map(|t| (t, Vec3::ZERO)));

            let query = st.position + body.rot.mul_vec(c.anchor + pose.contact + turned.map_or(lowest, |((_, w, _), o)| o + w.contact)) + Vec3::Z * CONTACT_QUERY_ABOVE;
            st.corners.axis[i] = kingpin.map(|(axis, ..)| axis);
            WheelKinematics { rack_yield, pose, heading_rate, travel_camber, kingpin, hub, spin, turned, query }
        })
    }

    fn ground_contact(&self, st: &CarState, ground: &Ground, body: &Body, kinematics: &[WheelKinematics; 4], steer: &[f64; 4]) -> ([SurfaceContact; 4], [Vec3; 4]) {
        let _phase = phase::enter(Phase::Surface);
        let mut g = ground.contacts(kinematics.each_ref().map(|k| k.query));
        let surface = g.map(|g| g.normal);
        if st.enveloping {
            for i in 0..4 {
                let (ss, cs) = steer[i].psin_cos();
                let ahead = body.rot.mul_vec(Vec3::new(cs, ss, 0.0));
                if let Some(heading) = Vec3::new(ahead.x, ahead.y, 0.0).try_normalize() {
                    g[i] = self.envelopes[i].contact(ground, kinematics[i].query, &g[i], heading);
                }
            }
        }
        (g, surface)
    }

    #[allow(clippy::too_many_arguments)]
    fn contact_patches(
        &self,
        st: &CarState,
        body: &Body,
        kinematics: &[WheelKinematics; 4],
        ground: &[SurfaceContact; 4],
        surface: &[Vec3; 4],
        steer: &[f64; 4],
        brakes: &Brakes,
    ) -> [Patch; 4] {
        std::array::from_fn(|i| {
            let (c, k, g) = (&self.corners[i], &kinematics[i], &ground[i]);
            let (rot, to_body) = (&body.rot, &body.to_body);
            let front = i < 2;
            let pose = &k.pose;
            let kingpin = k.kingpin.map(|(axis, wheel, rate)| (axis, wheel.on_ground(to_body.mul_vec(surface[i])), rate));
            let turned = k.turned.map(|((axis, wheel, rate), o)| ((axis, wheel.on_ground(to_body.mul_vec(surface[i])), rate), o));

            let travel_rate = st.corners.travel_rate[i];
            let turn = pose.turn_rate();
            let (shift, j, swing) = match turned {
                Some(((axis, wheel, rate), origin)) => {
                    let patch = axis.patch_velocity(&wheel);
                    let bump_turn = rate * (pose.steer_rate - wheel.heading_rate(turn));
                    let shift = origin + wheel.contact;
                    let j = pose.contact_rate + turn.cross(shift) + patch * bump_turn;
                    let rack_turn = rate * (k.heading_rate - pose.steer_rate * travel_rate);
                    (shift, j, patch * rack_turn)
                }
                None => {
                    let n = to_body.mul_vec(surface[i]);
                    let down = -(n - k.spin * k.spin.dot(n)).try_normalize().unwrap_or(Vec3::Z);
                    let shift = k.hub + down * c.radius;
                    (shift, pose.contact_rate + turn.cross(shift), Vec3::ZERO)
                }
            };
            let r = rot.mul_vec(c.anchor + pose.contact + shift);
            let point = st.position + r;
            let travel_dir = rot.mul_vec(j);
            let vel = st.velocity + body.omega_world.cross(r) + travel_dir * travel_rate + rot.mul_vec(swing);

            let n = g.normal;
            let deflection = c.static_load / c.tire_rate - n.dot(point - g.point);
            let fz = (c.tire_rate * deflection).max(0.0);

            let body_camber = turned.map_or(k.travel_camber, |((_, w, _), _)| w.camber);
            let (ss, cs) = steer[i].psin_cos();
            let (sc, cc) = body_camber.psin_cos();
            let axis = rot.mul_vec(Vec3::new(-ss * cc, cs * cc, -sc));
            let hx = axis.cross(n).try_normalize().unwrap_or(Vec3::X);
            let hy = n.cross(hx);
            let camber = (-axis.dot(n)).clamp(-1.0, 1.0).pasin();

            let disc = st.brakes.map_or(0.0, |b| b[i].disc);
            let pedal_travel = brakes.hydraulics[usize::from(!front)].1;
            let pad_left = st.pads.map(|pads| pads[i]);
            let (capacity, friction) = brakes.axles[usize::from(!front)].torque(brakes.wheel_pedal[i], disc, pad_left.unwrap_or(f64::INFINITY));
            let input = WheelInput {
                fz,
                vx: vel.dot(hx),
                vy: vel.dot(hy),
                camber,
                drive_torque: 0.0,
                brake_torque: capacity,
                yaw_rate: body.omega_world.dot(n) + k.heading_rate,
                surface: g.properties,
            };
            let brake = BrakeOutput { capacity, friction, pedal_travel, pad_left, ..BrakeOutput::default() };
            Patch { kingpin, point, ground: g.point, normal: n, hx, hy, travel_dir, brake, input }
        })
    }

    fn tire_forces(&self, st: &mut CarState, patches: &[Patch; 4], dt: f64) -> ([WheelOutput; 4], [HeatInput; 4]) {
        let _phase = phase::enter(Phase::Tires);
        let (m, wheels) = (self, &mut st.wheels);
        let mut heat = [HeatInput::default(); 4];
        let out = std::array::from_fn(|i| {
            let (w, h) = wheels.contact(i, m.tire(i), m.wheel_params(i), &patches[i].input, dt);
            heat[i] = h;
            w
        });
        (out, heat)
    }

    fn tire_thermal(&self, st: &mut CarState, heat: &[HeatInput; 4], wheels: &mut [WheelOutput; 4], dt: f64) {
        let _phase = phase::enter(Phase::Tires);
        for i in 0..4 {
            wheels[i].heat = st.wheels.heat(i, self.tire(i), &heat[i], dt);
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn tire_loads(
        &self,
        st: &mut CarState,
        body: &Body,
        kinematics: &[WheelKinematics; 4],
        patches: &[Patch; 4],
        surface: &[Vec3; 4],
        wheels: &[WheelOutput; 4],
        dt: f64,
        lanes: &mut Lanes,
        out: &mut CarOutput,
    ) -> Vec3 {
        let mut torque = Vec3::ZERO;
        for i in 0..4 {
            let (c, p, w) = (&self.corners[i], &patches[i], &wheels[i]);
            let n = p.normal;
            lanes.tire_force[i] = p.hx * w.forces.fx + p.hy * w.forces.fy + n * p.input.fz;
            if let Some(k) = &c.compliance {
                let (toe, lean) = k.deflection(c.left, w.forces.fx, w.forces.fy);
                let a = dt / (COMPLIANCE_LAG + dt);
                let y = &mut st.corners.yielded[i];
                *y = (y.0 + a * (toe - y.0), y.1 + a * (lean - y.1));
            }
            lanes.contact[i] = p.point - n * n.dot(p.point - p.ground);
            lanes.normal[i] = n;
            torque += n * w.forces.mz;

            let to_body = &body.to_body;
            out.corners[i] = CornerOutput {
                wheel: *w,
                fz: p.input.fz,
                steer_angle: lanes.steer[i],
                travel: st.corners.travel[i],
                suspension_force: 0.0,
                stop_force: 0.0,
                camber: p.input.camber,
                kingpin_moment: p.kingpin.map_or(0.0, |(axis, s, _)| axis.moment_of(&s, to_body.mul_vec(lanes.tire_force[i]), to_body.mul_vec(n), w.forces.mz)),
                kingpin_gear: lanes.column_gear.get(i).copied().unwrap_or(0.0),
                rack_yield: kinematics[i].rack_yield,
                contact: lanes.contact[i],
                normal: to_body.mul_vec(n),
                surface_normal: to_body.mul_vec(surface[i]),
                brake: p.brake,
                half_shaft: lanes.half_shaft.get(i).copied().flatten(),
            };
        }
        torque
    }

    #[allow(clippy::too_many_arguments)]
    fn wheel_spin(&self, st: &mut CarState, throttle: f64, clutch: Option<f64>, patches: &[Patch; 4], lanes: &Lanes, dt: f64, out: &mut CarOutput) {
        let _phase = phase::enter(Phase::Drivetrain);
        let m = self;
        let driven = m.def.params.driven_wheels();
        let inertia = std::array::from_fn(|i| m.wheel_params(i).inertia);
        let wheels = out.corners.map(|c| c.wheel);
        let fz = out.corners.map(|c| c.fz);
        let brakes = patches.map(|p| p.input.brake_torque);
        let free = st.wheels.spin(driven.map(|d| !d), inertia, &wheels, fz, [0.0; 4], brakes, dt);
        let loads = std::array::from_fn(|i| if driven[i] { Wheels::<4>::load_torque(&wheels[i]) } else { 0.0 });
        st
            .drivetrain
            .set_wheel_friction(std::array::from_fn(|i| if driven[i] { brakes[i].max(0.0) + Wheels::<4>::rolling_torque(&wheels[i], fz[i]) } else { 0.0 }));
        out.drivetrain = st.drivetrain.step(&m.drivetrain, throttle, clutch, st.wheels.omegas(), loads, inertia, dt);
        let torques = out.drivetrain.wheel_torques;
        let powered = st.wheels.spin(driven, inertia, &wheels, fz, torques, brakes, dt);
        for i in 0..4 {
            out.corners[i].brake.power = if driven[i] { powered[i] } else { free[i] };
        }
        for i in (FL..RL).filter(|&i| driven[i]) {
            out.corners[i].kingpin_moment += torques[i] * lanes.spin_on_axis[i];
        }
        st.drivetrain.integrate_twist(&m.drivetrain, st.wheels.omegas(), dt);
    }

    fn brake_heat(&self, st: &mut CarState, patches: &[Patch; 4], dt: f64, out: &mut CarOutput) {
        let p = &self.def.params;
        let Some(states) = &mut st.brakes else { return };
        for (i, state) in states.iter_mut().enumerate() {
            let axle = if i < RL { &p.brakes.front } else { &p.brakes.rear };
            if let Some(a) = axle {
                let b = &mut out.corners[i].brake;
                let pad_left = st.pads.map(|pads| pads[i]);
                let input = &patches[i].input;
                let corner_speed = input.vx.phypot(input.vy);
                b.hub_heat = a.step(state, b.power, corner_speed, st.wheels.ambient(i), pad_left, dt);
                if let Some(fluid) = &p.brakes.fluid {
                    a.boil(state, fluid, dt);
                }
                if let Some(pads) = &mut st.pads {
                    pads[i] = (pads[i] - a.wear(b.power, state.pad, dt)).max(0.0);
                    b.pad_left = Some(pads[i]);
                }
                b.temperatures = Some(*state);
            }
        }
    }

    fn suspension_forces(&self, st: &CarState) -> ([f64; 4], [f64; 4]) {
        let (cs, s) = (&self.corners, &st.corners);
        let stops: [f64; 4] = std::array::from_fn(|i| {
            let c = &cs[i];
            let rubber = |b: BumpStop| {
                let f = b.force(s.travel[i]) + s.rubber[i];
                if b.damping > 0.0 { (f + b.damping_force(s.travel[i], s.travel_rate[i])).max(0.0) } else { f }
            };
            c.bump_stop.map_or(0.0, rubber) + c.droop_limit.map_or(0.0, |d| d.force(s.travel[i], s.travel_rate[i]))
        });
        let suspension = std::array::from_fn(|i| {
            let c = &cs[i];
            let damping = if s.travel_rate[i] > 0.0 { c.bump } else { c.rebound };
            c.preload + c.wheel_rate * s.travel[i] + damping * s.travel_rate[i] + c.anti_roll * (s.travel[i] - s.travel[i ^ 1]) + stops[i]
        });
        (suspension, stops)
    }

    #[allow(clippy::too_many_arguments)]
    fn unsprung(&self, st: &mut CarState, patches: &[Patch; 4], lanes: &Lanes, suspension: &[f64; 4], shaft: &[f64; 4], gravity: Vec3, dt: f64) -> [Vec3; 4] {
        let (cs, s) = (&self.corners, &mut st.corners);
        let prev_accel = st.prev_accel;
        std::array::from_fn(|i| {
            let c = &cs[i];
            let j = patches[i].travel_dir;
            let generalised = lanes.tire_force[i].dot(j) + shaft[i] * lanes.pitch_rate[i] + c.unsprung_mass * (gravity - prev_accel).dot(j);
            let accel = (generalised - suspension[i]) / (c.unsprung_mass * j.length_squared());
            s.travel_rate[i] += accel * dt;
            let moved = s.travel_rate[i] * dt;
            s.travel[i] += moved;
            if let Some(b) = c.bump_stop.filter(|b| b.hysteresis > 0.0) {
                s.rubber[i] = b.hysteresis_force(s.rubber[i], s.travel[i], moved);
            }
            lanes.tire_force[i] - j * (c.unsprung_mass * accel)
        })
    }
}

#[derive(Debug, Clone, Copy)]
struct Brakes<'a> {
    axles: [AxleBrake<'a>; 2],
    wheel_pedal: [f64; 4],
    hydraulics: [(f64, f64); 2],
}

mod digest {
    use super::Corners;
    use crate::model::CornerParams;
    use crate::steering::{HalfShaft, KingpinAxis, KingpinGeometry};
    use crate::suspension::{BumpStop, Compliance, CornerKinematics, DroopLimit};
    use apex_core::math::Vec3;
    use std::fmt;

    #[derive(Debug)]
    #[allow(dead_code)]
    pub(super) struct Corner<'a> {
        anchor: Vec3,
        left: bool,
        kinematics: &'a CornerKinematics,
        bump_stop: Option<BumpStop>,
        droop_limit: Option<DroopLimit>,
        static_load: f64,
        preload: f64,
        wheel_rate: f64,
        tire_rate: f64,
        unsprung_mass: f64,
        bump: f64,
        rebound: f64,
        anti_roll: f64,
        camber: f64,
        toe: f64,
        radius: f64,
        kingpin: Option<KingpinGeometry>,
        axis: Option<KingpinAxis>,
        shaft: Option<HalfShaft>,
        travel: f64,
        travel_rate: f64,
        rubber: f64,
        compliance: Option<Compliance>,
        yielded: (f64, f64),
        rack_yield: f64,
    }

    impl<'a> Corner<'a> {
        pub(super) fn of(p: &'a CornerParams, s: &Corners, i: usize) -> Self {
            Self {
                anchor: p.anchor,
                left: p.left,
                kinematics: &p.kinematics,
                bump_stop: p.bump_stop,
                droop_limit: p.droop_limit,
                static_load: p.static_load,
                preload: p.preload,
                wheel_rate: p.wheel_rate,
                tire_rate: p.tire_rate,
                unsprung_mass: p.unsprung_mass,
                bump: p.bump,
                rebound: p.rebound,
                anti_roll: p.anti_roll,
                camber: p.camber,
                toe: p.toe,
                radius: p.radius,
                kingpin: p.kingpin,
                axis: s.axis[i],
                shaft: p.shaft,
                travel: s.travel[i],
                travel_rate: s.travel_rate[i],
                rubber: s.rubber[i],
                compliance: p.compliance,
                yielded: s.yielded[i],
                rack_yield: s.rack_yield[i],
            }
        }
    }

    pub(super) struct Text(pub String);

    impl fmt::Debug for Text {
        fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            f.write_str(&self.0)
        }
    }

    pub(super) struct Owner<'a, P, S> {
        pub name: &'static str,
        pub field: (&'static str, &'a P),
        pub state: (&'a S, &'static str),
    }

    impl<P: fmt::Debug, S: fmt::Debug> fmt::Debug for Owner<'_, P, S> {
        fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            write!(f, "{} {{ {}: {:?}, ", self.name, self.field.0, self.field.1)?;
            let mut rest = Skip { out: f, skip: self.state.1.len() + 3 };
            fmt::Write::write_fmt(&mut rest, format_args!("{:?}", self.state.0))
        }
    }

    struct Skip<'a, 'f> {
        out: &'a mut fmt::Formatter<'f>,
        skip: usize,
    }

    impl fmt::Write for Skip<'_, '_> {
        fn write_str(&mut self, s: &str) -> fmt::Result {
            let n = self.skip.min(s.len());
            self.skip -= n;
            self.out.write_str(&s[n..])
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::steering::SteeringStiffness;
    use crate::suspension::Compliance;
    use std::path::Path;

    fn new_car() -> Car {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        Car::new(CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car data"))
    }

    pub(crate) fn as_digested(mut def: CarDefinition) -> CarDefinition {
        def.params.clutch.thermal = None;
        def.params.clutch.friction = None;
        for tire in [&mut def.front_tire, &mut def.rear_tire] {
            let mut t = (**tire).clone();
            t.structure.hysteresis_force_share = 0.1;
            *tire = t.into();
        }
        def
    }

    fn car_with(edit: impl FnOnce(&mut crate::CarParams)) -> Car {
        let mut def = new_car().definition().clone();
        edit(&mut def.params);
        Car::new(def)
    }

    fn no_toe(p: &mut crate::CarParams) {
        p.front.static_toe_deg = 0.0;
        p.rear.static_toe_deg = 0.0;
    }

    fn untoed_car() -> Car {
        car_with(no_toe)
    }

    fn weight(car: &Car) -> f64 {
        car.definition().params.mass.mass * GRAVITY
    }

    #[test]
    fn state_digest_is_the_same_as_before_the_split() {
        let mut car = Car::new(as_digested(new_car().definition().clone()));
        assert_eq!(car.state_digest(), 0x755b_8cb2_fbe8_ca69, "new");
        car.place(3.0, -2.0, 0.4);
        assert_eq!(car.state_digest(), 0x11e0_eb62_f491_7465, "placed");
        for k in 0..3000 {
            let c = Controls { steering_wheel_angle: 0.3 * (k as f64 * 0.003).psin(), throttle: 0.8, brake: if k > 2500 { 0.6 } else { 0.0 }, clutch: None };
            car.step(&c, 1e-3);
        }
        assert_eq!(car.state_digest(), 0xcaac_c627_976f_a9c4, "driven");
        car.set_fuel(Some(20.0)).unwrap();
        for _ in 0..500 {
            car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
        }
        assert_eq!(car.state_digest(), 0x7aac_97d7_b557_623d, "fuelled");
    }

    #[test]
    fn car_state_is_plain_fixed_size_data() {
        fn plain<T: Copy + 'static>() -> usize {
            std::mem::size_of::<T>()
        }
        let size = plain::<CarState>();
        println!(
            "CarState {size} bytes: corners {}, wheels {} (one lane: {}), drivetrain {}, aids {}",
            plain::<Corners>(),
            plain::<Wheels<4>>(),
            plain::<Wheels<1>>(),
            plain::<Drivetrain>(),
            plain::<AidsState>()
        );
        let mut car = new_car();
        let saved = car.state;
        for _ in 0..500 {
            car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
        }
        assert_ne!(car.state_digest(), new_car().state_digest());
        car.state = saved;
        assert_eq!(car.state_digest(), new_car().state_digest());
    }

    #[test]
    fn state_digest_tracks_every_bit_of_state() {
        let mut a = new_car();
        let d0 = a.state_digest();
        assert_eq!(a.clone().state_digest(), d0);
        let c = Controls { steering_wheel_angle: 0.2, throttle: 0.5, ..Default::default() };
        let mut b = new_car();
        for _ in 0..500 {
            a.step(&c, 1e-3);
            b.step(&c, 1e-3);
        }
        assert_ne!(a.state_digest(), d0);
        assert_eq!(a.state_digest(), b.state_digest());
        let mut nudged = a.clone();
        nudged.state.velocity.y = f64::from_bits(nudged.state.velocity.y.to_bits() ^ 1);
        assert_ne!(nudged.state_digest(), a.state_digest());
        let mut warmer = a.clone();
        let mut t = warmer.tire_temperatures();
        t[RR].carcass += 1e-9;
        warmer.set_tire_states(t);
        assert_ne!(warmer.state_digest(), a.state_digest());
        let mut elsewhere = a.clone();
        elsewhere.set_surface(Ground::Plane { grade: 0.0, properties: apex_core::surface::SurfaceProperties::ASPHALT });
        assert_eq!(elsewhere.state_digest(), a.state_digest());
    }

    fn fz(out: &CarOutput) -> [f64; 4] {
        out.corners.map(|c| c.fz)
    }

    fn drive(car: &mut Car, speed: f64, sw: f64, seconds: f64, dt: f64) -> CarOutput {
        let mut out = CarOutput::default();
        for _ in 0..(seconds / dt).round() as usize {
            let err = speed - car.body_velocity().x;
            let controls = Controls {
                steering_wheel_angle: sw,
                throttle: (0.5 * err).clamp(0.0, 1.0),
                brake: (-0.5 * err).clamp(0.0, 1.0),
                clutch: None,
            };
            out = car.step(&controls, dt);
        }
        out
    }

    #[test]
    fn settles_at_rest_with_static_weight_split() {
        let mut car = new_car();
        let mut out = CarOutput::default();
        for _ in 0..3000 {
            out = car.step(&Controls::default(), 1e-3);
        }
        let f = fz(&out);
        let total: f64 = f.iter().sum();
        assert!((total / weight(&car) - 1.0).abs() < 1e-3, "total load {total}");
        assert!(((f[FL] + f[FR]) / total - 0.40).abs() < 1e-3);
        assert!(car.state.velocity.length() < 1e-4, "creeping at {:?}", car.state.velocity);
        assert!((car.state.position.z - 0.30).abs() < 1e-3, "ride height {}", car.state.position.z);
    }

    #[test]
    fn car_files_solve_their_suspension_in_3d() {
        let (car, tol) = (new_car(), 1e-9);
        let p = &car.definition().params;
        for i in 0..4 {
            let k = car.corner_kinematics(i);
            assert!(k.is_spatial(), "corner {i}");
            let (front, left) = (i < RL, i % 2 == 0);
            let axle = if front { &p.front } else { &p.rear };
            let lin = axle.geometry(if front { p.geometry.track_front } else { p.geometry.track_rear }).corner(front, left);
            let (a, b) = (lin.pose(0.0), k.pose(0.0));
            assert!((a.contact_rate - b.contact_rate).length() < tol, "corner {i}: {:?} vs {:?}", a.contact_rate, b.contact_rate);
            assert!((a.camber_rate - b.camber_rate).abs() < tol && (a.pitch_rate - b.pitch_rate).abs() < tol);
            assert!((a.steer_rate - b.steer_rate).abs() < tol, "corner {i}: bump steer {} vs {}", a.steer_rate, b.steer_rate);
        }
    }

    #[test]
    fn parked_car_barely_moves_when_steered_to_lock() {
        let mut car = new_car();
        let start = car.state.position;
        for i in 0..25_000 {
            let sw = 3.0 * (f64::from(i) / 500.0).min(1.0);
            car.step(&Controls { steering_wheel_angle: sw, ..Default::default() }, 1e-3);
        }
        let moved = (car.state.position - start).length();
        assert!(moved < 6e-3, "moved {moved} m");
        assert!(car.state.velocity.length() < 1e-3, "still moving at {:?}", car.state.velocity);
    }

    fn rear_contact(car: &Car, i: usize, travel: f64, heading: f64) -> Vec3 {
        let c = &car.model.corners[i];
        let pose = c.kinematics.pose(travel);
        let a = pose.toe_axis.expect("3D rear");
        let upright = Quat::from_axis_angle(Vec3::Y, pose.pitch) * Quat::from_axis_angle(Vec3::X, -pose.camber);
        let (sg, cg) = c.camber.psin_cos();
        let axis = KingpinAxis::through(a.point, a.direction, upright.rotate(Vec3::new(0.0, sg, cg) * c.radius), upright.rotate(Vec3::new(0.0, cg, -sg)), c.radius);
        axis.steer(axis.solve(heading).0).on_ground(Vec3::Z).contact
    }

    #[test]
    fn rear_patch_moves_with_bump_steer() {
        let (name, car) = ("FF1600", new_car());
        for i in [RL, RR] {
            let mut worst: f64 = 0.0;
            for k in -6..=6 {
                let q = f64::from(k) * 5e-3;
                let pose = car.model.corners[i].kinematics.pose(q);
                let unsteered = rear_contact(&car, i, q, 0.0);
                let d = rear_contact(&car, i, q, pose.steer) - unsteered;
                if i == RL && k % 2 == 0 {
                    println!("{name} RL {:+3.0} mm: bump steer {:+.3} mrad, patch {:+.4} {:+.4} {:+.5} mm", q * 1e3, pose.steer * 1e3, d.x * 1e3, d.y * 1e3, d.z * 1e3);
                }
                worst = worst.max(d.length());
            }
            assert!(worst > 1e-8 && worst < 3e-5, "{name} corner {i}: patch moved {worst} m");
        }
    }

    #[test]
    fn rear_patch_swings_with_a_bent_toe_link() {
        let (name, mut car) = ("FF1600", new_car());
        let held = Controls { brake: 0.5, ..Default::default() };
        let mut out = CarOutput::default();
        for _ in 0..2000 {
            out = car.step(&held, 1e-3);
        }
        let patch = |car: &Car, out: &CarOutput, i: usize| {
            car.pose().inverse_transform_point(out.corners[i].contact) - car.model.corners[i].kinematics.pose(out.corners[i].travel).contact
        };
        let before = [patch(&car, &out, RL), patch(&car, &out, RR)];
        let toe = 3f64.to_radians();
        car.set_damage(true);
        car.bend(RL, toe);
        for _ in 0..3000 {
            out = car.step(&held, 1e-3);
        }
        let moved = patch(&car, &out, RL) - before[0];
        let other = patch(&car, &out, RR) - before[1];
        let q = out.corners[RL].travel;
        let heading = car.model.corners[RL].kinematics.pose(q).steer;
        let expected = rear_contact(&car, RL, q, heading + toe) - rear_contact(&car, RL, q, heading);
        println!("{name}: 3 deg of toe moves the RL patch {:.3?} mm (axis {:.3?} mm); RR {:.4?} mm", moved * 1e3, expected * 1e3, other * 1e3);
        assert!(expected.x.phypot(expected.y) > 1e-3, "{name}: {expected:?}");
        let flat = |v: Vec3| v.x.phypot(v.y);
        assert!(flat(moved - expected) < 0.05 * flat(expected), "{name}: moved {moved:?}, axis {expected:?}");
        assert!(flat(other) < 0.02 * flat(expected), "{name}: RR moved {other:?}");
    }

    #[test]
    fn static_toe_points_both_wheels_in_or_out() {
        let mut car = new_car();
        let mut out = CarOutput::default();
        for _ in 0..1000 {
            out = car.step(&Controls::default(), 1e-3);
        }
        let p = &car.definition().params;
        let steer = |i: usize| out.corners[i].steer_angle.to_degrees();
        for (l, r, set) in [(FL, FR, p.front.static_toe_deg), (RL, RR, p.rear.static_toe_deg)] {
            println!("toe {set:+.3} deg: left steer {:+.4}, right {:+.4}", steer(l), steer(r));
            assert!(set != 0.0);
            assert!((-steer(l) - set).abs() < 0.01 && (steer(r) - set).abs() < 0.01, "{set}: {} / {}", steer(l), steer(r));
            assert!((steer(l) + steer(r)).abs() < 1e-9, "mirror: {} / {}", steer(l), steer(r));
        }
        assert!(p.front.static_toe_deg < 0.0 && p.rear.static_toe_deg > 0.0);
    }

    #[test]
    fn wheels_stand_on_their_lowest_point() {
        let mut car = untoed_car();
        car.set_speed(25.0);
        for k in 0..400 {
            let pose = car.pose();
            let out = car.step(&Controls { brake: 0.8, ..Default::default() }, 1e-3);
            if k < 399 {
                continue;
            }
            for i in 0..4 {
                let c = &car.model.corners[i];
                let kp = c.kinematics.pose(out.corners[i].travel);
                let upright = Quat::from_axis_angle(Vec3::Y, kp.pitch) * Quat::from_axis_angle(Vec3::X, -kp.camber);
                let hub = c.anchor + kp.contact + upright.rotate(Vec3::new(0.0, c.camber.psin(), c.camber.pcos()) * c.radius);
                let ahead = upright.rotate(Vec3::Y).cross(pose.inverse_transform_vector(Vec3::Z)).try_normalize().unwrap();
                let patch = pose.inverse_transform_point(out.corners[i].contact) - hub;
                let material = c.radius * kp.pitch.psin();
                println!("corner {i}: travel {:.1} mm, patch {:.3} mm ahead of the hub (material point {:.3} mm)", kp.travel * 1e3, patch.dot(ahead) * 1e3, -material * 1e3);
                assert!(material.abs() > 2e-4, "corner {i}: upright pitched {} rad", kp.pitch);
                assert!(patch.dot(ahead).abs() < 0.1 * material.abs(), "corner {i}: patch {patch:?} from the hub");
            }
        }
    }

    fn ice() -> Ground {
        Ground::Plane { grade: 0.0, properties: apex_core::surface::SurfaceProperties::dry(1e-6, 0.0) }
    }

    fn potential_energy(car: &Car, out: &CarOutput) -> f64 {
        let mut e = car.state.mass.mass * GRAVITY * car.state.position.z;
        for (i, c) in car.model.corners.iter().enumerate() {
            let t = car.state.corners.travel[i];
            e += (c.preload + c.unsprung_mass * GRAVITY) * t + 0.5 * c.wheel_rate * t * t;
            e += 0.5 * out.corners[i].fz * out.corners[i].fz / c.tire_rate;
            if i % 2 == 0 {
                let roll = t - car.state.corners.travel[i + 1];
                e += 0.5 * c.anti_roll * roll * roll;
            }
        }
        e
    }

    #[test]
    fn steering_at_rest_lifts_the_car_by_the_work_it_takes() {
        for (name, mut car) in [
            ("FF1600", new_car()),
            ("FF1600 linear", linear_car()),
            ("FF1600 front drive", layout_car(DriveLayout::Front)),
        ] {
            car.set_surface(ice());
            let s = &car.definition().params.steering;
            let lock = s.lock();
            let mut out = CarOutput::default();
            for _ in 0..3000 {
                out = car.step(&Controls::default(), 1e-3);
            }
            let (e0, z0, travel0) = (potential_energy(&car, &out), car.state.position.z, out.corners.map(|c| c.travel));
            let patch0 = car.pose().inverse_transform_point(out.corners[FL].contact);
            let (mut work, mut prev, mut peak) = (0.0, 0.0, (0.0, 0.0, 0.0));
            for k in 0..16_000 {
                let sw = lock * (f64::from(k) / 6000.0).min(1.0) * (1.0 - (f64::from(k - 8000) / 6000.0).clamp(0.0, 1.0));
                out = car.step(&Controls { steering_wheel_angle: sw, ..Default::default() }, 1e-3);
                let ground = car.pose().inverse_transform_vector(Vec3::Z);
                for i in [FL, FR] {
                    let axis = car.kingpin(i).expect("front kingpin");
                    let wheel = axis.steer(axis.solve(out.corners[i].steer_angle).0).on_ground(ground);
                    work -= axis.moment_of(&wheel, ground * out.corners[i].fz, ground, 0.0) * out.corners[i].kingpin_gear * (sw - prev);
                }
                prev = sw;
                if k == 7999 {
                    peak = (potential_energy(&car, &out) - e0, work, car.state.position.z - z0);
                    let axis = car.kingpin(FL).unwrap();
                    let ground = car.pose().inverse_transform_vector(Vec3::Z);
                    let shift = axis.steer(axis.solve(out.corners[FL].steer_angle).0).on_ground(ground).contact;
                    let patch = car.pose().inverse_transform_point(out.corners[FL].contact) - patch0;
                    let pose = car.model.corners[FL].kinematics.pose(out.corners[FL].travel);
                    let moved = patch - pose.contact - shift;
                    assert!(moved.x.phypot(moved.y) < 2e-4, "{name}: patch moved {patch:?}, kingpin {shift:?}");
                }
            }
            let (stored, done, rose) = peak;
            println!("{name}: rack work {done:.3} J to lock, stored {stored:.3} J, CG rose {:.3} mm", rose * 1e3);
            assert!(rose > 1e-4, "{name}: rose {} mm", rose * 1e3);
            assert!(stored > 0.3 && (done / stored - 1.0).abs() < 0.003, "{name}: work {done} J, stored {stored} J");
            let back = potential_energy(&car, &out) - e0;
            assert!(back.abs() < 0.01 * stored && work.abs() < 0.01 * stored, "{name}: back at centre {back} J, net work {work} J");
            for (i, (t, t0)) in out.corners.map(|c| c.travel).iter().zip(travel0).enumerate() {
                assert!((t - t0).abs() < 1e-6, "{name}: corner {i} travel {t} vs {t0}");
            }
        }
    }

    fn lock_to_lock(car: &mut Car, brake: f64, cycles: usize) -> (Vec<f64>, Vec3, [f64; 4]) {
        let s = &car.definition().params.steering;
        let lock = s.lock();
        let held = Controls { brake, ..Default::default() };
        for _ in 0..2000 {
            car.step(&held, 1e-3);
        }
        let start = car.state.position;
        let n = (lock / 1.5 / 1e-3) as usize;
        let (mut steps, mut slipping) = (Vec::new(), [0.0; 4]);
        for _ in 0..cycles {
            let before = car.state.position;
            let out_and_across = (0..3 * n).map(|k| if k < n { k as f64 / n as f64 } else { 2.0 - k as f64 / n as f64 });
            let back = (0..=n).map(|k| k as f64 / n as f64 - 1.0);
            for f in out_and_across.chain(back).chain(std::iter::repeat_n(0.0, 2000)) {
                car.step(&Controls { steering_wheel_angle: f * lock, ..held }, 1e-3);
                for (i, t) in slipping.iter_mut().enumerate() {
                    if car.wheel(i).omega() != 0.0 {
                        *t += 1e-3;
                    }
                }
            }
            steps.push((car.state.position - before).length());
        }
        (steps, car.state.position - start, slipping)
    }

    #[test]
    fn steering_lock_to_lock_at_rest_returns_the_car() {
        let (name, mut car) = ("FF1600", new_car());
        let (steps, d, slipping) = lock_to_lock(&mut car, 0.8, 10);
        println!("{name}: {:?} mm a cycle, {:?} mm net", steps.iter().map(|s| (s * 1e6).round() / 1e3).collect::<Vec<_>>(), d * 1e3);
        assert_eq!(slipping, [0.0; 4], "{name}: a brake slipped");
        assert!(d.x.phypot(d.y) < 6e-4 && d.z.abs() < 4e-4, "{name}: moved {:?} mm", d * 1e3);
        assert!(steps.windows(2).all(|w| w[1] < w[0]), "{name}: moved {steps:?} m a cycle");
        assert!(steps[9] < 2e-5 && steps[9] < 0.25 * steps[0], "{name}: moved {steps:?} m a cycle");
        assert!(car.state.velocity.length() < 1e-5, "{name}: still moving at {:?}", car.state.velocity);
    }

    #[test]
    fn steering_lock_to_lock_on_a_light_brake_shuffles_the_car() {
        let (name, mut car, most) = ("FF1600", new_car(), 8e-4);
        let (steps, d, slipping) = lock_to_lock(&mut car, 0.3, 10);
        println!("{name}: {:?} mm a cycle, {:?} mm net, brakes slipped {slipping:?} s", steps.iter().map(|s| (s * 1e6).round() / 1e3).collect::<Vec<_>>(), d * 1e3);
        assert!(slipping[FL] > 1.0 && slipping[FR] > 1.0, "{name}: brakes slipped {slipping:?} s");
        let max = steps.iter().copied().fold(0.0, f64::max);
        assert!(max < most && steps[9] < 0.8 * max, "{name}: moved {steps:?} m a cycle");
        assert!(d.length() < 10.0 * most, "{name}: moved {:?} mm", d * 1e3);
        assert!(car.state.velocity.length() < 1e-5, "{name}: still moving at {:?}", car.state.velocity);
    }

    #[test]
    fn parking_on_the_brakes_is_heavier() {
        let effort = |brake: f64| {
            let mut car = new_car();
            let mut out = CarOutput::default();
            for k in 0..2100 {
                let sw = (f64::from(k - 1000).max(0.0) * 1e-3 * 90f64.to_radians()).min(100f64.to_radians());
                out = car.step(&Controls { steering_wheel_angle: sw, brake, ..Default::default() }, 1e-3);
            }
            out.steering_torque
        };
        let (free, braked) = (effort(0.0), effort(0.3));
        assert!(free < -8.0 && free > -11.0, "free to roll {free} N m");
        assert!(braked < 1.4 * free, "on the brakes {braked} N m, free {free} N m");
    }

    #[test]
    fn straight_line_stays_straight() {
        let mut car = new_car();
        car.set_speed(30.0);
        for _ in 0..3000 {
            car.step(&Controls::default(), 1e-3);
        }
        let v = car.body_velocity();
        assert!(v.y.abs() < 1e-9 && car.state.angular_velocity.z.abs() < 1e-9, "{v:?}");
        assert!(v.x > 24.0 && v.x < 29.0, "coasted to {}", v.x);
    }

    fn launch(car: &mut Car, target: f64, shift_rpm: f64, max_time: f64) -> (Option<f64>, f64) {
        let mut max_rpm: f64 = 0.0;
        let mut t = 0.0;
        while t < max_time {
            let out = car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
            max_rpm = max_rpm.max(out.drivetrain.rpm);
            if out.drivetrain.rpm > shift_rpm {
                car.shift_up();
            }
            t += 1e-3;
            if car.body_velocity().x >= target {
                return (Some(t), max_rpm);
            }
        }
        (None, max_rpm)
    }

    fn layout_car(layout: DriveLayout) -> Car {
        let mut def = new_car().definition().clone();
        let front_ratio = def.matched_front_ratio();
        let p = &mut def.params;
        p.driveline.layout = layout;
        if let Some(c) = &mut p.engine.compression {
            c.firing_pulses = false;
        }
        if layout == DriveLayout::All {
            p.centre_diff = Some(crate::drivetrain::CentreDiffParams {
                preload: 50.0,
                power_ramp: 0.3,
                coast_ramp: 0.1,
                front_ratio,
                ..crate::drivetrain::CentreDiffParams::open(0.4)
            });
        }
        Car::new(def)
    }

    #[test]
    fn front_and_all_wheel_drive_accelerate_brake_and_idle_without_creep() {
        for layout in [DriveLayout::Front, DriveLayout::All] {
            for dt in [1e-3, 1.0 / 360.0] {
                let steps = |s: f64| (s / dt).round() as usize;
                let driven = layout.driven();
                let mut car = layout_car(layout);
                let mut out = CarOutput::default();
                for _ in 0..steps(3.0) {
                    out = car.step(&Controls::default(), dt);
                }
                assert!((out.drivetrain.rpm - 1000.0).abs() < 100.0, "{layout:?} dt {dt}: idle {} rpm", out.drivetrain.rpm);
                assert!(car.state.velocity.length() < 0.01, "{layout:?} dt {dt}: creeping at {:?}", car.state.velocity);

                let mut t = 0.0;
                while car.body_velocity().x < 100.0 / 3.6 && t < 15.0 {
                    let out = car.step(&Controls { throttle: 1.0, ..Default::default() }, dt);
                    for (i, (driven, torque)) in driven.iter().zip(out.drivetrain.wheel_torques).enumerate() {
                        assert!(*driven || torque == 0.0, "{layout:?}: undriven wheel {i} driven");
                    }
                    if out.drivetrain.rpm > 6500.0 {
                        car.shift_up();
                    }
                    t += dt;
                }
                println!("{layout:?} dt {dt}: 0-100 km/h {t:.2} s");
                let band = if layout == DriveLayout::Front { 7.0..12.0 } else { 4.0..5.5 };
                assert!(band.contains(&t), "{layout:?} dt {dt}: 0-100 km/h in {t:.2} s");

                drive(&mut car, 25.0, 0.0, 4.0, dt);
                let (mut prev, mut jump): (Option<CarOutput>, f64) = (None, 0.0);
                for _ in 0..steps(0.5) {
                    let out = drive(&mut car, 25.0, 0.0, dt, dt);
                    if let Some(p) = prev {
                        let d = &out.drivetrain;
                        jump = jump
                            .max((d.shaft_torque - p.drivetrain.shaft_torque).abs())
                            .max((d.centre_torque - p.drivetrain.centre_torque).abs());
                        assert_eq!(d.centre_locked, p.drivetrain.centre_locked, "{layout:?} dt {dt}: centre toggles");
                    }
                    prev = Some(out);
                }
                assert!(jump < 2.0, "{layout:?} dt {dt}: driveline torque jumps {jump:.1} N m a step");

                let mut car = layout_car(layout);
                car.set_lever(Some(2));
                car.set_speed(17.0);
                let mut worst: f64 = 0.0;
                for i in 0..steps(6.0) {
                    out = car.step(&Controls { brake: 1.0, clutch: Some(0.0), ..Default::default() }, dt);
                    if i >= steps(3.0) {
                        worst = worst.max(out.drivetrain.shaft_torque.abs());
                    }
                }
                println!("{layout:?} dt {dt}: stopped in gear, shaft {:.2} N m at 6 s, worst {worst:.2} N m after 3 s", out.drivetrain.shaft_torque);
                assert!(out.drivetrain.stalled, "{layout:?} dt {dt}: {:?}", out.drivetrain);
                assert!(car.body_velocity().x.abs() < 0.05, "{layout:?} dt {dt}: creeping at {} m/s", car.body_velocity().x);
                assert!(out.drivetrain.shaft_torque.abs() < 50.0, "{layout:?} dt {dt}: shaft {}", out.drivetrain.shaft_torque);
                assert!(worst < 50.0, "{layout:?} dt {dt}: shaft reached {worst} N m at rest");
            }
        }
    }

    #[test]
    fn front_drive_torque_acts_about_the_kingpins_and_anti_lifts_the_front() {
        let accelerate = |layout: DriveLayout, sv_ic_height: Option<f64>| {
            let mut car = layout_car(layout);
            let mut def = car.definition().clone();
            if let Some(h) = sv_ic_height {
                def.params.front.sv_ic_height = h;
                car = Car::new(def.clone());
            }
            let mut rest = CarOutput::default();
            for _ in 0..2000 {
                rest = car.step(&Controls { clutch: Some(1.0), ..Default::default() }, 1e-3);
            }
            let mut car = Car::new(def.clone());
            let mut out = CarOutput::default();
            for _ in 0..1500 {
                out = car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
            }
            let pair = |o: &CarOutput, f: fn(&CornerOutput) -> f64| f(&o.corners[FL]) + f(&o.corners[FR]);
            let dfz = pair(&out, |c| c.fz) - pair(&rest, |c| c.fz);
            let ds = pair(&out, |c| c.suspension_force) - pair(&rest, |c| c.suspension_force);
            let p = &def.params;
            let radius = def.front_tire.loaded_radius(rest.corners[FL].fz);
            let geometry = def.axle_geometry(true).anti_squat(radius, p.mass.cg_height, p.geometry.wheelbase);
            (out, 1.0 - ds / dfz, geometry)
        };
        let (fwd, measured, geometry) = accelerate(DriveLayout::Front, None);
        let torque = fwd.drivetrain.wheel_torques[FL];
        assert!(torque > 100.0, "{:?}", fwd.drivetrain);
        let [l, r] = [fwd.corners[FL].kingpin_moment, fwd.corners[FR].kingpin_moment];
        assert!(l < -1.0 && (l + r).abs() < 1e-6 * l.abs(), "kingpin moments {l} {r}");
        assert!(fwd.steering_torque.abs() < 1e-6 * l.abs(), "rim {}", fwd.steering_torque);
        let (rwd, ..) = accelerate(DriveLayout::Rear, None);
        assert!(rwd.corners[FL].kingpin_moment.abs() < 0.2 * l.abs(), "{}", rwd.corners[FL].kingpin_moment);
        assert!(geometry < -0.3 && (measured - geometry).abs() < 0.1, "as built: {measured:.2} vs {geometry:.2}");
        let (_, measured, geometry) = accelerate(DriveLayout::Front, Some(0.45));
        assert!(geometry > 0.3 && (measured - geometry).abs() < 0.1, "raised IC: {measured:.2} vs {geometry:.2}");
    }

    #[test]
    fn idles_without_creeping() {
        let mut car = new_car();
        let mut out = CarOutput::default();
        for _ in 0..3000 {
            out = car.step(&Controls::default(), 1e-3);
        }
        assert!((out.drivetrain.rpm - 1000.0).abs() < 100.0, "idle {} rpm", out.drivetrain.rpm);
        assert!(car.state.velocity.length() < 0.05, "creeping at {:?}", car.state.velocity);
    }

    #[test]
    fn zero_to_100_kmh_is_plausible_and_respects_the_limiter() {
        let mut car = new_car();
        let (t, max_rpm) = launch(&mut car, 100.0 / 3.6, 6500.0, 20.0);
        let t = t.expect("must reach 100 km/h");
        assert!((4.5..9.0).contains(&t), "0-100 km/h in {t:.2} s");
        assert!(max_rpm < 6800.0 + 150.0, "limiter overshoot to {max_rpm:.0} rpm");
    }

    #[test]
    fn top_speed_is_limiter_or_drag_bound() {
        let mut car = new_car();
        launch(&mut car, f64::INFINITY, 6600.0, 60.0);
        let kmh = car.body_velocity().x * 3.6;
        assert_eq!(car.drivetrain().gear(), 4);
        assert!((165.0..200.0).contains(&kmh), "top speed {kmh:.0} km/h");
    }

    #[test]
    fn clutch_locks_when_cruising() {
        let mut car = new_car();
        car.set_speed(25.0);
        let out = drive(&mut car, 25.0, 0.0, 3.0, 1e-3);
        assert!(out.drivetrain.clutch_slip_rpm.abs() < 5.0, "slip {} rpm", out.drivetrain.clutch_slip_rpm);
        assert!(out.drivetrain.gear >= 3);
    }

    #[test]
    fn engine_braking_slows_the_car() {
        let coast = |clutch| {
            let mut car = new_car();
            car.set_speed(25.0);
            for _ in 0..2000 {
                car.step(&Controls { clutch, ..Default::default() }, 1e-3);
            }
            car.body_velocity().x
        };
        let in_gear = coast(None);
        let declutched = coast(Some(1.0));
        assert!(in_gear < declutched - 0.3, "in gear {in_gear} vs clutch in {declutched}");
    }

    #[test]
    fn reverses_from_rest_through_neutral() {
        let mut car = new_car();
        for i in 0..4000 {
            if i < 500 {
                car.shift_down();
            }
            let throttle = if i > 500 { 0.3 } else { 0.0 };
            car.step(&Controls { throttle, ..Default::default() }, 1e-3);
        }
        assert_eq!(car.drivetrain().gear(), crate::drivetrain::REVERSE);
        assert!(car.body_velocity().x < -2.0, "reversing at {} m/s", car.body_velocity().x);
    }

    fn tip_in(dt: f64) -> Vec<f64> {
        let mut car = car_with(|p| p.engine.compression.as_mut().unwrap().firing_pulses = false);
        car.set_speed(17.0);
        assert_eq!(car.drivetrain().gear(), 2);
        let mut shaft = Vec::new();
        for i in 0..(4.0 / dt) as usize {
            let t = i as f64 * dt;
            let throttle = if t < 3.0 { (0.5 * (17.0 - car.body_velocity().x)).clamp(0.0, 0.3) } else { 1.0 };
            let out = car.step(&Controls { throttle, ..Default::default() }, dt);
            if t >= 3.0 {
                shaft.push(out.drivetrain.shaft_torque);
            }
        }
        shaft
    }

    #[test]
    fn tip_in_shunts_then_the_tires_damp_it() {
        let dt = 1e-3;
        let shaft = tip_in(dt);
        let settled = shaft[400..600].iter().sum::<f64>() / 200.0;
        let peaks: Vec<usize> = (1..600).filter(|&i| shaft[i] > shaft[i - 1] && shaft[i] >= shaft[i + 1]).collect();
        let freq = 1.0 / ((peaks[1] - peaks[0]) as f64 * dt);
        let overshoot = shaft[peaks[0]] / settled - 1.0;
        assert!((5.5..7.9).contains(&freq), "shunt {freq:.1} Hz");
        assert!((0.1..0.5).contains(&overshoot), "overshoot {overshoot:.2}");
        let late = shaft[300..600].iter().map(|&x| (x - settled).abs()).fold(0.0, f64::max);
        assert!(late < 0.05 * settled, "still ringing {late:.0} N m about {settled:.0}");
        let coarse = tip_in(1.0 / 360.0);
        let peak = |s: &[f64]| s.iter().copied().fold(f64::MIN, f64::max);
        assert!((peak(&coarse) / peak(&shaft) - 1.0).abs() < 0.05, "{} vs {}", peak(&coarse), peak(&shaft));
    }

    #[test]
    fn h_pattern_pulls_away_on_the_clutch_pedal() {
        let mut car = new_car();
        car.set_lever(Some(1));
        let mut min_rpm = f64::MAX;
        let mut pedal: f64 = 1.0;
        for i in 0..4000 {
            let t = f64::from(i) * 1e-3;
            let rpm = car.drivetrain().rpm();
            if t >= 0.5 {
                pedal = (pedal - 1e-3 / 1.5 + if rpm < 2200.0 { 2e-3 } else { 0.0 }).clamp(0.0, 1.0);
            }
            let throttle = (0.002 * (3000.0 - rpm)).clamp(0.0, 1.0);
            let out = car.step(&Controls { throttle, clutch: Some(pedal), ..Default::default() }, 1e-3);
            if t > 0.5 {
                min_rpm = min_rpm.min(out.drivetrain.rpm);
            }
        }
        assert!(min_rpm > 1500.0, "bogged to {min_rpm:.0} rpm");
        assert!(car.body_velocity().x > 5.0, "only {} m/s", car.body_velocity().x);
        assert_eq!(car.drivetrain().gear(), 1);
    }

    #[test]
    fn braking_to_a_stop_in_gear_stalls_instead_of_creeping() {
        for dt in [1e-3, 1.0 / 360.0] {
            let mut car = new_car();
            car.set_lever(Some(2));
            car.set_speed(17.0);
            let mut out = CarOutput::default();
            for _ in 0..(6.0 / dt) as usize {
                out = car.step(&Controls { brake: 1.0, clutch: Some(0.0), ..Default::default() }, dt);
            }
            assert!(out.drivetrain.stalled, "dt {dt}: {:?}", out.drivetrain);
            assert!(car.body_velocity().x.abs() < 0.05, "dt {dt}: creeping at {} m/s", car.body_velocity().x);
            assert!(out.drivetrain.shaft_torque.abs() < 50.0, "dt {dt}: shaft {}", out.drivetrain.shaft_torque);
        }
    }

    #[test]
    fn downshift_does_not_lock_the_rears() {
        let mut car = new_car();
        car.set_speed(25.0);
        car.step(&Controls::default(), 1e-3);
        car.shift_down();
        let mut worst: f64 = 0.0;
        for _ in 0..800 {
            let out = car.step(&Controls::default(), 1e-3);
            worst = worst.min(out.corners[RL].wheel.slip_ratio).min(out.corners[RR].wheel.slip_ratio);
        }
        assert!(worst > -0.15, "rear slip ratio reached {worst}");
    }

    #[test]
    fn acceleration_transfers_load_rearward() {
        let mut car = new_car();
        let mut out = CarOutput::default();
        for _ in 0..1500 {
            out = car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
        }
        let p = &car.definition().params;
        let f = fz(&out);
        let static_rear = weight(&car) * (1.0 - p.mass.weight_front);
        let transfer = f[RL] + f[RR] - static_rear;
        let expected = p.mass.mass * out.acceleration.x * p.mass.cg_height / p.geometry.wheelbase;
        assert!(out.acceleration.x > 3.0, "accel {}", out.acceleration.x);
        assert!((transfer / expected - 1.0).abs() < 0.05, "transfer {transfer} N vs {expected} N");
    }

    #[test]
    fn braking_transfers_load_forward() {
        let mut car = new_car();
        car.set_speed(25.0);
        let mut out = CarOutput::default();
        for _ in 0..1000 {
            out = car.step(&Controls { brake: 0.5, ..Default::default() }, 1e-3);
        }
        let p = &car.definition().params;
        let f = fz(&out);
        let static_front = weight(&car) * p.mass.weight_front;
        let transfer = f[FL] + f[FR] - static_front;
        let expected = -p.mass.mass * out.acceleration.x * p.mass.cg_height / p.geometry.wheelbase;
        assert!(out.acceleration.x < -5.0, "decel {}", out.acceleration.x);
        assert!((transfer / expected - 1.0).abs() < 0.05, "transfer {transfer} N vs {expected} N");
    }

    #[test]
    fn compliance_toes_the_outside_front_out() {
        let rigid = |p: &mut crate::CarParams| (p.front.compliance, p.rear.compliance) = (None, None);
        let soft = Compliance { lateral_toe_deg_per_kn: 0.2, ..Compliance::default() };
        let sw = 8.0 * 2.0_f64.to_radians();
        let run = |car: &mut Car| {
            car.set_speed(20.0);
            drive(car, 20.0, sw, 6.0, 1e-3)
        };
        let (mut a, mut b) = (car_with(rigid), car_with(|p| {
            rigid(p);
            p.front.compliance = Some(soft);
        }));
        let (oa, ob) = (run(&mut a), run(&mut b));
        let fy = ob.corners[FR].wheel.forces.fy;
        let expected = 0.2 * fy * 1e-3;
        let toe = (oa.corners[FR].steer_angle - ob.corners[FR].steer_angle).to_degrees();
        println!("outside front at {:.2} kN: toe-out {toe:.4} deg (expected {expected:.4}); yaw rate {:.3} -> {:.3} rad/s", fy * 1e-3, a.state.angular_velocity.z, b.state.angular_velocity.z);
        assert!(fy > 500.0 && (toe / expected - 1.0).abs() < 0.1, "{toe} vs {expected}");
        assert!(b.state.angular_velocity.z < a.state.angular_velocity.z);
        let mut c = car_with(|p| {
            rigid(p);
            p.front.compliance = Some(Compliance::default());
        });
        let oc = run(&mut c);
        assert_eq!(oc.corners[FR].steer_angle, oa.corners[FR].steer_angle);
        assert_eq!(c.state.position, a.state.position);
    }

    #[test]
    fn compliance_rests_quietly_at_a_standstill() {
        let road = Compliance { lateral_toe_deg_per_kn: 0.3, braking_toe_deg_per_kn: 0.2, lateral_camber_deg_per_kn: 0.2 };
        for dt in [1e-4, 1e-3, 1.0 / 360.0] {
            let mut car = car_with(|p| {
                no_toe(p);
                (p.front.compliance, p.rear.compliance) = (Some(road), Some(road));
            });
            let mut out = CarOutput::default();
            for _ in 0..(1.0 / dt) as usize {
                out = car.step(&Controls::default(), dt);
            }
            let force = out.corners.iter().map(|c| c.wheel.forces.fx.phypot(c.wheel.forces.fy)).fold(0.0, f64::max);
            let toe = out.corners.iter().map(|c| c.steer_angle.abs()).fold(0.0, f64::max).to_degrees();
            println!("parked at {:.0} Hz: largest tire force {force:.1} N, toe {toe:.5} deg", 1.0 / dt);
            assert!(force < 50.0 && toe < 0.01, "{force} N, {toe} deg");
        }
    }

    #[test]
    fn steering_yields_to_the_kingpin_moments() {
        let sw = 8.0 * 2.0_f64.to_radians();
        let run = |car: &mut Car| {
            car.set_speed(20.0);
            drive(car, 20.0, sw, 6.0, 1e-3)
        };
        let mut rigid = car_with(|p| p.steering.stiffness = None);
        let mut soft = new_car();
        let k = soft.definition().params.steering.stiffness.expect("the FF1600 gives one");
        let (or, os) = (run(&mut rigid), run(&mut soft));
        let r = soft.rack().unwrap().clone();
        let (shared, rod) = k.compliance(r.per_rad);
        let force = [FL, FR].map(|i| os.corners[i].kingpin_moment * os.corners[i].kingpin_gear / r.per_rad);
        for (j, i) in [FL, FR].into_iter().enumerate() {
            let expected = shared * (force[0] + force[1]) + rod * force[j];
            let y = os.corners[i].rack_yield;
            println!("{i}: rack yield {:.4} mm (expected {:.4}), steer {:.4} -> {:.4} deg", y * 1e3, expected * 1e3, or.corners[i].steer_angle.to_degrees(), os.corners[i].steer_angle.to_degrees());
            assert!(y < -5e-5 && (y / expected - 1.0).abs() < 0.01, "{y} vs {expected}");
            assert!(os.corners[i].steer_angle < or.corners[i].steer_angle);
            assert_eq!(or.corners[i].rack_yield, 0.0);
        }
        println!("yaw rate {:.4} -> {:.4} rad/s, column {:.3} -> {:.3} N m", rigid.state.angular_velocity.z, soft.state.angular_velocity.z, or.steering_torque, os.steering_torque);
        assert!(soft.state.angular_velocity.z < rigid.state.angular_velocity.z);
        assert!(os.steering_torque < 0.0 && os.steering_torque > or.steering_torque);
        let mut empty = car_with(|p| p.steering.stiffness = Some(SteeringStiffness::default()));
        let oe = run(&mut empty);
        assert_eq!(oe.corners[FL].steer_angle, or.corners[FL].steer_angle);
        assert_eq!(empty.state.position, rigid.state.position);
    }

    #[test]
    fn braking_stretches_the_tie_rods_alone() {
        let mut car = new_car();
        car.set_speed(25.0);
        let mut out = CarOutput::default();
        for _ in 0..500 {
            out = car.step(&Controls { brake: 0.6, ..Controls::default() }, 1e-3);
        }
        let k = car.definition().params.steering.stiffness.unwrap();
        let r = car.rack().unwrap().clone();
        let (shared, rod) = k.compliance(r.per_rad);
        let [l, rr] = [FL, FR].map(|i| out.corners[i].rack_yield);
        let force = [FL, FR].map(|i| out.corners[i].kingpin_moment * out.corners[i].kingpin_gear / r.per_rad);
        println!("braking: rack yield {:.4} / {:.4} mm, forces {force:?} N, steer {:.4} / {:.4} deg", l * 1e3, rr * 1e3, out.corners[FL].steer_angle.to_degrees(), out.corners[FR].steer_angle.to_degrees());
        assert!(((l + rr) * 0.5).abs() < 0.05 * l.abs(), "{l} {rr}");
        assert!((l / (rod * force[0] + shared * (force[0] + force[1])) - 1.0).abs() < 0.05);
        assert!(out.corners[FL].steer_angle > 1e-4 && out.corners[FR].steer_angle < -1e-4);
    }

    #[test]
    fn steering_yield_rests_quietly_at_a_standstill() {
        let soft = SteeringStiffness { column: Some(700.0 / 3.0), rack: Some(1e7 / 3.0), tie_rod: Some(1.5e7 / 3.0) };
        for dt in [1e-4, 1e-3, 1.0 / 360.0] {
            let mut car = car_with(|p| p.steering.stiffness = Some(soft));
            let c = Controls { steering_wheel_angle: 1.0, ..Controls::default() };
            let n = (1.0 / dt) as usize;
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for s in 0..2 * n {
                let out = car.step(&c, dt);
                if s >= 2 * n - n / 5 {
                    (lo, hi) = (lo.min(out.steering_torque), hi.max(out.steering_torque));
                }
            }
            println!("parked at {:.0} Hz, wheel at 57 deg: column {lo:.4} .. {hi:.4} N m", 1.0 / dt);
            assert!(hi - lo < 0.02, "{lo} .. {hi}");
            assert!(car.state.velocity.length() < 1e-4, "{:?}", car.state.velocity);
        }
    }

    #[test]
    fn steering_stiffness_needs_a_rack() {
        let def = new_car().definition().clone();
        assert!(def.check_rack().is_ok());
        let mut no_rack = def.clone();
        no_rack.params.steering.rack_travel_per_rev = None;
        assert!(no_rack.check_rack().unwrap_err().contains("needs rack_travel_per_rev"));
        let mut negative = def.clone();
        negative.params.steering.stiffness = Some(SteeringStiffness { rack: Some(-1.0), ..SteeringStiffness::default() });
        assert!(negative.check_rack().is_err());
    }

    #[test]
    fn steady_cornering_transfers_load_outward() {
        let mut car = new_car();
        car.set_speed(20.0);
        let sw = 8.0 * 2.0_f64.to_radians();
        let out = drive(&mut car, 20.0, sw, 8.0, 1e-3);
        let p = &car.definition().params;
        let ay = out.acceleration.y;
        assert!(ay > 2.0 && car.state.angular_velocity.z > 0.0, "ay {ay}, r {}", car.state.angular_velocity.z);

        let f = fz(&out);
        let outer_minus_inner = (f[FR] + f[RR]) - (f[FL] + f[RL]);
        let track = 0.5 * (p.geometry.track_front + p.geometry.track_rear);
        let expected = 2.0 * p.mass.mass * ay * p.mass.cg_height / track;
        assert!((outer_minus_inner / expected - 1.0).abs() < 0.05, "{outer_minus_inner} N vs {expected} N");
    }

    fn corner_steadily(car: &mut Car) -> CarOutput {
        car.set_speed(20.0);
        drive(car, 20.0, 8.0 * 2.0_f64.to_radians(), 8.0, 1e-3)
    }

    #[test]
    fn geometric_load_transfer_matches_the_roll_centres() {
        let mut car = new_car();
        car.set_speed(20.0);
        let out = drive(&mut car, 20.0, 8.0 * 0.75_f64.to_radians(), 8.0, 1e-3);
        let p = &car.definition().params;
        for (axle, l, r, track) in [(&p.front, FL, FR, p.geometry.track_front), (&p.rear, RL, RR, p.geometry.track_rear)] {
            let c = &out.corners;
            let transfer = c[r].fz - c[l].fz;
            let elastic = c[r].suspension_force - c[l].suspension_force;
            let fy = c[l].wheel.forces.fy + c[r].wheel.forces.fy - 2.0 * axle.unsprung_mass * out.acceleration.y;
            let rc = (transfer - elastic) * 0.5 * track / fy;
            assert!((rc / axle.roll_centre_height - 1.0).abs() < 0.05, "roll centre {rc:.4} m vs {}", axle.roll_centre_height);
        }
    }

    #[test]
    fn roll_centres_at_cg_height_stop_suspension_roll() {
        let roll = |car: &mut Car| {
            let out = corner_steadily(car);
            assert!(out.acceleration.y > 2.0);
            (out.corners[FR].travel - out.corners[FL].travel, out.corners[RR].travel - out.corners[RL].travel)
        };
        let base = roll(&mut new_car());
        let high = roll(&mut car_with(|p| {
            let m = &p.mass;
            let rc = m.cg_height * m.mass / (m.mass - 2.0 * (p.front.unsprung_mass + p.rear.unsprung_mass));
            p.front.roll_centre_height = rc;
            p.rear.roll_centre_height = rc;
        }));
        assert!(base.0 > 0.004, "baseline front roll travel {}", base.0);
        assert!(high.0.abs() < 0.1 * base.0 && high.1.abs() < 0.1 * base.1, "{high:?} vs {base:?}");
    }

    #[test]
    fn body_roll_and_camber_gain_reach_the_tire() {
        let mut car = new_car();
        let out = corner_steadily(&mut car);
        let roll = car.state.orientation.rotate(Vec3::Y).z.pasin();
        assert!(roll > 0.002, "roll {roll}");
        for i in 0..4 {
            let (c, axis) = (&car.model.corners[i], car.state.corners.axis[i]);
            let pose = c.kinematics.pose(out.corners[i].travel);
            let travel_camber = c.camber + pose.camber;
            let steer_camber = axis.map_or(0.0, |k| k.steer(k.solve(out.corners[i].steer_angle).0).camber - travel_camber);
            if i < RL {
                assert!(steer_camber > 0.0, "corner {i}: {steer_camber}");
            }
            let expected = travel_camber + steer_camber - roll;
            assert!((out.corners[i].camber - expected).abs() < 0.05_f64.to_radians(), "corner {i}");
        }
        assert!(car.model.corners[FR].kinematics.pose(out.corners[FR].travel).camber > 0.0);
    }

    #[test]
    fn full_anti_dive_and_anti_lift_hold_the_pitch_in_braking() {
        let brake = |car: &mut Car| {
            car.set_speed(25.0);
            let mut out = CarOutput::default();
            for _ in 0..1000 {
                out = car.step(&Controls { brake: 0.5, clutch: Some(1.0), ..Default::default() }, 1e-3);
            }
            assert!(out.acceleration.x < -5.0);
            (out.corners[FL].travel, out.corners[RL].travel)
        };
        let base = brake(&mut untoed_car());
        let full = brake(&mut car_with(|p| {
            no_toe(p);
            let m = &p.mass;
            let k = m.mass * m.cg_height / p.geometry.wheelbase;
            let bias = p.brakes.front_bias();
            p.front.sv_ic_height = p.front.sv_swing_arm_length * k / (bias * m.mass - 2.0 * p.front.unsprung_mass);
            p.rear.sv_ic_height = p.rear.sv_swing_arm_length * k / ((1.0 - bias) * m.mass - 2.0 * p.rear.unsprung_mass);
        }));
        assert!(base.0 > 0.003 && base.1 < -0.003, "baseline travel {base:?}");
        assert!(full.0.abs() < 0.1 * base.0 && full.1.abs() < -0.1 * base.1, "{full:?} vs {base:?}");
    }

    #[test]
    fn full_anti_squat_holds_the_rear_up() {
        let squat = |car: &mut Car| {
            let mut out = CarOutput::default();
            for _ in 0..1500 {
                out = car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
            }
            assert!(out.acceleration.x > 3.0);
            out.corners[RL].travel
        };
        let base = squat(&mut untoed_car());
        let full = squat(&mut car_with(|p| {
            no_toe(p);
            let radius = 0.271;
            let m = &p.mass;
            let l = p.rear.sv_swing_arm_length;
            p.rear.sv_ic_height = m.mass * (radius + m.cg_height * l / p.geometry.wheelbase)
                / (m.mass - 2.0 * p.rear.unsprung_mass);
        }));
        assert!(base > 0.002, "baseline squat {base}");
        assert!(full.abs() < 0.1 * base, "{full} vs {base}");
    }

    #[test]
    fn wheel_hops_at_its_natural_frequency() {
        let mut car = car_with(|p| p.rear.anti_roll_rate = 0.0);
        for _ in 0..1000 {
            car.step(&Controls::default(), 1e-4);
        }
        car.state.corners.travel_rate[RL] = 0.3;
        let mut crossings = Vec::new();
        let mut last = car.state.corners.travel_rate[RL];
        for n in 0..3000 {
            car.step(&Controls::default(), 1e-4);
            let x = car.state.corners.travel_rate[RL];
            if last > 0.0 && x <= 0.0 || last < 0.0 && x >= 0.0 {
                crossings.push(f64::from(n) * 1e-4);
            }
            last = x;
        }
        let c = car.model.corners[RL];
        let omega = ((c.wheel_rate + c.tire_rate) / c.unsprung_mass).sqrt();
        let zeta = 0.5 * (c.bump + c.rebound) / (2.0 * (c.unsprung_mass * (c.wheel_rate + c.tire_rate)).sqrt());
        let expected = omega * (1.0 - zeta * zeta).sqrt() / std::f64::consts::TAU;
        let measured = 1.0 / (crossings[2] - crossings[0]);
        assert!((measured / expected - 1.0).abs() < 0.05, "hop at {measured:.1} Hz, expected ~{expected:.1} Hz");
    }

    #[test]
    fn steering_torque_centres_the_wheel() {
        let mut car = new_car();
        car.set_speed(20.0);
        let out = drive(&mut car, 20.0, 8.0 * 2.0_f64.to_radians(), 3.0, 1e-3);
        assert!(out.steering_torque < -1.0 && out.steering_torque > -40.0, "torque {}", out.steering_torque);
        let out = drive(&mut car, 20.0, -8.0 * 2.0_f64.to_radians(), 3.0, 1e-3);
        assert!(out.steering_torque > 1.0, "torque {}", out.steering_torque);
    }

    #[test]
    fn starting_with_the_wheel_turned_does_not_kick() {
        let mut car = new_car();
        let out = car.step(&Controls { steering_wheel_angle: 0.5, ..Default::default() }, 1e-3);
        assert!(out.steering_torque.abs() < 0.5, "first-step torque {}", out.steering_torque);
    }

    #[test]
    fn ackermann_turns_the_inner_wheel_more() {
        let car = new_car();
        let [l, r, _, _] = car.steer_angles(0.5);
        assert!(l > r && r > 0.0, "left {l} right {r}");
        let [l, r, _, _] = car.steer_angles(-0.5);
        assert!(r < l && l < 0.0, "left {l} right {r}");
    }

    #[test]
    fn rack_gives_the_files_ratio_and_ackermann() {
        let car = new_car();
        let def = car.definition().clone();
        let s = &def.params.steering;
        let (ratio, ackermann) = def.rack_values().expect("a rack");
        assert!((ratio / s.ratio - 1.0).abs() < 0.01 && (ackermann - s.ackermann).abs() < 0.02, "{ratio} {ackermann}");
        let [(l, _), (r, _)] = def.rack_steer(0.5 * car.rack().unwrap().lock).unwrap();
        assert!(l > r && r > 0.0, "{l} {r}");
        let mut wrong = def.clone();
        wrong.params.steering.ratio *= 1.05;
        let e = wrong.check_rack().unwrap_err();
        assert!(e.contains(&format!("ratio = {ratio:.3}")), "{e}");
        let mut wrong = def.clone();
        wrong.params.steering.ackermann += 0.1;
        assert!(wrong.check_rack().is_err());

        let mut fixed = def.clone();
        fixed.params.steering.rack_travel_per_rev = None;
        let fixed = Car::new(fixed);
        assert!(fixed.rack().is_none());
        for (angle, rate) in fixed.front_steer(0.0) {
            assert!(angle == 0.0 && (rate * s.ratio - 1.0).abs() < 1e-12);
        }
        let mut linear = def.clone();
        linear.params.front.make_linear();
        assert!(linear.rack().is_none() && linear.check_rack().is_err());
    }

    #[test]
    fn steering_gear_rates_are_the_angle_derivatives() {
        let car = new_car();
        let ratio = car.definition().params.steering.ratio;
        assert!(car.rack().is_some());
        for (i, rate) in car.front_steer(0.0).iter().map(|s| s.1).enumerate() {
            assert!((rate * ratio - 1.0).abs() < 0.01, "wheel {i}: {rate}");
        }
        for sw in [-3.0, -1.0, -0.2, 0.1, 0.7, 2.5] {
            let h = 1e-6;
            let (lo, hi) = (car.front_steer(sw - h), car.front_steer(sw + h));
            for (i, s) in car.front_steer(sw).iter().enumerate() {
                let fd = (hi[i].0 - lo[i].0) / (2.0 * h);
                assert!((s.1 - fd).abs() < 1e-6, "sw {sw} wheel {i}: {} vs {fd}", s.1);
            }
        }
        let lock = car.definition().params.steering.max_wheel_angle_deg.to_radians() * ratio;
        assert_eq!(car.front_steer(lock + 0.5)[0].0, car.front_steer(lock)[0].0);
        assert_eq!(car.front_steer(lock + 0.5)[1].1, car.front_steer(lock)[1].1);
    }

    fn progressive_ff1600(p: &mut crate::CarParams) {
        p.steering.progressive = Some(crate::steering::ProgressiveRack { steering_wheel_deg: vec![0.0, 20.0, 120.0], ratio: vec![8.0, 8.0, 6.0] });
    }

    #[test]
    fn progressive_rack_quickens_towards_the_lock() {
        for through_rack in [true, false] {
            let without = |p: &mut crate::CarParams| {
                if !through_rack {
                    p.steering.rack_travel_per_rev = None;
                    p.steering.stiffness = None;
                }
            };
            let plain = car_with(without);
            let car = car_with(|p| {
                without(p);
                progressive_ff1600(p);
            });
            assert_eq!(car.rack().is_some(), through_rack);
            let (def, s) = (car.definition(), &car.definition().params.steering);
            def.check_rack().expect("the rack gives the file's ratio and Ackermann");
            if through_rack {
                let ((r, a), (r0, a0)) = (def.rack_values().unwrap(), plain.definition().rack_values().unwrap());
                assert!((r - r0).abs() < 1e-12 && (a - a0).abs() < 1e-9, "{r} {a} vs {r0} {a0}");
                assert_eq!(car.rack().unwrap().lock, s.lock());
            }
            let (lock, plain_lock) = (s.lock(), plain.definition().params.steering.lock());
            let expected = 20.0 + 100.0 + (8.0 * 25.0 - 20.0 - 100.0 * 7.0 / 6.0) * 0.75;
            assert!((lock.to_degrees() - expected).abs() < 1e-9 && plain_lock.to_degrees() == 200.0, "{} {}", lock.to_degrees(), plain_lock.to_degrees());
            assert_eq!(car.front_steer(0.0), plain.front_steer(0.0));
            let (at, plain_at) = (car.front_steer(lock), plain.front_steer(plain_lock));
            for i in 0..2 {
                assert!((at[i].0 - plain_at[i].0).abs() < 1e-9, "wheel {i}: {} vs {}", at[i].0, plain_at[i].0);
                assert!((at[i].1 / plain_at[i].1 - 4.0 / 3.0).abs() < 1e-6, "wheel {i}: gear {} vs {}", at[i].1, plain_at[i].1);
            }
            for sw in [-2.8, -1.0, -0.2, 0.1, 0.34, 0.36, 0.7, 2.0, 2.5] {
                let h = 1e-6;
                let (lo, hi) = (car.front_steer(sw - h), car.front_steer(sw + h));
                for (i, st) in car.front_steer(sw).iter().enumerate() {
                    let fd = (hi[i].0 - lo[i].0) / (2.0 * h);
                    assert!((st.1 - fd).abs() < 1e-6, "rack {through_rack}, sw {sw} wheel {i}: {} vs {fd}", st.1);
                }
            }
            assert_eq!(car.front_steer(lock + 0.5)[0].0, at[0].0);
            assert_eq!(car.front_steer(lock + 0.5)[1].1, at[1].1);
        }
    }

    #[test]
    fn column_torque_is_the_virtual_work_of_the_kingpin_moments() {
        for assist in [None, Some(crate::steering::tests::test_assist())] {
            let mut car = car_with(|p| p.steering.assist = assist.clone());
            rack_torque_is_the_virtual_work(&mut car);
            let mut car = car_with(|p| {
                p.steering.assist = assist.clone();
                progressive_ff1600(p);
            });
            rack_torque_is_the_virtual_work(&mut car);
        }
    }

    fn rack_torque_is_the_virtual_work(car: &mut Car) {
        let sw = 0.8;
        let out = drive(car, 15.0, sw, 3.0, 1e-3);
        let h = 1e-6;
        let mut expected = 0.0;
        let rack = car.rack().expect("steered through the rack").clone();
        for i in [FL, FR] {
            let k = *car.kingpin(i).expect("front kingpin");
            let kin = car.model.corners[i].kinematics;
            let at = |sw: f64| kin.pose_with_rack(out.corners[i].travel, rack.position(sw) + out.corners[i].rack_yield).steer;
            let toe = out.corners[i].steer_angle - at(sw);
            let delta = |sw: f64| k.solve(at(sw) + toe).0;
            expected += out.corners[i].kingpin_moment * (delta(sw + h) - delta(sw - h)) / (2.0 * h);
        }
        assert!(out.rack_torque.abs() > 1.0 && out.corners[FL].rack_yield != 0.0);
        assert!((out.rack_torque - expected).abs() < 1e-6, "{} vs {expected}", out.rack_torque);
        assert_eq!(out.steering_torque, out.rack_torque - out.assist_torque);
        match &car.definition().params.steering.assist {
            None => assert_eq!(out.assist_torque, 0.0),
            Some(a) => {
                let split = a.split(out.rack_torque, car.body_velocity().x);
                assert!(split.abs() > 1.0 && (out.assist_torque - split).abs() < 0.01 * split.abs(), "{} vs {split}", out.assist_torque);
            }
        }
    }

    #[test]
    fn an_outside_rack_torque_is_assisted_within_the_rack() {
        let kicks = [[0.0, 0.0], [60.0, 0.0], [60.0, 40.0], [-60.0, 0.0], [0.0, 25.0], [-4.0, -4.0], [0.0, 0.0], [400.0, 300.0], [-400.0, 0.0], [8e-3, 0.0]];
        const CAP: f64 = 8.0;
        for dt in [1e-3, 1.0 / 360.0] {
            for assist in [None, Some(crate::steering::tests::test_assist())] {
                let mut car = car_with(|p| p.steering.assist = assist.clone());
                assert!(car.model.steer_compliance.is_some());
                drive(&mut car, 15.0, 0.8, 2.0, dt);
                let c = Controls { steering_wheel_angle: 0.8, ..Controls::default() };
                let (mut kicked, mut capped) = (0, 0);
                for s in 0..2000 {
                    let m = kicks[(s / 7) % kicks.len()].map(|k| k * if s % 3 == 0 { 1.0 } else { 0.7 });
                    let mut bare = car.clone();
                    let tires = bare.step(&c, dt);
                    car.set_kingpin_kick(m, CAP);
                    let out = car.step(&c, dt);
                    if m == [0.0; 2] {
                        assert_eq!(out, tires);
                        continue;
                    }
                    kicked += 1;
                    let rim = m[0] * tires.corners[FL].kingpin_gear + m[1] * tires.corners[FR].kingpin_gear;
                    let k = out.kick_torque;
                    assert!(k.abs() <= CAP + 1e-9 && k * rim > 0.0, "kick {k} for {rim}");
                    if rim.abs() > CAP {
                        capped += 1;
                        assert!((k.abs() - CAP).abs() < 1e-9);
                    } else {
                        assert!((k - rim).abs() < 1e-12 * rim.abs().max(1.0));
                    }
                    assert!((out.rack_torque - (tires.rack_torque + k)).abs() < 1e-9 * out.rack_torque.abs().max(1.0));
                    assert_ne!(car.state.corners.rack_yield[FL], bare.state.corners.rack_yield[FL]);
                    let (rim, rack) = (out.steering_torque, out.rack_torque);
                    match &assist {
                        None => assert_eq!((rim, out.assist_torque), (rack, 0.0)),
                        Some(_) => {
                            assert!(rim.abs() <= rack.abs() && rim * rack >= 0.0, "rim {rim} against rack {rack} (kick {k})");
                            assert_eq!(rim, rack - out.assist_torque);
                        }
                    }
                }
                assert!(kicked > 1000 && capped > 100, "{kicked} kicked, {capped} capped");
            }
            let mut car = car_with(|p| p.steering.assist = Some(crate::steering::tests::test_assist()));
            drive(&mut car, 15.0, 0.8, 2.0, dt);
            let c = Controls { steering_wheel_angle: 0.8, ..Controls::default() };
            let mut out = CarOutput::default();
            for _ in 0..(0.5 / dt) as usize {
                car.set_kingpin_kick([40.0, 0.0], CAP);
                out = car.step(&c, dt);
            }
            assert!(out.kick_torque > 2.0);
            let split = car.definition().params.steering.assist.as_ref().unwrap().split(out.rack_torque, car.body_velocity().x);
            assert!((out.assist_torque - split).abs() < 0.02 * split.abs(), "{} vs {split}", out.assist_torque);
        }
    }

    #[test]
    fn power_steering_rests_quietly() {
        for dt in [1e-3, 1.0 / 360.0] {
            let mut car = car_with(|p| p.steering.assist = Some(crate::steering::tests::test_assist()));
            let n = (1.0 / dt) as usize;
            let c = |s: usize| Controls { steering_wheel_angle: (s as f64 / n as f64).min(1.0), ..Controls::default() };
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            let mut out = CarOutput::default();
            for s in 0..2 * n {
                out = car.step(&c(s), dt);
                if s >= 2 * n - n / 5 {
                    (lo, hi) = (lo.min(out.steering_torque), hi.max(out.steering_torque));
                }
            }
            println!("parked at {:.0} Hz, wheel at 57 deg: rim {lo:.4} .. {hi:.4} N m, rack {:.3}", 1.0 / dt, out.rack_torque);
            assert!(hi - lo < 0.02, "{lo} .. {hi}");
            assert!(out.assist_torque.abs() > 0.5 * out.rack_torque.abs(), "{out:?}");
            let mut bare = car_with(|_| {});
            let mut plain = CarOutput::default();
            for s in 0..2 * n {
                plain = bare.step(&c(s), dt);
            }
            let y = |o: &CarOutput| o.corners[FL].rack_yield.abs() + o.corners[FR].rack_yield.abs();
            assert!(y(&out) < y(&plain), "{} vs {}", y(&out), y(&plain));
        }
    }

    #[test]
    fn cornering_is_step_size_independent() {
        let yaw = |dt: f64| {
            let mut car = new_car();
            car.set_speed(20.0);
            drive(&mut car, 20.0, 8.0 * 2.0_f64.to_radians(), 6.0, dt);
            car.state.angular_velocity.z
        };
        let (a, b) = (yaw(1.0 / 360.0), yaw(1e-3));
        assert!((a / b - 1.0).abs() < 0.02, "360 Hz {a} vs 1 kHz {b}");
    }

    fn on(grade: f64, grip: f64, rolling_resistance: f64) -> Car {
        let mut car = new_car();
        let properties = apex_core::surface::SurfaceProperties::dry(grip, rolling_resistance);
        car.set_surface(Ground::Plane { grade, properties });
        car.place(0.0, 0.0, 0.0);
        car
    }

    #[test]
    fn place_keeps_tire_temperatures() {
        let mut car = new_car();
        for i in 0..4 {
            assert_eq!(car.wheel(i).thermal_grip(), 1.0);
        }
        let ambient = apex_tire::Ambient::from_celsius(8.0, 12.0);
        car.set_ambient(ambient);
        car.set_tire_temperatures(ambient.air);
        car.set_thermal_grip(false);
        car.place(3.0, 4.0, 1.0);
        assert_eq!(car.tire_temperatures(), [ThermalState::uniform(ambient.air); 4]);
        assert_eq!(car.wheel(RR).ambient(), &ambient);
        assert!(!car.wheel(FL).thermal_grip_enabled());
    }

    #[test]
    fn low_grip_surface_scales_braking() {
        let decel = |grip: f64| {
            let mut car = on(0.0, grip, 0.0);
            drive(&mut car, 0.0, 0.0, 0.5, 1e-3);
            car.set_speed(20.0);
            let v0 = car.body_velocity().x;
            let held = Controls { brake: 1.0, clutch: Some(1.0), ..Default::default() };
            for _ in 0..800 {
                car.step(&held, 1e-3);
            }
            (v0 - car.body_velocity().x) / 0.8
        };
        let (asphalt, grass) = (decel(1.0), decel(0.55));
        assert!(asphalt > 10.0, "asphalt decel {asphalt}");
        let ratio = grass / asphalt;
        assert!((0.45..0.68).contains(&ratio), "grass/asphalt braking {ratio:.2} ({grass:.1} vs {asphalt:.1} m/s^2)");
    }

    #[test]
    fn soft_surface_drags() {
        let coast = |rr: f64| {
            let mut car = on(0.0, 1.0, rr);
            drive(&mut car, 0.0, 0.0, 0.5, 1e-3);
            car.set_speed(15.0);
            let declutched = Controls { clutch: Some(1.0), ..Default::default() };
            for _ in 0..3000 {
                car.step(&declutched, 1e-3);
            }
            car.body_velocity().x
        };
        let extra_loss = coast(0.0) - coast(0.04);
        let expected = 0.04 * GRAVITY * 3.0;
        assert!((extra_loss / expected - 1.0).abs() < 0.2, "extra loss {extra_loss:.2} m/s vs {expected:.2}");
    }

    #[test]
    fn brakes_hold_on_a_slope_and_it_rolls_without() {
        let grade = 0.10;
        let mut car = on(grade, 1.0, 0.0);
        let braked = Controls { brake: 1.0, clutch: Some(1.0), ..Default::default() };
        let start = car.state.position;
        for _ in 0..3000 {
            car.step(&braked, 1e-3);
        }
        assert!(car.state.velocity.length() < 0.02, "creeping at {:?}", car.state.velocity);
        assert!((car.state.position - start).length() < 0.15, "moved {:?}", car.state.position - start);
        let pitch = car.state.orientation.rotate(Vec3::X).z;
        assert!((pitch + grade).abs() < 0.02, "body slope {pitch}");

        let rolling = Controls { clutch: Some(1.0), ..Default::default() };
        for _ in 0..2000 {
            car.step(&rolling, 1e-3);
        }
        let rr = car.definition().front_tire.structure.rolling_resistance;
        let expected = 2.0 * GRAVITY * (grade.patan().psin() - rr * grade.patan().pcos());
        let v = car.body_velocity().x;
        assert!((v / expected - 1.0).abs() < 0.15, "rolled to {v:.2} m/s, expected ~{expected:.2}");
    }

    fn manoeuvre(car: &mut Car) -> Vec<CarOutput> {
        let mut outs = Vec::new();
        for k in 0..4000 {
            let t = k as f64 * 1e-3;
            let c = Controls {
                steering_wheel_angle: if t > 1.0 { 0.6 * (t - 1.0).min(1.0) } else { 0.0 },
                throttle: if t < 2.5 { 0.7 } else { 0.0 },
                brake: if t > 3.0 { 0.6 } else { 0.0 },
                clutch: None,
            };
            outs.push(car.step(&c, 1e-3));
        }
        outs
    }

    #[test]
    fn enveloping_leaves_planes_unchanged() {
        for grade in [0.0, 0.08] {
            let run = |enveloping: bool| {
                let mut car = if grade == 0.0 { new_car() } else { on(grade, 1.0, 0.0) };
                car.set_tire_enveloping(enveloping);
                car.set_speed(15.0);
                let outs = manoeuvre(&mut car);
                (outs, car.state.position, car.state.velocity, car.state.orientation, car.state.angular_velocity)
            };
            let (with, without) = (run(true), run(false));
            assert!(with.0 == without.0, "outputs differ on grade {grade}");
            assert_eq!((with.1, with.2), (without.1, without.2), "state differs on grade {grade}");
            assert_eq!((with.3, with.4), (without.3, without.4), "attitude differs on grade {grade}");
        }
    }

    fn over(road: fn(f64) -> f64, speed: f64, enveloping: bool) -> (f64, f64) {
        let mut car = new_car();
        car.set_surface(Ground::Road(road));
        car.set_tire_enveloping(enveloping);
        car.place(-5.0, 0.0, 0.0);
        for _ in 0..1500 {
            car.step(&Controls { clutch: Some(1.0), ..Default::default() }, 1e-3);
        }
        car.set_speed(speed);
        let (mut load, mut rate): (f64, f64) = (0.0, 0.0);
        while car.state.position.x < 4.0 {
            let out = car.step(&Controls { clutch: Some(1.0), ..Default::default() }, 1e-3);
            load = load.max(out.corners[FL].fz);
            rate = rate.max(car.state.corners.travel_rate[FL].abs());
        }
        (load, rate)
    }

    #[test]
    fn enveloping_softens_a_square_step() {
        let step = |x: f64| if x >= 0.0 { 0.02 } else { 0.0 };
        let mut ratio = vec![];
        for speed in [2.0, 5.0, 20.0] {
            let (point, cams) = (over(step, speed, false), over(step, speed, true));
            println!(
                "20 mm step at {speed:>2.0} m/s, front left: peak load {:.0} -> {:.0} N, peak travel rate {:.2} -> {:.2} m/s",
                point.0, cams.0, point.1, cams.1
            );
            assert!(cams.0 < point.0 && cams.1 <= point.1 * 1.01, "worse at {speed} m/s: {cams:?} vs {point:?}");
            ratio.push(cams.0 / point.0);
        }
        assert!(ratio[0] < 0.75, "walking pace peak load ratio {:.2}", ratio[0]);
        assert!(ratio.windows(2).all(|w| w[1] > w[0]), "relief should shrink with speed: {ratio:?}");
    }

    #[test]
    fn enveloping_bridges_a_short_bump() {
        let bump = |x: f64| if (0.0..0.08).contains(&x) { 0.0075 * (1.0 - (std::f64::consts::TAU * x / 0.08).pcos()) } else { 0.0 };
        let (point, cams) = (over(bump, 20.0, false), over(bump, 20.0, true));
        println!("15 x 80 mm bump at 20 m/s, front left: peak load {:.0} -> {:.0} N, peak travel rate {:.2} -> {:.2} m/s", point.0, cams.0, point.1, cams.1);
        assert!(cams.0 < 0.85 * point.0, "peak load {:.0} vs {:.0} N", cams.0, point.0);
    }

    fn linear_car() -> Car {
        car_with(|p| {
            for axle in [&mut p.front, &mut p.rear] {
                axle.make_linear();
            }
        })
    }

    #[test]
    fn linkage_matches_the_linear_model_near_ride_height() {
        let gentle = |car: &mut Car| {
            car.set_speed(20.0);
            let out = drive(car, 20.0, 8.0 * 0.75_f64.to_radians(), 8.0, 1e-3);
            (out, car.state.angular_velocity.z)
        };
        let (mut lin, mut non) = (linear_car(), car_with(|p| p.steering.stiffness = None));
        assert!(non.corner_kinematics(FL).is_linkage() && !lin.corner_kinematics(FL).is_linkage());
        let ((a, ra), (b, rb)) = (gentle(&mut lin), gentle(&mut non));
        assert!(b.corners.iter().all(|c| c.stop_force == 0.0));
        assert!((rb / ra - 1.0).abs() < 0.005, "yaw rate {rb} vs {ra}");
        assert!((b.steering_torque / a.steering_torque - 1.0).abs() < 0.01, "{} vs {}", b.steering_torque, a.steering_torque);
        for i in 0..4 {
            let (x, y) = (&a.corners[i], &b.corners[i]);
            assert!((y.fz - x.fz).abs() < 0.005 * x.fz, "corner {i}: {} vs {} N", y.fz, x.fz);
            assert!((y.travel - x.travel).abs() < 0.2e-3, "corner {i}: {} vs {} m", y.travel, x.travel);
            assert!((y.camber - x.camber).abs() < 0.01_f64.to_radians(), "corner {i}");
        }
        let (mut lin, mut non) = (car_with(|p| {
            no_toe(p);
            for axle in [&mut p.front, &mut p.rear] {
                axle.make_linear();
            }
        }), untoed_car());
        for _ in 0..2000 {
            lin.step(&Controls::default(), 1e-3);
            non.step(&Controls::default(), 1e-3);
        }
        assert!((lin.state.position.z - non.state.position.z).abs() < 1e-6);
    }

    #[test]
    fn wheels_hang_at_the_droop_limit() {
        let mut car = new_car();
        for _ in 0..1000 {
            car.step(&Controls::default(), 1e-3);
        }
        car.state.position.z += 0.6;
        car.state.velocity = Vec3::ZERO;
        let mut hanging = [0.0; 4];
        let mut airborne = true;
        for _ in 0..250 {
            let out = car.step(&Controls::default(), 1e-3);
            airborne &= out.corners.iter().all(|c| c.fz == 0.0);
            hanging = out.corners.map(|c| c.travel);
        }
        assert!(airborne, "touched down early");
        let p = &car.definition().params;
        for (i, t) in hanging.iter().enumerate() {
            let limit = if i < RL { p.front.droop_limit } else { p.rear.droop_limit }.unwrap();
            assert!(*t < -limit && *t > -limit - 0.004, "corner {i}: travel {t} vs limit -{limit}");
        }
        let mut out = CarOutput::default();
        for _ in 0..3000 {
            out = car.step(&Controls::default(), 1e-3);
        }
        assert!((fz(&out).iter().sum::<f64>() / weight(&car) - 1.0).abs() < 1e-3);
        assert!(out.corners.iter().all(|c| c.stop_force == 0.0));
    }

    fn braking_over(car: &mut Car, road: fn(f64) -> f64) -> (f64, f64) {
        car.set_surface(Ground::Road(road));
        car.place(-5.0, 0.0, 0.0);
        for _ in 0..1500 {
            car.step(&Controls { clutch: Some(1.0), ..Default::default() }, 1e-3);
        }
        car.set_speed(20.0);
        let (mut travel, mut stop): (f64, f64) = (0.0, 0.0);
        while car.state.position.x < 3.0 {
            let out = car.step(&Controls { brake: 1.0, clutch: Some(1.0), ..Default::default() }, 1e-3);
            travel = travel.max(out.corners[FL].travel);
            stop = stop.max(out.corners[FL].stop_force);
        }
        (travel, stop)
    }

    #[test]
    fn stops_are_stable_at_360_hz() {
        let dt = 1.0 / 360.0;
        let mut car = new_car();
        for _ in 0..720 {
            car.step(&Controls::default(), dt);
        }
        let rest = car.state.position.z;
        car.state.position.z += 1.0;
        car.state.velocity = Vec3::ZERO;
        let mut swing: [(f64, f64); 4] = [(f64::MAX, f64::MIN); 4];
        for n in 0..150 {
            let out = car.step(&Controls::default(), dt);
            assert!(out.corners.iter().all(|c| c.fz == 0.0), "touched down early");
            if n >= 100 {
                for (s, c) in swing.iter_mut().zip(out.corners.iter()) {
                    *s = (s.0.min(c.travel), s.1.max(c.travel));
                }
            }
        }
        for (i, (lo, hi)) in swing.iter().enumerate() {
            assert!(hi - lo < 0.2e-3, "corner {i} rings at the droop limit: {lo} .. {hi}");
        }
        for _ in 0..1080 {
            car.step(&Controls::default(), dt);
        }
        car.state.position.z = rest + 0.06;
        car.state.velocity = Vec3::new(0.0, 0.0, -1.5);
        let mut peak_stop: f64 = 0.0;
        let mut out = CarOutput::default();
        for _ in 0..1080 {
            out = car.step(&Controls::default(), dt);
            peak_stop = peak_stop.max(out.corners.iter().map(|c| c.stop_force).fold(0.0, f64::max));
        }
        println!("360 Hz: drop at 1.5 m/s, peak bump-stop force {peak_stop:.0} N");
        assert!(peak_stop > 0.0, "the drop should reach the rubbers");
        assert!((car.state.position.z - rest).abs() < 1e-3, "settled {} vs {rest}", car.state.position.z);
        assert!(out.corners.iter().all(|c| c.stop_force == 0.0 && c.travel.abs() < 0.005));
    }

    #[test]
    fn rubber_hysteresis_absorbs_a_landing_without_chatter() {
        let landing_with = |hysteresis: f64, damping: f64, dt: f64| {
            let mut car = car_with(|p| {
                for axle in [&mut p.front, &mut p.rear] {
                    let b = axle.bump_stop.as_mut().unwrap();
                    (b.hysteresis, b.damping) = (hysteresis, damping);
                }
            });
            for _ in 0..(2.0 / dt) as usize {
                car.step(&Controls::default(), dt);
            }
            car.state.position.z += 0.06;
            car.state.velocity = Vec3::new(0.0, 0.0, -1.5);
            let (mut work, mut prev, mut turns, mut rising, mut last_force) = (0.0, 0.0, 0, true, 0.0);
            for _ in 0..(1.5 / dt) as usize {
                let out = car.step(&Controls::default(), dt);
                let (q, f) = (out.corners[FL].travel, out.corners[FL].stop_force.max(0.0));
                work += 0.5 * (f + last_force) * (q - prev);
                if f > 0.0 && last_force > 0.0 && (f > last_force) != rising {
                    rising = !rising;
                    turns += 1;
                }
                (prev, last_force) = (q, f);
            }
            (work, turns)
        };
        let landing = |hysteresis: f64, dt: f64| landing_with(hysteresis, 0.0, dt);
        let mut lost = Vec::new();
        for dt in [1e-3, 1.0 / 360.0] {
            let ((elastic, _), (damped, turns)) = (landing(0.0, dt), landing(0.15, dt));
            println!("landing at {:.0} Hz: front-left rubber gives back all but {elastic:.3} J elastic, {damped:.3} J with hysteresis 0.15 ({turns} turns of its force)", 1.0 / dt);
            assert!(damped > 1.0 && elastic.abs() < 0.1 * damped, "{elastic} {damped}");
            assert!(turns <= 4, "the rubber's force chatters: {turns} turns");
            lost.push(damped);
            let (viscous, turns) = landing_with(0.15, 200.0, dt);
            println!("  with damping 50 / 200 N s/m as well: {:.3} / {viscous:.3} J ({turns} turns)", landing_with(0.15, 50.0, dt).0);
            assert!(viscous > damped * 1.05 && turns <= 4, "{viscous} vs {damped}, {turns} turns");
        }
        assert!((lost[1] / lost[0] - 1.0).abs() < 0.15, "1 kHz {} J vs 360 Hz {} J", lost[0], lost[1]);
    }

    #[test]
    fn bump_stops_catch_a_kerb_under_braking() {
        let gap = new_car().definition().params.front.bump_stop.expect("front bump stop").gap;
        let (flat, flat_stop) = braking_over(&mut new_car(), |_| 0.0);
        assert!(flat < gap && flat > 0.005 && flat_stop == 0.0, "flat braking {flat} m");
        let kerb = |x: f64| 0.03 * (x / 0.25).clamp(0.0, 1.0);
        let (free, _) = braking_over(&mut linear_car(), kerb);
        let (held, stop) = braking_over(&mut new_car(), kerb);
        println!(
            "braking onto a 30 mm kerb ramp at 20 m/s, front-left peak travel: {:.1} mm without stops, {:.1} mm with (rubber at {:.0} mm, peak {stop:.0} N); flat {:.1} mm",
            free * 1e3,
            held * 1e3,
            gap * 1e3,
            flat * 1e3
        );
        assert!(free > gap + 0.005, "springs alone {free} m");
        assert!(held > gap && held < free - 0.0005, "{held} vs {free}");
        assert!(stop > 300.0, "stop force {stop}");
    }

    #[test]
    fn a_tank_without_fuel_changes_nothing() {
        let mut with = new_car();
        let mut without = car_with(|p| p.fuel = None);
        assert!(with.definition().params.fuel.is_some());
        let c = Controls { steering_wheel_angle: 0.3, throttle: 0.7, ..Default::default() };
        for _ in 0..3000 {
            assert_eq!(with.step(&c, 1e-3), without.step(&c, 1e-3));
        }
        assert_eq!(with.state_digest(), without.state_digest());
        assert!(without.set_fuel(Some(1.0)).is_err(), "no tank to fill");
        with.set_fuel(Some(5.0)).unwrap();
        assert_ne!(with.state_digest(), without.state_digest());
        with.set_fuel(None).unwrap();
        assert_eq!(with.state_digest(), without.state_digest());
        assert!(with.set_fuel(Some(-1.0)).is_err());
        with.set_fuel(Some(1e3)).unwrap();
        assert_eq!(with.fuel(), Some(with.definition().params.fuel.unwrap().capacity()), "filled to the brim");
    }

    #[test]
    fn fuel_moves_the_cg_and_the_inertia() {
        let mut car = car_with(|p| {
            let f = p.fuel.as_mut().unwrap();
            (f.capacity_l, f.from_front_axle, f.height, f.left) = (60.0, 0.2, 0.45, 0.25);
            f.tank = None;
        });
        let p = car.definition().params.clone();
        let empty = p.mass_properties(0.0);
        assert_eq!((empty.mass, empty.cg, empty.inertia), (500.0, Vec3::ZERO, Vec3::new(55.0, 330.0, 350.0)));
        let fuel = 40.0;
        car.set_fuel(Some(fuel)).unwrap();
        let m = *car.mass_properties();
        let r = p.fuel_position().unwrap();
        let cg = r * (fuel / (p.mass.mass + fuel));
        let about = |mass: f64, at: Vec3| {
            let d = at - cg;
            Vec3::new(d.y * d.y + d.z * d.z, d.x * d.x + d.z * d.z, d.x * d.x + d.y * d.y) * mass
        };
        let inertia = empty.inertia + about(p.mass.mass, Vec3::ZERO) + about(fuel, r);
        assert!((m.mass - 540.0).abs() < 1e-12 && (m.cg - cg).length() < 1e-12, "{m:?}");
        assert!((m.inertia - inertia).length() < 1e-9, "{:?} against {inertia:?}", m.inertia);
        assert!(m.cg.x > 0.08 && m.cg.z > 0.01 && m.cg.y > 0.01, "{:?}", m.cg);
        car.state.drivetrain.set_fuel_supply(false);
        let mut out = CarOutput::default();
        for _ in 0..4000 {
            out = car.step(&Controls::default(), 1e-3);
        }
        let f = fz(&out);
        let total: f64 = f.iter().sum();
        let wb = p.geometry.wheelbase;
        let rear_axle = wb * p.mass.weight_front;
        let front_share = (rear_axle + m.cg.x) / wb;
        assert!((total / (m.mass * GRAVITY) - 1.0).abs() < 1e-3, "total load {total}");
        assert!(((f[FL] + f[FR]) / total - front_share).abs() < 1e-3, "front {} against {front_share}", (f[FL] + f[FR]) / total);
        let left = (f[FL] + f[RL]) / total;
        let track = 0.5 * (p.geometry.track_front + p.geometry.track_rear);
        assert!((left - (0.5 + m.cg.y / track)).abs() < 2e-3, "left {left}");
        assert!(car.state.velocity.length() < 1e-4 && car.state.angular_velocity.length() < 1e-4, "creeping at {:?}", car.state.velocity);
        assert_eq!(out.fuel, fuel, "the engine is off");
    }

    #[test]
    fn burns_its_bsfc_at_full_throttle_a_little_at_idle_and_none_on_the_overrun() {
        let mut car = new_car();
        car.set_fuel(Some(15.0)).unwrap();
        let bsfc = car.definition().params.fuel.unwrap().bsfc_g_per_kwh;
        let mut idle = CarOutput::default();
        for _ in 0..1000 {
            idle = car.step(&Controls::default(), 1e-3);
        }
        let kg_per_hour = idle.fuel_flow * 3600.0;
        assert!((0.1..1.5).contains(&kg_per_hour), "idle {kg_per_hour:.2} kg/h");
        let mut at_peak = None;
        let mut rpm = car.drivetrain().rpm();
        for _ in 0..10_000 {
            let out = car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
            let d = out.drivetrain;
            if (5950.0..6050.0).contains(&rpm) && !d.limiter && d.clutch_slip_rpm.abs() < 1.0 {
                let brake_power = d.engine_torque * rpm * std::f64::consts::TAU / 60.0;
                at_peak = Some(out.fuel_flow / brake_power * 3.6e9);
                break;
            }
            rpm = d.rpm;
        }
        let at_peak = at_peak.expect("never at peak power");
        assert!((at_peak / bsfc - 1.0).abs() < 0.01, "{at_peak:.1} g/kWh against {bsfc}");
        let mut coasting = car.clone();
        coasting.set_speed(30.0);
        for _ in 0..200 {
            let out = coasting.step(&Controls::default(), 1e-3);
            assert_eq!(out.fuel_flow, 0.0, "{} rpm", out.drivetrain.rpm);
        }
        let mut twin = car.clone();
        let c = Controls { throttle: 0.6, steering_wheel_angle: 0.2, ..Default::default() };
        for _ in 0..500 {
            assert_eq!(car.step(&c, 1e-3), twin.step(&c, 1e-3));
        }
        assert_eq!(car.state_digest(), twin.state_digest());
        twin.set_fuel(twin.fuel().map(|f| f - 1e-9)).unwrap();
        assert_ne!(car.state_digest(), twin.state_digest());
    }

    #[test]
    fn a_full_tank_slows_acceleration_by_most_of_its_mass_share() {
        let run = |fuel: f64| {
            let mut car = new_car();
            car.set_fuel(Some(fuel)).unwrap();
            car.set_speed(100.0 / 3.6);
            let mut t = 0.0;
            while car.body_velocity().x < 140.0 / 3.6 {
                car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
                t += 1e-3;
                assert!(t < 20.0, "never got there");
            }
            (t, car.mass_properties().mass)
        };
        let (empty, m) = run(1.0);
        let (full, m_full) = run(18.6);
        let ratio = (full / empty - 1.0) / (m_full / m - 1.0);
        println!("100-140 km/h: {empty:.3} s at {m:.1} kg, {full:.3} s at {m_full:.1} kg: {ratio:.2} of the mass share");
        assert!((0.6..1.0).contains(&ratio), "{ratio:.2}");
    }

    #[test]
    fn runs_dry_and_restarts_when_refuelled() {
        let mut car = new_car();
        car.set_fuel(Some(0.01)).unwrap();
        let mut dry_at = None;
        for i in 0..8000 {
            let out = car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
            if out.fuel == 0.0 && dry_at.is_none() {
                dry_at = Some(i);
            }
        }
        let dry_at = dry_at.expect("never ran dry");
        assert!((500..6000).contains(&dry_at), "dry after {dry_at} ms");
        assert!(car.drivetrain().stalled());
        car.set_starter(true);
        for _ in 0..3000 {
            let out = car.step(&Controls { brake: 1.0, ..Default::default() }, 1e-3);
            assert!(out.drivetrain.stalled && out.fuel_flow == 0.0);
        }
        car.set_starter(false);
        car.set_fuel(Some(2.0)).unwrap();
        for _ in 0..2000 {
            car.step(&Controls { brake: 1.0, ..Default::default() }, 1e-3);
        }
        assert!(!car.drivetrain().stalled(), "{} rpm", car.drivetrain().rpm());
    }

    #[test]
    fn the_fuel_sinks_as_the_tank_empties_and_the_springs_can_carry_it() {
        let p = new_car().definition().params.clone();
        let f = p.fuel.unwrap();
        let t = f.tank.unwrap();
        let full = p.fuel_position_at(f.capacity()).unwrap();
        assert!((full - p.fuel_position().unwrap()).length() < 1e-12);
        let low = p.fuel_position_at(0.1 * f.capacity()).unwrap();
        let drop = full.z - low.z;
        assert!((drop - 0.45 * t.level(f.capacity_l)).abs() < 1e-12, "{drop}");
        let settle = |setup_l: f64| {
            let mut car = car_with(|p| p.fuel.as_mut().unwrap().setup_l = setup_l);
            car.set_fuel(Some(20.0 * f.density_kg_per_l)).unwrap();
            let mut out = CarOutput::default();
            for _ in 0..4000 {
                out = car.step(&Controls { brake: 1.0, ..Default::default() }, 1e-3);
            }
            out.corners.map(|c| c.travel)
        };
        let empty = settle(0.0);
        let set_up = settle(20.0);
        assert!(set_up.iter().all(|t| t.abs() < 2e-4), "set up for 20 l: {set_up:?}");
        assert!(empty[RL] > 3e-4 && empty[RL] > empty[FL], "set up empty, the rear sinks most: {empty:?}");
    }

    #[test]
    fn slosh_rings_at_the_tanks_frequency_and_the_chassis_recoils() {
        let mut car = new_car();
        let f = car.definition().params.fuel.unwrap();
        let t = f.tank.unwrap();
        let litres = 12.0;
        car.set_fuel(Some(litres * f.density_kg_per_l)).unwrap();
        for _ in 0..3000 {
            car.step(&Controls { brake: 1.0, ..Default::default() }, 1e-3);
        }
        let mut airborne = car.clone();
        car.state.tank.as_mut().unwrap().slope = [0.0, 0.15];
        let mut ys = Vec::new();
        for _ in 0..6000 {
            let out = car.step(&Controls { brake: 1.0, ..Default::default() }, 1e-3);
            ys.push(out.fuel_tank.slosh[1]);
        }
        let crossings: Vec<usize> = (1..ys.len()).filter(|&i| ys[i - 1] > 0.0 && ys[i] <= 0.0).collect();
        let period = (crossings[2] - crossings[1]) as f64 * 1e-3;
        let h = t.level(litres);
        let w = crate::fuel::TankParams::slosh_omega(t.width, h, GRAVITY);
        let zeta = t.slosh_damping;
        let expected = 2.0 * std::f64::consts::PI / (w * (1.0 - zeta * zeta).sqrt());
        assert!((period / expected - 1.0).abs() < 0.05, "period {period} s against {expected} s");
        let peak = |a: usize, b: usize| ys[a..b].iter().fold(0.0_f64, |m, y| m.max(*y));
        let ratio = peak(crossings[1], crossings[2]) / peak(crossings[0], crossings[1]);
        let expected_ratio = (-2.0 * std::f64::consts::PI * zeta / (1.0 - zeta * zeta).sqrt()).pexp();
        assert!((ratio / expected_ratio - 1.0).abs() < 0.15, "decay {ratio} against {expected_ratio}");
        assert!(ys.last().unwrap().abs() < 1e-4, "settled: {}", ys.last().unwrap());
        airborne.state.position.z += 2.0;
        airborne.state.tank.as_mut().unwrap().slope = [0.0, 0.15];
        airborne.step(&Controls::default(), 1e-3);
        let cg = |c: &Car| c.state.position + c.state.orientation.rotate(c.state.mass.cg);
        let (cg0, ref0) = (cg(&airborne), airborne.state.position);
        let (mut max_ref, mut max_cg) = (0.0_f64, 0.0_f64);
        for _ in 0..300 {
            airborne.step(&Controls::default(), 1e-3);
            max_ref = max_ref.max((airborne.state.position - ref0).y.abs());
            max_cg = max_cg.max((cg(&airborne) - cg0).y.abs());
        }
        assert!(max_ref > 1e-4 && max_cg < 0.01 * max_ref, "reference moved {max_ref}, CG {max_cg}");
    }

    #[test]
    fn a_long_corner_on_a_low_tank_starves_the_engine() {
        let def = new_car().definition().clone();
        let f = def.params.fuel.unwrap();
        let t = f.tank.unwrap();
        let lateral: Vec<f64> = [0.5, 2.0, 5.0, 10.0].iter().map(|l| t.starvation_g(*l, true).unwrap_or(f64::INFINITY)).collect();
        assert!(lateral.windows(2).all(|w| w[0] < w[1]), "{lateral:?}");
        assert!(lateral[0] < 0.3 && lateral[3] > 1.0, "{lateral:?}");
        assert_eq!(t.starvation_g(f.capacity_l, true), None, "a brim-full tank cannot slosh");
        let run = |litres: f64| {
            let mut car = Car::new(def.clone());
            car.set_fuel(Some(litres * f.density_kg_per_l)).unwrap();
            car.set_speed(16.0);
            let mut starved_at = None;
            for i in 0..30_000 {
                let err = 16.0 - car.body_velocity().x;
                let controls = Controls { steering_wheel_angle: 1.4, throttle: (0.5 * err).clamp(0.0, 1.0), ..Default::default() };
                let out = car.step(&controls, 1e-3);
                if out.fuel_tank.starved && starved_at.is_none() {
                    starved_at = Some((i, out.acceleration.y / GRAVITY));
                }
            }
            starved_at
        };
        let (at, g) = run(0.4).expect("starved on 0.4 l");
        assert!(at > 500 && g > 0.6, "starved after {at} ms at {g} g");
        assert_eq!(run(15.0), None, "15 l aboard");
    }

    #[test]
    fn a_starved_engine_fires_again_when_fed() {
        let mut car = new_car();
        let f = car.definition().params.fuel.unwrap();
        car.set_fuel(Some(1.0 * f.density_kg_per_l)).unwrap();
        let mut starved = false;
        for _ in 0..30_000 {
            car.state.tank.as_mut().unwrap().slope = [0.0, -2.0];
            let out = car.step(&Controls { throttle: 0.3, brake: 1.0, clutch: Some(1.0), ..Default::default() }, 1e-3);
            if out.fuel_tank.starved {
                starved = true;
                break;
            }
        }
        assert!(starved, "never starved");
        let out = car.step(&Controls { brake: 1.0, clutch: Some(1.0), ..Default::default() }, 1e-3);
        assert!(out.drivetrain.stalled && out.fuel_flow == 0.0, "{:?}", out.drivetrain);
        let mut out = out;
        for _ in 0..3000 {
            out = car.step(&Controls { brake: 1.0, clutch: Some(1.0), ..Default::default() }, 1e-3);
        }
        assert!(!out.fuel_tank.starved && !out.drivetrain.stalled, "{:?}", out.fuel_tank);
    }

    #[test]
    fn refuelling_pours_at_the_rigs_rate() {
        let mut car = new_car();
        let f = car.definition().params.fuel.unwrap();
        assert!(car.refuel(5.0, 1.0).is_err(), "no fuel modelled");
        car.set_fuel(Some(0.0)).unwrap();
        let target = 10.0 * f.density_kg_per_l;
        let mut seconds = 0.01;
        while !car.refuel(target, 0.01).unwrap() {
            seconds += 0.01;
        }
        assert!((seconds - 10.0 / f.refuel_l_per_s).abs() < 0.02, "{seconds} s");
        assert_eq!(car.fuel(), Some(target));
        assert!(car.refuel(1e3, 1e3).unwrap() && car.fuel() == Some(f.capacity()), "to the brim at most");
    }

    #[test]
    fn kingpin_axis_follows_the_travel() {
        let mut car = new_car();
        car.step(&Controls::default(), 1e-3);
        let rest = car.kingpin(FL).unwrap().axis();
        car.set_speed(30.0);
        let mut travel = 0.0;
        for _ in 0..600 {
            travel = car.step(&Controls { brake: 0.8, clutch: Some(1.0), ..Default::default() }, 1e-3).corners[FL].travel;
        }
        let dived = car.kingpin(FL).unwrap().axis();
        assert!(travel > 0.006, "travel {travel}");
        let caster = |e: Vec3| (-e.x).patan2(e.z);
        let kpi = |e: Vec3| (-e.y).patan2(e.z);
        let pose = car.corner_kinematics(FL).pose(travel);
        assert!((caster(dived) - caster(rest) + pose.pitch).abs() < 1e-3, "caster {} -> {}", caster(rest), caster(dived));
        assert!((kpi(dived) - kpi(rest) + pose.camber).abs() < 1e-3, "kpi {} -> {}", kpi(rest), kpi(dived));
        assert!(caster(dived) > caster(rest) && kpi(dived) > kpi(rest));
    }

    fn stop(mut car: Car, kmh: f64, pedal: f64, dt: f64) -> (f64, f64, Car) {
        car.set_speed(kmh / 3.6);
        let (mut distance, mut heat) = (0.0, 0.0);
        while car.body_velocity().x > 0.2 {
            let out = car.step(&Controls { brake: pedal, clutch: Some(1.0), ..Default::default() }, dt);
            distance += car.body_velocity().x * dt;
            heat += out.corners.iter().map(|c| c.brake.power).sum::<f64>() * dt;
        }
        (distance, heat, car)
    }

    #[test]
    fn warm_brakes_stop_as_the_compact_form_and_compact_has_no_temperatures() {
        let warm = new_car();
        let b = &warm.definition().params.brakes;
        let (torque, bias) = (b.max_torque(), b.front_bias());
        assert!((torque - 2280.0).abs() < 1.0 && (bias - 0.549).abs() < 1e-3, "{torque} {bias}");
        let compact = car_with(|p| p.brakes = crate::BrakeParams::constant(torque, bias));
        assert_eq!(compact.brake_temperatures(), None);
        let (d_warm, _, _) = stop(warm, 100.0, 0.6, 1e-3);
        let (d_compact, heat, mut after) = stop(compact, 100.0, 0.6, 1e-3);
        assert!((d_warm - d_compact).abs() < 0.01, "{d_warm} vs {d_compact} m");
        assert!(heat > 0.0);
        after.set_brake_temperatures(1000.0);
        let out = after.step(&Controls { brake: 1.0, ..Default::default() }, 1e-3);
        assert_eq!(after.brake_temperatures(), None);
        let fl = &out.corners[FL].brake;
        assert!((fl.capacity - 0.5 * torque * bias).abs() < 1e-9 && fl.friction == 1.0 && fl.temperatures.is_none(), "{fl:?}");
    }

    #[test]
    fn a_stop_heats_the_discs_by_the_energy_and_cold_pads_bite_less() {
        let mut cold = new_car();
        cold.set_brake_temperatures(293.15);
        let (d_cold, heat, after) = stop(cold, 100.0, 0.5, 1e-3);
        let kinetic = 0.5 * 500.0 * (100.0_f64 / 3.6).powi(2);
        assert!(heat < kinetic && heat > 0.88 * kinetic, "{heat} J of {kinetic}");
        let t = after.brake_temperatures().unwrap();
        let front = &after.definition().params.brakes.front.as_ref().unwrap();
        let disc_share = 1.0 - front.pad.heat_share;
        let ideal = 0.6 * heat / 2.0 * disc_share / front.disc.heat_capacity;
        let rise = t[FL].disc - 293.15;
        assert!(rise > 0.85 * ideal && rise < 1.05 * ideal, "{rise} K vs {ideal}");
        assert!(t[FL].disc > t[FL].pad && t[FL].pad > 293.15 && t[RL].disc > 293.15, "{t:?}");
        assert!((t[FL].disc - t[FR].disc).abs() < 0.5, "{t:?}");
        let (d_warm, _, _) = stop(new_car(), 100.0, 0.5, 1e-3);
        assert!(d_cold > 1.08 * d_warm, "cold {d_cold} m, warm {d_warm} m");
        let mut slow = new_car();
        slow.set_brake_temperatures(293.15);
        let (d_slow, _, after_slow) = stop(slow, 100.0, 0.5, 1.0 / 360.0);
        let ts = after_slow.brake_temperatures().unwrap();
        assert!((ts[FL].disc - t[FL].disc).abs() < 0.01 * rise, "{ts:?} vs {t:?}");
        assert!((d_slow - d_cold).abs() < 0.01 * d_cold, "{d_slow} vs {d_cold}");
    }

    #[test]
    fn clutch_temperature_is_in_the_digest_where_modelled() {
        let mut car = new_car();
        let d0 = car.state_digest();
        car.set_clutch_temperature(car.clutch_temperature() + 50.0);
        assert_ne!(car.state_digest(), d0);
        let mut bare = Car::new(as_digested(new_car().definition().clone()));
        let d1 = bare.state_digest();
        bare.set_clutch_temperature(bare.clutch_temperature() + 50.0);
        assert_eq!(bare.state_digest(), d1, "no clutch heat model: the digest text as before");
    }

    #[test]
    fn a_tire_wet_loss_scale_is_in_the_digest_where_not_the_reference() {
        let mut def = new_car().definition().clone();
        let d0 = Car::new(def.clone()).state_digest();
        let mut slick = (*def.front_tire).clone();
        slick.wet.loss_scale = 2.75;
        def.front_tire = slick.into();
        assert_ne!(Car::new(def).state_digest(), d0);
    }

    #[test]
    fn clutch_lining_is_state_kept_when_placed_and_in_the_digest_where_modelled() {
        let mut car = new_car();
        assert_eq!(car.clutch_lining(), Some(1.5e-3));
        let d0 = car.state_digest();
        car.set_clutch_lining(Some(0.7e-3));
        assert_ne!(car.state_digest(), d0);
        car.place(10.0, 0.0, 0.0);
        assert_eq!(car.clutch_lining(), Some(0.7e-3));
        let mut bare = Car::new(as_digested(new_car().definition().clone()));
        assert_eq!(bare.clutch_lining(), None);
        let d1 = bare.state_digest();
        bare.set_clutch_lining(Some(0.7e-3));
        assert_eq!(bare.state_digest(), d1, "no clutch wear model: the digest text as before");
    }

    #[test]
    fn brake_temperatures_are_state() {
        let mut car = new_car();
        let warm = car.brake_temperatures().unwrap();
        let front = car.definition().params.brakes.front.clone().unwrap();
        assert_eq!(warm[FL], front.warm());
        let d0 = car.state_digest();
        car.set_brake_temperatures(300.0);
        assert_ne!(car.state_digest(), d0);
        assert_eq!(car.brake_temperatures().unwrap(), [crate::BrakeTemperatures::uniform(300.0); 4]);
        car.place(5.0, 0.0, 1.0);
        assert_eq!(car.brake_temperatures().unwrap()[RR].disc, 300.0);
        car.set_brake_states(Some(warm));
        assert_eq!(car.brake_temperatures(), Some(warm));
        car.set_brake_temperatures(300.0);
        car.warm_brakes();
        assert_eq!(car.brake_temperatures(), Some(warm));
        assert_eq!(car.state_digest(), {
            let mut c = new_car();
            c.place(5.0, 0.0, 1.0);
            c.state_digest()
        });
        let new = car.pad_thickness().unwrap();
        assert_eq!(new, [12e-3; 4]);
        car.set_pad_thickness(Some([5e-3; 4]));
        let worn = car.state_digest();
        assert_ne!(worn, d0);
        car.set_brake_temperatures(300.0);
        assert_eq!(car.pad_thickness(), Some([5e-3; 4]));
        car.set_pad_thickness(None);
        assert_eq!(car.pad_thickness(), Some([5e-3; 4]));
    }

    #[test]
    fn a_travel_pedal_loses_the_vapour_a_force_pedal_pushes_through() {
        use crate::PedalSensor;
        let mut car = new_car();
        let d0 = car.state_digest();
        car.set_brake_pedal(PedalSensor::Travel { reserve: 0.25 });
        assert_ne!(car.state_digest(), d0);
        assert_eq!(car.brake_pedal(), PedalSensor::Travel { reserve: 0.25 });
        let capacity = |sensor: PedalSensor, vapour: f64| {
            let mut c = new_car();
            c.set_brake_pedal(sensor);
            let mut s = c.brake_temperatures().unwrap();
            for t in &mut s {
                t.vapour = vapour;
            }
            c.set_brake_states(Some(s));
            let out = c.step(&Controls { brake: 0.6, clutch: Some(1.0), ..Default::default() }, 1e-3);
            (out.corners[FL].brake.capacity, out.corners[FL].brake.pedal_travel)
        };
        let travel = PedalSensor::Travel { reserve: 0.25 };
        let (force, _) = capacity(PedalSensor::Force, 0.0);
        let (sound, _) = capacity(travel, 0.0);
        assert!((sound / force - 1.25).abs() < 1e-3, "{sound} vs {force}");
        let (force_v, long) = capacity(PedalSensor::Force, 0.5e-6);
        let (travel_v, short) = capacity(travel, 0.5e-6);
        assert!((force_v - force).abs() < 1e-9 && long > short, "{force_v} {long} {short}");
        assert!(travel_v < 0.8 * sound, "{travel_v} vs {sound}");
    }
}

#[cfg(test)]
mod placed_on_a_track {
    use super::*;
    use std::ops::Range;
    use std::path::Path;

    const STEP: f64 = 1e-3;
    const SPACING: f64 = 20.0;
    const SETTLED: Range<usize> = 400..600;
    const FIRST_STEPS: Range<usize> = 0..1;
    const FIRST_50_MS: Range<usize> = 5..50;
    const FIRST_STEP_BAND: f64 = 0.03;
    const FIRST_50_MS_BAND: f64 = 0.2;
    const ROAD_PLANE_BAND: f64 = 20.0;

    struct Worst {
        share: f64,
        s: f64,
        corner: usize,
        off: Vec<String>,
    }

    impl Worst {
        fn new() -> Self {
            Self { share: 0.0, s: 0.0, corner: 0, off: Vec::new() }
        }

        fn check(&mut self, s: f64, fz: &[[f64; 4]], window: Range<usize>, band: f64) {
            let n = SETTLED.len() as f64;
            for i in 0..4 {
                let settled = fz[SETTLED].iter().map(|f| f[i]).sum::<f64>() / n;
                let share = fz[window.clone()].iter().map(|f| (f[i] / settled - 1.0).abs()).fold(0.0, f64::max);
                if share > self.share {
                    (self.share, self.s, self.corner) = (share, s, i);
                }
                if share > band {
                    self.off.push(format!("s {s:.0} corner {i}: {:.1} % off its settled {settled:.0} N", share * 1e2));
                }
            }
        }

        fn report(&self, what: &str, wheels: usize, band: f64) {
            println!("{what}: worst {:.1} % off its settled load, at s {:.0} corner {}", self.share * 1e2, self.s, self.corner);
            assert!(self.off.is_empty(), "{what}: {} of {wheels} wheels more than {:.0} % off:\n{}", self.off.len(), band * 1e2, self.off.join("\n"));
        }
    }

    #[test]
    fn wheels_start_at_their_settled_loads_all_round_zandvoort() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = apex_track::Track::load(&data, "tracks/zandvoort.toml").expect("Zandvoort");
        let mut car = Car::new(CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car data"));
        let stations: Vec<_> = (0..(track.length() / SPACING) as usize).map(|k| track.stations()[track.station_index(k as f64 * SPACING)]).collect();
        car.set_surface(Ground::Track(track.into()));
        let track = car.ground().track().cloned().expect("Zandvoort");
        let starts = stations.len();
        let (mut first_step, mut first_50_ms) = (Worst::new(), Worst::new());
        let mut off_the_plane: Vec<(f64, usize, f64)> = Vec::new();
        let controls = Controls { brake: 0.3, ..Default::default() };
        for (k, st) in stations.iter().enumerate() {
            let s = k as f64 * SPACING;
            car.place(st.centre.x, st.centre.y, st.tangent.y.patan2(st.tangent.x));
            let first = car.step(&controls, STEP);
            let on_asphalt = first.corners.iter().all(|c| track.material_at(c.contact) == apex_track::Material::Asphalt);
            for (i, off) in on_a_crowned_banked_road::loads_off_the_road_plane(&car, &track, &first).into_iter().enumerate() {
                if let (true, Some(off)) = (on_asphalt, off) {
                    off_the_plane.push((s, i, off));
                }
            }
            let fz: Vec<[f64; 4]> = std::iter::once(first.corners.map(|c| c.fz)).chain((1..SETTLED.end).map(|_| car.step(&controls, STEP).corners.map(|c| c.fz))).collect();
            first_step.check(s, &fz, FIRST_STEPS, FIRST_STEP_BAND);
            first_50_ms.check(s, &fz, FIRST_50_MS, FIRST_50_MS_BAND);
        }
        first_step.report("first step", 4 * starts, FIRST_STEP_BAND);
        first_50_ms.report("first 50 ms", 4 * starts, FIRST_50_MS_BAND);
        let rms = (off_the_plane.iter().map(|o| o.2 * o.2).sum::<f64>() / off_the_plane.len() as f64).sqrt();
        let worst = off_the_plane.iter().copied().fold((0.0, 0, 0.0f64), |w, o| if o.2.abs() > w.2.abs() { o } else { w });
        println!(
            "first step on asphalt, {} wheels: {rms:.1} N rms off the road's plane under the tire, worst {:+.1} N at s {:.0} corner {}",
            off_the_plane.len(),
            worst.2,
            worst.0,
            worst.1
        );
        assert!(worst.2.abs() < ROAD_PLANE_BAND, "a wheel {:+.1} N off the road's plane under it at s {:.0} corner {}", worst.2, worst.0, worst.1);
    }
}

#[cfg(test)]
mod on_a_crowned_banked_road {
    use super::*;
    use apex_core::surface::Surface;
    use std::path::Path;

    const SLOPE_SPAN: f64 = 0.005;
    const LOAD_BAND: f64 = 3.0;

    fn road(bank_deg: f64) -> apex_track::Track {
        let points = [[0.0, 0.0], [100.0, 0.0], [200.0, 0.0], [260.0, 60.0], [200.0, 120.0], [100.0, 120.0], [0.0, 120.0], [-60.0, 60.0]]
            .map(|[x, y]| format!("[{x}, {y}, 0, {bank_deg}]"))
            .join(", ");
        let crown = ["[0, 0.03, 0.06, 0.03, 0]"; 8].join(", ");
        let toml = format!("name = \"crowned and banked\"\nwidth = 6.0\nroughness = 0.0\npoints = [{points}]\nprofile = [{crown}]\n");
        apex_track::Track::from_toml_str(&toml).expect("synthetic road")
    }

    fn distance_to_the_road(track: &apex_track::Track, p: Vec3) -> f64 {
        let at = |dx: f64, dy: f64| track.height(Vec3::new(p.x + dx, p.y + dy, p.z + CONTACT_QUERY_ABOVE));
        let gx = (at(SLOPE_SPAN, 0.0) - at(-SLOPE_SPAN, 0.0)) / (2.0 * SLOPE_SPAN);
        let gy = (at(0.0, SLOPE_SPAN) - at(0.0, -SLOPE_SPAN)) / (2.0 * SLOPE_SPAN);
        (p.z - at(0.0, 0.0)) / (1.0 + gx * gx + gy * gy).sqrt()
    }

    pub(super) fn loads_off_the_road_plane(car: &Car, track: &apex_track::Track, out: &CarOutput) -> [Option<f64>; 4] {
        std::array::from_fn(|i| {
            let (c, corner) = (&car.model.corners[i], &out.corners[i]);
            (corner.fz > 0.0).then(|| {
                let n = car.state.orientation.rotate(corner.normal);
                let tire = corner.contact + n * ((c.static_load - corner.fz) / c.tire_rate);
                corner.fz - (c.static_load - c.tire_rate * distance_to_the_road(track, tire))
            })
        })
    }

    #[test]
    fn loads_are_the_tires_distance_to_the_road_whatever_the_bank_and_roll() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let mut car = Car::new(CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car data"));
        let mut worst = 0.0f64;
        for bank_deg in [0.0, 3.0, 6.0] {
            car.set_surface(Ground::Track(road(bank_deg).into()));
            let track = car.ground().track().cloned().expect("a track");
            let st = track.stations()[track.station_index(100.0)];
            for roll_deg in [-0.2, 0.0, 0.2] {
                car.place(st.centre.x, st.centre.y, st.tangent.y.patan2(st.tangent.x));
                car.state.orientation = car.state.orientation * Quat::from_axis_angle(Vec3::X, f64::to_radians(roll_deg));
                let out = car.step(&Controls { brake: 0.3, ..Default::default() }, 1e-3);
                for (i, off) in loads_off_the_road_plane(&car, &track, &out).into_iter().enumerate() {
                    let off = off.unwrap_or_else(|| panic!("bank {bank_deg} deg, roll {roll_deg} deg: corner {i} off the ground"));
                    worst = worst.max(off.abs());
                    assert!(off.abs() < LOAD_BAND, "bank {bank_deg} deg, roll {roll_deg} deg, corner {i}: {:.0} N, {off:+.1} N off the road's plane", out.corners[i].fz);
                }
            }
        }
        println!("worst corner {worst:.2} N from its distance to the road");
    }
}
