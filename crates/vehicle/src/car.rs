//! The car: a 6-DOF rigid body on four corners.
//!
//! # Model (first version)
//!
//! - **Body:** rigid, 6 DOF, principal inertia about the CG. Linear motion in
//!   world frame, rotation in body frame with the gyroscopic term, orientation
//!   advanced by the exponential map. Semi-implicit Euler.
//! - **Corners:** an anchor on the body above each contact patch. Suspension
//!   wheel rate in series with the tire's vertical stiffness, bump/rebound
//!   damping, anti-roll bar, along world vertical. Free lengths are set so the
//!   car sits level at its design ride height under static load.
//! - **Wheels:** [`Wheel`] per corner (spin dynamics + transient tire).
//!   Contact forces act at the ground point under each anchor.
//! - **Steering:** ratio, lock, partial Ackermann. Column torque = sum of front
//!   kingpin moments (tire Mz plus Fy x mechanical trail) / ratio.
//! - **Power:** engine, clutch, sequential gearbox and open differential (see
//!   [`crate::drivetrain`]). Brakes with fixed front bias. Aero drag and
//!   downforce at the CG.
//! - **Ground:** flat plane z = 0.
//!
//! # Deliberate simplifications, each with a roadmap item
//!
//! - No unsprung mass (no wheel hop): the wheel is massless vertically.
//! - No suspension kinematics: roll centres at ground level, no camber gain,
//!   no anti-dive/anti-squat, camber fixed at its static value.
//!
//! Frames follow docs/CONVENTIONS.md: ISO, x forward, y left, z up.

use crate::GRAVITY;
use crate::drivetrain::{Drivetrain, DrivetrainOutput};
use crate::params::CarDefinition;
use crate::wheel::{Wheel, WheelInput, WheelOutput};
use apex_core::math::{Quat, Vec3};

const AIR_DENSITY: f64 = 1.225; // kg/m^3, sea level

pub const FL: usize = 0;
pub const FR: usize = 1;
pub const RL: usize = 2;
pub const RR: usize = 3;

/// Driver inputs.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Controls {
    /// Steering-wheel angle [rad], positive = turning left (ISO).
    pub steering_wheel_angle: f64,
    /// 0..=1
    pub throttle: f64,
    /// 0..=1
    pub brake: f64,
    /// Clutch pedal 0..=1 (1 = disengaged), or None for the automatic clutch.
    pub clutch: Option<f64>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CornerOutput {
    pub wheel: WheelOutput,
    /// Vertical load [N].
    pub fz: f64,
    /// Road-wheel steer angle [rad].
    pub steer_angle: f64,
    /// Suspension + tire compression relative to the static position [m].
    pub compression: f64,
    /// Moment about the steering axis [N m], front corners only.
    pub kingpin_moment: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CarOutput {
    pub corners: [CornerOutput; 4],
    /// Torque the front tires put into the steering wheel [N m], positive =
    /// turning it left. This is what force feedback renders.
    pub steering_torque: f64,
    /// Acceleration felt by the driver (specific force), body frame [m/s^2].
    pub acceleration: Vec3,
    pub drivetrain: DrivetrainOutput,
}

#[derive(Debug, Clone, Copy)]
struct Corner {
    /// Anchor in body coordinates (directly above the contact patch, at
    /// ground level when the car sits at design ride height).
    anchor: Vec3,
    /// Free length: compression at the anchor height that gives zero force.
    free_length: f64,
    /// Wheel rate in series with tire vertical stiffness [N/m].
    stiffness: f64,
    bump: f64,
    rebound: f64,
    anti_roll: f64,
    /// ISO inclination angle [rad].
    camber: f64,
}

#[derive(Debug, Clone)]
pub struct Car {
    def: CarDefinition,
    corners: [Corner; 4],
    wheels: [Wheel; 4],
    drivetrain: Drivetrain,
    /// Principal moments of inertia (roll, pitch, yaw) [kg m^2].
    inertia: Vec3,
    /// CG position, world [m].
    pub position: Vec3,
    /// Body-to-world rotation.
    pub orientation: Quat,
    /// CG velocity, world [m/s].
    pub velocity: Vec3,
    /// Angular velocity, body frame [rad/s].
    pub angular_velocity: Vec3,
    /// Road-wheel steer angles at the previous step, for steering rate.
    /// None right after creation, so a wheel that is already turned does
    /// not read as an instant steering jump (it used to kick the wheel).
    prev_steer: Option<[f64; 4]>,
}

impl Car {
    /// A car at rest on flat ground at the origin, facing +x.
    pub fn new(def: CarDefinition) -> Self {
        let p = &def.params;
        let m = &p.mass;
        let weight = m.mass * GRAVITY;
        let a = p.geometry.wheelbase * (1.0 - m.weight_front); // CG to front axle
        let b = p.geometry.wheelbase * m.weight_front; // CG to rear axle

        let corner = |front: bool, left: bool| {
            let axle = if front { &p.front } else { &p.rear };
            let tire = if front { &def.front_tire } else { &def.rear_tire };
            let track = if front { p.geometry.track_front } else { p.geometry.track_rear };
            let x = if front { a } else { -b };
            let y = if left { 0.5 * track } else { -0.5 * track };
            let static_load = weight * if front { m.weight_front } else { 1.0 - m.weight_front } / 2.0;
            let kt = tire.structure.vertical_stiffness;
            let stiffness = 1.0 / (1.0 / axle.wheel_rate + 1.0 / kt);
            let camber = axle.static_camber_deg.to_radians() * if left { 1.0 } else { -1.0 };
            Corner {
                anchor: Vec3::new(x, y, -m.cg_height),
                free_length: static_load / stiffness,
                stiffness,
                bump: axle.bump_damping,
                rebound: axle.rebound_damping,
                anti_roll: axle.anti_roll_rate,
                camber,
            }
        };
        let corners = [corner(true, true), corner(true, false), corner(false, true), corner(false, false)];
        let fw = || Wheel::new(def.front_tire.clone(), def.front_wheel.clone());
        let rw = || Wheel::new(def.rear_tire.clone(), def.rear_wheel.clone());
        let wheels = [fw(), fw(), rw(), rw()];
        let inertia = Vec3::new(m.inertia[0], m.inertia[1], m.inertia[2]);
        let drivetrain = Drivetrain::new(p.drivetrain());

        Self {
            corners,
            wheels,
            drivetrain,
            inertia,
            position: Vec3::new(0.0, 0.0, m.cg_height),
            orientation: Quat::IDENTITY,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            prev_steer: None,
            def,
        }
    }

    pub fn definition(&self) -> &CarDefinition {
        &self.def
    }

    pub fn wheel(&self, corner: usize) -> &Wheel {
        &self.wheels[corner]
    }

    pub fn drivetrain(&self) -> &Drivetrain {
        &self.drivetrain
    }

    /// Sequential shift requests (ignored while a shift is in progress).
    pub fn shift_up(&mut self) {
        self.drivetrain.shift_up();
    }

    pub fn shift_down(&mut self) {
        self.drivetrain.shift_down();
    }

    /// Put the car in straight-line motion at `speed` along its heading, with
    /// free-rolling wheels.
    pub fn set_speed(&mut self, speed: f64) {
        self.velocity = self.orientation.rotate(Vec3::X) * speed;
        for (wheel, corner) in self.wheels.iter_mut().zip(&self.corners) {
            wheel.set_rolling(speed, corner.free_length * corner.stiffness);
        }
        let carrier = 0.5 * (self.wheels[RL].omega() + self.wheels[RR].omega());
        self.drivetrain.match_speed(carrier);
    }

    /// CG velocity in body coordinates [m/s].
    pub fn body_velocity(&self) -> Vec3 {
        self.orientation.conjugate().rotate(self.velocity)
    }

    /// Road-wheel steer angles for a steering-wheel angle: [FL, FR, RL, RR].
    pub fn steer_angles(&self, steering_wheel_angle: f64) -> [f64; 4] {
        let p = &self.def.params;
        let s = &p.steering;
        let lock = s.max_wheel_angle_deg.to_radians();
        let d = (steering_wheel_angle / s.ratio).clamp(-lock, lock);
        if d.abs() < 1e-9 {
            return [0.0; 4];
        }
        // Signed turn radius of the front-axle centre (positive = left), and
        // inner/outer angles for the chosen fraction of ideal Ackermann.
        let l = p.geometry.wheelbase;
        let r = l / d.tan();
        let half = 0.5 * p.geometry.track_front * s.ackermann;
        [(l / (r - half)).atan(), (l / (r + half)).atan(), 0.0, 0.0]
    }

    pub fn step(&mut self, controls: &Controls, dt: f64) -> CarOutput {
        let p = &self.def.params;
        let mass = p.mass.mass;
        let rot = self.orientation.to_mat3();
        let omega_world = rot.mul_vec(self.angular_velocity);
        let steer = self.steer_angles(controls.steering_wheel_angle);

        // Corner kinematics first: the anti-roll bars need both sides.
        let mut anchor_w = [Vec3::ZERO; 4];
        let mut vel_w = [Vec3::ZERO; 4];
        let mut comp = [0.0; 4];
        for i in 0..4 {
            let r = rot.mul_vec(self.corners[i].anchor);
            anchor_w[i] = self.position + r;
            vel_w[i] = self.velocity + omega_world.cross(r);
            comp[i] = self.corners[i].free_length - anchor_w[i].z;
        }

        let brake_total = controls.brake.clamp(0.0, 1.0) * p.brakes.max_torque;

        let mut out = CarOutput::default();
        let mut force = Vec3::new(0.0, 0.0, -mass * GRAVITY);
        let mut torque = Vec3::ZERO; // about the CG, world frame
        let mut brakes = [0.0; 4];

        for i in 0..4 {
            let c = self.corners[i];
            let front = i < 2;
            let rate = -vel_w[i].z; // compression rate
            let damping = if rate > 0.0 { c.bump } else { c.rebound };
            let fz = if comp[i] > 0.0 {
                (c.stiffness * comp[i] + damping * rate + c.anti_roll * (comp[i] - comp[i ^ 1])).max(0.0)
            } else {
                0.0 // wheel off the ground
            };

            // Wheel heading projected onto the ground plane.
            let (s, cs) = steer[i].sin_cos();
            let h = rot.mul_vec(Vec3::new(cs, s, 0.0));
            let hx = Vec3::new(h.x, h.y, 0.0).try_normalize().unwrap_or(Vec3::X);
            let hy = Vec3::Z.cross(hx);

            let brake_share = if front { p.brakes.front_bias } else { 1.0 - p.brakes.front_bias } / 2.0;
            let input = WheelInput {
                fz,
                vx: vel_w[i].dot(hx),
                vy: vel_w[i].dot(hy),
                camber: c.camber,
                drive_torque: 0.0, // rear: applied below, after the drivetrain solve
                brake_torque: brake_total * brake_share,
                yaw_rate: omega_world.z + self.prev_steer.map_or(0.0, |prev| (steer[i] - prev[i]) / dt),
            };
            brakes[i] = input.brake_torque;
            let w = self.wheels[i].update_contact(&input, dt);

            let f = hx * w.forces.fx + hy * w.forces.fy + Vec3::Z * fz;
            let contact = Vec3::new(anchor_w[i].x, anchor_w[i].y, 0.0);
            force += f;
            torque += (contact - self.position).cross(f) + Vec3::Z * w.forces.mz;

            out.corners[i] = CornerOutput {
                wheel: w,
                fz,
                steer_angle: steer[i],
                compression: comp[i] - c.free_length,
                kingpin_moment: if front { w.forces.mz - w.forces.fy * p.steering.mechanical_trail } else { 0.0 },
            };
        }
        self.prev_steer = Some(steer);

        // Spin: fronts are free; rears are coupled through the drivetrain.
        for i in [FL, FR] {
            self.wheels[i].integrate_spin(&out.corners[i].wheel, out.corners[i].fz, 0.0, brakes[i], dt);
        }
        let loads = [RL, RR].map(|i| self.wheels[i].load_torque(&out.corners[i].wheel, out.corners[i].fz));
        out.drivetrain = self.drivetrain.step(
            controls.throttle,
            controls.clutch,
            [self.wheels[RL].omega(), self.wheels[RR].omega()],
            loads,
            self.wheels[RL].inertia(),
            dt,
        );
        for i in [RL, RR] {
            self.wheels[i].integrate_spin(&out.corners[i].wheel, out.corners[i].fz, out.drivetrain.wheel_torque, brakes[i], dt);
        }
        out.steering_torque = (out.corners[FL].kingpin_moment + out.corners[FR].kingpin_moment) / p.steering.ratio;

        // Aero at the CG (no wind).
        let speed = self.velocity.length();
        force -= self.velocity * (0.5 * AIR_DENSITY * p.aero.drag_area * speed);
        force.z -= 0.5 * AIR_DENSITY * p.aero.downforce_area * speed * speed;

        // Integrate: linear in world, angular in body (Euler's equations).
        let specific_force = (force + Vec3::Z * (mass * GRAVITY)) / mass;
        out.acceleration = rot.transpose().mul_vec(specific_force);
        self.velocity += force / mass * dt;
        self.position += self.velocity * dt;

        let tau = rot.transpose().mul_vec(torque);
        let w = self.angular_velocity;
        let i = self.inertia;
        let iw = Vec3::new(i.x * w.x, i.y * w.y, i.z * w.z);
        let net = tau - w.cross(iw);
        self.angular_velocity += Vec3::new(net.x / i.x, net.y / i.y, net.z / i.z) * dt;
        self.orientation = (self.orientation * Quat::from_rotation_vector(self.angular_velocity * dt)).normalized();

        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    fn new_car() -> Car {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        Car::new(CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car data"))
    }

    fn weight(car: &Car) -> f64 {
        car.definition().params.mass.mass * GRAVITY
    }

    fn fz(out: &CarOutput) -> [f64; 4] {
        out.corners.map(|c| c.fz)
    }

    /// Hold `speed` with a simple throttle controller and a fixed steering
    /// angle; returns the last output after `seconds`.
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
        assert!(car.velocity.length() < 1e-4, "creeping at {:?}", car.velocity);
        assert!((car.position.z - 0.30).abs() < 1e-3, "ride height {}", car.position.z);
    }

    #[test]
    fn parked_car_barely_moves_when_steered_to_lock() {
        // Steering at a stationary car twists the contact patches (bore
        // torque); with no brakes the car may roll a few cm along its turning
        // circle until rolling relaxes the twist, as a real one does. It must
        // not drift away.
        let mut car = new_car();
        let start = car.position;
        for i in 0..5000 {
            let sw = 3.0 * (f64::from(i) / 500.0).min(1.0); // ~0.5 s to lock
            car.step(&Controls { steering_wheel_angle: sw, ..Default::default() }, 1e-3);
        }
        let moved = (car.position - start).length();
        assert!(moved < 0.05, "moved {moved} m");
        assert!(car.velocity.length() < 5e-3, "still moving at {:?}", car.velocity);
    }
    #[test]
    fn straight_line_stays_straight() {
        let mut car = new_car();
        car.set_speed(30.0);
        for _ in 0..3000 {
            car.step(&Controls::default(), 1e-3);
        }
        let v = car.body_velocity();
        assert!(v.y.abs() < 1e-9 && car.angular_velocity.z.abs() < 1e-9, "{v:?}");
        // Closed throttle in gear: drag, rolling resistance and engine braking.
        assert!(v.x > 24.0 && v.x < 29.0, "coasted to {}", v.x);
    }

    /// Full throttle from rest, upshifting at `shift_rpm`; returns the time to
    /// reach `target` m/s (or None) and the highest rpm seen.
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

    #[test]
    fn idles_without_creeping() {
        let mut car = new_car();
        let mut out = CarOutput::default();
        for _ in 0..3000 {
            out = car.step(&Controls::default(), 1e-3);
        }
        assert!((out.drivetrain.rpm - 1000.0).abs() < 100.0, "idle {} rpm", out.drivetrain.rpm);
        assert!(car.velocity.length() < 0.05, "creeping at {:?}", car.velocity);
    }

    #[test]
    fn zero_to_100_kmh_is_plausible_and_respects_the_limiter() {
        let mut car = new_car();
        let (t, max_rpm) = launch(&mut car, 100.0 / 3.6, 6500.0, 20.0);
        let t = t.expect("must reach 100 km/h");
        // Formula Ford 1600: roughly 5-7 s, traction-limited off the line.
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
    fn steady_cornering_transfers_load_outward() {
        let mut car = new_car();
        car.set_speed(20.0);
        let sw = 8.0 * 2.0_f64.to_radians(); // 2 deg at the road wheels, left
        let out = drive(&mut car, 20.0, sw, 8.0, 1e-3);
        let p = &car.definition().params;
        let ay = out.acceleration.y;
        assert!(ay > 2.0 && car.angular_velocity.z > 0.0, "ay {ay}, r {}", car.angular_velocity.z);

        let f = fz(&out);
        let outer_minus_inner = (f[FR] + f[RR]) - (f[FL] + f[RL]);
        let track = 0.5 * (p.geometry.track_front + p.geometry.track_rear);
        let expected = 2.0 * p.mass.mass * ay * p.mass.cg_height / track;
        assert!((outer_minus_inner / expected - 1.0).abs() < 0.05, "{outer_minus_inner} N vs {expected} N");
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
    fn ackermann_turns_the_inner_wheel_more() {        let car = new_car();
        let [l, r, _, _] = car.steer_angles(0.5);
        assert!(l > r && r > 0.0, "left {l} right {r}");
        let [l, r, _, _] = car.steer_angles(-0.5);
        assert!(r < l && l < 0.0, "left {l} right {r}");
    }

    #[test]
    fn cornering_is_step_size_independent() {
        let yaw = |dt: f64| {
            let mut car = new_car();
            car.set_speed(20.0);
            drive(&mut car, 20.0, 8.0 * 2.0_f64.to_radians(), 6.0, dt);
            car.angular_velocity.z
        };
        let (a, b) = (yaw(1.0 / 360.0), yaw(1e-3));
        assert!((a / b - 1.0).abs() < 0.02, "360 Hz {a} vs 1 kHz {b}");
    }
}
