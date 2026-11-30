use apex_core::fmath::PortableMath;
use crate::learn::{Learning, Sight};
use crate::replay::CarInputs;
use crate::trace::{self, Slot, What};
use apex_core::math::Vec3;
use apex_track::{AxleGrip, Fade, GripLimits, RacingLine, Refinement, Scrub, SpeedProfile, Track, FADE_POINTS, SCRUB_POINTS};
use apex_vehicle::{Car, CarDefinition, CarOutput, Controls, DriveLayout, GRAVITY};
use std::sync::{Arc, Mutex};

const AIR_DENSITY: f64 = 1.2;

#[derive(Debug)]
pub struct Plan {
    pub line: RacingLine,
    pub profile: SpeedProfile,
    full: Option<(f64, SpeedProfile)>,
    pub grip: GripLimits,
    pub inset: f64,
    pub widen: Vec<[f64; 2]>,
    pub kerbs: Option<f64>,
    brake_full: f64,
    pub feel: CarFeel,
    pub learn_ceiling: f64,
    pub refinement: Option<Refinement>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CarFeel {
    pub understeer: f64,
    pub growth: [f64; 2],
    pub front_peak_slip: f64,
    pub drive: Arc<[f64]>,
    pub grip: f64,
    pub scrub: [f64; SCRUB_POINTS],
    pub fade: [f64; FADE_POINTS],
}

const FEEL_SPEED: f64 = 20.0;
const FEEL_AERO_SPEED: f64 = 60.0;

impl CarFeel {
    pub fn of(def: &CarDefinition) -> Self {
        static MEASURED: Mutex<Vec<(String, CarFeel)>> = Mutex::new(Vec::new());
        let key = format!("{:?} {:?} {:?}", def.params, def.front_tire, def.rear_tire);
        if let Some((_, feel)) = MEASURED.lock().unwrap_or_else(|e| e.into_inner()).iter().find(|(k, _)| *k == key) {
            return feel.clone();
        }
        let static_front = 0.5 * def.params.mass.mass * GRAVITY * def.params.mass.weight_front;
        let ramp = apex_vehicle::validation::ramp_steer(def);
        let grip = ramp.max_ay;
        let growth = downforce_growth(def);
        let feel = Self {
            understeer: understeer_gradient(def, deg_per_g_to_rad_per_accel(ramp.understeer_gradient)),
            growth,
            front_peak_slip: peak_slip(&def.front_tire, static_front),
            drive: drive_curve(def).into(),
            grip,
            scrub: scrub_curve(def, grip),
            fade: grip_fade(def, growth, grip),
        };
        MEASURED.lock().unwrap_or_else(|e| e.into_inner()).push((key, feel.clone()));
        feel
    }

    pub fn drive_force(&self, v: f64) -> f64 {
        let d = &self.drive;
        let n = d.len();
        if n == 0 {
            return 0.0;
        }
        let x = v - 0.5;
        if x <= 0.0 {
            d[0]
        } else if x < (n - 1) as f64 {
            let i = x.floor() as usize;
            d[i] + (x - i as f64) * (d[i + 1] - d[i])
        } else {
            let last = n as f64 - 0.5;
            d[n - 1] * last / v.max(last)
        }
    }
}

fn drive_curve(def: &CarDefinition) -> Vec<f64> {
    const DT: f64 = 1e-3;
    let m = def.params.mass.mass;
    let driven = def.params.driven_wheels();
    let mut car = Car::new(def.clone());
    let mut pilot = Autopilot::new();
    let mut out = CarOutput::default();
    let mut reached = vec![0.0];
    let mut t = 0.0;
    while t < 60.0 && t - reached[reached.len() - 1] < 3.0 {
        let spin = (0..4).filter(|&i| driven[i]).map(|i| out.corners[i].wheel.slip_ratio).fold(f64::NEG_INFINITY, f64::max);
        let throttle = pilot.lift_past(spin, TRACTION_SLIP, DT);
        shift(&mut car, &out, throttle, 0.0);
        out = car.step(&Controls { throttle, ..Default::default() }, DT);
        t += DT;
        let v = car.body_velocity().x;
        while v >= reached.len() as f64 {
            reached.push(t);
        }
    }
    let mut drive: Vec<f64> = reached.windows(2).enumerate().map(|(k, w)| m * (1.0 / (w[1] - w[0]) + resistance(def, k as f64 + 0.5))).collect();
    if t < 60.0 {
        drive.push(m * resistance(def, drive.len() as f64 + 0.5));
    }
    drive
}

fn ramp_steer(def: &CarDefinition, until_g: f64, mut each: impl FnMut(f64, &CarOutput)) {
    const RATE: f64 = 8.0;
    const DT: f64 = 1e-3;
    let mut car = Car::new(def.clone());
    car.set_speed(FEEL_SPEED);
    let mut t = 0.0;
    while t < 10.0 {
        let sw = (RATE * t).to_radians();
        let err = FEEL_SPEED - car.body_velocity().x;
        let (throttle, brake) = ((0.5 * err).clamp(0.0, 1.0), (-0.5 * err).clamp(0.0, 1.0));
        let out = car.step(&Controls { steering_wheel_angle: sw, throttle, brake, clutch: None }, DT);
        t += DT;
        if out.acceleration.y >= until_g * GRAVITY {
            break;
        }
        each(sw, &out);
    }
}

fn understeer_gradient(def: &CarDefinition, validated: f64) -> f64 {
    let p = &def.params;
    let mut first: Option<(f64, f64)> = None;
    let mut last = None;
    ramp_steer(def, 0.4, |sw, out| {
        let ay = out.acceleration.y;
        if ay >= 0.1 * GRAVITY {
            let excess = p.steering.road_wheel(sw) - (p.geometry.wheelbase * ay / (FEEL_SPEED * FEEL_SPEED)).patan();
            first.get_or_insert((ay, excess));
            last = Some((ay, excess));
        }
    });
    match (first, last) {
        (Some(a), Some(b)) if b.0 > a.0 + 0.1 * GRAVITY => ((b.1 - a.1) / (b.0 - a.0)).max(0.0),
        _ if validated.is_finite() => validated.max(0.0),
        _ => 0.0,
    }
}

fn deg_per_g_to_rad_per_accel(deg_per_g: f64) -> f64 {
    deg_per_g.to_radians() / GRAVITY
}

fn scrub_curve(def: &CarDefinition, grip: f64) -> [f64; SCRUB_POINTS] {
    let mut seen = vec![(0.0, 0.0)];
    ramp_steer(def, grip, |_, out| {
        let share = out.acceleration.y / (grip * GRAVITY);
        if share > seen[seen.len() - 1].0 {
            let c = &out.corners;
            let front = 0.5 * (c[0].wheel.slip_angle.abs() + c[1].wheel.slip_angle.abs());
            let rear = 0.5 * (c[2].wheel.slip_angle.abs() + c[3].wheel.slip_angle.abs());
            seen.push((share, cornering_drag(1.0, [front, rear], def.params.mass.weight_front)));
        }
    });
    std::array::from_fn(|k| slip_at_share(&seen, k as f64 / (SCRUB_POINTS - 1) as f64))
}

fn slip_at_share(seen: &[(f64, f64)], share: f64) -> f64 {
    let n = seen.len();
    if n < 2 {
        return 0.0;
    }
    let k = seen.iter().position(|&(u, _)| u >= share).unwrap_or(n - 1).clamp(1, n - 1);
    let ((u0, a0), (u1, a1)) = (seen[k - 1], seen[k]);
    let along = if u1 > u0 { (share - u0) / (u1 - u0) } else { 1.0 };
    (a0 + along * (a1 - a0)).max(0.0)
}

fn grip_fade(def: &CarDefinition, growth: [f64; 2], grip: f64) -> [f64; FADE_POINTS] {
    let [front, rear] = axles(def, growth, def.params.mass.mass);
    let planned = |v: f64| {
        let [f, r] = [front, rear].map(|a| 1.0 + a.downforce_at(v) / GRAVITY);
        front.grip(f).min(rear.grip(r))
    };
    let base = Fade::speed(0);
    std::array::from_fn(|k| {
        let v = Fade::speed(k);
        let held = if k == 0 { grip } else { apex_vehicle::validation::ramp_steer_at(Car::new(def.clone()), v).max_ay };
        (held / grip / (planned(v) / planned(base))).min(1.0)
    })
}

fn axles(def: &CarDefinition, growth: [f64; 2], m: f64) -> [AxleGrip; 2] {
    let p = &def.params;
    let wf = p.mass.weight_front;
    let axle = |area: f64, growth: f64, share: f64, tire: &apex_tire::Tire| AxleGrip {
        downforce: 0.5 * AIR_DENSITY * area / (m * share),
        growth,
        sensitivity: load_sensitivity(tire, 0.5 * m * GRAVITY * share),
    };
    [axle(p.aero.downforce_front, growth[0], wf, &def.front_tire), axle(p.aero.downforce_rear, growth[1], 1.0 - wf, &def.rear_tire)]
}

fn hysteresis_drag(def: &CarDefinition) -> [f64; 2] {
    let wf = def.params.mass.weight_front;
    let [f, r] = [&def.front_tire.structure, &def.rear_tire.structure];
    [
        wf * f.rolling_resistance * f.hysteresis_force_share + (1.0 - wf) * r.rolling_resistance * r.hysteresis_force_share,
        wf * f.rolling_resistance_speed * f.hysteresis_force_share + (1.0 - wf) * r.rolling_resistance_speed * r.hysteresis_force_share,
    ]
}

fn downforce_growth(def: &CarDefinition) -> [f64; 2] {
    let a = &def.params.aero;
    if a.map.is_none() || a.downforce_area() <= 0.0 {
        return [0.0; 2];
    }
    const DT: f64 = 1e-3;
    let v = FEEL_AERO_SPEED;
    let mut car = Car::new(def.clone());
    car.set_speed(v);
    let (mut sum, mut count) = ([0.0; 2], 0.0);
    for k in 0..1500 {
        let err = v - car.body_velocity().x;
        let (throttle, brake) = ((0.5 * err).clamp(0.0, 1.0), (-0.5 * err).clamp(0.0, 1.0));
        let out = car.step(&Controls { throttle, brake, ..Default::default() }, DT);
        if k >= 1000 {
            sum[0] += out.aero.coefficients.front;
            sum[1] += out.aero.coefficients.rear;
            count += 1.0;
        }
    }
    let reference = [a.downforce_front, a.downforce_rear];
    std::array::from_fn(|i| if reference[i] > 0.0 { (sum[i] / count / reference[i] - 1.0) / (v * v) } else { 0.0 })
}

fn peak_slip(tire: &apex_tire::Tire, load: f64) -> f64 {
    (1..=400).map(|k| 0.001 * f64::from(k)).fold((0.0, 0.0), |best, a| {
        let fy = tire.mf.pure_lateral(load, a, 0.0);
        if fy > best.1 { (a, fy) } else { best }
    }).0
}

fn load_sensitivity(tire: &apex_tire::Tire, load: f64) -> f64 {
    let mu = |fz: f64| tire.mf.peak_lateral(fz, 0.0) / fz;
    (mu(1.1 * load) - mu(0.9 * load)) / (0.2 * mu(load))
}

const CREST: f64 = 1.15;

impl Plan {
    pub fn new(track: &Track, def: &CarDefinition, pace_g: f64, margin: f64) -> Self {
        Self::using_kerbs(track, def, pace_g, margin, None)
    }

    pub fn using_kerbs(track: &Track, def: &CarDefinition, pace_g: f64, margin: f64, kerbs: Option<f64>) -> Self {
        let p = &def.params;
        let half_car = 0.5 * p.geometry.track_front.max(p.geometry.track_rear);
        let inset = half_car + margin;
        let widen = kerbs.map_or_else(Vec::new, |onto| kerb_widening(track, margin, onto));
        let line = RacingLine::minimum_curvature_within(track, inset, &widen);
        let feel = CarFeel::of(def);
        let (line, refinement) = Self::limits(def, pace_g, &feel, p.mass.mass, |grip, power, drag| line.minimum_time_within(track, inset, &widen, grip, power, drag));
        let mut plan = Self::on_line_feeling(line, def, pace_g, inset, feel);
        plan.refinement = Some(refinement);
        plan.widen = widen;
        plan.kerbs = kerbs;
        plan
    }

    pub fn repaced(&self, def: &CarDefinition, pace_g: f64) -> Self {
        let mut plan = Self::on_line_feeling(self.line.clone(), def, pace_g, self.inset, self.feel.clone());
        plan.widen.clone_from(&self.widen);
        plan.kerbs = self.kerbs;
        plan
    }

    pub fn widened(&self, index: usize, offset: f64) -> f64 {
        self.widen.get(index).map_or(0.0, |w| w[usize::from(offset >= 0.0)])
    }

    pub fn racing(track: &Track, def: &CarDefinition) -> Self {
        Self::new(track, def, Autopilot::RACING_PACE, RACING_MARGIN)
    }

    pub fn reference(track: &Track, def: &CarDefinition) -> Self {
        Self::new(track, def, Autopilot::reference_pace(def), RACING_MARGIN)
    }

    pub fn centreline(track: &Track, def: &CarDefinition, pace_g: f64) -> Self {
        let inset = track.edge_offset_range().1;
        Self::on_line(RacingLine::centreline(track), def, pace_g, inset)
    }

    fn on_line(line: RacingLine, def: &CarDefinition, pace_g: f64, inset: f64) -> Self {
        Self::on_line_feeling(line, def, pace_g, inset, CarFeel::of(def))
    }

    fn on_line_feeling(line: RacingLine, def: &CarDefinition, pace_g: f64, inset: f64, feel: CarFeel) -> Self {
        let p = &def.params;
        let m = p.mass.mass;
        let (grip, profile) = Self::profile_at(&line, def, pace_g, &feel, m);
        let full = p.fuel.as_ref().map(|tank| {
            let kg = tank.capacity();
            (kg, Self::profile_at(&line, def, pace_g, &feel, m + kg).1)
        });
        let r = def.rear_tire.mf.unloaded_radius.min(def.front_tire.mf.unloaded_radius);
        let brake_full = p.brakes.max_torque() / (r * m);
        let learn_ceiling = (feel.grip / pace_g).sqrt().min(crate::learn::FACTOR_MAX);
        Self { line, profile, full, grip, inset, widen: Vec::new(), kerbs: None, brake_full, feel, learn_ceiling, refinement: None }
    }

    fn profile_at(line: &RacingLine, def: &CarDefinition, pace_g: f64, feel: &CarFeel, mass: f64) -> (GripLimits, SpeedProfile) {
        Self::limits(def, pace_g, feel, mass, |grip, power, drag| (*grip, line.speed_profile(grip, power, drag)))
    }

    fn limits<T>(def: &CarDefinition, pace_g: f64, feel: &CarFeel, mass: f64, with: impl FnOnce(&GripLimits, &dyn Fn(f64) -> f64, &dyn Fn(f64) -> f64) -> T) -> T {
        let p = &def.params;
        let m = mass;
        let wf = p.mass.weight_front;
        let [front, rear] = axles(def, feel.growth, m);
        let heavier = m / p.mass.mass - 1.0;
        let mu = pace_g * GRAVITY * (1.0 + (wf * front.sensitivity + (1.0 - wf) * rear.sensitivity) * heavier);
        let (traction, drive_front) = match p.layout() {
            DriveLayout::Rear => (mu * (1.0 - wf), 0.0),
            DriveLayout::Front => (mu * wf, 1.0),
            DriveLayout::All => (mu, wf),
        };
        let power = |v: f64| feel.drive_force(v) / m;
        let drag = |v: f64| resistance_of(def, v, m);
        let top_speed = (60..120).map(f64::from).find(|&v| power(v) <= drag(v)).unwrap_or(120.0).max(60.0);
        let true_share = pace_g / feel.grip;
        let felt = Scrub { slip: feel.scrub, rolling: [0.0; 2] };
        let scrub = Scrub { slip: std::array::from_fn(|k| felt.per_lateral(true_share * k as f64 / (SCRUB_POINTS - 1) as f64, 0.0)), rolling: hysteresis_drag(def) };
        let grip = GripLimits { lateral: mu, braking: mu, traction, top_speed, front, rear, weight_front: wf, drive_front, crest: CREST, transfer: p.mass.cg_height / p.geometry.wheelbase, brake_front: Some(p.brakes.front_bias()), scrub, fade: Fade { at: feel.fade.map(|f| (f * feel.grip / pace_g).min(1.0)) } };
        with(&grip, &power, &drag)
    }

    pub fn speed_at(&self, u: f64, fuel: Option<f64>) -> (f64, f64) {
        let (v, a) = (interp(&self.profile.speed, u), interp(&self.profile.accel, u));
        match (fuel, &self.full) {
            (Some(kg), Some((cap, full))) if kg > 0.0 => {
                let w = (kg / cap).min(1.0);
                (v + w * (interp(&full.speed, u) - v), a + w * (interp(&full.accel, u) - a))
            }
            _ => (v, a),
        }
    }

    pub fn feed_at(&self, u: f64, per_second: f64, fuel: Option<f64>) -> f64 {
        let (_, ahead) = self.speed_at(u + FEED_LEAD * per_second, fuel);
        let (_, onset) = self.speed_at(u + BRAKE_LEAD * per_second, fuel);
        if ahead < 0.0 && onset >= 0.0 && self.straight_and_level(u + BRAKE_LEAD * per_second, u + FEED_LEAD * per_second) { onset } else { ahead }
    }

    fn straight_and_level(&self, from: f64, to: f64) -> bool {
        let n = self.profile.speed.len();
        (from.floor() as i64..=to.ceil() as i64).all(|k| {
            let i = k.rem_euclid(n as i64) as usize;
            let v = self.profile.speed[i];
            let lateral = v * v * self.line.curvature[i].abs() / self.grip.lateral_at(&self.line, i, v).max(1e-9);
            let lift = v * v * self.line.vertical_curvature[i].abs() / GRAVITY;
            lateral < STRAIGHT_BRAKING && lift < LEVEL_BRAKING
        })
    }

    pub fn predicted_lap(&self) -> f64 {
        self.profile.lap_time(&self.line)
    }

    pub fn fuel_per_lap(&self, def: &CarDefinition) -> Option<f64> {
        let p = &def.params;
        let isfc = p.indicated_sfc()?;
        let rpm = 0.85 * p.engine.rev_limit_rpm;
        let friction = p.drivetrain().friction_torque(rpm) * rpm * std::f64::consts::TAU / 60.0;
        let (v, a) = (&self.profile.speed, &self.profile.accel);
        let n = v.len();
        let work: f64 = (0..n)
            .map(|i| {
                let speed = (0.5 * (v[i] + v[(i + 1) % n])).max(0.1);
                let g = self.line.grade[i];
                let need = a[i] + resistance(def, speed) + GRAVITY * g / (1.0 + g * g).sqrt();
                let ds = self.line.segment(i);
                if need > 0.0 { p.mass.mass * need * ds / 0.9 + friction * ds / speed } else { 0.0 }
            })
            .sum();
        Some(isfc * work)
    }
}

fn cornering_drag(lateral: f64, slip: [f64; 2], weight_front: f64) -> f64 {
    lateral.abs() * (weight_front * slip[0] + (1.0 - weight_front) * slip[1])
}

fn resistance(def: &CarDefinition, v: f64) -> f64 {
    resistance_of(def, v, def.params.mass.mass)
}

fn resistance_of(def: &CarDefinition, v: f64, mass: f64) -> f64 {
    let a = &def.params.aero;
    let wf = def.params.mass.weight_front;
    let rolling = wf * def.front_tire.structure.rolling_resistance_at(v) + (1.0 - wf) * def.rear_tire.structure.rolling_resistance_at(v);
    0.5 * AIR_DENSITY * a.drag_area * v * v / mass + rolling * (GRAVITY + 0.5 * AIR_DENSITY * a.downforce_area() * v * v / mass)
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct OnTrack {
    pub s: f64,
    pub offset: f64,
    pub speed: f64,
}

impl OnTrack {
    pub fn of(track: &Track, car: &Car, hint: Option<usize>) -> (Self, usize) {
        let loc = track.locate(car.state.position, hint);
        let t = track.stations()[loc.index].tangent;
        (Self { s: loc.s, offset: loc.offset, speed: car.state.velocity.x * t.x + car.state.velocity.y * t.y }, loc.index)
    }
}

const SHIFT_TIME: f64 = 0.5;
const SHIFT_RATE: f64 = 3.0;
const JOIN_SLOPE: f64 = 0.04;
const TRACTION_SLIP: f64 = 0.1;
const TRACTION_SQUEEZE: f64 = 0.05;
const KICK_TIME: f64 = 0.3;
const KICK_SLIP: f64 = 0.3;
const LOCK_SLIP: f64 = 0.12;
const LOCK_SQUEEZE: f64 = 0.05;
const BRAKE_FEEL_TIME: f64 = 0.3;
const BRAKE_FEEL_PEDAL: f64 = 0.2;
const BRAKE_FEEL_RANGE: [f64; 2] = [0.3, 2.0];

const PUSH_LIFT: f64 = 0.5;

#[derive(Debug, Clone, Copy)]
struct Join {
    from: f64,
    along: f64,
    length: f64,
}

#[derive(Debug, Clone, Default)]
pub struct Autopilot {
    hint: Option<usize>,
    steer: f64,
    pub corner_accel: f64,
    pub max_speed: f64,
    pub offset: f64,
    plan: Option<Arc<Plan>>,
    integral: f64,
    lift: f64,
    ease: f64,
    brake_feel: f64,
    last_brake: f64,
    shift: f64,
    joined: bool,
    join: Option<Join>,
    last_s: Option<f64>,
    clock: f64,
    travelled: f64,
    recovery: Option<Recovery>,
    stuck: f64,
    over: bool,
    last_throttle: f64,
    last_gear: i32,
    since_upshift: f64,
    pub learning: Learning,
}

impl Autopilot {
    pub fn new() -> Self {
        Self { hint: None, steer: 0.0, corner_accel: 0.8 * GRAVITY, max_speed: 45.0, offset: 0.0, plan: None, integral: 0.0, lift: 0.0, ease: 0.0, brake_feel: 0.0, last_brake: 0.0, shift: 0.0, joined: false, join: None, last_s: None, clock: 0.0, travelled: 0.0, recovery: None, stuck: 0.0, over: false, last_throttle: 0.0, last_gear: 0, since_upshift: f64::INFINITY, learning: Learning::default() }
    }

    pub const RACING_PACE: f64 = 1.1;

    pub fn reference_pace(def: &CarDefinition) -> f64 {
        def.params.robot.map_or(Self::RACING_PACE, |r| r.pace_g)
    }

    pub const GRIP_SHARE: f64 = 0.832;

    pub fn grip_of(def: &CarDefinition) -> f64 {
        CarFeel::of(def).grip
    }

    pub fn racing(track: &Track, def: &CarDefinition, pace_g: f64, kerbs: Option<f64>) -> Self {
        Self::with_plan(Arc::new(Plan::using_kerbs(track, def, pace_g, RACING_MARGIN, kerbs)))
    }

    pub fn with_plan(plan: Arc<Plan>) -> Self {
        let corner_accel = plan.grip.lateral;
        let mut pilot = Self { corner_accel, max_speed: plan.grip.top_speed, ..Self::new() };
        pilot.learning.ceiling = Some(plan.learn_ceiling);
        pilot.plan = Some(plan);
        pilot
    }

    pub fn plan(&self) -> Option<&Arc<Plan>> {
        self.plan.as_ref()
    }

    pub fn line_error(&self, track: &Track, loc: apex_track::Location) -> f64 {
        match &self.plan {
            Some(plan) => loc.offset - interp(&plan.line.offsets, loc.s / (track.length() / track.stations().len() as f64)),
            None => loc.offset - on_asphalt(self.offset, track.stations()[loc.index].half_width),
        }
    }

    pub fn reset(&mut self) {
        self.hint = None;
        self.steer = 0.0;
        self.integral = 0.0;
        self.lift = 0.0;
        self.ease = 0.0;
        self.last_gear = 0;
        self.since_upshift = f64::INFINITY;
        self.shift = 0.0;
        self.joined = false;
        self.join = None;
        self.recovery = None;
        self.stuck = 0.0;
        self.over = false;
    }

    pub fn self_help(&self) -> bool {
        self.recovery.is_some_and(|r| self.clock - r.since < RECOVER_GIVE_UP)
    }

    pub fn controls(&mut self, track: &Track, inputs: &mut impl CarInputs, last: &CarOutput, dt: f64) -> Controls {
        let _phase = apex_core::phase::enter(apex_core::phase::Phase::Robot);
        if let Some(plan) = self.plan.clone() {
            return self.racing_controls(&plan, track, inputs, last, dt);
        }
        let car = inputs.car();
        let speed = car.body_velocity().x.max(0.0);
        let loc = track.locate(car.state.position, self.hint);
        self.hint = Some(loc.index);
        let stations = track.stations();
        let n = stations.len();
        let ds = track.length() / n as f64;
        let ahead = |metres: f64| stations[(loc.index + (metres / ds).round() as usize) % n];

        let lookahead = 8.0 + 0.6 * speed;
        let s = loc.s + lookahead;
        let i = (s / ds).floor();
        let frac = s / ds - i;
        let (a, b) = (stations[i as usize % n], stations[(i as usize + 1) % n]);
        let offset = on_asphalt(self.offset, a.half_width + (b.half_width - a.half_width) * frac);
        let target = a.centre + (b.centre - a.centre) * frac + (a.left + (b.left - a.left) * frac) * offset;
        let to = car.pose().inverse_transform_point(target);
        let alpha = to.y.patan2(to.x);
        let p = &car.definition().params;
        let road_wheel = (2.0 * p.geometry.wheelbase * alpha.psin() / lookahead).patan();
        self.steer += (p.steering.steering_wheel_for(road_wheel) - self.steer) * (1.0 - (-dt / 0.06).pexp());
        let steering_wheel_angle = self.steer;

        let decel = 0.8 * GRAVITY;
        let horizon = speed * speed / (2.0 * decel) + 30.0;
        let mut target_speed = self.max_speed;
        let mut d = 0.0;
        while d < horizon {
            let k = ahead(d).curvature.abs().max(1e-4);
            let corner = (self.corner_accel / k).sqrt();
            target_speed = target_speed.min((corner * corner + 2.0 * decel * d).sqrt());
            d += 2.0;
        }
        let err = target_speed - speed;
        let (throttle, brake) = ((0.4 * err).clamp(0.0, 1.0), (-0.25 * err).clamp(0.0, 1.0));

        shift(inputs, last, throttle, brake);
        Controls { steering_wheel_angle, throttle, brake, clutch: None }
    }

    fn racing_controls(&mut self, plan: &Plan, track: &Track, inputs: &mut impl CarInputs, last: &CarOutput, dt: f64) -> Controls {
        let car = inputs.car();
        let speed = car.body_velocity().x.max(0.0);
        let loc = track.locate(car.state.position, self.hint);
        self.hint = Some(loc.index);
        let n = track.stations().len();
        let ds = track.length() / n as f64;
        let u = loc.s / ds;
        let line = &plan.line;
        if !self.joined {
            self.shift = loc.offset - interp(&line.offsets, u);
            self.joined = true;
            self.join = Some(Join { from: self.shift, along: 0.0, length: self.shift.abs() / JOIN_SLOPE });
        }
        self.ease_to_line(speed, dt);
        self.travelled += speed * dt;
        if self.last_s.is_some_and(|l| loc.s < l - 0.5 * track.length()) {
            self.learning.end_lap(self.travelled > LEARN_AFTER * track.length());
        }
        self.last_s = Some(loc.s);
        if let Some(c) = self.recover(plan, track, inputs, last, loc, dt) {
            return c;
        }
        let car = inputs.car();

        let e = loc.offset - (interp(&line.offsets, u) + self.shift);
        let t = interp_dir(&line.tangents, u);
        let course = if speed > 3.0 {
            Vec3::new(car.state.velocity.x, car.state.velocity.y, 0.0)
        } else {
            car.pose().transform_vector(Vec3::new(1.0, 0.0, 0.0))
        };
        let heading = (t.x * course.y - t.y * course.x).patan2(t.x * course.x + t.y * course.y);

        let p = &car.definition().params;
        let k_ff = interp(&line.curvature, u + LEAD * speed / ds);
        let preview = PREVIEW_BASE + PREVIEW_TIME * speed;
        if self.join.is_none() {
            self.integral = (self.integral + e * speed * dt / INTEGRAL_DISTANCE).clamp(-1.5, 1.5);
        }
        let e_line = e;
        let e = e + self.integral;
        let yaw_excess = (car.state.angular_velocity.z - speed * k_ff) / speed.max(5.0);
        let k_cmd = k_ff - e / (preview * preview) - HEADING_GAIN * heading / preview - YAW_DAMPING * yaw_excess;
        let road_wheel = (p.geometry.wheelbase * k_cmd).patan() + plan.feel.understeer * speed * speed * k_cmd;
        self.steer += (p.steering.steering_wheel_for(road_wheel) - self.steer) * (1.0 - (-dt / HAND).pexp());
        let steering_wheel_angle = self.steer;

        let (v_plan, _) = plan.speed_at(u + SPEED_LEAD * speed / ds, car.fuel());
        let a_plan = plan.feed_at(u, speed / ds, car.fuel());
        let learned = self.learning.factor_at(loc.s + SPEED_LEAD * speed);
        let target = v_plan * learned;
        let a_ff = a_plan.min(-0.0);
        let err = target - speed;
        let braking = (a_ff < -0.5 && err < SLOW_IN_BRAKING) || err < -1.0;
        let mass = car.mass_properties().mass;
        let grade = interp(&line.grade, u);
        let c = &last.corners;
        let front = 0.5 * (c[0].wheel.slip_angle.abs() + c[1].wheel.slip_angle.abs());
        let rear = 0.5 * (c[2].wheel.slip_angle.abs() + c[3].wheel.slip_angle.abs());
        let [h0, h2] = hysteresis_drag(car.definition());
        let scrub = cornering_drag(last.acceleration.y, [front, rear], p.mass.weight_front) + last.acceleration.y.abs() * (h0 + h2 * speed * speed);
        let free = resistance_of(car.definition(), speed, mass) + scrub + GRAVITY * grade / (1.0 + grade * grade).sqrt();
        let drive = plan.feel.drive_force(speed).max(1.0);
        let throttle_for = |a: f64| (a + free) * mass / drive;
        let feel = &mut self.brake_feel;
        if *feel == 0.0 {
            *feel = plan.brake_full;
        }
        if self.last_brake > BRAKE_FEEL_PEDAL && speed > 10.0 && self.ease < 0.01 {
            let felt = (-last.acceleration.x - resistance_of(car.definition(), speed, car.mass_properties().mass)) / self.last_brake;
            let felt = felt.clamp(BRAKE_FEEL_RANGE[0] * plan.brake_full, BRAKE_FEEL_RANGE[1] * plan.brake_full);
            *feel += (felt - *feel) * (1.0 - (-dt / BRAKE_FEEL_TIME).pexp());
        }
        let brake_full = *feel;
        let (mut throttle, mut brake) = if braking {
            let pedal = (-a_ff - free) / brake_full + 0.15 * plan.brake_full / brake_full * (-err);
            if pedal >= 0.0 || err < -1.0 {
                (0.0, pedal.clamp(0.0, 1.0))
            } else {
                (throttle_for(-pedal * brake_full - free).clamp(0.0, 1.0), 0.0)
            }
        } else {
            ((throttle_for(a_plan.max(0.0)).max(0.0) + 0.6 * err).clamp(0.0, 1.0), 0.0)
        };
        let lock = c.iter().map(|c| c.wheel.slip_ratio).fold(0.0, f64::min);
        brake *= self.feather(lock, dt);
        if rear > front + 0.02 && speed > 5.0 {
            brake *= 0.5;
            throttle *= 0.5;
        }
        let peak = plan.feel.front_peak_slip;
        let half_car = 0.5 * p.geometry.track_front.max(p.geometry.track_rear);
        let sight = Sight {
            front: front / peak,
            rear_out: rear - front,
            lock: -lock,
            error: e_line.abs(),
            edge: track.stations()[loc.index].half_width + plan.widened(loc.index, loc.offset) - loc.offset.abs() - half_car,
            planned: interp(&plan.profile.speed, u),
            speed,
            disturbed: self.shift.abs() > 0.05 || speed < 5.0,
            flat_out: self.last_throttle >= 0.99 && self.last_brake == 0.0,
        };
        self.learning.see(loc.s, track.length(), sight);
        if front > peak && speed > 5.0 {
            throttle *= (1.0 - (front / peak - 1.0) / PUSH_LIFT).max(0.0);
        }
        let driven = p.driven_wheels();
        let spin = (0..4).filter(|&i| driven[i]).map(|i| c[i].wheel.slip_ratio).fold(f64::NEG_INFINITY, f64::max);
        throttle *= self.traction(spin, last.drivetrain.gear, dt);
        self.last_brake = brake;
        self.last_throttle = throttle;
        shift(inputs, last, throttle, brake);
        Controls { steering_wheel_angle, throttle, brake, clutch: None }
    }

    fn recover(&mut self, plan: &Plan, track: &Track, inputs: &mut impl CarInputs, last: &CarOutput, loc: apex_track::Location, dt: f64) -> Option<Controls> {
        let car = inputs.car();
        let v = car.body_velocity().x;
        if !car.upright() {
            if !self.over {
                trace::emit(0, What::TurnedOver { speed: car.state.velocity.length() });
            }
            self.over = true;
            self.recovery = None;
            self.stuck = 0.0;
            self.last_throttle = 0.0;
            self.last_brake = 1.0;
            return Some(Controls { steering_wheel_angle: 0.0, throttle: 0.0, brake: 1.0, clutch: None });
        }
        self.over = false;
        let forward = car.pose().transform_vector(Vec3::new(1.0, 0.0, 0.0));
        let st = track.stations()[loc.index];
        let psi = (st.tangent.x * forward.y - st.tangent.y * forward.x).patan2(st.tangent.x * forward.x + st.tangent.y * forward.y);
        self.stuck = if v.abs() < 0.5 && self.last_throttle > 0.3 { self.stuck + dt } else { 0.0 };
        if self.recovery.is_none() {
            let wrong = psi.abs() > RECOVER_ANGLE && car.state.velocity.length() < RECOVER_SPEED;
            if !(wrong || self.stuck > STUCK_TIME) {
                return None;
            }
            let dir = if wrong { 1.0 } else { -1.0 };
            if trace::on() {
                let why = if wrong { "facing the wrong way" } else { "stuck: still on the throttle" };
                trace::emit(0, What::Recover { why, heading: psi.to_degrees(), speed: v });
            }
            self.recovery = Some(Recovery { since: self.clock, waiting: false, dir, moved: 0.0, still: 0.0, straight: !wrong });
            self.stuck = 0.0;
        }
        let mut r = self.recovery.expect("recovering");
        let p = &car.definition().params;
        let lock = RECOVER_LOCK * p.steering.lock();
        let gear = car.drivetrain().gear();
        let mut steer = 0.0;
        let (mut throttle, mut brake) = (0.0, 1.0);
        let mut want_gear = 1;
        let given_up = self.clock - r.since >= RECOVER_GIVE_UP;
        if given_up && self.clock - dt - r.since < RECOVER_GIVE_UP {
            trace::emit(0, What::RecoverGiveUp { after: self.clock - r.since });
        }
        if given_up {
        } else if r.waiting {
            if psi.abs() > RECOVER_REDO {
                r.waiting = false;
                trace::emit(0, What::RecoverRedo { heading: psi.to_degrees() });
            } else if gear == 1 {
                self.recovery = None;
                let u = loc.s / (track.length() / track.stations().len() as f64);
                self.shift = loc.offset - interp(&plan.line.offsets, u);
                self.join = None;
                self.integral = 0.0;
                self.steer = 0.0;
                trace::emit(0, What::RecoverGo { offset: self.shift, after: self.clock - r.since });
                return None;
            }
        } else if psi.abs() < RECOVER_DONE && !r.straight {
            r.waiting = true;
            trace::emit(0, What::RecoverTurned { heading: psi.to_degrees(), after: self.clock - r.since });
        } else {
            let room = |dir: f64| {
                let probe = car.state.position + forward * (dir * RECOVER_REACH);
                let at = track.locate(probe, Some(loc.index));
                let edge = track.stations()[at.index].half_width - RECOVER_EDGE;
                at.offset.abs() < edge || at.offset.abs() < loc.offset.abs() - 0.2
            };
            if r.moved > RECOVER_MOVE || r.still > RECOVER_STILL || !room(r.dir) {
                if v.abs() < 0.3 {
                    if trace::on() {
                        let why = if !room(r.dir) { "the edge" } else if r.moved > RECOVER_MOVE { "its distance" } else { "not moving" };
                        if r.moved > RECOVER_MOVED {
                            trace::emit(0, What::RecoverMove { dir: -r.dir, why, moved: r.moved, heading: psi.to_degrees() });
                        } else {
                            let other = if room(-r.dir) { "" } else { " both ways" };
                            let why = if other.is_empty() { why } else { "the edge both ways" };
                            trace::level(0, Slot::RecoverBlocked, Some((trace::key(why), What::RecoverBlocked { why, heading: psi.to_degrees() })));
                        }
                    }
                    r = Recovery { dir: -r.dir, moved: 0.0, still: 0.0, straight: false, ..r };
                }
            } else {
                if r.moved > RECOVER_MOVED {
                    trace::level(0, Slot::RecoverBlocked, None);
                }
                want_gear = if r.dir > 0.0 { 1 } else { -1 };
                if gear == want_gear {
                    steer = if r.straight { 0.0 } else { -psi.signum() * r.dir * lock };
                    let err = RECOVER_CRAWL - r.dir * v;
                    let hill = RECOVER_HILL * (r.dir * forward.z).max(0.0);
                    let rolling_back = r.dir * v < -RECOVER_ROLLBACK && !room(-r.dir);
                    throttle = if rolling_back { 0.0 } else { (0.12 + 0.15 * err + hill).clamp(0.0, RECOVER_THROTTLE + hill) };
                    brake = if rolling_back { 1.0 } else if err < -1.0 { 0.3 } else { 0.0 };
                    r.moved += v.abs() * dt;
                    r.still = if v.abs() < 0.2 { r.still + dt } else { 0.0 };
                }
            }
        }
        if gear != want_gear && v.abs() < 0.3 {
            (throttle, brake) = (0.0, 1.0);
            if gear > want_gear {
                inputs.shift_down();
            } else {
                inputs.shift_up();
            }
        }
        self.recovery = Some(r);
        self.steer += (steer - self.steer) * (1.0 - (-dt / RECOVER_HAND).pexp());
        inputs.set_starter(last.drivetrain.stalled);
        self.last_throttle = 0.0;
        self.last_brake = brake;
        Some(Controls { steering_wheel_angle: self.steer, throttle, brake, clutch: None })
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Recovery {
    since: f64,
    waiting: bool,
    dir: f64,
    moved: f64,
    still: f64,
    straight: bool,
}

const RECOVER_ANGLE: f64 = 60.0 * std::f64::consts::PI / 180.0;
const RECOVER_SPEED: f64 = 4.0;
const STUCK_TIME: f64 = 3.0;
const RECOVER_DONE: f64 = 35.0 * std::f64::consts::PI / 180.0;
const RECOVER_REDO: f64 = 50.0 * std::f64::consts::PI / 180.0;
const RECOVER_CRAWL: f64 = 2.0;
const RECOVER_THROTTLE: f64 = 0.35;
const RECOVER_HILL: f64 = 2.0;
const RECOVER_ROLLBACK: f64 = 0.3;
const RECOVER_MOVE: f64 = 8.0;
const RECOVER_STILL: f64 = 1.5;
const RECOVER_REACH: f64 = 3.0;
const RECOVER_EDGE: f64 = 0.3;
const RECOVER_LOCK: f64 = 0.95;
const RECOVER_HAND: f64 = 0.2;
const RECOVER_MOVED: f64 = 0.05;
pub const RECOVER_GIVE_UP: f64 = 40.0;

impl Autopilot {
    fn feather(&mut self, lock: f64, dt: f64) -> f64 {
        let slip = -lock;
        let ease = if slip > LOCK_SLIP { 1.0 - (LOCK_SLIP / slip).powi(2) } else { 0.0 };
        self.ease = if ease > self.ease { ease } else { self.ease + (ease - self.ease) * (1.0 - (-dt / LOCK_SQUEEZE).pexp()) };
        1.0 - self.ease
    }

    fn traction(&mut self, spin: f64, gear: i32, dt: f64) -> f64 {
        let allowed = self.spin_allowed(gear, dt);
        self.lift_past(spin, allowed, dt)
    }

    fn lift_past(&mut self, spin: f64, allowed: f64, dt: f64) -> f64 {
        let lift = if spin > allowed { 1.0 - (allowed / spin).powi(2) } else { 0.0 };
        self.lift = if lift > self.lift { lift } else { self.lift + (lift - self.lift) * (1.0 - (-dt / TRACTION_SQUEEZE).pexp()) };
        1.0 - self.lift
    }

    fn spin_allowed(&mut self, gear: i32, dt: f64) -> f64 {
        if gear > self.last_gear && self.last_gear > 0 {
            self.since_upshift = 0.0;
        }
        if gear > 0 {
            self.last_gear = gear;
        }
        self.since_upshift += dt;
        if self.since_upshift < KICK_TIME { KICK_SLIP } else { TRACTION_SLIP }
    }

    fn ease_to_line(&mut self, speed: f64, dt: f64) {
        self.clock += dt;
        if let Some(join) = &mut self.join {
            join.along += speed * dt;
            let x = (join.along / join.length.max(1e-9)).min(1.0);
            self.shift = join.from * (1.0 - x * x * (3.0 - 2.0 * x));
            if x >= 1.0 {
                self.join = None;
            }
            return;
        }
        let step = (0.0 - self.shift) * (1.0 - (-dt / SHIFT_TIME).pexp());
        self.shift += step.clamp(-SHIFT_RATE * dt, SHIFT_RATE * dt);
    }

}

const LEARN_AFTER: f64 = 1.5;
const RACING_MARGIN: f64 = 0.45;
pub const KERB_RAMP: f64 = 10.0;
const KERB_SHARE: f64 = 0.5;

pub fn kerb_widening(track: &Track, margin: f64, onto: f64) -> Vec<[f64; 2]> {
    let flags = track.kerbs();
    let n = flags.len();
    let ds = track.length() / n as f64;
    let mut widen = vec![[0.0; 2]; n];
    for side in 0..2 {
        let on = |i: usize| flags[i % n][side];
        let mut from_start = vec![0usize; n];
        let mut to_end = vec![0usize; n];
        let Some(first) = (0..n).find(|&i| !on(i)) else {
            for (i, w) in widen.iter_mut().enumerate() {
                w[side] = margin + onto.min(KERB_SHARE * track.kerb_strip(i)[side]);
            }
            continue;
        };
        for k in 1..=n {
            let (i, prev) = ((first + k) % n, (first + k - 1) % n);
            from_start[i] = if on(i) { from_start[prev] + 1 } else { 0 };
        }
        for k in 1..=n {
            let (i, next) = ((first + n - k) % n, (first + n - k + 1) % n);
            to_end[i] = if on(i) { to_end[next] + 1 } else { 0 };
        }
        for (i, w) in widen.iter_mut().enumerate() {
            if on(i) {
                let ends = from_start[i].min(to_end[i]) as f64 * ds;
                let ramp = (ends / KERB_RAMP).min(1.0);
                w[side] = ramp * (margin + onto.min(KERB_SHARE * track.kerb_strip(i)[side]));
            }
        }
    }
    widen
}
const PREVIEW_BASE: f64 = 4.0;
const PREVIEW_TIME: f64 = 0.25;
const INTEGRAL_DISTANCE: f64 = 60.0;
const HEADING_GAIN: f64 = 2.2;
const YAW_DAMPING: f64 = 1.0;
const LEAD: f64 = 0.12;
const HAND: f64 = 0.03;
const SPEED_LEAD: f64 = 0.08;
const FEED_LEAD: f64 = 0.3;
const BRAKE_LEAD: f64 = 0.05;
const STRAIGHT_BRAKING: f64 = 0.3;
const LEVEL_BRAKING: f64 = 0.3;
const SLOW_IN_BRAKING: f64 = 5.0;

fn shift(inputs: &mut impl CarInputs, last: &CarOutput, throttle: f64, brake: f64) {
    let dt = &last.drivetrain;
    inputs.set_starter(dt.stalled && !last.fuel_tank.dry);
    let points = ShiftPoints::of(&inputs.car().definition().params.engine);
    if dt.gear > 0 && dt.mean_rpm > points.up && throttle > 0.5 {
        inputs.shift_up();
    } else if dt.gear > 1 && points.wants_lower_gear(inputs.car(), dt.gear, dt.mean_rpm, brake) {
        inputs.shift_down();
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShiftPoints {
    pub up: f64,
    pub down_ceiling: f64,
    pub braking_floor: f64,
}

const LIMITER_HEADROOM_RPM: f64 = 500.0;
const DOWNSHIFT_HYSTERESIS_RPM: f64 = 800.0;
const LUG_FLOOR_IDLES: f64 = 3.0;

impl ShiftPoints {
    pub fn of(engine: &apex_vehicle::drivetrain::EngineParams) -> Self {
        let up = engine.rev_limit_rpm - LIMITER_HEADROOM_RPM;
        Self { up, down_ceiling: up - DOWNSHIFT_HYSTERESIS_RPM, braking_floor: LUG_FLOOR_IDLES * engine.idle_rpm }
    }

    fn wants_lower_gear(self, car: &Car, gear: i32, rpm: f64, brake: f64) -> bool {
        if brake > 0.0 {
            rpm < self.braking_floor
        } else {
            revs_one_down(car, gear, rpm) < self.down_ceiling
        }
    }
}

fn revs_one_down(car: &Car, gear: i32, rpm: f64) -> f64 {
    let ratios = &car.definition().params.gearbox.ratios;
    let g = gear as usize;
    match (ratios.get(g - 2), ratios.get(g - 1)) {
        (Some(lower), Some(&now)) if now > 0.0 => rpm * lower / now,
        _ => f64::INFINITY,
    }
}

fn interp(v: &[f64], u: f64) -> f64 {
    let n = v.len();
    let u = u.rem_euclid(n as f64);
    let i = u.floor();
    let f = u - i;
    let i = i as usize % n;
    v[i] * (1.0 - f) + v[(i + 1) % n] * f
}

fn interp_dir(v: &[Vec3], u: f64) -> Vec3 {
    let n = v.len();
    let u = u.rem_euclid(n as f64);
    let i = u.floor();
    let f = u - i;
    let i = i as usize % n;
    (v[i] * (1.0 - f) + v[(i + 1) % n] * f).try_normalize().unwrap_or(v[i])
}

const INSIDE_THE_EDGE: f64 = 0.2;

fn on_asphalt(offset: f64, half_width: f64) -> f64 {
    let room = (half_width - INSIDE_THE_EDGE).max(0.0);
    offset.clamp(-room, room)
}

#[cfg(test)]
mod traction_tests {
    use super::*;
    use std::path::Path;

    #[test]
    fn the_robot_measures_its_car() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let deg_per_g = |rad: f64| rad.to_degrees() * GRAVITY;
        let ff = CarFeel::of(&CarDefinition::load(&data, "cars/ff1600_placeholder.toml").unwrap());
        let ff = CarFeel { drive: Arc::from([]), ..ff };
        println!("FF1600 {ff:?}, {:.3} deg/g", deg_per_g(ff.understeer));
        assert!((deg_per_g(ff.understeer) - 0.64).abs() < 0.02, "{ff:?}");
        assert_eq!(ff.growth, [0.0; 2]);
        assert!((2f64.to_radians()..10f64.to_radians()).contains(&ff.front_peak_slip), "{ff:?}");
        assert!((0.025..0.032).contains(&ff.scrub[6]), "{ff:?}");
        assert!(ff.scrub.windows(2).all(|w| w[1] > w[0]) && ff.scrub[10] > 2.0 * ff.scrub[6], "{ff:?}");
        assert!(ff.fade[0] == 1.0 && ff.fade.iter().all(|&f| (0.9..=1.0).contains(&f)) && ff.fade[4] < 0.99, "{ff:?}");
    }

    #[test]
    fn the_robot_and_the_chassis_rig_measure_one_understeer() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").unwrap();
        let validated = apex_vehicle::validation::ramp_steer(&def).understeer_gradient;
        let robot = understeer_gradient(&def, f64::NAN).to_degrees() * GRAVITY;
        println!("FF1600 understeer: robot {robot:.3}, chassis rig {validated:.3} deg/g");
        assert!((robot - validated).abs() < 0.05, "robot {robot:.3} vs chassis rig {validated:.3} deg/g");
    }

    #[test]
    fn a_car_the_short_ramp_cannot_measure_takes_the_chassis_rigs_understeer() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let mut def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").unwrap();
        let slower = 15.0;
        def.params.steering.ratio *= slower;
        def.params.steering.rack_travel_per_rev = def.params.steering.rack_travel_per_rev.map(|t| t / slower);
        assert_eq!(understeer_gradient(&def, f64::NAN), 0.0, "the robot's short ramp should fall short on the slow rack");
        let validated = apex_vehicle::validation::ramp_steer(&def).understeer_gradient;
        let robot = understeer_gradient(&def, deg_per_g_to_rad_per_accel(validated)).to_degrees() * GRAVITY;
        println!("slow rack (ratio {}): robot {robot:.3}, chassis rig {validated:.3} deg/g", def.params.steering.ratio);
        assert!(validated.is_finite(), "the chassis rig measures the slow rack");
        assert!(validated > 0.3, "chassis rig {validated:.3} deg/g");
        assert!((robot - validated).abs() < 1e-9, "robot {robot:.3} vs chassis rig {validated:.3} deg/g");
    }

    #[test]
    fn the_drive_is_what_the_car_does() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let car = "cars/ff1600_placeholder.toml";
        let def = CarDefinition::load(&data, car).unwrap();
        let feel = CarFeel::of(&def);
        let (peak_kw, _) = apex_vehicle::validation::peak_power(&def);
        let m = def.params.mass.mass;
        let top = (1..200).map(f64::from).find(|&v| feel.drive_force(v) / m <= resistance(&def, v)).unwrap();
        let power = |v: f64| feel.drive_force(v) * v / 1e3;
        let best = (20..top as u32).map(|v| power(f64::from(v))).fold(0.0, f64::max);
        println!("{car}: {} m/s measured, top speed {top} m/s, best {best:.0} kW at the wheels of {peak_kw:.0} kW", feel.drive.len());
        assert!((0.75..1.0).contains(&(best / peak_kw)), "{car}: {best:.0} of {peak_kw:.0} kW");
        assert!(top < feel.drive.len() as f64 + 3.0, "{car}: top speed {top} beyond what was measured ({})", feel.drive.len());
        let v = feel.drive.len() as f64 + 10.0;
        assert!((power(v) - power(v + 10.0)).abs() < 1e-9, "power over speed beyond the measurement");
    }

    #[test]
    fn a_locking_wheel_feathers_the_brake() {
        let mut pilot = Autopilot::new();
        let dt = 1e-3;
        assert_eq!(pilot.feather(-0.05, dt), 1.0);
        let just = pilot.feather(-0.13, dt);
        assert!((0.8..0.9).contains(&just), "just past the peak: {just}");
        let sliding = pilot.feather(-0.4, dt);
        assert!(sliding < 0.1, "sliding: {sliding}");
        let mut t = 0.0;
        let mut share = 0.0;
        while t < 3.0 * LOCK_SQUEEZE {
            share = pilot.feather(0.0, dt);
            t += dt;
        }
        assert!(share > 0.94, "{share} after three time constants");
    }

    #[test]
    fn the_plan_follows_the_fuel_aboard() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Track::load(&data, "tracks/zandvoort.toml").unwrap();
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").unwrap();
        let plan = Plan::reference(&track, &def);
        let (cap, full) = plan.full.as_ref().expect("the FF1600 has a tank");
        let n = full.speed.len();
        assert!((0..n).all(|i| full.speed[i] <= plan.profile.speed[i] + 1e-9));
        let lap = |p: &SpeedProfile| p.lap_time(&plan.line);
        println!("predicted: empty {:.3} s, full ({cap:.1} kg) {:.3} s", lap(&plan.profile), lap(full));
        assert!(lap(full) > lap(&plan.profile) + 0.2);
        let u = 500.0;
        let (empty, half, brim) = (plan.speed_at(u, None), plan.speed_at(u, Some(0.5 * cap)), plan.speed_at(u, Some(*cap)));
        assert_eq!(plan.speed_at(u, Some(0.0)), empty);
        assert!((half.0 - 0.5 * (empty.0 + brim.0)).abs() < 1e-9 && brim.0 < empty.0);
    }

    #[test]
    fn wheelspin_lifts_at_once_and_the_foot_comes_back() {
        for dt in [1e-3, 1.0 / 360.0] {
            let mut pilot = Autopilot::new();
            assert_eq!(pilot.traction(0.05, 2, dt), 1.0, "gripping: all of it");
            assert!((pilot.traction(0.2, 2, dt) - 0.25).abs() < 1e-12, "twice the slip: a quarter");
            assert!(pilot.traction(0.4, 2, dt) < pilot.traction(0.2, 2, dt) + 1e-12, "more spin, more lift at once");
            let mut t = 0.0;
            let mut share = 0.0;
            while t < 3.0 * TRACTION_SQUEEZE {
                share = pilot.traction(0.0, 2, dt);
                t += dt;
            }
            assert!((0.94..0.97).contains(&share), "dt {dt}: {share} after 3 time constants");
            pilot.reset();
            assert_eq!(pilot.traction(0.0, 2, dt), 1.0);
        }
    }

    #[test]
    fn an_upshifts_kick_spins_the_wheels_without_a_lift() {
        let dt = 1e-3;
        let mut pilot = Autopilot::new();
        pilot.traction(0.0, 2, dt);
        pilot.traction(0.0, 0, dt);
        assert_eq!(pilot.traction(0.25, 3, dt), 1.0, "the clutch's spin, not the foot's");
        assert!(pilot.traction(0.6, 3, dt) < 0.3, "a spin past the kick's still lifts");
        pilot.reset();
        pilot.traction(0.0, 2, dt);
        pilot.traction(0.0, 3, dt);
        let mut t = 0.0;
        while t < KICK_TIME {
            pilot.traction(0.0, 3, dt);
            t += dt;
        }
        assert!(pilot.traction(0.2, 3, dt) < 0.3, "after the kick, the usual lift");
        pilot.reset();
        pilot.traction(0.0, 3, dt);
        pilot.traction(0.0, 0, dt);
        assert!(pilot.traction(0.2, 2, dt) < 0.3, "a downshift is no kick");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_track::LapTimer;
    use apex_vehicle::Car;
    use apex_vehicle::CarDefinition;
    use std::path::Path;
    use std::sync::Arc;

    #[test]
    fn the_robot_shifts_down_while_the_lower_gear_stays_under_its_ceiling() {
        struct Shifts(Car, i32);
        impl CarInputs for Shifts {
            fn car(&self) -> &Car {
                &self.0
            }
            fn shift_up(&mut self) {
                self.1 += 1;
            }
            fn shift_down(&mut self) {
                self.1 -= 1;
            }
            fn set_starter(&mut self, _: bool) {}
            fn set_lever(&mut self, _: Option<i32>) {}
        }
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let car = Car::new(CarDefinition::load(&data, "cars/ff1600_placeholder.toml").unwrap());
        let ratios = car.definition().params.gearbox.ratios.clone();
        let step = ratios[1] / ratios[2];
        let p = ShiftPoints::of(&car.definition().params.engine);
        let other = apex_vehicle::drivetrain::EngineParams { rev_limit_rpm: 6750.0, idle_rpm: 1200.0, ..car.definition().params.engine.clone() };
        let mut inputs = Shifts(car, 0);
        let mut at = |rpm: f64, throttle: f64, brake: f64| {
            let mut last = CarOutput::default();
            last.drivetrain.gear = 3;
            last.drivetrain.mean_rpm = rpm;
            inputs.1 = 0;
            shift(&mut inputs, &last, throttle, brake);
            inputs.1
        };
        assert_eq!(p, ShiftPoints { up: 6300.0, down_ceiling: 5500.0, braking_floor: 3000.0 }, "the FF1600's shift points");
        assert_eq!(ShiftPoints::of(&other), ShiftPoints { up: 6250.0, down_ceiling: 5450.0, braking_floor: 3600.0 }, "another engine's");
        assert_eq!(at(0.98 * p.down_ceiling / step, 0.0, 0.0), -1, "2nd fits under the ceiling");
        assert_eq!(at(1.02 * p.down_ceiling / step, 0.0, 0.0), 0, "2nd would rev past the ceiling");
        assert_eq!(at(p.up / step, 1.0, 0.0), 0, "just after an upshift: no hunting back down");
        assert_eq!(at(1.01 * p.up, 1.0, 0.0), 1);
        assert_eq!(at(0.98 * p.down_ceiling / step, 0.0, 0.5), 0, "on the brakes: no early downshift");
        assert_eq!(at(0.99 * p.braking_floor, 0.0, 0.5), -1, "on the brakes: down before it lugs");
    }

    #[test]
    fn a_dry_robot_leaves_the_starter_alone() {
        struct Inputs(Car, Option<bool>);
        impl CarInputs for Inputs {
            fn car(&self) -> &Car {
                &self.0
            }
            fn shift_up(&mut self) {}
            fn shift_down(&mut self) {}
            fn set_starter(&mut self, held: bool) {
                self.1 = Some(held);
            }
            fn set_lever(&mut self, _: Option<i32>) {}
        }
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let mut inputs = Inputs(Car::new(CarDefinition::load(&data, "cars/ff1600_placeholder.toml").unwrap()), None);
        let mut last = CarOutput::default();
        last.drivetrain.stalled = true;
        shift(&mut inputs, &last, 0.0, 0.0);
        assert_eq!(inputs.1, Some(true), "stalled: crank it");
        last.fuel_tank.dry = true;
        shift(&mut inputs, &last, 0.0, 0.0);
        assert_eq!(inputs.1, Some(false), "dry: leave it");
    }

    #[test]
    fn fuel_estimate_is_a_little_over_the_robots_use() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Track::load(&data, "tracks/zandvoort.toml").expect("track");
        let (car, used) = ("cars/ff1600_placeholder.toml", 0.482);
        let def = CarDefinition::load(&data, car).expect("car");
        let estimate = Plan::reference(&track, &def).fuel_per_lap(&def).expect("a tank");
        assert!((1.0..1.15).contains(&(estimate / used)), "{car}: {estimate:.3} kg against {used}");
        let mut bare = def.clone();
        bare.params.fuel = None;
        assert_eq!(Plan::reference(&track, &bare).fuel_per_lap(&bare), None);
    }

    #[test]
    fn robot_laps_the_bundled_track() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Arc::new(Track::load(&data, "tracks/zandvoort.toml").expect("track"));
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car");
        let mut car = Car::new(def);
        car.set_surface(track.clone());
        let (x, y, yaw) = track.start_position();
        car.place(x, y, yaw);

        let mut pilot = Autopilot::new();
        let mut timer = LapTimer::new();
        let mut out = CarOutput::default();
        let dt = 1e-3;
        let mut t = 0.0;
        let mut worst: f64 = 0.0;
        let mut hint = None;
        while timer.laps.is_empty() && t < 250.0 {
            let c = pilot.controls(&track, &mut car, &out, dt);
            out = car.step(&c, dt);
            t += dt;
            let loc = track.locate(car.state.position, hint);
            hint = Some(loc.index);
            worst = worst.max(loc.offset.abs());
            timer.update(&track, car.state.position, None, t);
        }
        let lap = timer.laps.first().expect("completed a lap").time;
        assert!((140.0..170.0).contains(&lap), "lap {lap:.2} s");
        assert!(worst < 3.0, "strayed {worst:.1} m from the centreline");
    }
}

#[cfg(test)]
mod kerb_tests {
    use super::*;
    use apex_track::LapTimer;
    use apex_vehicle::Car;
    use apex_vehicle::CarDefinition;
    use std::path::Path;
    use std::sync::Arc;

    #[derive(Debug)]
    struct Peaks {
        load: f64,
        slow_load: f64,
        torque: f64,
        mean_torque: f64,
        kerb_time: f64,
        kerb_rumble: f64,
        kerb_ripple: f64,
        kerb_load_ripple: f64,
    }

    fn lap_peaks(offset: f64, enveloping: bool) -> Peaks {
        const WINDOW: usize = 60;
        const SHORT: usize = 20;
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Arc::new(Track::load(&data, "tracks/zandvoort.toml").expect("track"));
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car");
        let p = def.params.clone();
        let mut car = Car::new(def);
        car.set_surface(track.clone());
        car.set_tire_enveloping(enveloping);
        let (x, y, yaw) = track.start_position();
        car.place(x, y, yaw);
        let mut pilot = Autopilot::new();
        pilot.offset = offset;
        pilot.corner_accel = 0.5 * GRAVITY;
        let mut out = CarOutput::default();
        let mut timer = LapTimer::new();
        let mut peaks = Peaks { load: 0.0, slow_load: 0.0, torque: 0.0, mean_torque: 0.0, kerb_time: 0.0, kerb_rumble: 0.0, kerb_ripple: 0.0, kerb_load_ripple: 0.0 };
        let (mut recent, mut sum) = ([0.0; WINDOW], 0.0);
        let (mut torques, mut loads) = ([0.0; SHORT], [0.0; SHORT]);
        let (mut torque_sum, mut load_sum) = (0.0, 0.0);
        let (mut rumble, mut ripple, mut load_ripple, mut on_kerb) = (0.0, 0.0, 0.0, 0usize);
        let (mut abs_torque, mut counted) = (0.0, 0usize);
        let mut prev_torque = 0.0;
        let fl = apex_core::math::Vec3::new(
            p.geometry.wheelbase * (1.0 - p.mass.weight_front),
            0.5 * p.geometry.track_front,
            -p.mass.cg_height,
        );
        let mut step = 0;
        let mut t = 0.0;
        while timer.laps.is_empty() && t < 300.0 {
            let c = pilot.controls(&track, &mut car, &out, 1e-3);
            out = car.step(&c, 1e-3);
            t += 1e-3;
            timer.update(&track, car.state.position, None, t);
            let fz = out.corners[0].fz;
            sum += fz - recent[step % WINDOW];
            recent[step % WINDOW] = fz;
            let torque = out.steering_torque;
            torque_sum += torque - torques[step % SHORT];
            torques[step % SHORT] = torque;
            load_sum += fz - loads[step % SHORT];
            loads[step % SHORT] = fz;
            step += 1;
            if t > 1.0 {
                peaks.load = peaks.load.max(fz);
                peaks.slow_load = peaks.slow_load.max(sum / WINDOW as f64);
                peaks.torque = peaks.torque.max(torque.abs());
                abs_torque += torque.abs();
                counted += 1;
                let patch = car.pose().transform_point(fl);
                if track.material_at(patch) == apex_track::Material::Kerb {
                    on_kerb += 1;
                    rumble += (torque - prev_torque).powi(2);
                    let (late_torque, late_load) = (torques[(step + SHORT / 2) % SHORT], loads[(step + SHORT / 2) % SHORT]);
                    ripple += (late_torque - torque_sum / SHORT as f64).powi(2);
                    load_ripple += (late_load - load_sum / SHORT as f64).powi(2);
                }
            }
            prev_torque = torque;
        }
        assert!(!timer.laps.is_empty(), "no lap at offset {offset}");
        let n = on_kerb.max(1) as f64;
        peaks.kerb_time = on_kerb as f64 * 1e-3;
        peaks.mean_torque = abs_torque / counted.max(1) as f64;
        peaks.kerb_rumble = (rumble / n).sqrt();
        peaks.kerb_ripple = (ripple / n).sqrt();
        peaks.kerb_load_ripple = (load_ripple / n).sqrt();
        peaks
    }

    #[test]
    fn kerbs_are_felt_but_do_not_spike() {
        let centre = lap_peaks(0.0, true);
        let kerb = lap_peaks(4.6, true);
        assert!(kerb.load > 1.1 * centre.load, "kerbs not felt: {kerb:?} vs {centre:?}");
        assert!(kerb.slow_load < 1.8 * centre.slow_load, "kerb load spike: {kerb:?} vs {centre:?}");
        assert!(kerb.load < 2.2 * centre.load, "kerb ridge ripple too big: {kerb:?} vs {centre:?}");
        assert!(kerb.torque < 1.4 * centre.torque, "kerb torque spike: {kerb:?} vs {centre:?}");
    }

    #[test]
    fn enveloping_on_kerbs() {
        let (point, cams) = (lap_peaks(4.6, false), lap_peaks(4.6, true));
        let (point_c, cams_c) = (lap_peaks(0.0, false), lap_peaks(0.0, true));
        println!("centre line, point contact: {point_c:?}");
        println!("centre line, enveloping:    {cams_c:?}");
        println!("kerb line,   point contact: {point:?}");
        println!("kerb line,   enveloping:    {cams:?}");
        let near = |a: f64, b: f64, tol: f64| (a / b - 1.0).abs() < tol;
        assert!(near(cams_c.load, point_c.load, 0.01) && near(cams_c.mean_torque, point_c.mean_torque, 0.01), "centre line changed");
        assert!(cams.kerb_time > 5.0, "kerb lap spent {:.1} s on kerbs", cams.kerb_time);
        for (what, c, p, most) in [
            ("rumble", cams.kerb_rumble, point.kerb_rumble, 1.0),
            ("torque ripple", cams.kerb_ripple, point.kerb_ripple, 1.0),
            ("load ripple", cams.kerb_load_ripple, point.kerb_load_ripple, 0.97),
        ] {
            assert!(c < most * p && c > 0.7 * p, "kerb {what}: {c:.3} enveloping vs {p:.3} point contact");
        }
        assert!(cams.load <= point.load, "kerb peak load {:.0} vs {:.0}", cams.load, point.load);
    }
}

#[cfg(test)]
mod limit_tests {
    use super::*;
    use apex_track::LapTimer;
    use apex_vehicle::CarDefinition;
    use apex_vehicle::Car;
    use apex_vehicle::car::FL;
    use std::path::Path;
    use std::sync::Arc;

    #[test]
    fn near_limit_lap_is_smooth() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Arc::new(Track::load(&data, "tracks/zandvoort.toml").expect("track"));
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car");
        let mut car = Car::new(def);
        car.set_thermal_grip(false);
        car.set_surface(track.clone());
        let (x, y, yaw) = track.start_position();
        car.place(x, y, yaw);
        let mut pilot = Autopilot::new();
        pilot.corner_accel = 1.1 * GRAVITY;
        pilot.max_speed = 60.0;
        let mut out = CarOutput::default();
        let mut timer = LapTimer::new();
        let (mut prev_torque, mut prev_fz) = (0.0, 0.0);
        let (mut sum, mut count, mut lift_offs) = (0.0, 0.0, 0);
        let mut t = 0.0;
        while timer.laps.is_empty() && t < 300.0 {
            let c = pilot.controls(&track, &mut car, &out, 1e-3);
            out = car.step(&c, 1e-3);
            t += 1e-3;
            timer.update(&track, car.state.position, None, t);
            let fz = out.corners[FL].fz;
            if t > 1.0 {
                sum += (out.steering_torque - prev_torque).powi(2);
                count += 1.0;
                if fz == 0.0 && prev_fz > 0.0 {
                    lift_offs += 1;
                }
            }
            prev_torque = out.steering_torque;
            prev_fz = fz;
        }
        assert!(!timer.laps.is_empty(), "no lap");
        let rms = (sum / count).sqrt();
        println!("near-limit lap {:.3} s, rumble {rms:.4} N m per step, {lift_offs} lift-offs", timer.laps[0].time);
        assert!(rms < 0.03, "column torque changes {rms:.3} N m per step (rumble)");
        assert_eq!(lift_offs, 0, "inside front bounced off the road");
    }
}

#[cfg(test)]
mod racing_tests {
    use super::*;
    use crate::laps::wheel_contacts;
    use apex_track::LapTimer;
    use apex_vehicle::Car;
    use std::path::Path;

    fn venue() -> (Arc<Track>, CarDefinition) {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Arc::new(Track::load(&data, "tracks/zandvoort.toml").expect("track"));
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car");
        (track, def)
    }

    #[test]
    fn braking_over_a_bump_is_still_fed_early() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Track::load(&data, "tracks/nurburgring_gp.toml").unwrap();
        let def = CarDefinition::load(&data, "cars/f4.toml").unwrap();
        let plan = Plan::new(&track, &def, Autopilot::grip_of(&def), RACING_MARGIN);
        let n = plan.profile.speed.len();
        let ds = track.length() / n as f64;
        let a = &plan.profile.accel;
        let i = ((3000.0 / ds) as usize..(3150.0 / ds) as usize).find(|&i| a[i - 1] >= 0.0 && a[i] < -5.0).expect("the braking point before the chicane");
        let lift = (i..i + (10.0 / ds) as usize).map(|k| plan.profile.speed[k].powi(2) * plan.line.vertical_curvature[k].abs() / GRAVITY).fold(0.0, f64::max);
        let per_second = plan.profile.speed[i] / ds;
        let before = plan.feed_at(i as f64 - 0.2 * per_second, per_second, None);
        println!("s = {:.0} m: the plan brakes at {:.1} m/s^2 over a bump of {lift:.2} g; fed {before:.1} m/s^2 0.2 s before", i as f64 * ds, a[i]);
        assert!(lift > LEVEL_BRAKING && before < -1.0, "lift {lift}, fed {before}");
    }

    #[test]
    fn braking_on_a_straight_starts_at_the_plans_own_point() {
        let (track, def) = venue();
        let plan = Plan::new(&track, &def, Autopilot::grip_of(&def), RACING_MARGIN);
        let n = plan.profile.speed.len();
        let ds = track.length() / n as f64;
        let a = &plan.profile.accel;
        let (mut straight, mut turning) = (Vec::new(), Vec::new());
        for i in 1..n {
            let hard = (i..i + (30.0 / ds) as usize).any(|k| a[k % n] < -5.0);
            if !(a[i - 1] >= 0.0 && a[i] < 0.0 && hard) {
                continue;
            }
            let per_second = plan.profile.speed[i] / ds;
            let before = plan.feed_at(i as f64 - 0.2 * per_second, per_second, None);
            let after = plan.feed_at(i as f64 + 0.03 * per_second, per_second, None);
            assert!(after < -1.0, "s = {:.0} m: {after} m/s^2 just past the plan's braking point", i as f64 * ds);
            if before >= 0.0 { straight.push(i as f64 * ds) } else { turning.push(i as f64 * ds) }
        }
        println!("braking at the plan's point at s = {straight:?} m, fed {FEED_LEAD} s early at {turning:?} m");
        assert!(straight.len() >= 2 && !turning.is_empty(), "straight {straight:?}, turning {turning:?}");
    }

    #[test]
    fn at_the_full_grip_the_plan_corners_at_speed_as_the_car_holds() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let def = CarDefinition::load(&data, "cars/f4.toml").unwrap();
        let feel = CarFeel::of(&def);
        let planned = |pace: f64, v: f64| {
            Plan::limits(&def, pace, &feel, def.params.mass.mass, |g, _, _| {
                let [f, r] = [g.front, g.rear].map(|a| 1.0 + a.downforce_at(v) / GRAVITY);
                g.lateral_of(v) * g.front.grip(f).min(g.rear.grip(r))
            })
        };
        let held = |v: f64| apex_vehicle::validation::ramp_steer_at(Car::new(def.clone()), v).max_ay;
        println!("F4 fade {:?}", feel.fade);
        assert!(feel.fade[0] == 1.0 && feel.fade[3] < 0.995 && feel.fade.iter().all(|&f| f <= 1.0), "{:?}", feel.fade);
        for v in [40.0, 50.0] {
            let (plan, car) = (planned(feel.grip, v) / planned(feel.grip, FEEL_SPEED), held(v) / held(FEEL_SPEED));
            println!("{v} m/s: plan {plan:.4}, car {car:.4} of their grip at {FEEL_SPEED} m/s");
            assert!((plan - car).abs() < 1e-3, "{v} m/s: plan {plan:.4} against the car's {car:.4}");
        }
        let unfaded = Plan::limits(&def, Autopilot::RACING_PACE, &feel, def.params.mass.mass, |g, _, _| g.fade);
        assert_eq!(unfaded, Fade::NONE, "at the reference pace the car holds more than the plan asks");
    }

    #[test]
    fn plan_is_inside_the_track_and_faster_than_the_centreline() {
        let (track, def) = venue();
        let plan = Plan::new(&track, &def, Autopilot::RACING_PACE, RACING_MARGIN);
        let centre = Plan::centreline(&track, &def, Autopilot::RACING_PACE);
        let half_car = 0.5 * def.params.geometry.track_front.max(def.params.geometry.track_rear);
        assert!((plan.inset - (half_car + RACING_MARGIN)).abs() < 1e-12);
        for (st, o) in track.stations().iter().zip(&plan.line.offsets) {
            assert!(o.abs() <= st.half_width - plan.inset + 1e-12, "line {o:.3} m out at s = {:.0} m, band {:.3}", st.s, st.half_width - plan.inset);
        }
        let (t, tc) = (plan.predicted_lap(), centre.predicted_lap());
        println!("predicted at {} g: racing line {t:.3} s, centreline {tc:.3} s", Autopilot::RACING_PACE);
        assert!(t < tc - 4.0, "racing line {t:.2} s vs centreline {tc:.2} s");
        let l = &plan.line;
        for (i, v) in plan.profile.speed.iter().enumerate() {
            let into = -l.bank[i] * l.curvature[i].signum();
            let load = (into.pcos() + v * v * (l.vertical_curvature[i] + l.curvature[i].abs() * into.psin()) / GRAVITY).max(0.05);
            let demand = v * v * l.curvature[i].abs() * into.pcos() - GRAVITY * into.psin();
            assert!(demand <= plan.grip.lateral * load * (1.0 + 1e-6) + 1e-9, "station {i}");
        }
    }

    #[test]
    fn the_line_on_the_kerbs_stays_in_its_widened_band() {
        let (track, def) = venue();
        let onto = 0.4;
        let widen = kerb_widening(&track, RACING_MARGIN, onto);
        let flags = track.kerbs();
        let ds = track.length() / flags.len() as f64;
        let (mut full, mut ramped) = (0, 0);
        for (i, (w, f)) in widen.iter().zip(flags).enumerate() {
            for side in 0..2 {
                let most = RACING_MARGIN + onto.min(KERB_SHARE * track.kerb_strip(i)[side]);
                if !f[side] {
                    assert_eq!(w[side], 0.0, "station {i} side {side}: widened with no kerb");
                    continue;
                }
                assert!(w[side] > 0.0 && w[side] <= most + 1e-12, "station {i} side {side}: {} of {most}", w[side]);
                let (prev, next) = (flags[(i + flags.len() - 1) % flags.len()][side], flags[(i + 1) % flags.len()][side]);
                if !prev || !next {
                    assert!(w[side] <= most * ds / KERB_RAMP + 1e-12, "station {i}: {} at a kerb's end", w[side]);
                }
                if (w[side] - most).abs() < 1e-12 {
                    full += 1;
                } else {
                    ramped += 1;
                }
            }
        }
        assert!(full > 0 && ramped > 0, "{full} stations fully widened, {ramped} ramped");

        let plan = Plan::using_kerbs(&track, &def, Autopilot::RACING_PACE, RACING_MARGIN, Some(onto));
        assert_eq!(plan.kerbs, Some(onto));
        let (mut onto_kerb, mut furthest) = ([0usize; 2], 0.0f64);
        for (i, (st, &o)) in track.stations().iter().zip(&plan.line.offsets).enumerate() {
            let band = st.half_width - plan.inset;
            let side = usize::from(o >= 0.0);
            let room = band + widen[i][side];
            assert!(o.abs() <= room + 1e-12, "line {o:.3} m out at s = {:.0} m, band {room:.3}", st.s);
            assert_eq!(plan.widened(i, o), widen[i][side]);
            let past = o.abs() + plan.inset - RACING_MARGIN - st.half_width;
            if past > 0.0 {
                onto_kerb[side] += 1;
                furthest = furthest.max(past);
            }
        }
        println!("on the kerbs: {onto_kerb:?} stations [right, left] with the wheels past the edge, at most {furthest:.3} m; predicted {:.3} s", plan.predicted_lap());
        assert!(onto_kerb[0] > 0 && onto_kerb[1] > 0, "the line runs onto kerbs on both sides: {onto_kerb:?}");
        assert!(furthest > 0.5 * onto && furthest <= onto + 1e-9, "wheels {furthest:.3} m past the edge");
        let again = plan.repaced(&def, 1.0);
        assert_eq!((again.kerbs, &again.widen), (plan.kerbs, &plan.widen));
        let off = Plan::using_kerbs(&track, &def, Autopilot::RACING_PACE, RACING_MARGIN, None);
        let default = Plan::new(&track, &def, Autopilot::RACING_PACE, RACING_MARGIN);
        assert!(off.widen.is_empty() && off.kerbs.is_none());
        assert_eq!(off.line.offsets, default.line.offsets);
    }

    struct LapRun {
        laps: Vec<apex_track::Lap>,
        outermost: f64,
        line_error: f64,
    }

    fn run(mut pilot: Autopilot, laps: usize) -> LapRun {
        let (track, def) = venue();
        let mut car = Car::new(def);
        car.set_surface(track.clone());
        let (x, y, yaw) = track.start_position();
        car.place(x, y, yaw);
        let mut timer = LapTimer::new();
        let mut out = CarOutput::default();
        let (dt, mut t) = (1e-3, 0.0);
        let (mut outermost, mut line_error) = (f64::NEG_INFINITY, 0.0f64);
        let mut hint = None;
        while timer.laps.len() < laps && t < 200.0 * laps as f64 {
            let c = pilot.controls(&track, &mut car, &out, dt);
            out = car.step(&c, dt);
            t += dt;
            timer.update(&track, car.state.position, Some(&wheel_contacts(&car, &out)), t);
            if timer.in_progress().is_some() {
                outermost = timer.limits().beyond.iter().copied().fold(outermost, f64::max);
            }
            let loc = track.locate(car.state.position, hint);
            hint = Some(loc.index);
            if !timer.laps.is_empty() {
                line_error = line_error.max(pilot.line_error(&track, loc).abs());
            }
        }
        LapRun { laps: timer.laps, outermost, line_error }
    }

    #[test]
    fn racing_robot_is_faster_and_keeps_all_tires_on_track() {
        let (track, def) = venue();
        let new = run(Autopilot::racing(&track, &def, Autopilot::RACING_PACE, None), 2);
        let old = run(Autopilot::new(), 1);
        let times: Vec<f64> = new.laps.iter().map(|l| l.time).collect();
        println!(
            "racing line: laps {times:.3?} s, outermost tire {:.3} m past the edge, line error {:.3} m; centreline robot lap 1 {:.3} s",
            new.outermost, new.line_error, old.laps[0].time
        );
        assert_eq!(new.laps.len(), 2, "racing robot did not finish two laps");
        for lap in &new.laps {
            assert!(lap.valid() && lap.excursions == 0, "{lap:?}");
        }
        assert!(new.outermost < 0.0, "a tire went {:.3} m past the edge", new.outermost);
        assert!(new.line_error < 1.0, "{:.2} m off the line", new.line_error);
        assert!(new.laps[0].time < old.laps[0].time - 20.0, "{times:?} vs {}", old.laps[0].time);
        assert!(new.laps[1].time < 123.0 && new.laps[1].time < new.laps[0].time, "{times:?}");
    }

    #[test]
    fn a_spun_robot_turns_round_under_its_own_power() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car");
        let id = "zandvoort";
        let track = Arc::new(Track::load(&data, &format!("tracks/{id}.toml")).expect("track"));
        let plan = Arc::new(Plan::reference(&track, &def));
        let n = track.stations().len();
        for k in 0..12 {
            let st = track.stations()[(k * n / 12 + 37) % n];
            let along = st.tangent.y.patan2(st.tangent.x);
            let (yaw, offset) = if k % 2 == 0 { (along + std::f64::consts::PI, 0.0) } else { (along + std::f64::consts::FRAC_PI_2 * 1.2, st.half_width - 2.5) };
            let mut car = Car::new(def.clone());
            car.set_surface(track.clone());
            let p = st.centre + st.left * offset;
            car.place(p.x, p.y, yaw);
            let mut pilot = Autopilot::with_plan(plan.clone());
            let mut out = CarOutput::default();
            let (mut reverses, mut last_gear, mut going) = (0, 1, None);
            let mut hint = None;
            for step in 0..30_000 {
                let c = pilot.controls(&track, &mut car, &out, 1e-3);
                out = car.step(&c, 1e-3);
                let gear = car.drivetrain().gear();
                if gear == -1 && last_gear != -1 {
                    reverses += 1;
                }
                last_gear = gear;
                let loc = track.locate(car.state.position, hint);
                hint = Some(loc.index);
                let t = track.stations()[loc.index].tangent;
                if going.is_none() && car.state.velocity.x * t.x + car.state.velocity.y * t.y > 10.0 {
                    going = Some(step as f64 * 1e-3);
                }
                assert!(loc.offset.abs() < track.stations()[loc.index].half_width + 1.0, "{id} start {k}: off the track at {step} ms");
            }
            println!("{id} start {k} (s = {:.0} m): along the lap at 10 m/s after {going:?} s, {reverses} reverse moves", st.s);
            assert!(going.is_some_and(|t| t < 20.0), "{id} start {k}: not going after 20 s");
            assert!(!pilot.self_help(), "{id} start {k}: still recovering");
        }
    }

    #[test]
    fn line_error_is_against_the_robots_own_line() {
        let (track, def) = venue();
        let st = track.stations()[100];
        let loc = apex_track::Location { s: st.s, offset: 1.0, index: 100 };
        let mut centre = Autopilot::new();
        centre.offset = 0.25;
        assert!((centre.line_error(&track, loc) - 0.75).abs() < 1e-12);
        let racing = Autopilot::racing(&track, &def, 1.0, None);
        let off = racing.plan().unwrap().line.offsets[100];
        assert!((racing.line_error(&track, loc) - (1.0 - off)).abs() < 1e-9);
    }
}
