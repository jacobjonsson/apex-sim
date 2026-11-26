use crate::{DT, Inputs, sample};
use apex_platform::ffb_policy::{ColumnFeel, OutputPolicy, RimScale, SoftLock, TickInput, WheelSpeed, quantize_force};
use apex_vehicle::{Car, CarDefinition, Controls};
use std::f64::consts::TAU;
use std::time::Duration;

const SOFT_LOCK_RAMP_DEG: f64 = 10.0;
const SCRIPT_SECONDS: f64 = 10.0;
const OSCILLATION_SECONDS: f64 = 1.0;
const OSCILLATION_AMPLITUDE: f64 = 0.1;
const CLIP_SECONDS: f64 = 0.5;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaultKind {
    Spike,
    Nan,
    Gap,
    Late,
    Oscillation,
    Clip,
    Drift,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fault {
    pub kind: FaultKind,
    pub at: f64,
    pub size: f64,
}

impl FaultKind {
    pub const ALL: [(Self, &'static str, f64, &'static str); 7] = [
        (Self::Spike, "spike", 0.5, "command step for one physics step, in command units"),
        (Self::Nan, "nan", 0.0, "a NaN command for one physics step"),
        (Self::Gap, "gap", 80.0, "physics stops updating the command, ms"),
        (Self::Late, "late", 20.0, "the FFB thread misses its ticks, ms"),
        (Self::Oscillation, "osc", 40.0, "a 0.1 command sine for 1 s, Hz"),
        (Self::Clip, "clip", 4.0, "the command multiplied by this for 0.5 s"),
        (Self::Drift, "drift", 1e-9, "the second run's command offset from here on (non-determinism)"),
    ];

    pub fn name(self) -> &'static str {
        Self::ALL.iter().find(|k| k.0 == self).map_or("?", |k| k.1)
    }

    fn default_size(self) -> f64 {
        Self::ALL.iter().find(|k| k.0 == self).map_or(0.0, |k| k.2)
    }
}

impl Fault {
    pub fn parse(text: &str) -> Result<Self, String> {
        let usage = || {
            let kinds: Vec<String> = FaultKind::ALL.iter().map(|k| format!("  {:<6} {} (default {})", k.1, k.3, k.2)).collect();
            format!("--inject {text:?}: want KIND@SECONDS[:SIZE], KIND one of\n{}", kinds.join("\n"))
        };
        let (name, rest) = text.split_once('@').ok_or_else(usage)?;
        let kind = FaultKind::ALL.iter().find(|k| k.1 == name).ok_or_else(usage)?.0;
        let (at, size) = match rest.split_once(':') {
            Some((at, size)) => (at, Some(size)),
            None => (rest, None),
        };
        let at: f64 = at.parse().map_err(|_| usage())?;
        let size = size.map(str::parse::<f64>).transpose().map_err(|_| usage())?.unwrap_or(kind.default_size());
        if !at.is_finite() || at < 0.0 || !size.is_finite() {
            return Err(usage());
        }
        Ok(Self { kind, at, size })
    }

    pub fn span(&self) -> (f64, f64) {
        let length = match self.kind {
            FaultKind::Spike | FaultKind::Nan => DT,
            FaultKind::Gap | FaultKind::Late => self.size * 1e-3,
            FaultKind::Oscillation => OSCILLATION_SECONDS,
            FaultKind::Clip => CLIP_SECONDS,
            FaultKind::Drift => f64::INFINITY,
        };
        (self.at, self.at + length)
    }

    fn active(&self, t: f64) -> bool {
        let (from, to) = self.span();
        t >= from - 1e-9 && t < to - 1e-9
    }

    fn command(&self, t: f64, command: f64, run: usize) -> f64 {
        if !self.active(t) {
            return command;
        }
        match self.kind {
            FaultKind::Spike => command + self.size,
            FaultKind::Nan => f64::NAN,
            FaultKind::Oscillation => command + OSCILLATION_AMPLITUDE * (TAU * self.size * (t - self.at)).sin(),
            FaultKind::Clip => command * self.size,
            FaultKind::Drift if run > 0 => command + self.size,
            FaultKind::Drift | FaultKind::Gap | FaultKind::Late => command,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Rig {
    pub scale: RimScale,
    pub policy: OutputPolicy,
    pub speed: f64,
}

impl Rig {
    pub fn for_car(def: &CarDefinition, scale: RimScale, max_output: f64, speed: f64) -> Self {
        let steering = &def.params.steering;
        let column = steering.felt_column();
        let policy = OutputPolicy {
            max_output,
            stale_timeout: Duration::from_millis(50),
            ramp_in: Duration::from_millis(500),
            soft_lock: Some(SoftLock::new(steering.lock(), scale.half_rotation, SOFT_LOCK_RAMP_DEG.to_radians())),
            column: Some(ColumnFeel::at_rim(column.friction, column.damping, column.friction_speed, scale)),
        };
        Self { scale, policy, speed }
    }
}

#[derive(Debug, Clone, Copy)]
pub enum Drive<'a> {
    Script,
    Session(&'a Inputs),
}

impl Drive<'_> {
    fn span(&self) -> (f64, f64) {
        match self {
            Self::Script => (0.0, SCRIPT_SECONDS),
            Self::Session(i) => (i.time[0], i.time[i.time.len() - 1]),
        }
    }
}

fn smoothstep(x: f64) -> f64 {
    let x = x.clamp(0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

fn fade(t: f64, from: f64, to: f64) -> f64 {
    const EDGE: f64 = 0.3;
    smoothstep((t - from) / EDGE) * smoothstep((to - t) / EDGE)
}

pub fn script_steering(t: f64) -> f64 {
    const STEP_RISE: f64 = 0.15;
    let deg = if t < 1.0 {
        0.0
    } else if t < 4.0 {
        40.0 * fade(t, 1.0, 4.0) * (TAU * 0.5 * (t - 1.0)).sin()
    } else if t < 5.0 {
        0.0
    } else if t < 6.5 {
        60.0 * smoothstep((t - 5.0) / STEP_RISE)
    } else if t < 7.0 {
        60.0 * (1.0 - smoothstep((t - 6.5) / STEP_RISE))
    } else {
        let u = t - 7.0;
        let phase = TAU * (0.5 * u + 2.5 / 6.0 * u * u);
        30.0 * fade(t, 7.0, SCRIPT_SECONDS) * phase.sin()
    };
    deg.to_radians()
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Trace {
    pub period: f64,
    pub max_output: f64,
    pub time: Vec<f64>,
    pub command: Vec<f64>,
    pub target_age: Vec<f64>,
    pub output: Vec<f64>,
    pub physics: Vec<f64>,
    pub soft_lock: Vec<f64>,
    pub column: Vec<f64>,
    pub position: Vec<f64>,
    pub stale: Vec<bool>,
    pub written: Vec<bool>,
}

impl Trace {
    pub fn len(&self) -> usize {
        self.time.len()
    }
}

pub fn run(def: &CarDefinition, rig: &Rig, drive: Drive, faults: &[Fault], run_index: usize) -> Trace {
    let mut car = Car::new(def.clone());
    let (start, end) = drive.span();
    if matches!(drive, Drive::Script) {
        car.set_speed(rig.speed);
    }
    let steps = ((end - start) / DT).floor() as usize;
    let mut trace = Trace { period: DT, max_output: rig.policy.max_output, ..Trace::default() };
    let mut hints = (0, 0, 0);
    let mut wheel = WheelSpeed::default();
    let (mut target, mut target_time) = (0.0, f64::NEG_INFINITY);
    let mut last_sent = None;
    for k in 0..steps {
        let elapsed = k as f64 * DT;
        let controls = match drive {
            Drive::Script => {
                let err = rig.speed - car.body_velocity().x;
                Controls { steering_wheel_angle: script_steering(elapsed), throttle: (0.5 * err).clamp(0.0, 1.0), brake: 0.0, clutch: None }
            }
            Drive::Session(i) => {
                let t = start + elapsed;
                Controls {
                    steering_wheel_angle: sample(&i.time, &i.steering_deg, t, &mut hints.0).to_radians(),
                    throttle: sample(&i.time, &i.throttle, t, &mut hints.1),
                    brake: sample(&i.time, &i.brake, t, &mut hints.2),
                    clutch: None,
                }
            }
        };
        let out = car.step(&controls, DT);
        let physics_paused = faults.iter().any(|f| f.kind == FaultKind::Gap && f.active(elapsed));
        if !physics_paused {
            target = faults.iter().fold(rig.scale.command(out.steering_torque), |c, f| f.command(elapsed, c, run_index));
            target_time = elapsed;
        }

        let tick_time = elapsed + 0.5 * DT;
        if faults.iter().any(|f| f.kind == FaultKind::Late && f.active(tick_time)) {
            continue;
        }
        let position = rig.scale.wheel_position(controls.steering_wheel_angle);
        wheel.update(tick_time, position);
        let age = tick_time - target_time;
        let tick = rig.policy.mix(&TickInput {
            target,
            target_age: age.is_finite().then(|| Duration::from_secs_f64(age)),
            running_for: Duration::from_secs_f64(tick_time),
            position: wheel.position(),
            velocity: wheel.velocity(),
            polled: true,
        });
        let q = quantize_force(tick.output);
        let written = last_sent != Some(q);
        last_sent = Some(q);
        trace.time.push(tick_time);
        trace.command.push(target);
        trace.target_age.push(age);
        trace.output.push(tick.output);
        trace.physics.push(tick.physics);
        trace.soft_lock.push(tick.soft_lock);
        trace.column.push(tick.column);
        trace.position.push(position);
        trace.stale.push(tick.stale);
        trace.written.push(written);
    }
    trace
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn faults_parse_with_and_without_a_size() {
        assert_eq!(Fault::parse("spike@2.5"), Ok(Fault { kind: FaultKind::Spike, at: 2.5, size: 0.5 }));
        assert_eq!(Fault::parse("osc@3:25"), Ok(Fault { kind: FaultKind::Oscillation, at: 3.0, size: 25.0 }));
        for bad in ["spike", "wobble@1", "gap@x", "late@-1", "nan@1:y"] {
            assert!(Fault::parse(bad).is_err(), "{bad}");
        }
        assert_eq!(Fault::parse("gap@1:30").unwrap().span(), (1.0, 1.03));
    }

    #[test]
    fn the_script_steers_smoothly_and_returns_to_centre() {
        let angles: Vec<f64> = (0..10_000).map(|k| script_steering(f64::from(k) * DT)).collect();
        let fastest = angles.windows(2).map(|w| (w[1] - w[0]).abs() / DT).fold(0.0, f64::max);
        assert!(fastest < 12.0, "{fastest} rad/s");
        assert_eq!(script_steering(4.5), 0.0);
        assert!((script_steering(6.0) - 60f64.to_radians()).abs() < 1e-12);
    }
}
