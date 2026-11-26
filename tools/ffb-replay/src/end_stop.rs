use crate::DT;
use crate::virtual_wheel::Rig;
use apex_platform::ffb_policy::{TickInput, WheelSpeed};
use apex_vehicle::{Car, CarDefinition, Controls};
use std::time::Duration;

const SUBSTEPS: usize = 10;
const AXIS_COUNTS: f64 = 65_536.0;
const SETTLE_SECONDS: f64 = 1.0;
const MEASURE_SECONDS: f64 = 2.0;
const STILL_RIM_DEG: f64 = 0.1;
const STILL_OUTPUT: f64 = 0.1;
const TREND_TICKS: usize = 50;
const CROSSING_HYSTERESIS: f64 = 0.005;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hand {
    pub name: &'static str,
    pub stiffness: f64,
    pub damping: f64,
    pub inertia: f64,
    pub reach_deg: f64,
}

impl Hand {
    pub const SET: [Self; 4] = [
        Self { name: "light", stiffness: 3.0, damping: 0.1, inertia: 0.01, reach_deg: 20.0 },
        Self { name: "firm", stiffness: 10.0, damping: 0.3, inertia: 0.02, reach_deg: 30.0 },
        Self { name: "stiff", stiffness: 30.0, damping: 0.3, inertia: 0.02, reach_deg: 30.0 },
        Self { name: "loose grip", stiffness: 10.0, damping: 0.05, inertia: 0.005, reach_deg: 30.0 },
    ];
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Loop {
    pub rim_inertia: f64,
    pub base_max_torque: f64,
    pub output_delay_ms: usize,
    pub position_delay_ms: usize,
    pub physics_delay_ms: usize,
    pub speed: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hold {
    pub rim_p2p_deg: f64,
    pub output_p2p: f64,
    pub frequency_hz: f64,
    pub penetration_deg: f64,
}

impl Hold {
    pub fn still(&self) -> bool {
        self.rim_p2p_deg < STILL_RIM_DEG && self.output_p2p < STILL_OUTPUT
    }
}

fn delayed(history: &[f64], delay: usize) -> f64 {
    history[history.len().saturating_sub(delay + 1)]
}

fn quantized(position: f64) -> f64 {
    (position * 0.5 * AXIS_COUNTS).round() / (0.5 * AXIS_COUNTS)
}

pub fn hold(def: &CarDefinition, rig: &Rig, lp: Loop, hand: Hand) -> Hold {
    let half_rotation = rig.scale.half_rotation;
    let lock = rig.policy.soft_lock.map_or(1.0, |l| l.position);
    let to_axis = 1.0 / half_rotation;
    let hand_target = lock + hand.reach_deg.to_radians() * to_axis;
    let inertia = lp.rim_inertia + hand.inertia;
    let mut car = Car::new(def.clone());
    car.set_speed(lp.speed);
    let (mut position, mut speed) = (lock, 0.0);
    let mut wheel = WheelSpeed::default();
    let (mut sensed, mut outputs, mut commands) = (vec![position], Vec::new(), Vec::new());
    let ticks = ((SETTLE_SECONDS + MEASURE_SECONDS) / DT).round() as usize;
    let measured_from = (SETTLE_SECONDS / DT).round() as usize;
    let (mut rim, mut out) = (Vec::new(), Vec::new());
    for k in 0..ticks {
        let t = k as f64 * DT;
        let err = lp.speed - car.body_velocity().x;
        let controls = Controls { steering_wheel_angle: -position * half_rotation, throttle: (0.5 * err).clamp(0.0, 1.0), brake: 0.0, clutch: None };
        commands.push(rig.scale.command(car.step(&controls, DT).steering_torque));
        wheel.update(t, delayed(&sensed, lp.position_delay_ms));
        let tick = rig.policy.mix(&TickInput {
            target: delayed(&commands, lp.physics_delay_ms),
            target_age: Some(Duration::from_millis(1)),
            running_for: Duration::from_secs(10),
            position: wheel.position(),
            velocity: wheel.velocity(),
            polled: true,
        });
        outputs.push(tick.output);
        let device = delayed(&outputs, lp.output_delay_ms) * lp.base_max_torque;
        let h = DT / SUBSTEPS as f64;
        for _ in 0..SUBSTEPS {
            let push = (hand.stiffness * (hand_target - position) - hand.damping * speed) * half_rotation;
            speed += (device + push) / (inertia * half_rotation) * h;
            position += speed * h;
        }
        sensed.push(quantized(position));
        if k >= measured_from {
            rim.push(position * half_rotation);
            out.push(tick.output);
        }
    }
    summarise(&rim, &out, (lock * half_rotation).to_degrees())
}

pub const SPEEDS_KMH: [f64; 2] = [0.0, 40.0];
pub const OUTPUT_DELAYS_MS: [usize; 9] = [1, 2, 3, 4, 6, 8, 10, 12, 16];

pub fn run(def: &CarDefinition, rig: &Rig, base: Loop) -> usize {
    println!(
        "end stop held by a hand: rim {:.3} kg m^2, {:.0} N m base, gain {}, lock {:.0} deg, physics delay {} ms, position delay {} ms",
        base.rim_inertia,
        base.base_max_torque,
        rig.scale.gain,
        (rig.policy.soft_lock.map_or(1.0, |l| l.position) * rig.scale.half_rotation).to_degrees(),
        base.physics_delay_ms,
        base.position_delay_ms
    );
    println!("  {:<11} {:>6} {:>9} {:>10} {:>9} {:>8} {:>9}  ", "hand", "km/h", "delay ms", "rim p-p", "out p-p", "Hz", "in (deg)");
    let mut chattering = 0;
    for kmh in SPEEDS_KMH {
        for hand in Hand::SET {
            for delay in OUTPUT_DELAYS_MS {
                let lp = Loop { output_delay_ms: delay, speed: kmh / 3.6, ..base };
                let r = hold(def, rig, lp, hand);
                let key = format!("end_stop.{}.{kmh:.0}kmh.{delay}ms", hand.name.replace(' ', "_"));
                crate::metric(format!("{key}.rim_p2p"), "deg", r.rim_p2p_deg);
                crate::metric(format!("{key}.output_p2p"), "-", r.output_p2p);
                crate::metric(format!("{key}.frequency"), "Hz", r.frequency_hz);
                let verdict = if r.penetration_deg < 0.0 {
                    "off the lock"
                } else if r.still() {
                    "still"
                } else {
                    "CHATTERS"
                };
                if verdict == "CHATTERS" && delay <= base.output_delay_ms {
                    chattering += 1;
                }
                println!(
                    "  {:<11} {kmh:>6.0} {delay:>9} {:>6.2} deg {:>9.3} {:>8.1} {:>9.1}  {verdict}",
                    hand.name, r.rim_p2p_deg, r.output_p2p, r.frequency_hz, r.penetration_deg
                );
            }
        }
    }
    chattering
}

fn p2p(values: &[f64]) -> f64 {
    let (lo, hi) = values.iter().fold((f64::MAX, f64::MIN), |(lo, hi), &v| (lo.min(v), hi.max(v)));
    hi - lo
}

fn residual(values: &[f64]) -> Vec<f64> {
    let half = TREND_TICKS / 2;
    (0..values.len())
        .map(|i| {
            let window = &values[i.saturating_sub(half)..(i + half + 1).min(values.len())];
            values[i] - window.iter().sum::<f64>() / window.len() as f64
        })
        .collect()
}

fn crossings(values: &[f64]) -> usize {
    let mut count = 0;
    let mut side = 0.0;
    for &v in values {
        if v.abs() > CROSSING_HYSTERESIS && v.signum() != side {
            if side != 0.0 {
                count += 1;
            }
            side = v.signum();
        }
    }
    count
}

fn summarise(rim: &[f64], out: &[f64], lock_deg: f64) -> Hold {
    let wobble = residual(out);
    let rim_mean = rim.iter().sum::<f64>() / rim.len() as f64;
    Hold {
        rim_p2p_deg: p2p(&residual(rim)).to_degrees(),
        output_p2p: p2p(&wobble),
        frequency_hz: crossings(&wobble) as f64 / 2.0 / MEASURE_SECONDS,
        penetration_deg: rim_mean.to_degrees() - lock_deg,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_platform::ffb_policy::{RimScale, SoftLock};
    use std::path::Path;

    fn def() -> CarDefinition {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        CarDefinition::load(&data, crate::DEFAULT_CAR).expect("car data")
    }

    fn rig(def: &CarDefinition) -> Rig {
        let scale = RimScale { gain: 0.5, base_max_torque: 12.0, half_rotation: 450f64.to_radians() };
        Rig::for_car(def, scale, 1.0, 0.0)
    }

    fn nominal() -> Loop {
        Loop { rim_inertia: 0.04, base_max_torque: 12.0, output_delay_ms: 2, position_delay_ms: 0, physics_delay_ms: crate::PHYSICS_DELAY_MS, speed: 0.0 }
    }

    #[test]
    fn every_hand_holds_the_rim_still_on_the_end_stop_at_the_ffb_threads_delay() {
        let d = def();
        let r = rig(&d);
        for kmh in SPEEDS_KMH {
            for hand in Hand::SET {
                let h = hold(&d, &r, Loop { speed: kmh / 3.6, ..nominal() }, hand);
                assert!(h.still() || h.penetration_deg < 0.0, "{} at {kmh} km/h: {h:?}", hand.name);
            }
        }
    }

    #[test]
    fn a_light_rim_with_slow_position_reads_holds_still_where_the_10_degree_wall_chattered() {
        let d = def();
        let new = rig(&d);
        let lock = new.policy.soft_lock.expect("soft lock");
        let mut old = new;
        old.policy.soft_lock = Some(SoftLock::new(lock.position * new.scale.half_rotation, new.scale.half_rotation, 10f64.to_radians()));
        let slow = Loop { rim_inertia: 0.02, output_delay_ms: 4, position_delay_ms: 4, ..nominal() };
        let loose = Hand::SET[3];
        let (before, after) = (hold(&d, &old, slow, loose), hold(&d, &new, slow, loose));
        assert!(!before.still() && before.output_p2p > 0.5, "{before:?}");
        assert!(after.still(), "{after:?}");
    }
}
