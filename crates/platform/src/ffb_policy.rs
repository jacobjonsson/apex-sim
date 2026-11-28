#![deny(clippy::disallowed_methods)]

use apex_core::fmath::PortableMath;
use std::time::Duration;

pub const VELOCITY_FILTER_TAU: f64 = 0.003;
pub const SOFT_LOCK_RAMP_DEG: f64 = 12.0;
pub const FORCE_STEPS: i32 = 10_000;
pub const RAMP_IN: Duration = Duration::from_millis(500);

pub fn quantize_force(fraction: f64) -> i32 {
    if !fraction.is_finite() {
        return 0;
    }
    (fraction.clamp(-1.0, 1.0) * f64::from(FORCE_STEPS)).round() as i32
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SoftLock {
    pub position: f64,
    pub stiffness: f64,
    pub damping: f64,
}

impl SoftLock {
    pub fn new(lock: f64, half_rotation: f64, ramp: f64) -> Self {
        let position = (lock / half_rotation).clamp(0.0, 1.0);
        let stiffness = half_rotation / ramp;
        let damping = 0.04 * stiffness;
        Self { position, stiffness, damping }
    }

    pub fn at_car_lock(lock: f64, half_rotation: f64) -> Self {
        Self::new(lock, half_rotation, SOFT_LOCK_RAMP_DEG.to_radians())
    }

    pub fn force(&self, pos: f64, vel: f64) -> f64 {
        let excess = pos.abs() - self.position;
        if excess <= 0.0 {
            return 0.0;
        }
        let spring = -pos.signum() * (self.stiffness * excess).min(1.0);
        (spring - self.damping * vel).clamp(-1.0, 1.0)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ColumnFeel {
    pub friction: f64,
    pub damping: f64,
    pub friction_speed: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RimScale {
    pub gain: f64,
    pub base_max_torque: f64,
    pub half_rotation: f64,
}

impl RimScale {
    pub fn command(&self, steering_torque: f64) -> f64 {
        -steering_torque * self.gain / self.base_max_torque
    }

    pub fn wheel_position(&self, steering_wheel_angle: f64) -> f64 {
        -steering_wheel_angle / self.half_rotation
    }
}

impl ColumnFeel {
    pub fn force(&self, vel: f64) -> f64 {
        let friction = if self.friction_speed > 0.0 { self.friction * (vel / self.friction_speed).ptanh() } else { 0.0 };
        (-(friction + self.damping * vel)).clamp(-1.0, 1.0)
    }

    pub fn at_rim(friction: f64, damping: f64, friction_speed: f64, scale: RimScale) -> Self {
        let per_nm = scale.gain / scale.base_max_torque;
        Self { friction: friction * per_nm, damping: damping * scale.half_rotation * per_nm, friction_speed: friction_speed / scale.half_rotation }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OutputPolicy {
    pub max_output: f64,
    pub stale_timeout: Duration,
    pub ramp_in: Duration,
    pub soft_lock: Option<SoftLock>,
    pub column: Option<ColumnFeel>,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct TickInput {
    pub target: f64,
    pub target_age: Option<Duration>,
    pub running_for: Duration,
    pub position: Option<f64>,
    pub velocity: f64,
    pub polled: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct TickOutput {
    pub output: f64,
    pub physics: f64,
    pub soft_lock: f64,
    pub column: f64,
    pub stale: bool,
}

impl OutputPolicy {
    pub fn physics(&self, target: f64, target_age: Option<Duration>, running_for: Duration) -> (f64, bool) {
        let stale = target_age.is_none_or(|age| age > self.stale_timeout);
        if stale || !target.is_finite() {
            return (0.0, stale);
        }
        (target.clamp(-1.0, 1.0) * self.max_output * self.ramp(running_for), false)
    }

    pub fn ramp(&self, running_for: Duration) -> f64 {
        if self.ramp_in.is_zero() { 1.0 } else { (running_for.as_secs_f64() / self.ramp_in.as_secs_f64()).min(1.0) }
    }

    pub fn mix(&self, tick: &TickInput) -> TickOutput {
        let (physics, stale) = self.physics(tick.target, tick.target_age, tick.running_for);
        let ramp = self.ramp(tick.running_for);
        let mut out = TickOutput { output: physics, physics, stale, ..TickOutput::default() };
        if let (Some(lock), Some(pos)) = (self.soft_lock, tick.position) {
            out.soft_lock = lock.force(pos, tick.velocity) * ramp;
            out.output = (out.output + out.soft_lock).clamp(-self.max_output, self.max_output);
        }
        if let (Some(column), true) = (self.column, tick.polled) {
            out.column = column.force(tick.velocity) * ramp;
            out.output = (out.output + out.column).clamp(-self.max_output, self.max_output);
        }
        out
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct WheelSpeed {
    last: Option<(f64, f64)>,
    velocity: f64,
}

impl WheelSpeed {
    pub fn update(&mut self, time: f64, position: f64) {
        if let Some((t, p)) = self.last {
            let dt = time - t;
            if dt > 0.0 {
                self.velocity += ((position - p) / dt - self.velocity) * (1.0 - (-dt / VELOCITY_FILTER_TAU).pexp());
            }
        }
        self.last = Some((time, position));
    }

    pub fn position(&self) -> Option<f64> {
        self.last.map(|(_, p)| p)
    }

    pub fn velocity(&self) -> f64 {
        self.velocity
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: Duration = Duration::from_millis(1);
    const LONG_AGO: Duration = Duration::from_secs(5);

    fn policy() -> OutputPolicy {
        OutputPolicy { max_output: 0.5, stale_timeout: 50 * MS, ramp_in: 500 * MS, soft_lock: None, column: None }
    }

    #[test]
    fn caps_output() {
        assert_eq!(policy().physics(1.0, Some(MS), LONG_AGO), (0.5, false));
        assert_eq!(policy().physics(-3.0, Some(MS), LONG_AGO), (-0.5, false));
    }

    #[test]
    fn max_output_scales_the_target() {
        for max_output in [0.5, 0.8, 1.0] {
            let p = OutputPolicy { max_output, ..policy() };
            for target in [0.25, 0.5, 0.9, 1.0] {
                let (out, _) = p.physics(target, Some(MS), LONG_AGO);
                assert!((out - target * max_output).abs() < 1e-15, "{target} x {max_output} -> {out}");
            }
            assert_eq!(p.physics(1.5, Some(MS), LONG_AGO).0, max_output);
        }
    }

    #[test]
    fn ramps_in() {
        let (out, _) = policy().physics(1.0, Some(MS), 250 * MS);
        assert!((out - 0.25).abs() < 1e-12);
    }

    #[test]
    fn stale_or_missing_target_is_zero() {
        assert_eq!(policy().physics(1.0, None, LONG_AGO), (0.0, true));
        assert_eq!(policy().physics(1.0, Some(51 * MS), LONG_AGO), (0.0, true));
    }

    #[test]
    fn non_finite_target_is_zero() {
        assert_eq!(policy().physics(f64::NAN, Some(MS), LONG_AGO).0, 0.0);
        assert_eq!(policy().physics(f64::INFINITY, Some(MS), LONG_AGO).0, 0.0);
        assert_eq!(quantize_force(f64::INFINITY), 0);
    }

    #[test]
    fn mix_caps_the_sum_and_keeps_the_end_stop_while_stale() {
        let lock = SoftLock::new(200.0, 450.0, 10.0);
        let p = OutputPolicy { soft_lock: Some(lock), column: Some(ColumnFeel { friction: 0.02, damping: 0.05, friction_speed: 0.1 }), ..policy() };
        let at_lock = TickInput { target: -1.0, target_age: Some(MS), running_for: LONG_AGO, position: Some(230.0 / 450.0), velocity: 0.0, polled: true };
        let fresh = p.mix(&at_lock);
        assert_eq!((fresh.physics, fresh.soft_lock, fresh.output, fresh.stale), (-0.5, -1.0, -0.5, false));
        let stale = p.mix(&TickInput { target_age: None, ..at_lock });
        assert_eq!((stale.physics, stale.soft_lock, stale.output, stale.stale), (0.0, -1.0, -0.5, true));
        let unpolled = p.mix(&TickInput { velocity: 2.0, polled: false, position: Some(0.0), ..at_lock });
        assert_eq!((unpolled.column, unpolled.output), (0.0, -0.5));
    }

    #[test]
    fn soft_lock_pushes_back_only_past_the_lock() {
        let lock = SoftLock::new(200.0, 450.0, 10.0);
        let at = |deg: f64| lock.force(deg / 450.0, 0.0);
        assert_eq!(at(150.0), 0.0);
        assert!(at(205.0) < -0.4 && at(205.0) > -0.6, "half force 5 deg in: {}", at(205.0));
        assert_eq!(at(230.0), -1.0);
        assert_eq!(at(-230.0), 1.0);
        assert!(lock.force(205.0 / 450.0, 1.0) < at(205.0));
    }

    fn bounces(lock: SoftLock, delay_ms: usize, velocity_tau: f64) -> usize {
        let (inertia, torque, half_rot) = (0.05, 12.0, 450f64.to_radians());
        let (mut angle, mut speed) = (lock.position * half_rot - 0.01, 3.0);
        let mut pipeline = vec![0.0; delay_ms + 1];
        let (mut filtered, mut last_pos) = (0.0, angle / half_rot);
        let mut reversals = 0;
        let mut last_sign = 1.0;
        for ms in 0..2000 {
            let pos = angle / half_rot;
            filtered += ((pos - last_pos) / 1e-3 - filtered) * (1.0 - (-1e-3 / velocity_tau).pexp());
            last_pos = pos;
            pipeline.push(lock.force(pos, filtered));
            let applied = pipeline[ms] * torque + 2.0;
            for _ in 0..10 {
                speed += applied / inertia * 1e-4;
                angle += speed * 1e-4;
            }
            if speed.abs() > 0.05 && speed.signum() != last_sign {
                reversals += 1;
                last_sign = speed.signum();
            }
        }
        reversals
    }

    #[test]
    fn soft_lock_settles_where_the_old_one_chattered() {
        let old = SoftLock { position: 200.0 / 450.0, stiffness: 450.0 / 5.0, damping: 0.0 };
        assert!(bounces(old, 12, 0.010) >= 5, "old wall should chatter");
        let new = SoftLock::new(200.0, 450.0, SOFT_LOCK_RAMP_DEG);
        let n = bounces(new, 2, VELOCITY_FILTER_TAU);
        assert!(n <= 1, "new wall reversed {n} times");
    }

    #[test]
    fn column_feel_opposes_motion() {
        let c = ColumnFeel { friction: 0.02, damping: 0.05, friction_speed: 0.1 };
        assert_eq!(c.force(0.0), 0.0);
        assert!(c.force(0.5) < 0.0 && c.force(-0.5) > 0.0);
        assert!((c.force(1.0) + 0.02 + 0.05).abs() < 1e-6);
        assert_eq!(c.force(1e3), -1.0);
        let none = ColumnFeel { friction: 0.02, damping: 0.0, friction_speed: 0.0 };
        assert_eq!(none.force(1.0), 0.0);
    }

    #[test]
    fn wheel_speed_follows_a_steady_turn() {
        let mut w = WheelSpeed::default();
        assert_eq!(w.position(), None);
        for k in 0..100 {
            w.update(f64::from(k) * 1e-3, 0.5 * f64::from(k) * 1e-3);
        }
        assert!((w.velocity() - 0.5).abs() < 1e-9, "{}", w.velocity());
        assert_eq!(w.position(), Some(0.5 * 99e-3));
    }
}
