use crate::scene::Snapshot;
use apex_core::math::{Quat, Vec3};
use std::f64::consts::{PI, TAU};

const G: f64 = 9.80665;
const GAIN: Vec3 = Vec3::new(0.015, 0.015, 0.010);
pub const MAX_OFFSET: f64 = 0.04;
const TILT_PER_METRE: f64 = 2.0 * PI / 180.0 / MAX_OFFSET;
const NECK_HZ: f64 = 1.6;
const NECK_DAMPING: f64 = 0.8;
const MAX_STEP: f64 = 1.0 / 480.0;
const MAX_GAP: f64 = 0.25;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeadPose {
    pub offset: Vec3,
    pub tilt: Quat,
}

impl Default for HeadPose {
    fn default() -> Self {
        Self { offset: Vec3::ZERO, tilt: Quat::IDENTITY }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Head {
    enabled: bool,
    offset: Vec3,
    velocity: Vec3,
    time: Option<f64>,
}

impl Head {
    pub fn new(enabled: bool) -> Self {
        Self { enabled, offset: Vec3::ZERO, velocity: Vec3::ZERO, time: None }
    }

    fn target(a: Vec3) -> Vec3 {
        let felt = Vec3::new(a.x, a.y, a.z - G) * (1.0 / G);
        let t = Vec3::new(-GAIN.x * felt.x, -GAIN.y * felt.y, -GAIN.z * felt.z);
        Vec3::new(t.x.clamp(-MAX_OFFSET, MAX_OFFSET), t.y.clamp(-MAX_OFFSET, MAX_OFFSET), t.z.clamp(-MAX_OFFSET, MAX_OFFSET))
    }

    pub fn update(&mut self, s: &Snapshot) -> HeadPose {
        if !self.enabled {
            return HeadPose::default();
        }
        let target = Self::target(s.acceleration);
        let dt = self.time.map_or(f64::INFINITY, |t| s.time - t);
        self.time = Some(s.time);
        if !(0.0..=MAX_GAP).contains(&dt) {
            self.offset = target;
            self.velocity = Vec3::ZERO;
        } else {
            let w = TAU * NECK_HZ;
            let steps = (dt / MAX_STEP).ceil().max(1.0);
            let h = dt / steps;
            for _ in 0..steps as usize {
                let accel = (target - self.offset) * (w * w) - self.velocity * (2.0 * NECK_DAMPING * w);
                self.velocity += accel * h;
                self.offset += self.velocity * h;
            }
        }
        let o = self.offset;
        self.offset = Vec3::new(o.x.clamp(-MAX_OFFSET, MAX_OFFSET), o.y.clamp(-MAX_OFFSET, MAX_OFFSET), o.z.clamp(-MAX_OFFSET, MAX_OFFSET));
        self.pose()
    }

    fn pose(&self) -> HeadPose {
        let pitch = Quat::from_axis_angle(Vec3::Y, TILT_PER_METRE * self.offset.x);
        let roll = Quat::from_axis_angle(Vec3::X, -TILT_PER_METRE * self.offset.y);
        HeadPose { offset: self.offset, tilt: roll * pitch }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_core::fmath::PortableMath;

    fn at(time: f64, a: Vec3) -> Snapshot {
        Snapshot { time, acceleration: a, ..Snapshot::default() }
    }

    const REST: Vec3 = Vec3::new(0.0, 0.0, G);

    fn run(head: &mut Head, fps: f64, t0: f64, seconds: f64, a: impl Fn(f64) -> Vec3) -> Vec<HeadPose> {
        let n = (seconds * fps).round() as usize;
        (1..=n)
            .map(|k| {
                let t = t0 + k as f64 / fps;
                head.update(&at(t, a(t)))
            })
            .collect()
    }

    #[test]
    fn off_never_moves_the_eye() {
        let mut head = Head::new(false);
        for p in run(&mut head, 240.0, 0.0, 3.0, |t| Vec3::new(-20.0 * (t * 7.0).psin(), 15.0, 30.0)) {
            assert_eq!(p, HeadPose::default());
        }
    }

    #[test]
    fn at_rest_the_head_stays_put() {
        let mut head = Head::new(true);
        for p in run(&mut head, 240.0, 0.0, 2.0, |_| REST) {
            assert!(p.offset.length() < 1e-12 && p.tilt.angle() < 1e-12);
        }
    }

    #[test]
    fn the_head_leans_against_the_g_force_and_settles() {
        let mut head = Head::new(true);
        run(&mut head, 240.0, 0.0, 0.5, |_| REST);
        let braking = Vec3::new(-2.0 * G, 0.0, G);
        let poses = run(&mut head, 240.0, 0.5, 2.0, |_| braking);
        let last = poses.last().unwrap();
        assert!((last.offset.x - 0.030).abs() < 1e-4 && last.offset.y.abs() < 1e-9, "{:?}", last.offset);
        let fwd = last.tilt.rotate(Vec3::X);
        assert!(fwd.z < 0.0 && (1.0..2.0).contains(&(-fwd.z).pasin().to_degrees()), "pitch {fwd:?}");
        let peak = poses.iter().map(|p| p.offset.x).fold(0.0, f64::max);
        assert!(peak < 1.06 * last.offset.x, "overshoot to {peak}");
        let settled = poses.iter().position(|p| (p.offset.x - last.offset.x).abs() < 0.05 * last.offset.x).unwrap();
        assert!(settled < 240, "settles within 5 % after {settled} frames");

        let cornering = Vec3::new(0.0, 1.8 * G, G);
        let last = *run(&mut head, 240.0, 2.5, 2.0, |_| cornering).last().unwrap();
        assert!((last.offset.y + 0.027).abs() < 1e-4, "{:?}", last.offset);
        assert!(last.tilt.rotate(Vec3::Z).y < -0.01);
    }

    #[test]
    fn the_head_stays_within_its_bounds() {
        let mut head = Head::new(true);
        let violent = |t: f64| Vec3::new(60.0 * (t * 3.0).psin().signum(), -50.0 * (t * 2.3).pcos().signum(), G + 80.0 * (t * 5.0).psin());
        for p in run(&mut head, 240.0, 0.0, 5.0, violent) {
            for c in [p.offset.x, p.offset.y, p.offset.z] {
                assert!(c.abs() <= MAX_OFFSET + 1e-12);
            }
            assert!(p.tilt.angle() <= 2.0f64.phypot(2.0).to_radians() + 1e-9);
        }
    }

    #[test]
    fn vibration_does_not_shake_the_view() {
        let mut head = Head::new(true);
        let buzz = |t: f64| REST + Vec3::new(G, G, G) * (TAU * 25.0 * t).psin();
        let poses = run(&mut head, 240.0, 0.0, 4.0, buzz);
        let worst = poses[240..].iter().map(|p| p.offset.length()).fold(0.0, f64::max);
        assert!(worst < 5e-4, "moves {worst} m");
    }

    #[test]
    fn frame_rate_does_not_change_the_motion() {
        let a = |t: f64| Vec3::new(-15.0 * (t * 2.0).psin(), 12.0 * (t * 1.3).pcos(), G);
        let (mut fast, mut slow) = (Head::new(true), Head::new(true));
        let f = *run(&mut fast, 240.0, 0.0, 3.0, a).last().unwrap();
        let s = *run(&mut slow, 60.0, 0.0, 3.0, a).last().unwrap();
        assert!((f.offset - s.offset).length() < 1e-3, "{:?} vs {:?}", f.offset, s.offset);
        let reset = fast.update(&at(0.0, Vec3::new(-2.0 * G, 0.0, G)));
        assert!((reset.offset.x - 0.030).abs() < 1e-9);
    }
}
