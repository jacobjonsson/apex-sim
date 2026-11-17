//! Getting a robot going again after a spin or an off (APE-36).
//!
//! A [`Marshal`] watches one car. It steps in when the car is
//!
//! - **stuck**: under [`STUCK_SPEED`] for [`STUCK_TIME`] (against a
//!   barrier, beached, spun to a stop), outside the start's first seconds;
//! - **off and slow**: more than [`OFF_BY`] beyond the track's edge and
//!   under [`OFF_SPEED`] for [`OFF_TIME`] (it would only dig in further);
//! - **the wrong way**: pointing more than 120 deg from the direction of
//!   the lap for [`WRONG_TIME`] (spun round).
//!
//! It then waits for a gap and puts the car back on the track's
//! centreline where it is (or up to 200 m further back, 10 m at a time),
//! facing along the lap, at rest: only where no car is within
//! [`CLEAR`] and none is coming up from up to [`APPROACH`] behind, so the
//! A car that can still drive off by itself
//! (back to the track at a crawl) is left to its controller, which already
//! steers it back to its line, and so is a robot turning round under its
//! own power (APE-234, `Autopilot::self_help`): the marshal steps in only
//! once it has given up.
//!
//! The marshal's decisions come from the cars' states after the last step
//! (the board's traffic), so the field replays them exactly.

use crate::autopilot::Traffic;
use crate::trace;
use apex_track::Track;
use apex_vehicle::Car;

/// Stuck: under this speed [m/s] this long [s].
pub const STUCK_SPEED: f64 = 1.0;
pub const STUCK_TIME: f64 = 5.0;
/// Off: this far beyond the edge [m], under this speed [m/s], this long
/// [s].
pub const OFF_BY: f64 = 3.0;
pub const OFF_SPEED: f64 = 6.0;
pub const OFF_TIME: f64 = 3.0;
/// The wrong way round for this long [s].
pub const WRONG_TIME: f64 = 3.0;
/// No help in the first this many seconds (the grid, the standing start).
pub const SETTLE: f64 = 10.0;
/// Where it rejoins: no car within this distance [m], none coming up
/// within this distance behind [m].
pub const CLEAR: f64 = 15.0;
pub const APPROACH: f64 = 120.0;

/// Watches one car.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Marshal {
    clock: f64,
    stuck: f64,
    off: f64,
    wrong: f64,
    /// The car has needed help since (waiting for a gap) [s of its clock].
    pub waiting: Option<f64>,
    /// Times it put the car back.
    pub rescues: u32,
}

impl Marshal {
    /// One step of `dt` with the car `car` at `here` on `track`: where to
    /// put it back now, if it needs help and there is a gap (`traffic`:
    /// every car, `me` this one). `self_help`: its driver is getting it
    /// going by itself (no help needed meanwhile).
    #[allow(clippy::too_many_arguments)]
    pub fn step(&mut self, track: &Track, car: &Car, here: &Traffic, traffic: &[Traffic], me: usize, self_help: bool, dt: f64) -> Option<(f64, f64, f64)> {
        self.clock += dt;
        let speed = car.velocity.length();
        let st = track.stations()[track.station_index(here.s)];
        let forward = car.orientation.rotate(apex_core::math::Vec3::X);
        let heading = forward.x * st.tangent.x + forward.y * st.tangent.y;
        let beyond = here.offset.abs() - st.half_width;
        let grow = |t: &mut f64, on: bool| *t = if on && !self_help { *t + dt } else { 0.0 };
        grow(&mut self.stuck, speed < STUCK_SPEED);
        grow(&mut self.off, beyond > OFF_BY && speed < OFF_SPEED);
        grow(&mut self.wrong, heading < -0.5);
        if self.waiting.is_none() && self.clock > SETTLE && (self.stuck > STUCK_TIME || self.off > OFF_TIME || self.wrong > WRONG_TIME) {
            self.waiting = Some(self.clock);
            if trace::on() {
                let why = if self.stuck > STUCK_TIME {
                    "stuck"
                } else if self.off > OFF_TIME {
                    "off the track and slow"
                } else {
                    "the wrong way round"
                };
                trace::emit(me, trace::What::MarshalWait { why });
            }
        }
        let since = self.waiting?;
        let pose = rejoin(track, here.s, traffic, me)?;
        if trace::on() {
            let s = track.locate(apex_core::math::Vec3::new(pose.0, pose.1, 0.0), None).s;
            trace::emit(me, trace::What::MarshalReset { s, waited: self.clock - since });
        }
        self.waiting = None;
        self.stuck = 0.0;
        self.off = 0.0;
        self.wrong = 0.0;
        self.rescues += 1;
        Some(pose)
    }
}

/// Where a car at `s` on the lap goes back on `track`: the centreline at
/// `s` or up to 200 m behind it, the first spot with no other car of
/// `traffic` within [`CLEAR`] and none coming up within [`APPROACH`]
/// behind it; None if there is no such spot now.
pub fn rejoin(track: &Track, s: f64, traffic: &[Traffic], me: usize) -> Option<(f64, f64, f64)> {
    let len = track.length();
    let spot_ok = |spot: f64| {
        traffic.iter().enumerate().all(|(j, t)| {
            if j == me {
                return true;
            }
            // Where the other car is from the spot (ahead positive).
            let d = (t.s - spot + 0.5 * len).rem_euclid(len) - 0.5 * len;
            d.abs() > CLEAR && !(d < 0.0 && d > -APPROACH && t.speed > 2.0)
        })
    };
    let spot = (0..=20).map(|k| (s - 10.0 * f64::from(k)).rem_euclid(len)).find(|&x| spot_ok(x))?;
    let st = track.stations()[track.station_index(spot)];
    Some((st.centre.x, st.centre.y, st.tangent.y.atan2(st.tangent.x)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_core::math::Vec3;
    use std::path::Path;
    use std::sync::Arc;

    fn setup() -> (Arc<Track>, Car) {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Arc::new(Track::load(&data, "tracks/zandvoort.toml").unwrap());
        let def = apex_vehicle::CarDefinition::load(&data, "cars/ff1600_placeholder.toml").unwrap();
        let mut car = Car::new(def);
        car.set_surface(track.clone());
        (track, car)
    }

    /// A car stopped on the track for long enough is put back on the
    /// centreline facing along the lap, never in front of a car coming
    /// up (behind it instead), and right where it is once that car has
    /// gone by.
    #[test]
    fn a_stuck_car_rejoins_clear_of_the_traffic() {
        let (track, mut car) = setup();
        let st = track.stations()[200];
        car.place(st.centre.x, st.centre.y, st.tangent.y.atan2(st.tangent.x) + 2.5);
        let me = Traffic { s: st.s, offset: 0.0, speed: 0.0 };
        // Another car coming up 60 m behind at speed.
        let coming = Traffic { s: st.s - 60.0, offset: 0.0, speed: 40.0 };
        let mut m = Marshal::default();
        let mut placed = None;
        for _ in 0..(1000.0 * (SETTLE + STUCK_TIME + 1.0)) as usize {
            placed = placed.or(m.step(&track, &car, &me, &[me, coming], 0, false, 1e-3));
        }
        let (x, y, yaw) = placed.expect("rejoined");
        let loc = track.locate(Vec3::new(x, y, 0.0), None);
        assert!(loc.offset.abs() < 0.5);
        assert!(loc.s < coming.s - CLEAR, "rejoined at {:.0} m, in front of the car at {:.0} m", loc.s, coming.s);
        assert!((yaw - track.stations()[loc.index].tangent.y.atan2(track.stations()[loc.index].tangent.x)).abs() < 1e-9);
        // Stuck again with the road clear: right where it is.
        let mut m = Marshal::default();
        let mut placed = None;
        for _ in 0..(1000.0 * (SETTLE + STUCK_TIME + 1.0)) as usize {
            placed = placed.or(m.step(&track, &car, &me, &[me], 0, false, 1e-3));
        }
        let (x, y, _) = placed.expect("rejoined");
        assert!((track.locate(Vec3::new(x, y, 0.0), None).s - st.s).abs() < 1.0);
        // (The test never moves the car, so it is rescued again later.)
        assert!(m.rescues >= 1);
    }

    /// Nothing happens to a car driving along, nor in the first seconds.
    #[test]
    fn a_car_driving_on_is_left_alone() {
        let (track, mut car) = setup();
        let st = track.stations()[100];
        let yaw = st.tangent.y.atan2(st.tangent.x);
        car.place(st.centre.x, st.centre.y, yaw);
        let mut m = Marshal::default();
        // Standing still, but within the start's first seconds.
        let me = Traffic { s: st.s, offset: 0.0, speed: 0.0 };
        for _ in 0..(1000.0 * (SETTLE - 1.0)) as usize {
            assert!(m.step(&track, &car, &me, &[me], 0, false, 1e-3).is_none());
        }
        // Moving along the track.
        car.velocity = Vec3::new(yaw.cos(), yaw.sin(), 0.0) * 30.0;
        let moving = Traffic { speed: 30.0, ..me };
        for _ in 0..20_000 {
            assert!(m.step(&track, &car, &moving, &[moving], 0, false, 1e-3).is_none());
        }
        assert!(m.waiting.is_none());
        // Stuck the wrong way round, but its driver is turning it round.
        car.velocity = Vec3::ZERO;
        car.place(st.centre.x, st.centre.y, yaw + std::f64::consts::PI);
        for _ in 0..30_000 {
            assert!(m.step(&track, &car, &me, &[me], 0, true, 1e-3).is_none());
        }
        assert!(m.waiting.is_none());
    }
}
