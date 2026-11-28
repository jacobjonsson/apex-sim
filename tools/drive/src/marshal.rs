use apex_core::fmath::PortableMath;
use crate::autopilot::OnTrack;
use crate::trace;
use apex_track::Track;
use apex_vehicle::Car;

pub const STUCK_SPEED: f64 = 1.0;
pub const STUCK_TIME: f64 = 5.0;
pub const OFF_BY: f64 = 3.0;
pub const OFF_SPEED: f64 = 6.0;
pub const OFF_TIME: f64 = 3.0;
pub const WRONG_TIME: f64 = 3.0;
pub const OVER_TIME: f64 = 2.0;
pub const SETTLE: f64 = 10.0;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Marshal {
    clock: f64,
    stuck: f64,
    off: f64,
    wrong: f64,
    over: f64,
    pub waiting: Option<f64>,
    pub rescues: u32,
}

impl Marshal {
    pub fn step(&mut self, track: &Track, car: &Car, here: &OnTrack, self_help: bool, dt: f64) -> Option<(f64, f64, f64)> {
        self.clock += dt;
        let speed = car.state.velocity.length();
        let st = track.stations()[track.station_index(here.s)];
        let forward = car.state.orientation.rotate(apex_core::math::Vec3::X);
        let heading = forward.x * st.tangent.x + forward.y * st.tangent.y;
        let beyond = here.offset.abs() - st.half_width;
        let grow = |t: &mut f64, on: bool| *t = if on && !self_help { *t + dt } else { 0.0 };
        grow(&mut self.stuck, speed < STUCK_SPEED);
        grow(&mut self.off, beyond > OFF_BY && speed < OFF_SPEED);
        grow(&mut self.wrong, heading < -0.5);
        self.over = if !car.upright() && speed < OFF_SPEED { self.over + dt } else { 0.0 };
        let turned_over = self.over > OVER_TIME;
        if self.waiting.is_none() && (turned_over || self.clock > SETTLE && (self.stuck > STUCK_TIME || self.off > OFF_TIME || self.wrong > WRONG_TIME)) {
            self.waiting = Some(self.clock);
            if trace::on() {
                let why = if turned_over {
                    "turned over"
                } else if self.stuck > STUCK_TIME {
                    "stuck"
                } else if self.off > OFF_TIME {
                    "off the track and slow"
                } else {
                    "the wrong way round"
                };
                trace::emit(0, trace::What::MarshalWait { why });
            }
        }
        let since = self.waiting?;
        let pose = rejoin(track, here.s);
        if trace::on() {
            let s = track.locate(apex_core::math::Vec3::new(pose.0, pose.1, 0.0), None).s;
            trace::emit(0, trace::What::MarshalReset { s, waited: self.clock - since });
        }
        self.waiting = None;
        self.stuck = 0.0;
        self.off = 0.0;
        self.wrong = 0.0;
        self.over = 0.0;
        self.rescues += 1;
        Some(pose)
    }
}

pub fn rejoin(track: &Track, s: f64) -> (f64, f64, f64) {
    let st = track.stations()[track.station_index(s.rem_euclid(track.length()))];
    (st.centre.x, st.centre.y, st.tangent.y.patan2(st.tangent.x))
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

    #[test]
    fn a_stuck_car_is_put_back_where_it_is() {
        let (track, mut car) = setup();
        let st = track.stations()[200];
        car.place(st.centre.x, st.centre.y, st.tangent.y.patan2(st.tangent.x) + 2.5);
        let me = OnTrack { s: st.s, offset: 0.0, speed: 0.0 };
        let mut m = Marshal::default();
        let mut placed = None;
        for _ in 0..(1000.0 * (SETTLE + STUCK_TIME + 1.0)) as usize {
            placed = placed.or(m.step(&track, &car, &me, false, 1e-3));
        }
        let (x, y, yaw) = placed.expect("rejoined");
        let loc = track.locate(Vec3::new(x, y, 0.0), None);
        assert!(loc.offset.abs() < 0.5);
        assert!((loc.s - st.s).abs() < 1.0);
        assert!((yaw - track.stations()[loc.index].tangent.y.patan2(track.stations()[loc.index].tangent.x)).abs() < 1e-9);
        assert!(m.rescues >= 1);
    }

    #[test]
    fn a_car_on_its_roof_is_put_back_at_once_even_while_the_robot_tries() {
        let (track, mut car) = setup();
        let st = track.stations()[200];
        car.place(st.centre.x, st.centre.y, st.tangent.y.patan2(st.tangent.x));
        car.state.orientation = car.state.orientation * apex_core::math::Quat::from_axis_angle(Vec3::X, std::f64::consts::PI);
        let me = OnTrack { s: st.s, offset: 0.0, speed: 0.0 };
        let mut m = Marshal::default();
        let steps = (1000.0 * (OVER_TIME + 0.1)) as usize;
        let placed = (0..steps).find_map(|_| m.step(&track, &car, &me, true, 1e-3));
        assert!(placed.is_some(), "rejoined within {OVER_TIME} s of turning over, before the {SETTLE} s settle");
        assert_eq!(m.rescues, 1);
    }

    #[test]
    fn a_car_driving_on_is_left_alone() {
        let (track, mut car) = setup();
        let st = track.stations()[100];
        let yaw = st.tangent.y.patan2(st.tangent.x);
        car.place(st.centre.x, st.centre.y, yaw);
        let mut m = Marshal::default();
        let me = OnTrack { s: st.s, offset: 0.0, speed: 0.0 };
        for _ in 0..(1000.0 * (SETTLE - 1.0)) as usize {
            assert!(m.step(&track, &car, &me, false, 1e-3).is_none());
        }
        car.state.velocity = Vec3::new(yaw.pcos(), yaw.psin(), 0.0) * 30.0;
        let moving = OnTrack { speed: 30.0, ..me };
        for _ in 0..20_000 {
            assert!(m.step(&track, &car, &moving, false, 1e-3).is_none());
        }
        assert!(m.waiting.is_none());
        car.state.velocity = Vec3::ZERO;
        car.place(st.centre.x, st.centre.y, yaw + std::f64::consts::PI);
        for _ in 0..30_000 {
            assert!(m.step(&track, &car, &me, true, 1e-3).is_none());
        }
        assert!(m.waiting.is_none());
    }
}
