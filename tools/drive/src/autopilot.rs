//! A simple robot driver for `drive preview` and `drive lap`: follows the
//! track centreline (pure pursuit), slows for bends, shifts by rpm.
//!
//! It is a test harness, not an AI opponent: it drives well inside the
//! car's limits so a lap exercises the whole surface pipeline (elevation,
//! banking, kerbs on the inside of tight bends) without drama.

use apex_track::Track;
use apex_vehicle::{Car, CarOutput, Controls, GRAVITY};

#[derive(Debug, Clone, Default)]
pub struct Autopilot {
    hint: Option<usize>,
    /// Smoothed steering-wheel angle [rad].
    steer: f64,
    /// Lateral acceleration it plans corners for [m/s^2].
    pub corner_accel: f64,
    pub max_speed: f64,
    /// Follow a line this far left of the centreline [m] (negative: right).
    pub offset: f64,
}

impl Autopilot {
    pub fn new() -> Self {
        Self { hint: None, steer: 0.0, corner_accel: 0.8 * GRAVITY, max_speed: 45.0, offset: 0.0 }
    }

    pub fn reset(&mut self) {
        self.hint = None;
        self.steer = 0.0;
    }

    /// Controls for the next step of length `dt` [s].
    pub fn controls(&mut self, track: &Track, car: &mut Car, last: &CarOutput, dt: f64) -> Controls {
        let speed = car.body_velocity().x.max(0.0);
        let loc = track.locate(car.position, self.hint);
        self.hint = Some(loc.index);
        let stations = track.stations();
        let n = stations.len();
        let ds = track.length() / n as f64;
        let ahead = |metres: f64| stations[(loc.index + (metres / ds).round() as usize) % n];

        // Steering: pure pursuit on a point ahead on the line, interpolated
        // between stations, low-passed like a human hand (~60 ms).
        let lookahead = 8.0 + 0.6 * speed;
        let s = loc.s + lookahead;
        let i = (s / ds).floor();
        let frac = s / ds - i;
        let (a, b) = (stations[i as usize % n], stations[(i as usize + 1) % n]);
        let target = a.centre + (b.centre - a.centre) * frac + (a.left + (b.left - a.left) * frac) * self.offset;
        let to = car.orientation.conjugate().rotate(target - car.position);
        let alpha = to.y.atan2(to.x);
        let p = &car.definition().params;
        let road_wheel = (2.0 * p.geometry.wheelbase * alpha.sin() / lookahead).atan();
        self.steer += (road_wheel * p.steering.ratio - self.steer) * (1.0 - (-dt / 0.06).exp());
        let steering_wheel_angle = self.steer;

        // Speed: the slowest corner within braking distance sets the target.
        let decel = 0.8 * GRAVITY;
        let horizon = speed * speed / (2.0 * decel) + 30.0;
        let mut target_speed = self.max_speed;
        let mut d = 0.0;
        while d < horizon {
            let k = ahead(d).curvature.abs().max(1e-4);
            let corner = (self.corner_accel / k).sqrt();
            // Speed we may carry here and still slow to `corner` by distance d.
            target_speed = target_speed.min((corner * corner + 2.0 * decel * d).sqrt());
            d += 2.0;
        }
        let err = target_speed - speed;
        let throttle = (0.4 * err).clamp(0.0, 1.0);
        let brake = (-0.25 * err).clamp(0.0, 1.0);

        let dt = &last.drivetrain;
        if dt.gear > 0 && dt.rpm > 6300.0 && throttle > 0.5 {
            car.shift_up();
        } else if dt.gear > 1 && dt.rpm < 3000.0 {
            car.shift_down();
        }
        Controls { steering_wheel_angle, throttle, brake, clutch: None }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_track::LapTimer;
    use apex_vehicle::CarDefinition;
    use std::path::Path;
    use std::sync::Arc;

    /// The robot laps the bundled track: the car, surface queries, kerbs,
    /// elevation and banking all work together without leaving the road.
    #[test]
    fn robot_laps_the_bundled_track() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Arc::new(Track::load(&data, "tracks/apex_park.toml").expect("track"));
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
        while timer.laps.is_empty() && t < 200.0 {
            let c = pilot.controls(&track, &mut car, &out, dt);
            out = car.step(&c, dt);
            t += dt;
            let loc = track.locate(car.position, hint);
            hint = Some(loc.index);
            worst = worst.max(loc.offset.abs());
            timer.update(&track, car.position, t);
        }
        let lap = timer.laps.first().copied().expect("completed a lap");
        // ~1.9 km at a cautious 0.8 g: between 60 and 85 s.
        assert!((60.0..85.0).contains(&lap), "lap {lap:.2} s");
        assert!(worst < 3.0, "strayed {worst:.1} m from the centreline");
    }
}

#[cfg(test)]
mod kerb_tests {
    use super::*;
    use apex_track::LapTimer;
    use apex_vehicle::CarDefinition;
    use std::path::Path;
    use std::sync::Arc;

    /// Peaks over a lap following a line `offset` m left of the centreline.
    #[derive(Debug)]
    struct Peaks {
        /// Front-left load [N].
        load: f64,
        /// Front-left load averaged over 60 ms [N]: what is left once the
        /// wheel-hop (19 Hz) and kerb-ridge (30-60 Hz) ripple is smoothed out.
        slow_load: f64,
        /// Column torque magnitude [N m].
        torque: f64,
    }

    fn lap_peaks(offset: f64) -> Peaks {
        const WINDOW: usize = 60; // steps of 1 ms
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Arc::new(Track::load(&data, "tracks/apex_park.toml").expect("track"));
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car");
        let mut car = Car::new(def);
        car.set_surface(track.clone());
        let (x, y, yaw) = track.start_position();
        car.place(x, y, yaw);
        let mut pilot = Autopilot::new();
        pilot.offset = offset;
        pilot.corner_accel = 0.5 * GRAVITY;
        let mut out = CarOutput::default();
        let mut timer = LapTimer::new();
        let mut peaks = Peaks { load: 0.0, slow_load: 0.0, torque: 0.0 };
        let (mut recent, mut sum) = ([0.0; WINDOW], 0.0);
        let mut step = 0;
        let mut t = 0.0;
        while timer.laps.is_empty() && t < 300.0 {
            let c = pilot.controls(&track, &mut car, &out, 1e-3);
            out = car.step(&c, 1e-3);
            t += 1e-3;
            timer.update(&track, car.position, t);
            let fz = out.corners[0].fz;
            sum += fz - recent[step % WINDOW];
            recent[step % WINDOW] = fz;
            step += 1;
            if t > 1.0 {
                peaks.load = peaks.load.max(fz);
                peaks.slow_load = peaks.slow_load.max(sum / WINDOW as f64);
                peaks.torque = peaks.torque.max(out.steering_torque.abs());
            }
        }
        assert!(!timer.laps.is_empty(), "no lap at offset {offset}");
        peaks
    }

    /// Riding the left kerbs (and the grass edge where there are none) is
    /// felt, but kerb ends and edges are ramps, not walls: point contact
    /// would turn a square step into a load spike and a kick in the wheel.
    /// The ends and edges are judged on the slow load. The ridges ripple it
    /// on top, much as on a real car: the unsprung mass (hop at ~19 Hz)
    /// cannot follow 30-60 Hz ridges, so the tire takes them, and the wheel
    /// skips from ridge to ridge at speed.
    #[test]
    fn kerbs_are_felt_but_do_not_spike() {
        let centre = lap_peaks(0.0);
        let kerb = lap_peaks(4.6);
        assert!(kerb.load > 1.1 * centre.load, "kerbs not felt: {kerb:?} vs {centre:?}");
        assert!(kerb.slow_load < 1.8 * centre.slow_load, "kerb load spike: {kerb:?} vs {centre:?}");
        assert!(kerb.load < 2.2 * centre.load, "kerb ridge ripple too big: {kerb:?} vs {centre:?}");
        assert!(kerb.torque < 1.4 * centre.torque, "kerb torque spike: {kerb:?} vs {centre:?}");
    }
}

#[cfg(test)]
mod limit_tests {
    use super::*;
    use apex_track::LapTimer;
    use apex_vehicle::CarDefinition;
    use apex_vehicle::car::FL;
    use std::path::Path;
    use std::sync::Arc;

    /// A lap near the grip limit (1.1 g planned) is smooth in the wheel and
    /// keeps the lightly loaded inside front on the road. Faceted track
    /// normals used to make it rumble here and bounce that wheel off the
    /// ground ~20 times a lap (seen on hardware).
    #[test]
    fn near_limit_lap_is_smooth() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Arc::new(Track::load(&data, "tracks/apex_park.toml").expect("track"));
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car");
        let mut car = Car::new(def);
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
            timer.update(&track, car.position, t);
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
        assert!(rms < 0.03, "column torque changes {rms:.3} N m per step (rumble)");
        assert_eq!(lift_offs, 0, "inside front bounced off the road");
    }
}
