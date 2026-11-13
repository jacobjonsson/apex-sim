//! **Track replay** (`ffb-replay track`): the logged session's line and
//! speed on the track it was driven on, with point-contact and enveloping
//! tires, to compare the steering-torque rumble on kerbs.
//!
//! Replaying the recorded steering open loop leaves the road within seconds
//! on a track, so here a path follower drives instead: pure pursuit on the
//! recorded line (track distance and offset), the recorded speed through
//! throttle and brake, and the recorded gear. The car rides the same kerbs
//! as the driver did, but the steering angle is the follower's, so compare
//! statistics, not samples. Spins, stops (under 4 m/s) and excursions past
//! `--max-offset` (default 7 m) are not a line to follow: there, wherever
//! the follower falls 3 m off the line for 0.5 s, and wherever the replayed
//! car itself spins or stalls (under 4 m/s forward), the car is put
//! back on the line at the next clean second of the recording, and the
//! first 1.5 s after each restart are left out of the statistics.
//!
//! `--lines` compares unpainted lines (grip 1, as before they had their own
//! material) with the track's painted-line grip instead, both enveloping;
//! `--wet W` sets the track's wetness for both runs.

use apex_core::math::Vec3;
use apex_track::{Material, Track};
use apex_vehicle::car::{FL, FR, RL, RR};
use apex_vehicle::{Car, CarDefinition, Controls};
use std::error::Error;
use std::fs;
use std::path::Path;
use std::sync::Arc;

type AnyResult<T> = Result<T, Box<dyn Error>>;

const DT: f64 = 1e-3;
/// Centred moving average for the "above ~10 Hz" part of the torque [steps].
const SHORT: usize = 20;

/// The recorded line, one row per logged sample.
pub struct Line {
    time: Vec<f64>,
    speed: Vec<f64>,
    gear: Vec<i32>,
    s: Vec<f64>,
    offset: Vec<f64>,
}

pub fn load_line(path: &Path) -> AnyResult<Line> {
    let text = fs::read_to_string(path).map_err(|e| format!("reading {}: {e}", path.display()))?;
    let mut lines = text.lines();
    let header: Vec<&str> = lines.next().ok_or("empty session file")?.split(',').collect();
    let col = |name: &str| header.iter().position(|h| h.starts_with(name)).ok_or(format!("no column {name}"));
    let (t, v, g, s, o) = (col("time")?, col("speed")?, col("gear")?, col("track_distance")?, col("track_offset")?);
    let mut line = Line { time: vec![], speed: vec![], gear: vec![], s: vec![], offset: vec![] };
    for row in lines {
        let x: Vec<f64> = row.split(',').map(|x| x.parse().unwrap_or(0.0)).collect();
        line.time.push(x[t]);
        line.speed.push(x[v] / 3.6);
        line.gear.push(x[g].round() as i32);
        line.s.push(x[s]);
        line.offset.push(x[o]);
    }
    Ok(line)
}

/// Rumble statistics for one tire model.
#[derive(Debug, Default, Clone, Copy)]
pub struct Rumble {
    /// Time with a front tire on a kerb [s], and in total [s].
    pub kerb_time: f64,
    /// Time with any tire's patch centre on a painted line [s], and the mean
    /// |rack torque| then [N m].
    pub line_time: f64,
    pub line_torque: f64,
    pub time: f64,
    /// Rack torque at the steering wheel, rms of its change per 1 ms step
    /// [N m]: on kerbs, elsewhere.
    pub kerb_step: f64,
    pub other_step: f64,
    /// Rack torque above ~10 Hz (less its centred 20 ms average), rms [N m]:
    /// on kerbs, elsewhere.
    pub kerb_ripple: f64,
    pub other_ripple: f64,
    /// Front loads above ~10 Hz, rms over both fronts on kerbs [N].
    pub kerb_load_ripple: f64,
    /// Peak front load [N] and peak |rack torque| [N m].
    pub peak_load: f64,
    pub peak_torque: f64,
    /// Mean |rack torque| [N m].
    pub mean_torque: f64,
    /// Times the car was put back on the line.
    pub restarts: usize,
    /// How well the follower held the recorded line: rms offset error [m].
    pub line_error: f64,
    /// Time with any corner on its bump stop [s]: with a front tire on a
    /// kerb, elsewhere; and with any corner at its droop limit.
    pub bump_time_kerb: f64,
    pub bump_time_other: f64,
    pub droop_time: f64,
    /// Peak bump-stop force [N].
    pub peak_stop: f64,
    /// Travel range [m] (min, max): fronts, rears.
    pub travel_front: (f64, f64),
    pub travel_rear: (f64, f64),
}

/// World position at track distance `s` and lateral `offset`.
fn on_track(track: &Track, s: f64, offset: f64) -> Vec3 {
    let st = track.stations();
    let n = st.len();
    let ds = track.length() / n as f64;
    let u = s.rem_euclid(track.length()) / ds;
    let i = u.floor() as usize % n;
    let f = u - u.floor();
    let (a, b) = (st[i], st[(i + 1) % n]);
    a.centre + (b.centre - a.centre) * f + (a.left + (b.left - a.left) * f) * offset
}

/// Distance from `from` forward to `to` along a closed track, in
/// (-length/2, length/2].
fn ahead(track: &Track, from: f64, to: f64) -> f64 {
    let l = track.length();
    let d = (to - from).rem_euclid(l);
    if d > 0.5 * l { d - l } else { d }
}

/// Samples at least this fast [m/s] and within `max_offset` of the
/// centreline are a line to follow; spins, stops and excursions are not.
const MIN_SPEED: f64 = 4.0;
/// Off the recorded line by more than this [m] for `LOST` steps: the
/// follower lost it (the driver held a slide it could not).
const LOST_BY: f64 = 3.0;
const LOST: usize = 500;
/// Steps left out of the statistics after a (re)start.
const QUIET: usize = 1500;

/// Replays `line` on `track` (see the module docs). Each time the
/// recording is not a line to follow, or the follower loses it, the car is
/// put back on the line at the next clean second of the recording.
pub fn replay(track: &Arc<Track>, def: &CarDefinition, line: &Line, max_offset: f64, enveloping: bool) -> Rumble {
    let len = line.time.len();
    let valid = |i: usize| line.speed[i] > MIN_SPEED && line.offset[i].abs() < max_offset;
    // Next sample from `from` that starts a clean second of recording.
    let clean_from = |from: usize| (from..len.saturating_sub(100)).find(|&j| (j..j + 100).all(valid));
    let sample_ahead = |from: usize, s: f64, distance: f64| {
        let mut q = from;
        while q + 1 < len && ahead(track, s, line.s[q]) < distance {
            q += 1;
        }
        q
    };

    let mut car = Car::new(def.clone());
    car.set_surface(track.clone());
    car.set_tire_enveloping(enveloping);
    let restart = |car: &mut Car, j: usize| {
        let at = on_track(track, line.s[j], line.offset[j]);
        let q = sample_ahead(j, line.s[j], 2.0);
        let to = on_track(track, line.s[q], line.offset[q]);
        car.place(at.x, at.y, (to.y - at.y).atan2(to.x - at.x));
        car.set_speed(line.speed[j]);
    };

    let p = &def.params;
    let patch = |i: usize| {
        let x = p.geometry.wheelbase * (1.0 - p.mass.weight_front);
        let y = 0.5 * p.geometry.track_front * if i == FL { 1.0 } else { -1.0 };
        Vec3::new(x, y, -p.mass.cg_height)
    };

    let mut r = Rumble::default();
    let (mut torques, mut loads) = ([0.0; SHORT], [[0.0; 2]; SHORT]);
    let (mut torque_sum, mut load_sum) = (0.0, [0.0; 2]);
    let (mut n_kerb, mut n_other, mut n_line) = (0usize, 0usize, 0usize);
    let (mut line_error, mut n_error) = (0.0, 0usize);
    let (mut prev_torque, mut steer, mut hint) = (0.0, 0.0, None);
    let (mut lost, mut quiet) = (0usize, QUIET);
    let mut step = 0usize;
    let Some(mut k) = clean_from(0) else { return r };
    restart(&mut car, k);
    loop {
        let speed = car.body_velocity().x.max(0.0);
        let loc = track.locate(car.position, hint);
        hint = Some(loc.index);
        // Progress: the last recorded sample not ahead of the car (never
        // more than 50 m behind it, so a lap later is not mistaken for now).
        while k + 1 < len && ahead(track, loc.s, line.s[k + 1]) <= 0.0 && ahead(track, loc.s, line.s[k + 1]) > -50.0 {
            k += 1;
        }
        if k + 1 >= len {
            break;
        }
        lost = if (loc.offset - line.offset[k]).abs() > LOST_BY { lost + 1 } else { 0 };
        // Spun or stalled while the recording drives on: not a line either.
        if quiet == 0 && speed < MIN_SPEED {
            lost = LOST + 1;
        }
        if !valid(k) || lost > LOST {
            let Some(j) = clean_from(k + 1) else { break };
            k = j;
            restart(&mut car, k);
            (steer, hint, lost, quiet) = (0.0, None, 0, QUIET);
            r.restarts += 1;
            continue;
        }

        // Pure pursuit on the recorded line, low-passed like the robot.
        let lookahead = 5.0 + 0.4 * speed;
        let q = sample_ahead(k, loc.s, lookahead);
        let target = on_track(track, line.s[q], line.offset[q]);
        let to = car.pose().inverse_transform_point(target);
        let alpha = to.y.atan2(to.x);
        let road_wheel = (2.0 * p.geometry.wheelbase * alpha.sin() / to.x.hypot(to.y).max(1.0)).atan();
        steer += (road_wheel * p.steering.ratio - steer) * (1.0 - (-DT / 0.03f64).exp());

        // The recorded speed a little ahead, so braking starts in time.
        let err = line.speed[sample_ahead(k, loc.s, 0.3 * speed)] - speed;
        let gear = car.drivetrain().gear();
        let want = line.gear[k].max(1);
        if gear < want {
            car.shift_up();
        } else if gear > want {
            car.shift_down();
        }
        let c = Controls {
            steering_wheel_angle: steer,
            throttle: err.clamp(0.0, 1.0),
            brake: (-0.5 * err).clamp(0.0, 1.0),
            clutch: None,
        };
        let out = car.step(&c, DT);

        let torque = out.steering_torque;
        let fz = [out.corners[FL].fz, out.corners[FR].fz];
        let slot = step % SHORT;
        torque_sum += torque - torques[slot];
        torques[slot] = torque;
        for (sum, (held, f)) in load_sum.iter_mut().zip(loads[slot].iter_mut().zip(fz)) {
            *sum += f - *held;
            *held = f;
        }
        step += 1;
        let change = (torque - prev_torque).powi(2);
        prev_torque = torque;
        if quiet > 0 {
            quiet -= 1;
            continue;
        }
        line_error += (loc.offset - line.offset[k]).powi(2);
        n_error += 1;
        let late = (step + SHORT / 2) % SHORT; // 10 steps back: the average's centre
        let ripple = (torques[late] - torque_sum / SHORT as f64).powi(2);
        let on_kerb = [FL, FR].iter().any(|&i| track.material_at(car.pose().transform_point(patch(i))) == Material::Kerb);
        if out.corners.iter().any(|c| track.material_at(c.contact) == Material::Line) {
            n_line += 1;
            r.line_torque += torque.abs();
        }
        if on_kerb {
            n_kerb += 1;
            r.kerb_step += change;
            r.kerb_ripple += ripple;
            for j in 0..2 {
                r.kerb_load_ripple += 0.5 * (loads[late][j] - load_sum[j] / SHORT as f64).powi(2);
            }
        } else {
            n_other += 1;
            r.other_step += change;
            r.other_ripple += ripple;
        }
        let stops = out.corners.map(|c| c.stop_force);
        if stops.iter().any(|&f| f > 0.0) {
            if on_kerb {
                r.bump_time_kerb += DT;
            } else {
                r.bump_time_other += DT;
            }
        }
        if stops.iter().any(|&f| f < 0.0) {
            r.droop_time += DT;
        }
        r.peak_stop = stops.iter().fold(r.peak_stop, |m, &f| m.max(f));
        for (range, corners) in [(&mut r.travel_front, [FL, FR]), (&mut r.travel_rear, [RL, RR])] {
            for i in corners {
                range.0 = range.0.min(out.corners[i].travel);
                range.1 = range.1.max(out.corners[i].travel);
            }
        }
        r.peak_load = r.peak_load.max(fz[0]).max(fz[1]);
        r.peak_torque = r.peak_torque.max(torque.abs());
        r.mean_torque += torque.abs();
    }
    let (nk, no) = (n_kerb.max(1) as f64, n_other.max(1) as f64);
    r.kerb_time = n_kerb as f64 * DT;
    r.line_time = n_line as f64 * DT;
    r.line_torque /= n_line.max(1) as f64;
    r.time = (n_kerb + n_other) as f64 * DT;
    r.kerb_step = (r.kerb_step / nk).sqrt();
    r.other_step = (r.other_step / no).sqrt();
    r.kerb_ripple = (r.kerb_ripple / nk).sqrt();
    r.other_ripple = (r.other_ripple / no).sqrt();
    r.kerb_load_ripple = (r.kerb_load_ripple / nk).sqrt();
    r.mean_torque /= (n_kerb + n_other).max(1) as f64;
    r.line_error = (line_error / n_error.max(1) as f64).sqrt();
    r
}

/// The car without its linkage, bump stops and droop limits: kinematics
/// linearised about ride height, linear springs both ways.
pub fn linear_suspension(def: &CarDefinition) -> CarDefinition {
    let mut d = def.clone();
    for axle in [&mut d.params.front, &mut d.params.rear] {
        (axle.linkage, axle.bump_stop, axle.droop_limit) = (None, None, None);
    }
    d
}

/// What a track replay compares.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Compare {
    /// Point contact against enveloping tires (the default).
    Contact,
    /// The linear suspension against the car file's, both enveloping.
    Suspension,
    /// Unpainted lines (grip 1) against the track's painted-line grip, both
    /// enveloping.
    Lines,
}

/// Track replay (see [`Compare`]); `wetness` overrides the track file's.
pub fn run(session: &Path, def: &CarDefinition, track_file: &str, max_offset: f64, compare: Compare, wetness: Option<f64>) -> AnyResult<()> {
    let mut loaded = Track::load(Path::new("data"), track_file)?;
    if let Some(w) = wetness {
        loaded.set_wetness(w);
    }
    let conditions = loaded.conditions();
    let track = Arc::new(loaded);
    let line = load_line(session)?;
    if line.time.len() < 200 {
        return Err("session too short".into());
    }
    println!(
        "track replay of {} ({:.0} s) on {}: following the recorded line where it is faster than {MIN_SPEED} m/s and within {max_offset} m of the centreline\n",
        session.display(),
        line.time[line.time.len() - 1] - line.time[0],
        track.name(),
    );
    println!("surface: painted lines {:.2} dry, wetness {:.2}
", conditions.line_grip, conditions.wetness);
    let (point, cams, heads) = match compare {
        Compare::Suspension => {
            let linear = replay(&track, &linear_suspension(def), &line, max_offset, true);
            (linear, replay(&track, def, &line, max_offset, true), ["linear", "car file"])
        }
        Compare::Lines => {
            let mut unpainted = Track::load(Path::new("data"), track_file)?;
            unpainted.set_conditions(apex_track::SurfaceConditions { line_grip: 1.0, ..conditions });
            let unpainted = Arc::new(unpainted);
            (replay(&unpainted, def, &line, max_offset, true), replay(&track, def, &line, max_offset, true), ["lines grip 1", "painted"])
        }
        Compare::Contact => {
            (replay(&track, def, &line, max_offset, false), replay(&track, def, &line, max_offset, true), ["point contact", "enveloping"])
        }
    };
    println!("rack torque at the steering wheel (N m) and front loads (N); kerb = a front tire on a kerb");
    println!("  {:<28} {:>13} {:>13}", "", heads[0], heads[1]);
    let row = |name: &str, a: f64, b: f64, digits: usize| {
        println!("  {name:<28} {a:>13.digits$} {b:>13.digits$}");
    };
    row("time replayed [s]", point.time, cams.time, 1);
    row("restarts on the line", point.restarts as f64, cams.restarts as f64, 0);
    row("line error rms [m]", point.line_error, cams.line_error, 2);
    row("time on kerbs [s]", point.kerb_time, cams.kerb_time, 1);
    row("time on painted lines [s]", point.line_time, cams.line_time, 2);
    row("on lines: mean |torque|", point.line_torque, cams.line_torque, 3);
    row("kerb: change per step rms", point.kerb_step, cams.kerb_step, 4);
    row("kerb: >10 Hz rms", point.kerb_ripple, cams.kerb_ripple, 3);
    row("kerb: front load >10 Hz rms", point.kerb_load_ripple, cams.kerb_load_ripple, 0);
    row("other: change per step rms", point.other_step, cams.other_step, 4);
    row("other: >10 Hz rms", point.other_ripple, cams.other_ripple, 3);
    row("mean |torque|", point.mean_torque, cams.mean_torque, 3);
    row("peak |torque|", point.peak_torque, cams.peak_torque, 2);
    row("peak front load", point.peak_load, cams.peak_load, 0);
    row("bump stops: on kerbs [s]", point.bump_time_kerb, cams.bump_time_kerb, 2);
    row("bump stops: elsewhere [s]", point.bump_time_other, cams.bump_time_other, 2);
    row("bump stop peak force [N]", point.peak_stop, cams.peak_stop, 0);
    row("at a droop limit [s]", point.droop_time, cams.droop_time, 2);
    row("front travel min [mm]", point.travel_front.0 * 1e3, cams.travel_front.0 * 1e3, 1);
    row("front travel max [mm]", point.travel_front.1 * 1e3, cams.travel_front.1 * 1e3, 1);
    row("rear travel min [mm]", point.travel_rear.0 * 1e3, cams.travel_rear.0 * 1e3, 1);
    row("rear travel max [mm]", point.travel_rear.1 * 1e3, cams.travel_rear.1 * 1e3, 1);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn on_track_and_ahead_agree_with_locate() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Track::load(&data, "tracks/apex_park.toml").expect("track");
        for (s, o) in [(10.0, 0.0), (500.3, 3.2), (1200.0, -4.5)] {
            let p = on_track(&track, s, o);
            let loc = track.locate(p, None);
            assert!(ahead(&track, s, loc.s).abs() < 0.05 && (loc.offset - o).abs() < 0.05, "{s} {o}: {loc:?}");
        }
        let l = track.length();
        assert!((ahead(&track, l - 1.0, 2.0) - 3.0).abs() < 1e-9);
        assert!((ahead(&track, 2.0, l - 1.0) + 3.0).abs() < 1e-9);
    }
}
