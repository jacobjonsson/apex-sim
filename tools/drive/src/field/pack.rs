//! A pack of copies of one car round it, for tests of what a full field
//! looks like (`effects.rs`): each of the others is the car moved along the
//! track to a place in a two-abreast pack, rows ahead and behind it,
//! keeping its attitude to the track (pitch, roll, ride height, wheels).
//! Drawing only: since APE-24 the preview's field is simulated
//! (`field::Field`).

use crate::scene::{Snapshot, WheelState};
use apex_core::math::{Quat, Vec3};
use apex_track::Track;

/// Rows of the pack are this far apart along the track [m].
pub const ROW_GAP: f64 = 12.0;
/// The two cars of a row run this far either side of the centreline, or
/// 1 m inside the track's edges where it is narrower [m].
pub const ABREAST: f64 = 1.8;
/// The right-hand car of a row is this much further back (a staggered
/// grid) [m].
pub const STAGGER: f64 = 5.0;

/// The other cars' places in an `n`-car field, in the order they are
/// added: (row, side), rows ahead (+) and behind (-) the robot's
/// alternately, side +1 left, -1 right. The robot's own row stays empty.
pub fn slots(n: usize) -> Vec<(i32, f64)> {
    let mut out = Vec::with_capacity(n.saturating_sub(1));
    let mut k = 1;
    while out.len() + 1 < n {
        for row in [k, -k] {
            for side in [1.0, -1.0] {
                if out.len() + 1 < n {
                    out.push((row, side));
                }
            }
        }
        k += 1;
    }
    out
}

/// The track at distance `s` [m] and `offset` [m] left of the centreline:
/// a point on the drawn surface and the rotation from the track's frame
/// there (x along it, y left across it, z up from it: its heading, grade
/// and banking) to the world. Interpolated between stations, so a car
/// carried along it moves smoothly.
pub fn frame(track: &Track, s: f64, offset: f64) -> (Vec3, Quat) {
    let st = track.stations();
    let n = st.len();
    let len = track.length();
    let s = s.rem_euclid(len);
    // The station at or before s, and the next.
    let near = track.station_index(s);
    let i = if (s - st[near].s).rem_euclid(len) > 0.5 * len { (near + n - 1) % n } else { near };
    let (a, b) = (st[i], st[(i + 1) % n]);
    let span = (b.s - a.s).rem_euclid(len).max(1e-9);
    let f = ((s - a.s).rem_euclid(len) / span).clamp(0.0, 1.0);
    let centre = a.centre + (b.centre - a.centre) * f;
    let along = a.tangent * (1.0 - f) + b.tangent * f;
    let heading = along.y.atan2(along.x);
    let left = Vec3::new(-heading.sin(), heading.cos(), 0.0);
    let bank = a.bank + (b.bank - a.bank) * f;
    let run = (b.centre - a.centre).x.hypot((b.centre - a.centre).y).max(1e-9);
    let grade = (b.centre.z - a.centre.z) / run;
    let p = centre + left * offset;
    let z = track.render_surface(Vec3::new(p.x, p.y, p.z + 2.0)).map_or(p.z, |(h, _)| h);
    // Yaw, then nose up the grade (negative about y), then the left side
    // up the bank (positive about x).
    let q = Quat::from_axis_angle(Vec3::Z, heading) * Quat::from_axis_angle(Vec3::Y, -grade.atan()) * Quat::from_axis_angle(Vec3::X, bank);
    (Vec3::new(p.x, p.y, z), q)
}

/// The other `n - 1` cars of an `n`-car field round `robot`, appended to
/// `out` (cleared first). `hint`: the robot's last station, kept between
/// calls.
pub fn place(track: &Track, robot: &Snapshot, n: usize, hint: &mut Option<usize>, out: &mut Vec<Snapshot>) {
    out.clear();
    if n < 2 {
        return;
    }
    let loc = track.locate(robot.position, *hint);
    *hint = Some(loc.index);
    // The robot relative to the track under it.
    let (base, frame_r) = frame(track, loc.s, loc.offset);
    let attitude = frame_r.conjugate() * robot.orientation;
    let lift = frame_r.inverse_rotate(robot.position - base);
    for (row, side) in slots(n) {
        let s = loc.s + f64::from(row) * ROW_GAP - if side < 0.0 { STAGGER } else { 0.0 };
        let half = track.stations()[track.station_index(s)].half_width;
        let offset = side * ABREAST.min(half - 1.0).max(0.0);
        let (p, q) = frame(track, s, offset);
        // Robot's track frame to this car's.
        let moved = |v: Vec3| q.rotate(frame_r.inverse_rotate(v));
        let wheels = robot.wheels.map(|w| WheelState { contact: p + moved(w.contact - base), velocity: moved(w.velocity), ..w });
        // The robot's plank stays its own: a copied scrape would throw
        // the robot's sparks once per car.
        let plank = crate::scene::PlankScrape::default();
        out.push(Snapshot { position: p + q.rotate(lift), orientation: q * attitude, velocity: moved(robot.velocity), wheels, plank, ..*robot });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_track::{Material, TrackLibrary};
    use std::path::Path;

    fn track(id: &str) -> Track {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let lib = TrackLibrary::load(&data).unwrap();
        let entry = lib.tracks.iter().find(|t| t.id == id).unwrap();
        Track::load(&data, &entry.file).unwrap()
    }

    #[test]
    fn slots_fill_rows_ahead_and_behind_two_abreast() {
        assert!(slots(0).is_empty() && slots(1).is_empty());
        assert_eq!(slots(2), vec![(1, 1.0)]);
        let s = slots(24);
        assert_eq!(s.len(), 23);
        // Every place once; rows 1..6 ahead, -1..-6 behind; never row 0.
        for (i, a) in s.iter().enumerate() {
            assert!(a.0 != 0 && a.0.abs() <= 6);
            assert!(s[i + 1..].iter().all(|b| b != a), "{a:?} twice");
        }
        assert_eq!(s.iter().filter(|a| a.0 > 0).count(), 12);
    }

    /// Carried along the track, a car stays level with the surface, on the
    /// asphalt, heading along the track; the frame moves smoothly.
    #[test]
    fn the_track_frame_sits_on_the_surface_and_follows_it() {
        let t = track("zandvoort");
        let mut last: Option<(Vec3, Quat)> = None;
        let step = 0.25;
        let mut s = 0.0;
        while s < t.length() {
            let (p, q) = frame(&t, s, 0.0);
            let st = t.stations()[t.station_index(s)];
            let fwd = q.rotate(Vec3::X);
            assert!(fwd.x * st.tangent.x + fwd.y * st.tangent.y > 0.95, "s {s}: heading off the track");
            assert!(matches!(t.material_at(p + Vec3::Z * 0.01), Material::Asphalt | Material::Line), "s {s}: off the asphalt");
            if let Some((lp, lq)) = last {
                assert!((p - lp).length() < 2.0 * step, "s {s}: jumped {:.2} m", (p - lp).length());
                let turn = (lq.rotate(Vec3::X) - fwd).length();
                assert!(turn < 0.05, "s {s}: heading jumped {turn}");
            }
            last = Some((p, q));
            s += step;
        }
    }

    /// The field: each car on the track, at the robot's height above it,
    /// clear of the robot and of each other. On Zandvoort's back straight
    /// (s 2700 m), where the lap is level and runs straight.
    #[test]
    fn the_field_sits_round_the_robot() {
        let t = track("zandvoort");
        let (base, q) = frame(&t, 2700.0, 0.7);
        let mut robot = Snapshot {
            position: base + q.rotate(Vec3::new(0.0, 0.0, 0.31)),
            orientation: q * Quat::from_axis_angle(Vec3::Y, -0.01),
            velocity: q.rotate(Vec3::new(40.0, 0.5, 0.0)),
            ..Snapshot::default()
        };
        for (i, w) in robot.wheels.iter_mut().enumerate() {
            let corner = Vec3::new(if i < 2 { 1.2 } else { -1.3 }, if i % 2 == 0 { 0.7 } else { -0.7 }, -0.31);
            w.contact = robot.position + robot.orientation.rotate(corner);
            w.velocity = robot.velocity;
        }
        let (mut hint, mut field) = (None, Vec::new());
        place(&t, &robot, 24, &mut hint, &mut field);
        assert_eq!(field.len(), 23);
        assert!(hint.is_some());
        let mut all = field.clone();
        all.push(robot);
        for (i, car) in field.iter().enumerate() {
            let loc = t.locate(car.position, None);
            let (surface, tq) = frame(&t, loc.s, loc.offset);
            // Height above the track along its normal: the robot's.
            let up = tq.rotate(Vec3::Z);
            assert!(((car.position - surface).dot(up) - 0.31).abs() < 0.02, "car {i} at {:.3} m", (car.position - surface).dot(up));
            assert!(loc.offset.abs() <= ABREAST + 0.02, "car {i} {:.2} m off the centreline", loc.offset);
            // The robot's slight nose-down attitude, relative to the track.
            let pitch = (tq.conjugate() * car.orientation).rotate(Vec3::X).z;
            assert!((pitch - 0.01f64.sin()).abs() < 1e-4, "car {i}: pitch {pitch}");
            // Its wheels with it, under its corners, moving as it does.
            for (k, w) in car.wheels.iter().enumerate() {
                let local = car.orientation.inverse_rotate(w.contact - car.position);
                let want = robot.orientation.inverse_rotate(robot.wheels[k].contact - robot.position);
                assert!((local - want).length() < 0.05, "car {i} wheel {k}: {local:?}, not {want:?}");
                assert!((w.velocity - car.velocity).length() < 1e-9 && (car.velocity.length() - robot.velocity.length()).abs() < 1e-9);
            }
            assert!(car.velocity.dot(tq.rotate(Vec3::X)) > 39.0, "car {i} not moving along the track");
            for (j, other) in all.iter().enumerate() {
                if j != i {
                    assert!((car.position - other.position).length() > 3.0, "cars {i} and {j} overlap");
                }
            }
        }
    }
}
