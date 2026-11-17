//! The track's barriers as walls a car can hit (APE-29): every solid
//! barrier of the scenery (`apex_track::Scenery`: mapped from OpenStreetMap
//! and measured in the LiDAR where the track has a scenery file, APE-357,
//! and the guard rails, tyre walls, pit wall and catch fences placed from
//! the track itself) cut into
//! `apex_vehicle::contact::Wall`s, one per segment of its polyline, as
//! thick, tall, hard and damped as what it is made of.
//!
//! Stiffness is per metre of overlap for one capsule against the slab, so
//! these set how far a hit goes in and how hard it peaks: into concrete
//! at 20 m/s, ~0.3 m and ~100 g; into tyres, about twice as deep at
//! two-thirds of the peak (`contact.rs`' tests). Against concrete the
//! overlap is the car crumpling and little comes back (it unloads at
//! 5 %); a rail, tyres and a fence give themselves and spring back more
//! (APE-191).

use apex_track::scenery::BarrierKind;
use apex_track::{Scenery, Track};
use apex_vehicle::contact::{Wall, WallMap};
use std::path::Path;

/// (half thickness [m], stiffness [N/m], damping [N s/m], friction,
/// unload): concrete's give is the car's crush and stays crushed; a rail,
/// tyres and a fence give themselves and spring back (APE-191).
fn answer(kind: BarrierKind) -> (f64, f64, f64, f64, f64) {
    match kind {
        BarrierKind::GuardRail => (0.15, 1.0e6, 4.0e3, 0.35, RAIL_UNLOAD),
        BarrierKind::TyreWall => (0.6, 2.0e5, 3.0e3, 0.6, TYRES_UNLOAD),
        BarrierKind::Wall => (0.15, 1.5e6, 5.0e3, 0.3, CONCRETE_UNLOAD),
        BarrierKind::PitWall => (0.2, 1.5e6, 5.0e3, 0.3, CONCRETE_UNLOAD),
        BarrierKind::CatchFence | BarrierKind::Fence => (0.05, 1.5e5, 5.0e3, 0.5, FENCE_UNLOAD),
    }
}

/// What a wall cut from a barrier is made of, from its numbers (for the
/// event trace, `trace.rs`): "guard_rail", "tyre_wall", "wall",
/// "pit_wall", "fence"; "barrier" if none matches.
pub fn kind_of(w: &Wall) -> &'static str {
    const KINDS: [(BarrierKind, &str); 5] = [
        (BarrierKind::GuardRail, "guard_rail"),
        (BarrierKind::TyreWall, "tyre_wall"),
        (BarrierKind::Wall, "wall"),
        (BarrierKind::PitWall, "pit_wall"),
        (BarrierKind::Fence, "fence"),
    ];
    KINDS
        .iter()
        .find(|(k, _)| {
            let (half, stiffness, damping, friction, unload) = answer(*k);
            (half, stiffness, damping, friction, unload) == (w.half_thickness, w.stiffness, w.damping, w.friction, w.unload)
        })
        .map_or("barrier", |(_, name)| name)
}

/// Concrete: the car's crush, as car against car. A rail, tyres and a
/// fence give back enough that a car is off them in 0.1-0.4 s, coming
/// back at 0.03-0.22 of its speed (`contact.rs` scratch sweep, APE-191;
/// the car used to sit in them up to 3 s); a rail less than its share,
/// as a hard hit bends it for good.
const CONCRETE_UNLOAD: f64 = 0.05;
const RAIL_UNLOAD: f64 = 0.15;
const TYRES_UNLOAD: f64 = 0.25;
const FENCE_UNLOAD: f64 = 0.2;

/// The walls of `scenery`'s barriers.
pub fn of_scenery(scenery: &Scenery) -> WallMap {
    let mut walls = Vec::new();
    // Only what a car can reach (APE-357): a fence behind a rail, or one
    // out in the dunes, is drawn but not hit.
    for b in scenery.barriers.iter().filter(|b| b.solid) {
        let (half_thickness, stiffness, damping, friction, unload) = answer(b.kind);
        for w in b.points.windows(2) {
            let (p, q) = (w[0], w[1]);
            walls.push(Wall {
                a: [p.x, p.y],
                b: [q.x, q.y],
                // From below the ground (a car's capsule can dip a little
                // into a dip) to the barrier's top.
                bottom: p.z.min(q.z) - 0.5,
                top: p.z.max(q.z) + b.kind.height(),
                half_thickness,
                stiffness,
                damping,
                friction,
                unload,
            });
        }
    }
    WallMap::new(walls)
}

/// The walls of the track `track_file` (relative to `data`), from its
/// scenery file if it has one and what is placed from the track itself.
pub fn of_track(data: &Path, track_file: &str, track: &Track) -> Result<WallMap, apex_track::TrackError> {
    let file = Scenery::load_file(data, track_file)?;
    Ok(of_scenery(&Scenery::build(track, &file)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_core::math::Vec3;
    use apex_track::TrackLibrary;
    use apex_vehicle::contact::{BodyState, ContactParams, ContactShape};
    use apex_vehicle::{Car, CarDefinition, Controls};

    fn data() -> std::path::PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    /// Every library track has barriers round it, none of them on the
    /// racing surface: a car on the centreline touches no wall anywhere
    /// round the lap.
    #[test]
    fn every_track_has_barriers_clear_of_the_track() {
        let lib = TrackLibrary::load(&data()).unwrap();
        let def = CarDefinition::load(&data(), "cars/ff1600_placeholder.toml").unwrap();
        let shape = ContactShape::new(&def);
        let params = ContactParams::default();
        for t in &lib.tracks {
            let track = Track::load(&data(), &t.file).unwrap();
            let walls = of_track(&data(), &t.file, &track).unwrap();
            assert!(walls.walls.len() > 100, "{}: {} walls", t.id, walls.walls.len());
            let mut ids = Vec::new();
            let mut on = Vec::new();
            for st in track.stations().iter().step_by(4) {
                let yaw = st.tangent.y.atan2(st.tangent.x);
                let body = BodyState { position: st.centre + Vec3::Z * 0.3, orientation: apex_core::math::Quat::from_axis_angle(Vec3::Z, yaw), ..BodyState::default() };
                on.clear();
                walls.forces(&shape, &body, &params, &mut ids, &mut on);
                assert!(on.is_empty(), "{}: a wall on the track at s = {:.0} m", t.id, st.s);
            }
        }
    }

    /// Only what a car can reach is hit (APE-357): Zandvoort's fences out
    /// in the dunes and behind its rails are drawn, not walls; its
    /// measured tyre walls, rails and concrete are.
    #[test]
    fn only_solid_barriers_are_walls() {
        let track = Track::load(&data(), "tracks/zandvoort.toml").unwrap();
        let file = Scenery::load_file(&data(), "tracks/zandvoort.toml").unwrap();
        let sc = Scenery::build(&track, &file);
        let segments = |solid: bool| sc.barriers.iter().filter(|b| b.solid == solid).map(|b| b.points.len() - 1).sum::<usize>();
        assert!(segments(false) > 100, "loose: {}", segments(false));
        let walls = of_scenery(&sc);
        assert_eq!(walls.walls.len(), segments(true));
        for kind in ["tyre_wall", "guard_rail", "wall", "pit_wall", "fence"] {
            assert!(walls.walls.iter().any(|w| kind_of(w) == kind), "no {kind}");
        }
        assert!(!sc.barriers.iter().any(|b| b.kind == BarrierKind::Fence && b.solid), "plain fences are all out of reach");
    }

    /// The whole chain as the physics loop runs it (APE-29, APE-30): a
    /// car aimed at 25 m/s at the barrier nearest Zandvoort's tightest bend
    /// (the Hans Ernst chicane), 20 deg off square from 15 m out, through
    /// `FocusContact`, stops; the hit kicks the steering (within its cap)
    /// and its impulse crunches in the car's sound. (Run straight on from
    /// the bend, the car crossed tens of metres of gravel and grass first
    /// and reached the barrier slowly, nose or tail first by chance: the
    /// cross-section profile's few centimetres, APE-358, turned it round.)
    /// The driver brakes once it touches: coasting on, it drifted off the
    /// wall at 2-6 m/s for seconds, and whether it was under 3 m/s at the
    /// end hung on centimetres of the track nearby (APE-366).
    ///
    /// The kick goes into the step with the tires' kingpin moments
    /// (APE-275, APE-277): the FF1600's rim gets the rack's torque, kick
    /// included, and its steering yields to it. With power steering the
    /// torque for the force feedback is never more than the rack's (what
    /// the rim would carry unassisted, kick included) nor against it.
    #[test]
    fn a_barrier_hit_shows_in_the_steering_and_the_sound() {
        barrier_hit("cars/ff1600_placeholder.toml");
    }

    fn barrier_hit(car_file: &str) {
        use crate::field::board::{FocusContact, MAX_KICK, Touch};
        let data = data();
        let track = std::sync::Arc::new(Track::load(&data, "tracks/zandvoort.toml").unwrap());
        let walls = std::sync::Arc::new(of_track(&data, "tracks/zandvoort.toml", &track).unwrap());
        let def = CarDefinition::load(&data, car_file).unwrap();
        let assisted = def.params.steering.assist.is_some();
        let st = track.stations();
        let k = (0..st.len()).max_by(|&a, &b| st[a].curvature.abs().total_cmp(&st[b].curvature.abs())).unwrap();
        // The nearest point of a wall to the bend's centre, and the way to it.
        let apex = st[k].centre;
        let near = |w: &apex_vehicle::contact::Wall| {
            let (dx, dy) = (w.b[0] - w.a[0], w.b[1] - w.a[1]);
            let t = (((apex.x - w.a[0]) * dx + (apex.y - w.a[1]) * dy) / (dx * dx + dy * dy).max(1e-12)).clamp(0.0, 1.0);
            Vec3::new(w.a[0] + t * dx, w.a[1] + t * dy, 0.0)
        };
        let flat = |p: Vec3| Vec3::new(p.x - apex.x, p.y - apex.y, 0.0).length();
        let hit = walls.walls.iter().map(near).min_by(|a, b| flat(*a).total_cmp(&flat(*b))).unwrap();
        let yaw = (hit.y - apex.y).atan2(hit.x - apex.x) + 20f64.to_radians();
        let start = hit - Vec3::new(yaw.cos(), yaw.sin(), 0.0) * 15.0;
        let touch = Touch { shape: std::sync::Arc::new(ContactShape::new(&def)), params: ContactParams::default(), walls: Some(walls) };
        let mut contact = FocusContact::new(None, touch, track.clone());
        let mut car = Car::new(def);
        car.set_surface(track.clone());
        car.place(start.x, start.y, yaw);
        car.velocity = Vec3::new(yaw.cos(), yaw.sin(), 0.0) * 25.0;
        let (mut kick, mut impulse, mut frames) = (0.0f64, 0.0, Vec::new());
        // The biggest kick's step: the rack's torque and the rim's.
        let mut at_kick = (0.0f64, 0.0f64);
        let mut stats = (0usize, 0.0f64, 0.0f64, 0.0f64, 0.0f64);
        let mut frame = apex_audio::AudioFrame { stalled: true, ..Default::default() };
        // The driver stands on the brake once the car touches the wall.
        let mut controls = Controls::default();
        for step in 0..5000 {
            contact.before_step(&mut car);
            let out = car.step(&controls, 1e-3);
            contact.after_step(&car);
            let k = out.kick_torque;
            if assisted {
                // Never more than unassisted, never reversed: the safety
                // of a direct-drive wheel.
                assert!(out.steering_torque.abs() <= out.rack_torque.abs() && out.steering_torque * out.rack_torque >= 0.0, "{car_file}: rim {} against rack {}", out.steering_torque, out.rack_torque);
                assert_eq!(out.steering_torque, out.rack_torque - out.assist_torque);
            } else {
                // Unassisted: the rim gets the rack's torque, kick included.
                assert_eq!(out.steering_torque, out.rack_torque);
            }
            if k != 0.0 {
                stats.0 += 1;
                stats.1 += k.abs() * 1e-3;
                stats.2 = stats.2.max(out.steering_torque.abs());
                stats.3 = stats.3.max(out.rack_torque.abs());
            }
            stats.4 = stats.4.max(out.corners[0].rack_yield.abs().max(out.corners[1].rack_yield.abs()));
            if k.abs() > kick {
                kick = k.abs();
                at_kick = (out.rack_torque, out.steering_torque);
            }
            let (i, scrape) = contact.impulse_and_scrape(&car, 1e-3);
            impulse += i;
            if impulse > 0.0 {
                controls.brake = 1.0;
            }
            frame.impacts += i;
            frame.scrape = scrape;
            if step % 10 == 9 {
                frames.push(frame);
            }
        }
        eprintln!(
            "{car_file}: kick on {} steps, {:.3} N m s in all; on them peak rim {:.2} N m, rack {:.2} N m; rack yield up to {:.3} mm",
            stats.0,
            stats.1,
            stats.2,
            stats.3,
            stats.4 * 1e3
        );
        assert!(car.velocity.length() < 3.0, "still at {:.1} m/s", car.velocity.length());
        assert!(impulse > 2000.0, "impulse {impulse:.0} N s");
        assert!(kick > 0.5 && kick <= MAX_KICK + 1e-9, "steering kick {kick:.2} N m");
        if assisted {
            // The motor takes its share of the hit.
            assert!(at_kick.1.abs() < at_kick.0.abs(), "{car_file}: rim {:.2} against rack {:.2}", at_kick.1, at_kick.0);
        }
        // The hit is the loudest moment of the run's sound.
        let mut synth = apex_audio::Synth::new(48_000.0);
        let mut blocks = Vec::new();
        let mut buf = vec![0.0f32; 960];
        for f in &frames {
            synth.render(f, &mut buf);
            blocks.push((buf.iter().map(|v| v * v).sum::<f32>() / buf.len() as f32).sqrt());
        }
        let (loudest, first) = blocks.iter().enumerate().fold((0.0f32, 0), |(m, i), (k, &v)| if v > m { (v, k) } else { (m, i) });
        let quiet = blocks[..20].iter().copied().fold(0.0f32, f32::max);
        assert!(loudest > 10.0 * quiet.max(1e-4) && loudest > 0.02, "crunch {loudest} vs before {quiet}");
        eprintln!(
            "{car_file}: barrier hit: impulse {impulse:.0} N s, steering kick {kick:.2} N m (rack {:.2}, rim {:.2}), crunch at {:.2} s ({loudest:.3} rms)",
            at_kick.0,
            at_kick.1,
            first as f64 * 0.01
        );
    }

    /// A car leaving Zandvoort at speed where it bends ends against a
    /// barrier, stopped, upright, not through it.
    #[test]
    fn a_car_off_the_track_is_stopped_by_a_barrier() {
        let data = data();
        let track = std::sync::Arc::new(Track::load(&data, "tracks/zandvoort.toml").unwrap());
        let walls = of_track(&data, "tracks/zandvoort.toml", &track).unwrap();
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").unwrap();
        let shape = ContactShape::new(&def);
        let params = ContactParams::default();
        // The tightest bend: straight on at 25 m/s from its entry.
        let st = track.stations();
        let k = (0..st.len()).max_by(|&a, &b| st[a].curvature.abs().total_cmp(&st[b].curvature.abs())).unwrap();
        let entry = st[(k + st.len() - 15) % st.len()];
        let mut car = Car::new(def.clone());
        car.set_surface(track.clone());
        let yaw = entry.tangent.y.atan2(entry.tangent.x);
        car.place(entry.centre.x, entry.centre.y, yaw);
        car.velocity = Vec3::new(yaw.cos(), yaw.sin(), 0.0) * 25.0;
        let (mut ids, mut on) = (Vec::new(), Vec::new());
        let mut hit = false;
        for _ in 0..6000 {
            on.clear();
            walls.forces(&shape, &BodyState::of(&car), &params, &mut ids, &mut on);
            hit |= !on.is_empty();
            let (f, m) = apex_vehicle::contact::resultant(&on, car.position);
            car.apply_external(f, m);
            car.step(&Controls { brake: 0.0, ..Controls::default() }, 1e-3);
        }
        assert!(hit, "never reached a barrier");
        assert!(car.velocity.length() < 3.0, "still at {:.1} m/s", car.velocity.length());
        assert!(car.orientation.rotate(Vec3::Z).z > 0.5, "upside down");
        let loc = track.locate(car.position, None);
        assert!(loc.offset.abs() < 60.0, "went through: {:.0} m off", loc.offset);
    }
}
