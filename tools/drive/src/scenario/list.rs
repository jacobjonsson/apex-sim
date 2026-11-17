//! The scenarios, each with its set-up, its checks and its numbers side by
//! side. Car 0 is the car in focus (a robot, or scripted at first), cars
//! 1.. the field's robots; the trace calls them c0, c1, ...

use super::world::{Setup, World};
use super::{AnyResult, Check, Param, Params, Run, Scenario, Site};
use crate::race::RaceSetup;
use crate::trace::What;
use apex_vehicle::Controls;
use std::sync::Arc;

pub static ALL: [Scenario; 5] = [TWO_CAR_PASS, STANDING_START_12, BARRIER_HIT_25, SIDE_CONTACT, SPIN_RECOVERY];

/// A number in [-1, 1) from `seed` and `k`; 0 for seed 1 (the scenario as
/// described).
fn jitter(seed: u64, k: u64) -> f64 {
    if seed == 1 {
        return 0.0;
    }
    let mut x = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ k.wrapping_mul(0xC2B2_AE3D_27D4_EB4F);
    x ^= x >> 33;
    x = x.wrapping_mul(0xFF51_AFD7_ED55_8CCD);
    x ^= x >> 33;
    2.0 * ((x >> 11) as f64 / (1u64 << 53) as f64) - 1.0
}

/// Car-to-car contact episodes between cars `a` and `b` (either order).
fn touches(run: &Run, a: u32, b: u32) -> Vec<(f64, u32, u32, f64, f64, f64)> {
    run.contacts().into_iter().filter(|c| (c.1, c.2) == (a, b) || (c.1, c.2) == (b, a)).collect()
}

fn no_contact(run: &Run) -> Result<String, String> {
    let c = run.contacts();
    match c.first() {
        None => Ok("none".into()),
        Some(first) => Err(format!("{} touches, the first c{}-c{} at {:.2} s ({:.0} N s)", c.len(), first.1, first.2, first.0 - first.3, first.4)),
    }
}

// ------------------------------------------------------------- two_car_pass

/// A slower robot ahead, a faster one close behind, coming up to a long
/// straight: the faster car presses until the slower one makes room
/// (APE-33), and goes by. At Zandvoort the back straight into the Hans
/// Ernst chicane (300 m): on the main straight into Tarzan (560 m, the
/// longest) the slower car makes room in time in only about half the
/// seeds (APE-348).
pub const TWO_CAR_PASS: Scenario = Scenario {
    name: "two_car_pass",
    about: "c1 (slow_g) ahead, c0 (fast_g) gap m behind, both on the line `lead` m before Zandvoort's back straight (`straight`); c0 must get by",
    seeds: "the gap (+-4 m) and the slow car's pace (+-0.01 g)",
    track: "zandvoort",
    params: &[
        Param { key: "limit", default: 150.0, about: "time limit [s]" },
        Param { key: "slow_g", default: 1.0, about: "the car ahead's pace [g]" },
        Param { key: "fast_g", default: 1.1, about: "the car behind's pace [g]" },
        Param { key: "gap", default: 15.0, about: "start gap, centre to centre [m]" },
        Param { key: "lead", default: 1700.0, about: "start this far before the straight [m] (the robots make room only after 1500 m)" },
        Param { key: "straight", default: 1.0, about: "which straight, by length: 0 the longest (the main straight), 1 the next (the back straight)" },
        Param { key: "pass_by", default: 120.0, about: "the pass must be done by [s]" },
        Param { key: "after", default: 15.0, about: "run on after the pass [s]" },
    ],
    setup: two_car_pass_setup,
    watch: two_car_pass_watch,
    checks: &[
        Check { name: "c0 passes c1 in time", test: |r| {
            let by = r.params.get("pass_by");
            match r.mark("passed") {
                Some(t) if t <= by => Ok(format!("at {t:.1} s")),
                Some(t) => Err(format!("at {t:.1} s, after {by:.0} s")),
                None => Err(format!("never in {:.0} s; c1 made room {} times", r.t, r.named("room").count())),
            }
        } },
        Check { name: "no contact", test: no_contact },
        Check { name: "c0 pulls away", test: |r| {
            let lead = r.cars[0].lap_position - r.cars[1].lap_position;
            if r.mark("passed").is_some() && lead > 10.0 { Ok(format!("{lead:.0} m ahead")) } else { Err(format!("{lead:+.0} m")) }
        } },
    ],
    numbers: |r| {
        let room: Vec<String> = r.named("room").map(|e| format!("{:.1}", e.t)).collect();
        format!(
            "pass {}; room at [{}] s; waits {}; lead {:+.0} m",
            r.mark("passed").map_or("--".into(), |t| format!("{t:.1} s")),
            room.join(", "),
            r.named("room.wait").count(),
            r.cars[0].lap_position - r.cars[1].lap_position
        )
    },
};

fn two_car_pass_setup(site: &Arc<Site>, p: &Params, seed: u64) -> AnyResult<Setup> {
    let mut s = Setup::grid(site, 2, true, p);
    s.pace(0, p.get("fast_g"));
    s.pace(1, p.get("slow_g") + 0.01 * jitter(seed, 1));
    let straights = site.straights();
    let (straight, _) = straights[(p.get("straight").max(0.0) as usize).min(straights.len() - 1)];
    let ahead = straight - p.get("lead");
    let gap = p.get("gap") + 4.0 * jitter(seed, 2);
    // Both at the slower car's speed (the car behind gains on it anyway).
    s.place_on_line(1, ahead, 0.0, 1.0);
    let speed = s.car(1).velocity.length();
    s.place_on_line(0, ahead - gap, 0.0, 1.0);
    s.car(0).set_speed(speed);
    Ok(s)
}

fn two_car_pass_watch(w: &mut World) -> bool {
    if !w.marked("passed") && w.passes.iter().any(|&(_, i, j)| (i, j) == (0, 1)) {
        w.mark("passed");
    }
    w.mark_time("passed").is_some_and(|t| w.t > t + w.params.get("after"))
}

// --------------------------------------------------------- standing_start_12

/// Twelve robots, each its own driver, from Zandvoort's grid through
/// Tarzan, the Gerlachbocht and the Hugenholtzbocht: away cleanly, no
/// jumps, no touching.
pub const STANDING_START_12: Scenario = Scenario {
    name: "standing_start_12",
    about: "12 robots (field drivers, cold tires) race from Zandvoort's grid; all must reach turn 3 (the Hugenholtzbocht) without contact",
    seeds: "the start lights' hold and the grid order (who drives which slot)",
    track: "zandvoort",
    params: &[
        Param { key: "limit", default: 60.0, about: "time limit [s]" },
        Param { key: "cars", default: 12.0, about: "cars on the grid" },
        Param { key: "beyond", default: 30.0, about: "past turn 3's apex by this much counts [m]" },
    ],
    setup: |site, p, seed| {
        let n = p.get("cars").round().clamp(2.0, 30.0) as usize;
        let mut s = Setup::grid(site, n, false, p);
        // Seed 1: car k + 1 in slot k; else the numbers shuffled.
        let mut grid: Vec<u32> = (1..=n as u32).collect();
        if seed != 1 {
            for i in (1..n).rev() {
                let j = ((jitter(seed, 100 + i as u64) + 1.0) * 0.5 * (i + 1) as f64) as usize;
                grid.swap(i, j.min(i));
            }
        }
        s.drivers(&grid);
        s.race(RaceSetup::race(5, seed));
        Ok(s)
    },
    watch: |w| {
        let t3 = turn3(&w.site);
        w.value("turn 3", t3);
        let beyond = w.params.get("beyond");
        if (0..w.len()).any(|k| w.lap_position(k) > t3 + beyond) {
            w.mark("first past turn 3");
        }
        let past = (0..w.len()).all(|k| w.lap_position(k) > t3 + beyond);
        if past {
            w.mark("all past turn 3");
        }
        past
    },
    checks: &[
        Check { name: "all past turn 3", test: |r| match r.mark("all past turn 3") {
            Some(t) => Ok(format!("at {t:.1} s")),
            None => {
                let t3 = turn3_of(r);
                let behind: Vec<String> = r.cars.iter().enumerate().filter(|(_, c)| c.lap_position < t3).map(|(k, c)| format!("c{k} at {:.0} m", c.lap_position)).collect();
                Err(format!("not in {:.0} s: {}", r.t, behind.join(", ")))
            }
        } },
        Check { name: "no contact", test: no_contact },
        Check { name: "no jump start", test: |r| {
            let jumped: Vec<String> = r.events.iter().filter_map(|e| match &e.what { What::Race(t) if t.contains("jumped") => Some(t.clone()), _ => None }).collect();
            if jumped.is_empty() { Ok("none".into()) } else { Err(jumped.join("; ")) }
        } },
        Check { name: "nobody spins", test: |r| {
            let spins: Vec<String> = r.named("spin").map(|e| format!("c{} at {:.1} s", e.car, e.t)).collect();
            if spins.is_empty() { Ok("none".into()) } else { Err(spins.join(", ")) }
        } },
    ],
    numbers: |r| {
        format!(
            "turn 3 at {:.0} m; lights out {}; first past {}, all past {}; offs {}; spins {}",
            turn3_of(r),
            r.events.iter().find(|e| matches!(&e.what, What::Race(t) if t == "lights out")).map_or("--".into(), |e| format!("{:.1} s", e.t)),
            r.mark("first past turn 3").map_or("--".into(), |t| format!("{t:.1} s")),
            r.mark("all past turn 3").map_or("--".into(), |t| format!("{t:.1} s")),
            r.named("off").count(),
            r.named("spin").count()
        )
    },
};

/// Where turn 3's apex is on the lap [m] (the third bend from the line).
fn turn3(site: &Site) -> f64 {
    let c = site.corners();
    c.get(2).or(c.last()).map_or(site.track.length() * 0.3, |c| c.0)
}

fn turn3_of(r: &Run) -> f64 {
    r.value("turn 3").unwrap_or(0.0)
}

// ------------------------------------------------------------ barrier_hit_25

/// Coasting after a hit, under this speed is stopped [m/s] (as
/// `walls.rs`' barrier tests: the car rolls on slowly, no brakes).
const STOPPED: f64 = 3.0;

/// A car run straight on at a bend into the barrier, coasting: it must
/// stop, not sit in the barrier, not go through.
pub const BARRIER_HIT_25: Scenario = Scenario {
    name: "barrier_hit_25",
    about: "c0 alone, coasting at `speed` straight on from `run_up` m before one of Zandvoort's tight, flat bends into its barrier",
    seeds: "which bend (seed k: the k-th tightest of the bends under 50 m radius and 8 deg of banking; 7 at Zandvoort, seed 8 is seed 1's), so another barrier and angle",
    track: "zandvoort",
    params: &[
        Param { key: "limit", default: 8.0, about: "time limit [s]" },
        Param { key: "speed", default: 25.0, about: "speed at the start [m/s]" },
        Param { key: "run_up", default: 20.0, about: "start this far before the bend's tightest point [m]" },
        Param { key: "max_contact", default: 0.5, about: "longest the first hit may hold the car, head on [s] (longer as it is more glancing)" },
        Param { key: "max_out", default: 0.35, about: "leaves the barrier with at most this share of its closing speed (and what it had along the barrier)" },
    ],
    setup: |site, p, seed| {
        let mut s = Setup::grid(site, 1, true, p);
        // The tight bends (radius under 50 m), not steeply banked: on such a one
        // (Zandvoort's Hugenholtzbocht, 10 deg) the banking turns the car
        // along before it reaches the barrier, a glancing blow that keeps
        // most of its speed.
        let flat = |s: f64| site.track.stations()[site.track.station_index(s)].bank.abs() < 8f64.to_radians();
        let mut bends: Vec<(f64, f64)> = site.corners().into_iter().filter(|&(s, k)| k.abs() > 1.0 / 50.0 && flat(s)).collect();
        bends.sort_by(|a, b| b.1.abs().total_cmp(&a.1.abs()));
        let (apex, _) = bends.get((seed as usize - 1) % bends.len().max(1)).copied().ok_or("no bends")?;
        s.place(0, apex - p.get("run_up"), 0.0, 0.0, p.get("speed"));
        s.script(|_, _, _, _, _| Some(Controls::default()));
        Ok(s)
    },
    watch: |w| {
        if !w.marked("hit") && !w.contact.contacts.is_empty() {
            w.mark("hit");
        }
        if w.marked("hit") && !w.marked("stopped") && w.focus.velocity.length() < STOPPED {
            w.mark("stopped");
        }
        w.mark_time("stopped").is_some_and(|t| w.t > t + 1.0)
    },
    checks: &[
        Check { name: "hits the barrier", test: |r| match r.named("barrier").next() {
            Some(e) => Ok(format!("at {:.2} s", e.t)),
            None => Err("never".into()),
        } },
        // Run straight on through a gravel trap (APE-356), the car can meet
        // its barrier at a slant (where the trap's barrier angles out from
        // the track: Mastersbocht, 72 deg). The barrier must take the
        // closing speed; along it the car slides on. So a hit may last
        // longer as the closing part is less (max_contact over its share
        // of the speed, at most 4 times), and the speed out is judged
        // against what is left of the speed along the barrier and
        // max_out of the closing speed. Head on, both are as before.
        Check { name: "off it quickly", test: |r| {
            let max = r.params.get("max_contact");
            let share = r.events.iter().find_map(|e| match e.what { What::Barrier { speed, closing, .. } => Some((closing / speed.max(1e-6)).clamp(0.25, 1.0)), _ => None }).unwrap_or(1.0);
            let max = max / share;
            match r.events.iter().find_map(|e| match e.what { What::BarrierEnd { dur, speed, .. } => Some((dur, speed)), _ => None }) {
                Some((dur, speed)) if dur <= max => Ok(format!("{dur:.3} s, leaving at {speed:.1} m/s")),
                Some((dur, _)) => Err(format!("held {dur:.3} s (over {max:.2} s)")),
                None => Err("no hit".into()),
            }
        } },
        Check { name: "the barrier takes its speed", test: |r| {
            let max = r.params.get("max_out");
            let into = r.events.iter().find_map(|e| match e.what { What::Barrier { speed, closing, .. } => Some((speed, closing)), _ => None });
            let out = r.events.iter().find_map(|e| match e.what { What::BarrierEnd { speed, .. } => Some(speed), _ => None });
            match (into, out) {
                (Some((i, c)), Some(o)) => {
                    let along = (i * i - c * c).max(0.0).sqrt();
                    let allowed = along.hypot(max * c).max(max * i);
                    let text = format!("in at {i:.1} m/s ({c:.1} closing), out at {o:.1} m/s ({:.2}; up to {allowed:.1})", o / i);
                    if o <= allowed { Ok(text) } else { Err(text) }
                }
                _ => Err("no hit".into()),
            }
        } },
        Check { name: "upright, not through", test: |r| {
            let c = &r.cars[0];
            if c.upright && c.at.offset.abs() < 60.0 { Ok(format!("{:.1} m across", c.at.offset)) } else { Err(format!("upright {}, {:.1} m across", c.upright, c.at.offset)) }
        } },
    ],
    numbers: |r| match r.events.iter().find_map(|e| match e.what { What::Barrier { kind, speed, closing, angle, .. } => Some((kind, speed, closing, angle)), _ => None }) {
        Some((kind, speed, closing, angle)) => {
            let end = r.events.iter().find_map(|e| match e.what { What::BarrierEnd { dur, peak, speed, .. } => Some((dur, peak, speed)), _ => None });
            let (dur, peak, out) = end.unwrap_or((0.0, 0.0, 0.0));
            format!("{kind} at {speed:.1} m/s ({closing:.1} closing, {angle:.0} deg); held {dur:.3} s, peak {:.0} kN, out at {out:.1} m/s", peak / 1e3)
        }
        None => "no hit".into(),
    },
};

// -------------------------------------------------------------- side_contact

/// Two cars side by side on a straight; c0, scripted, swerves into the
/// robot c1 for a moment, then drives on: they must part cleanly and race
/// on.
pub const SIDE_CONTACT: Scenario = Scenario {
    name: "side_contact",
    about: "c0 (scripted) beside the robot c1 on Zandvoort's main straight, `into` m along it, `across` m apart at `speed`, swerves into it for steer_for s, then holds its lane (handover=1: its robot drives on)",
    seeds: "how far apart (+-0.25 m) and how hard it steers (+-3 deg)",
    track: "zandvoort",
    params: &[
        Param { key: "limit", default: 10.0, about: "time limit [s]" },
        Param { key: "speed", default: 30.0, about: "both cars' speed at the start [m/s]" },
        Param { key: "across", default: 2.4, about: "centre to centre across at the start [m]" },
        Param { key: "steer_deg", default: 15.0, about: "c0's steering-wheel angle towards c1 [deg]" },
        Param { key: "steer_for", default: 0.6, about: "c0 steers into c1 for this long, then its robot drives [s]" },
        Param { key: "max_touch", default: 0.3, about: "longest one touch may last [s]" },
        Param { key: "handover", default: 0.0, about: "1: c0's robot takes over after the swerve (0: c0 holds its lane)" },
        Param { key: "straight", default: 0.0, about: "which straight, by length: 0 the longest (the main straight), 1 the next (the back straight)" },
        Param { key: "into", default: 300.0, about: "this far into the straight [m]: past the main straight's kink, 40 m before the line" },
    ],
    setup: |site, p, seed| {
        let mut s = Setup::grid(site, 2, true, p);
        let straights = site.straights();
        let (straight, _) = straights[(p.get("straight").max(0.0) as usize).min(straights.len() - 1)];
        let at = straight + p.get("into");
        let st = site.track.stations()[site.track.station_index(at)];
        let (line, _) = site.line_at(at);
        // c0 on the side of c1 with more room.
        let side = if line < 0.0 { 1.0 } else { -1.0 };
        let across = p.get("across") + 0.25 * jitter(seed, 1);
        let c0 = (line + side * across).clamp(-st.half_width + 1.0, st.half_width - 1.0);
        let c1 = c0 - side * across;
        s.place(1, at, c1, 0.0, p.get("speed"));
        s.place(0, at, c0, 0.0, p.get("speed"));
        s.set_param("lane", c0);
        s.script(|t, car, track, traffic, p| {
            if t >= p.get("steer_for") {
                // Its lane again at its speed, or its robot drives.
                return (p.get("handover") == 0.0).then(|| hold_lane(car, track, p.get("lane"), p.get("speed")));
            }
            // Towards c1 (left positive).
            let toward = match (traffic.first(), traffic.get(1)) {
                (Some(me), Some(them)) => (them.offset - me.offset).signum(),
                _ => 0.0,
            };
            Some(Controls { steering_wheel_angle: toward * p.get("steer_deg").to_radians(), throttle: 0.3, ..Controls::default() })
        });
        Ok(s)
    },
    watch: |_| false,
    checks: &[
        Check { name: "they touch", test: |r| {
            let t = touches(r, 0, 1);
            if t.is_empty() { Err("never".into()) } else { Ok(format!("{} times", t.len())) }
        } },
        Check { name: "each touch brief", test: |r| {
            let max = r.params.get("max_touch");
            let worst = touches(r, 0, 1).iter().map(|c| c.3).fold(0.0, f64::max);
            if worst <= max { Ok(format!("longest {worst:.3} s")) } else { Err(format!("one held {worst:.3} s (over {max} s)")) }
        } },
        Check { name: "at most 2 touches", test: |r| {
            let n = touches(r, 0, 1).len();
            if n <= 2 { Ok(format!("{n}")) } else { Err(format!("{n}: they keep rubbing")) }
        } },
        Check { name: "both race on", test: |r| {
            let bad: Vec<String> = r.cars.iter().enumerate().filter(|(_, c)| !(c.upright && c.on_track && c.speed > 15.0)).map(|(k, c)| format!("c{k}: {:.1} m/s, upright {}, on track {}", c.speed, c.upright, c.on_track)).collect();
            if bad.is_empty() { Ok(format!("{:.0} / {:.0} m/s", r.cars[0].speed, r.cars[1].speed)) } else { Err(bad.join("; ")) }
        } },
    ],
    numbers: |r| {
        let first = r.events.iter().find_map(|e| match e.what { What::Contact { closing, mine, theirs, .. } => Some((e.t, closing, mine, theirs)), _ => None });
        let worst = touches(r, 0, 1).into_iter().fold((0.0f64, 0.0f64), |a, c| (a.0.max(c.4), a.1.max(c.5)));
        match first {
            Some((t, closing, mine, theirs)) => format!(
                "first at {t:.2} s, {}/{} closing {closing:.2} m/s; worst {:.0} N s, peak {:.1} kN; c1 moved over {}",
                crate::trace::part_name(mine),
                crate::trace::part_name(theirs),
                worst.0,
                worst.1 / 1e3,
                r.events.iter().filter(|e| e.car == 1 && e.name() == "alongside").count()
            ),
            None => "no touch".into(),
        }
    },
};

/// A scripted driver keeping `offset` [m] across the track at `speed`
/// [m/s]: pure pursuit on a point 15 m ahead on that line, the throttle
/// and brake on the speed error.
fn hold_lane(car: &apex_vehicle::Car, track: &apex_track::Track, offset: f64, speed: f64) -> Controls {
    let p = &car.definition().params;
    let loc = track.locate(car.position, None);
    let ahead = 15.0;
    let st = track.stations()[track.station_index((loc.s + ahead).rem_euclid(track.length()))];
    let target = st.centre + st.left * offset;
    let to = car.pose().inverse_transform_point(target);
    let alpha = to.y.atan2(to.x);
    let road_wheel = (2.0 * p.geometry.wheelbase * alpha.sin() / ahead).atan();
    let err = speed - car.body_velocity().x;
    Controls { steering_wheel_angle: p.steering.steering_wheel_for(road_wheel), throttle: (0.3 + 0.2 * err).clamp(0.0, 1.0), brake: (-0.2 * err).clamp(0.0, 1.0), clutch: None }
}

// ------------------------------------------------------------- spin_recovery

/// A robot sent sideways on a straight spins; two robots come up behind:
/// it must turn round under its own power (APE-234), wait for them, and
/// race on, nobody touching.
pub const SPIN_RECOVERY: Scenario = Scenario {
    name: "spin_recovery",
    about: "c0 sliding at `speed` along Zandvoort's main straight, `into` m along it, turned `yaw_deg` off it, ends up facing the wrong way; c1, c2 on the line 120 and 220 m behind",
    seeds: "the angle (+-25 deg) and which way",
    track: "zandvoort",
    params: &[
        Param { key: "limit", default: 60.0, about: "time limit [s]" },
        Param { key: "speed", default: 12.0, about: "c0's speed at the start [m/s]" },
        Param { key: "yaw_deg", default: 150.0, about: "c0 turned this far off the lap [deg]" },
        Param { key: "racing_by", default: 40.0, about: "racing again (10 m/s along the lap) by [s]" },
        Param { key: "straight", default: 0.0, about: "which straight, by length: 0 the longest (the main straight), 1 the next (the back straight)" },
        Param { key: "into", default: 60.0, about: "this far into the straight [m]" },
    ],
    setup: |site, p, seed| {
        let mut s = Setup::grid(site, 3, true, p);
        let straights = site.straights();
        let (straight, _) = straights[(p.get("straight").max(0.0) as usize).min(straights.len() - 1)];
        let at = straight + p.get("into");
        let (line, _) = site.line_at(at);
        let sign = if jitter(seed, 2) < 0.0 { -1.0 } else { 1.0 };
        let yaw = sign * (p.get("yaw_deg") + 25.0 * jitter(seed, 1)).to_radians();
        s.place(0, at, line, yaw, p.get("speed"));
        // Sliding: its velocity still along the lap.
        let st = site.track.stations()[site.track.station_index(at)];
        s.car(0).velocity = st.tangent * p.get("speed");
        s.place_on_line(1, at - 120.0, 0.0, 1.0);
        s.place_on_line(2, at - 220.0, 0.0, 1.0);
        Ok(s)
    },
    watch: |w| {
        // Driving forwards along the lap again.
        if w.t > 2.0 && !w.marked("racing again") && w.at(0).speed > 10.0 && w.focus.body_velocity().x > 10.0 && !w.pilot.self_help() {
            w.mark("racing again");
        }
        w.mark_time("racing again").is_some_and(|t| w.t > t + 5.0)
    },
    checks: &[
        Check { name: "c0 spins", test: |r| match r.named("spin").find(|e| e.car == 0) {
            Some(e) => Ok(format!("at {:.2} s", e.t)),
            None => Err("it never spun: the scenario did not happen".into()),
        } },
        Check { name: "racing again in time", test: |r| {
            let by = r.params.get("racing_by");
            match r.mark("racing again") {
                Some(t) if t <= by => Ok(format!("at {t:.1} s")),
                Some(t) => Err(format!("at {t:.1} s, after {by:.0} s")),
                None => Err(format!("not in {:.0} s", r.t)),
            }
        } },
        Check { name: "under its own power", test: |r| {
            if r.cars[0].rescues == 0 { Ok("no marshal".into()) } else { Err(format!("the marshal put it back {} times", r.cars[0].rescues)) }
        } },
        Check { name: "no contact", test: no_contact },
    ],
    numbers: |r| {
        let at = |name: &str| r.events.iter().find(|e| e.car == 0 && e.name() == name).map_or("--".into(), |e| format!("{:.1}", e.t));
        format!("recover {} s, turned {} s, go {} s, racing {}; others' follows {}", at("recover"), at("recover.turned"), at("recover.go"), r.mark("racing again").map_or("--".into(), |t| format!("{t:.1} s")), r.events.iter().filter(|e| e.car > 0 && e.name() == "follow").count())
    },
};
