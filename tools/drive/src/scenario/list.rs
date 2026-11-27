use super::Scenario;
use super::world::Setup;
use super::{Check, Param};
use crate::trace::What;
use apex_vehicle::Controls;

pub static ALL: [Scenario; 2] = [BARRIER_HIT_25, SPIN_RECOVERY];

pub fn jitter(seed: u64, k: u64) -> f64 {
    if seed == 1 {
        return 0.0;
    }
    let mut x = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ k.wrapping_mul(0xC2B2_AE3D_27D4_EB4F);
    x ^= x >> 33;
    x = x.wrapping_mul(0xFF51_AFD7_ED55_8CCD);
    x ^= x >> 33;
    2.0 * ((x >> 11) as f64 / (1u64 << 53) as f64) - 1.0
}

const STOPPED: f64 = 3.0;

pub const BARRIER_HIT_25: Scenario = Scenario {
    name: "barrier_hit_25",
    about: "c0 alone, coasting at `speed` straight on from `run_up` m before one of Zandvoort's tight, flat bends into its barrier",
    seeds: "which bend (seed k: the k-th tightest of the bends under 50 m radius and 8 deg of banking; 7 at Zandvoort, seed 8 is seed 1's), so another barrier and angle",
    track: "zandvoort",
    params: &[
        Param { key: "limit", default: 8.0, about: "time limit [s]" },
        Param { key: "speed", default: 25.0, about: "speed at the start [m/s]" },
        Param { key: "run_up", default: 20.0, about: "start this far before the bend's tightest point [m]" },
        Param { key: "max_contact", default: 0.5, about: "longest the first hit may hold the car [s]" },
        Param { key: "max_out", default: 0.35, about: "comes back off the barrier, across it, at most this share of its closing speed into it" },
    ],
    setup: |site, p, seed| {
        let mut s = Setup::new(site, true, p);
        let flat = |s: f64| site.track.stations()[site.track.station_index(s)].bank.abs() < 8f64.to_radians();
        let mut bends: Vec<(f64, f64)> = site.corners().into_iter().filter(|&(s, k)| k.abs() > 1.0 / 50.0 && flat(s)).collect();
        bends.sort_by(|a, b| b.1.abs().total_cmp(&a.1.abs()));
        let (apex, _) = bends.get((seed as usize - 1) % bends.len().max(1)).copied().ok_or("no bends")?;
        s.place(apex - p.get("run_up"), 0.0, 0.0, p.get("speed"));
        s.script(|_| Some(Controls::default()));
        Ok(s)
    },
    watch: |w| {
        if !w.marked("hit") && !w.barriers.contacts.is_empty() {
            w.mark("hit");
        }
        if w.marked("hit") && !w.marked("stopped") && w.focus.state.velocity.length() < STOPPED {
            w.mark("stopped");
        }
        w.mark_time("stopped").is_some_and(|t| w.t > t + 1.0)
    },
    checks: &[
        Check { name: "hits the barrier", test: |r| match r.named("barrier").next() {
            Some(e) => Ok(format!("at {:.2} s", e.t)),
            None => Err("never".into()),
        } },
        Check { name: "off it quickly", test: |r| {
            let max = r.params.get("max_contact");
            match r.events.iter().find_map(|e| match e.what { What::BarrierEnd { dur, speed, .. } => Some((dur, speed)), _ => None }) {
                Some((dur, speed)) if dur <= max => Ok(format!("{dur:.3} s, leaving at {speed:.1} m/s")),
                Some((dur, _)) => Err(format!("held {dur:.3} s (over {max} s)")),
                None => Err("no hit".into()),
            }
        } },
        Check { name: "the barrier takes its speed", test: |r| {
            let max = r.params.get("max_out");
            let into = r.events.iter().find_map(|e| match e.what { What::Barrier { speed, closing, .. } => Some((speed, closing)), _ => None });
            let out = r.events.iter().find_map(|e| match e.what { What::BarrierEnd { speed, away, .. } => Some((speed, away)), _ => None });
            match (into, out) {
                (Some((_, closing)), Some((_, away))) if away > max * closing => {
                    Err(format!("into it at {closing:.1} m/s, back off it at {away:.1} m/s ({:.2}, over {max})", away / closing))
                }
                (Some((speed, _)), Some((out, _))) if out > speed => Err(format!("in at {speed:.1} m/s, out faster at {out:.1} m/s")),
                (Some((speed, closing)), Some((out, away))) => {
                    Ok(format!("into it at {closing:.1} m/s, back off it at {away:.1} m/s ({:.2}); in at {speed:.1} m/s, out at {out:.1} m/s", away / closing))
                }
                _ => Err("no hit".into()),
            }
        } },
        Check { name: "upright, not through", test: |r| {
            let Some(c) = &r.end else { return Err("it never ran".into()) };
            if c.upright && c.at.offset.abs() < 60.0 { Ok(format!("{:.1} m across", c.at.offset)) } else { Err(format!("upright {}, {:.1} m across", c.upright, c.at.offset)) }
        } },
    ],
    numbers: |r| match r.events.iter().find_map(|e| match e.what { What::Barrier { kind, speed, closing, angle, .. } => Some((kind, speed, closing, angle)), _ => None }) {
        Some((kind, speed, closing, angle)) => {
            let end = r.events.iter().find_map(|e| match e.what { What::BarrierEnd { dur, peak, speed, away, .. } => Some((dur, peak, speed, away)), _ => None });
            let (dur, peak, out, away) = end.unwrap_or((0.0, 0.0, 0.0, 0.0));
            format!("{kind} at {speed:.1} m/s ({closing:.1} closing, {angle:.0} deg); held {dur:.3} s, peak {:.0} kN, out at {out:.1} m/s ({away:.1} away)", peak / 1e3)
        }
        None => "no hit".into(),
    },
    spec: None,
};

pub const SPIN_RECOVERY: Scenario = Scenario {
    name: "spin_recovery",
    about: "c0 sliding at `speed` along Zandvoort's main straight, `into` m along it, turned `yaw_deg` off it, ends up facing the wrong way",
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
        let mut s = Setup::new(site, true, p);
        let straights = site.straights();
        let (straight, _) = straights[(p.get("straight").max(0.0) as usize).min(straights.len() - 1)];
        let at = straight + p.get("into");
        let (line, _) = site.line_at(at);
        let sign = if jitter(seed, 2) < 0.0 { -1.0 } else { 1.0 };
        let yaw = sign * (p.get("yaw_deg") + 25.0 * jitter(seed, 1)).to_radians();
        s.place(at, line, yaw, p.get("speed"));
        let st = site.track.stations()[site.track.station_index(at)];
        s.focus.state.velocity = st.tangent * p.get("speed");
        Ok(s)
    },
    watch: |w| {
        if w.t > 2.0 && !w.marked("racing again") && w.at().speed > 10.0 && w.focus.body_velocity().x > 10.0 && !w.pilot.self_help() {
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
            match &r.end {
                Some(c) if c.rescues == 0 => Ok("no marshal".into()),
                Some(c) => Err(format!("the marshal put it back {} times", c.rescues)),
                None => Err("it never ran".into()),
            }
        } },
    ],
    numbers: |r| {
        let at = |name: &str| r.events.iter().find(|e| e.car == 0 && e.name() == name).map_or("--".into(), |e| format!("{:.1}", e.t));
        format!("recover {} s, turned {} s, go {} s, racing {}", at("recover"), at("recover.turned"), at("recover.go"), r.mark("racing again").map_or("--".into(), |t| format!("{t:.1} s")))
    },
    spec: None,
};
