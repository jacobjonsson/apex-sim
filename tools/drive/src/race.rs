//! A race session (APE-37): the cars on the grid, the start lights, N laps,
//! the chequered flag, the cool-down lap; who is where and how far apart.
//!
//! Every car is on the track's staggered grid (`Track::grid_slot`). The
//! session's clock runs from the first physics step:
//!
//! - **Grid**: [`GRID_TIME`] standing on the grid, the lights dark.
//! - **Lights**: a red column more every second, five in all, then held a
//!   while ([`HOLD_MIN`] to [`HOLD_MAX`], drawn from the race's seed, so a
//!   replay holds it as long) and out: the start. A car that has moved more
//!   than [`JUMP_DISTANCE`] off its slot before then jumped the start.
//! - **Race**: [`RaceSetup::laps`] laps. The robots hold on their brakes
//!   until the lights go out, then launch (`autopilot.rs`).
//! - **Finish**: once the leader has covered the laps the chequered flag
//!   is out: every car finishes as it next crosses the line, then drives a
//!   cool-down lap (the robots at a cruise).
//!
//! Where every car is comes from the cars' states after each step
//! (`autopilot::Traffic`, the board's), the same on every thread that
//! steps cars: each runs its own [`Director`] and they agree, so the race
//! replays exactly.

use crate::autopilot::{Autopilot, Traffic};
use crate::scenery::StartLights;

/// On the grid before the lights begin [s].
pub const GRID_TIME: f64 = 3.0;
/// The lights, once all five are lit, are held this long before they go
/// out [s], drawn from the race's seed.
pub const HOLD_MIN: f64 = 0.5;
pub const HOLD_MAX: f64 = 2.0;
/// Moving this far before the lights go out is a jump start [m].
pub const JUMP_DISTANCE: f64 = 0.5;
/// A robot that has finished drives its cool-down lap at this share of
/// its pace.
pub const COOL_DOWN: f64 = 0.6;

/// What race is run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RaceSetup {
    pub laps: u32,
    /// Varies the lights' hold.
    pub seed: u64,
}

impl RaceSetup {
    /// When the lights go out [s of the session].
    pub fn go(&self) -> f64 {
        let mut x = self.seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0x5EED;
        x ^= x >> 31;
        x = x.wrapping_mul(0xBF58_476D_1CE4_E5B9);
        x ^= x >> 27;
        let u = (x >> 11) as f64 / (1u64 << 53) as f64;
        GRID_TIME + 4.0 + HOLD_MIN + (HOLD_MAX - HOLD_MIN) * u
    }

    /// What the lights show at `t` [s of the session].
    pub fn lights(&self, t: f64) -> StartLights {
        if t < GRID_TIME || t >= self.go() {
            return StartLights::default();
        }
        StartLights { reds: (((t - GRID_TIME) / 1.0).floor() as usize + 1).min(5), green: false }
    }

    /// The race's length [m] on a lap of `length`.
    pub fn distance(&self, length: f64) -> f64 {
        f64::from(self.laps) * length
    }
}

/// Where the race is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Phase {
    #[default]
    Grid,
    Lights,
    Racing,
    /// The leader has finished: the chequered flag is out.
    Chequered,
    /// Every car has finished.
    Over,
}

/// One car in the race.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Entry {
    pub number: u32,
    /// Distance covered since the grid [m] (the line is at 0).
    pub progress: f64,
    /// Where it was on the lap at the last step [m].
    last_s: Option<f64>,
    /// Where it stood on the grid [m].
    grid: Option<f64>,
    pub jumped: bool,
    /// Laps completed and their times [s].
    pub laps: Vec<f64>,
    lap_start: Option<f64>,
    /// When it finished [s of the session] (at the line after the flag).
    pub finished: Option<f64>,
    /// The line it must reach to finish [m of progress] (set at the flag).
    finish_line: Option<f64>,
}

impl Entry {
    pub fn best(&self) -> Option<f64> {
        self.laps.iter().copied().reduce(f64::min)
    }
}

/// Runs the race from the cars' places: phases, positions, laps, finishes.
#[derive(Debug, Clone)]
pub struct Director {
    pub setup: RaceSetup,
    length: f64,
    /// Physics step [s] and steps taken.
    dt: f64,
    steps: u64,
    pub phase: Phase,
    pub entries: Vec<Entry>,
    /// Session time [s].
    pub time: f64,
    /// When the leader took the flag [s].
    pub chequered: Option<f64>,
    /// Events since last asked ("lights out", "#3 finished P2", ...).
    pub events: Vec<String>,
}

impl Director {
    /// A race of `setup` on a lap of `length` [m] for the cars `numbers`
    /// (in the traffic's order), stepped every `dt` [s].
    pub fn new(setup: RaceSetup, length: f64, numbers: &[u32], dt: f64) -> Self {
        Self {
            setup,
            length,
            dt,
            steps: 0,
            phase: Phase::Grid,
            entries: numbers.iter().map(|&number| Entry { number, ..Entry::default() }).collect(),
            time: 0.0,
            chequered: None,
            events: Vec::new(),
        }
    }

    /// One step, every car where `traffic` has it (none: the step's
    /// traffic was not to be had, only the clock runs on).
    pub fn step(&mut self, traffic: &[Traffic]) {
        self.steps += 1;
        self.time = self.steps as f64 * self.dt;
        let t = self.time;
        let length = self.length;
        let go = self.setup.go();
        let total = self.setup.distance(self.length);
        let was = self.phase;
        for (e, tr) in self.entries.iter_mut().zip(traffic) {
            // Distance covered: the grid behind the line (negative), then
            // every move along the lap.
            let before = e.progress;
            e.progress = match e.last_s {
                None if tr.s > 0.5 * length => tr.s - length,
                None => tr.s,
                Some(last) => e.progress + ((tr.s - last + 0.5 * length).rem_euclid(length) - 0.5 * length),
            };
            e.last_s = Some(tr.s);
            let grid = *e.grid.get_or_insert(e.progress);
            if t < go && (e.progress - grid).abs() > JUMP_DISTANCE && !e.jumped {
                e.jumped = true;
                self.events.push(format!("#{} jumped the start", e.number));
            }
            if e.finished.is_some() {
                continue;
            }
            // Over the line: a lap done (the first crossing starts lap 1).
            let line = |p: f64| (p / length).floor();
            if line(e.progress) > line(before) && t > go {
                if let Some(start) = e.lap_start {
                    e.laps.push(t - start);
                }
                e.lap_start = Some(t);
            }
            if let Some(f) = e.finish_line
                && e.progress >= f
            {
                e.finished = Some(t);
            } else if e.finish_line.is_none() && e.progress >= total {
                e.finished = Some(t);
            }
        }
        // The leader across the finish: the flag; everyone else finishes
        // at their next crossing of the line.
        if self.chequered.is_none() && self.entries.iter().any(|e| e.finished.is_some()) {
            self.chequered = Some(t);
            for e in &mut self.entries {
                if e.finished.is_none() {
                    e.finish_line = Some(((e.progress / length).floor() + 1.0) * length);
                }
            }
        }
        // Finishers in order, as they cross.
        let mut done: Vec<(f64, u32)> = self.entries.iter().filter_map(|e| e.finished.map(|f| (f, e.number))).collect();
        done.sort_by(|a, b| a.0.total_cmp(&b.0));
        self.phase = if t < GRID_TIME {
            Phase::Grid
        } else if t < go {
            Phase::Lights
        } else if self.entries.iter().all(|e| e.finished.is_some()) {
            Phase::Over
        } else if self.chequered.is_some() {
            Phase::Chequered
        } else {
            Phase::Racing
        };
        // News in the order it happened: the lights, the flag, who
        // finished, everyone home.
        if self.phase != was && self.phase == Phase::Racing {
            self.events.push("lights out".into());
        }
        if self.chequered == Some(t) {
            self.events.push(format!("chequered flag: #{} wins", done[0].1));
        }
        for e in &self.entries {
            if e.finished == Some(t) && self.chequered != Some(t) {
                let pos = done.iter().position(|d| d.1 == e.number).map_or(0, |p| p + 1);
                self.events.push(format!("#{} finished P{pos}", e.number));
            }
        }
        if self.phase != was && self.phase == Phase::Over {
            self.events.push("every car has finished".into());
        }
    }

    /// The order now: finished cars by when they finished, then the rest
    /// by distance covered; indices into the entries.
    pub fn order(&self) -> Vec<usize> {
        let mut order: Vec<usize> = (0..self.entries.len()).collect();
        order.sort_by(|&a, &b| {
            let (ea, eb) = (&self.entries[a], &self.entries[b]);
            match (ea.finished, eb.finished) {
                (Some(x), Some(y)) => x.total_cmp(&y),
                (Some(_), None) => std::cmp::Ordering::Less,
                (None, Some(_)) => std::cmp::Ordering::Greater,
                (None, None) => eb.progress.total_cmp(&ea.progress),
            }
        });
        order
    }

    /// The robot driving car `k`: on its brakes until the lights go out,
    /// at a cruise once it has finished.
    pub fn drive(&self, k: usize, pilot: &mut Autopilot) {
        pilot.hold = self.time < self.setup.go();
        pilot.cruise = self.entries.get(k).and_then(|e| e.finished).map(|_| COOL_DOWN);
    }

    /// The race as car `k` sees it now.
    pub fn view(&self, k: usize) -> RaceView {
        RaceView {
            phase: self.phase,
            time: self.time,
            go: self.setup.go(),
            lights: self.setup.lights(self.time),
            standing: self.standing(k),
            jumped: self.entries.get(k).is_some_and(|e| e.jumped),
        }
    }

    /// Done: every car has finished, or the flag has been out `grace` [s].
    pub fn done(&self, grace: f64) -> bool {
        self.phase == Phase::Over || self.chequered.is_some_and(|c| self.time > c + grace)
    }

    /// The classification so far, a line a car: "P1  #3  10 laps
    /// 15:02.345  best 1:28.901", the others' gap to the winner (time, or
    /// laps down), "jump start" where it jumped.
    pub fn results(&self) -> Vec<String> {
        let order = self.order();
        let go = self.setup.go();
        let winner = order.first().and_then(|&k| self.entries[k].finished);
        let leader_laps = order.first().map_or(0, |&k| self.entries[k].laps.len());
        order
            .iter()
            .enumerate()
            .map(|(p, &k)| {
                let e = &self.entries[k];
                let down = leader_laps.saturating_sub(e.laps.len());
                let time = match (e.finished, winner) {
                    (Some(f), Some(_)) if p == 0 => lap_text(f - go),
                    (Some(f), Some(w)) if down == 0 => format!("+{:.3}", f - w),
                    (Some(_), _) => format!("+{down} lap{}", if down == 1 { "" } else { "s" }),
                    (None, _) => "running".into(),
                };
                let best = e.best().map_or("--".into(), lap_text);
                let jumped = if e.jumped { "  jump start" } else { "" };
                format!("P{:<2} #{:<2} {:>2} laps {time:>10}  best {best}{jumped}", p + 1, e.number, e.laps.len())
            })
            .collect()
    }

    /// Car `k`'s race now: position (from 1), laps begun (0 before the
    /// line), the gap to the car ahead and behind [m of track], and
    /// whether the flag is out for it.
    pub fn standing(&self, k: usize) -> Standing {
        let order = self.order();
        let pos = order.iter().position(|&i| i == k).unwrap_or(0);
        let e = &self.entries[k];
        let gap = |other: Option<&usize>| other.map(|&i| (self.entries[i].progress - e.progress).abs());
        Standing {
            position: pos + 1,
            cars: self.entries.len(),
            lap: ((e.progress / self.length).floor() as i64 + 1).clamp(0, i64::from(self.setup.laps)) as u32,
            laps: self.setup.laps,
            ahead: if pos > 0 { gap(order.get(pos - 1)) } else { None },
            behind: gap(order.get(pos + 1)),
            finished: e.finished.is_some(),
            chequered: self.chequered.is_some(),
        }
    }
}

/// The race as the HUD and the start lights see it, for one car.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RaceView {
    pub phase: Phase,
    /// Session time [s] and when the lights went (go) out.
    pub time: f64,
    pub go: f64,
    pub lights: StartLights,
    pub standing: Standing,
    pub jumped: bool,
}

/// One car's race at a glance (the HUD's).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Standing {
    pub position: usize,
    pub cars: usize,
    /// The lap it is on (1 ..= laps; 0 on the grid).
    pub lap: u32,
    pub laps: u32,
    /// Track distance to the car ahead and behind [m].
    pub ahead: Option<f64>,
    pub behind: Option<f64>,
    pub finished: bool,
    pub chequered: bool,
}

/// "1:28.901".
fn lap_text(t: f64) -> String {
    format!("{}:{:06.3}", (t / 60.0).floor(), t % 60.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_lights_come_on_one_a_second_and_go_out_after_a_hold() {
        let r = RaceSetup { laps: 3, seed: 7 };
        let go = r.go();
        assert!((GRID_TIME + 4.0 + HOLD_MIN..=GRID_TIME + 4.0 + HOLD_MAX).contains(&go));
        assert_eq!(r.lights(GRID_TIME - 0.1).reds, 0);
        assert_eq!(r.lights(GRID_TIME + 0.1).reds, 1);
        assert_eq!(r.lights(GRID_TIME + 2.5).reds, 3);
        assert_eq!(r.lights(GRID_TIME + 4.2).reds, 5);
        assert_eq!(r.lights(go - 1e-6).reds, 5);
        assert_eq!(r.lights(go).reds, 0);
        // The hold varies with the seed, the same for the same seed.
        assert_eq!(RaceSetup { laps: 3, seed: 7 }.go(), go);
        assert!((1..20).map(|s| RaceSetup { laps: 3, seed: s }.go()).any(|g| (g - go).abs() > 0.2));
    }

    /// Three cars round a 1000 m lap: positions follow distance, the
    /// first to cover the laps takes the flag and the others finish as
    /// they next cross the line; a car that crept forward on the grid
    /// jumped the start.
    #[test]
    fn a_race_runs_from_lights_to_flag() {
        let setup = RaceSetup { laps: 2, seed: 1 };
        let mut d = Director::new(setup, 1000.0, &[1, 2, 3], 0.01);
        let go = setup.go();
        let dt = 0.01;
        // Grid 10 m apart behind the line.
        let mut p = [-15.0, -25.0, -35.0];
        let speeds = [40.0, 39.0, 18.0];
        let mut t = 0.0;
        while d.phase != Phase::Over && t < 200.0 {
            t += dt;
            for k in 0..3 {
                if t > go {
                    p[k] += speeds[k] * dt;
                } else if k == 2 && t > go - 1.0 {
                    // Car 3 creeps.
                    p[k] += 1.0 * dt;
                }
            }
            let traffic: Vec<Traffic> = p.iter().map(|&x| Traffic { s: x.rem_euclid(1000.0), ..Traffic::default() }).collect();
            d.step(&traffic);
        }
        assert_eq!(d.phase, Phase::Over);
        let order: Vec<u32> = d.order().iter().map(|&k| d.entries[k].number).collect();
        assert_eq!(order, vec![1, 2, 3]);
        assert!(d.entries[2].jumped && !d.entries[0].jumped);
        // Car 1 covered 2 laps; car 3, a lap down, finished at its next line.
        assert_eq!(d.entries[0].laps.len(), 2);
        assert!(d.entries[2].progress < 2000.0 && d.entries[2].finished.is_some());
        assert!((d.entries[0].laps[1] - 1000.0 / 40.0).abs() < 0.05);
        assert!(d.events.iter().any(|e| e == "chequered flag: #1 wins"));
        let s = d.standing(1);
        assert_eq!((s.position, s.cars, s.finished), (2, 3, true));
        let r = d.results();
        assert!(r[0].starts_with("P1  #1   2 laps") && r[2].contains("+1 lap") && r[2].ends_with("jump start"), "{r:#?}");
    }
}
