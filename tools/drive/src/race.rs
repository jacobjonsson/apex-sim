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
//! **Qualifying** (APE-39) runs on the same director: no lights, the cars
//! leave the grid one by one ([`RELEASE_GAP`] apart, the front first) and
//! lap for [`RaceSetup::qualifying`] seconds; then the flag is out and each
//! car finishes as it next crosses the line. A lap counts when the car's
//! centre stayed within [`LIMITS`] of the track's edge (all four wheels
//! off is beyond it); the best lap that counts orders the field, and
//! [`Director::grid`] is the grid it sets for the race.
//!
//! Where every car is comes from the cars' states after each step
//! (`autopilot::Traffic`, the board's), the same on every thread that
//! steps cars: each runs its own [`Director`] and they agree, so the race
//! replays exactly.

use crate::autopilot::{Autopilot, Flag, Traffic};
use crate::scenery::StartLights;
use std::sync::Arc;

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
/// Timing marks along the lap this far apart [m]: when each car last
/// passed each, for the time gaps between cars.
pub const MARK: f64 = 10.0;
/// A car is alongside when its centre is within this distance along the
/// track [m] and between these distances across [m] (a car's length and
/// more; beside, not behind).
pub const ALONGSIDE_ALONG: f64 = 5.5;
pub const ALONGSIDE_ACROSS: [f64; 2] = [0.8, 4.5];
/// Rows of the standings tower: everyone in a field this size, else the
/// first [`TOWER_TOP`] and the cars round you.
pub const TOWER_ROWS: usize = 12;
pub const TOWER_TOP: usize = 3;
/// Rows of the results screen.
pub const RESULT_ROWS: usize = 20;
/// Flags and penalties (APE-40). A car is stopped when slower than
/// [`STOPPED_SPEED`] [m/s] along the track while racing (not finished),
/// from [`STOPPED_AFTER`] s after the start; the yellow flag is out from
/// [`YELLOW_BEFORE`] m before it to [`YELLOW_AFTER`] m past it.
pub const STOPPED_SPEED: f64 = 5.0;
pub const STOPPED_AFTER: f64 = 5.0;
pub const YELLOW_BEFORE: f64 = 250.0;
pub const YELLOW_AFTER: f64 = 30.0;
/// The blue flag: a car a lap or more ahead (further round the race) is
/// this close behind [s at its speed].
pub const BLUE_TIME: f64 = 1.5;
/// Track limits in a race: every time beyond [`LIMITS`] is a strike; the
/// first [`WARNINGS`] are warnings (the last of them the black and white
/// flag), each after that a [`PENALTY`] s time penalty. A jump start is
/// [`PENALTY`] s too.
pub const WARNINGS: u32 = 3;
pub const PENALTY: f64 = 5.0;
/// Back within this far of the edge [m] before a new excursion counts.
pub const LIMITS_BACK: f64 = 0.3;

/// Qualifying: the cars leave the grid this far apart [s].
pub const RELEASE_GAP: f64 = 2.0;
/// A lap does not count once the car's centre is this far beyond the
/// track's edge [m]: half a car's track and a little more, all four wheels
/// off.
pub const LIMITS: f64 = 0.9;

/// What session is run: a race, or qualifying.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RaceSetup {
    pub laps: u32,
    /// Varies the lights' hold.
    pub seed: u64,
    /// Qualifying: its length [s] (0: a race).
    pub qualifying: u32,
}

impl RaceSetup {
    /// A race of `laps` laps.
    pub fn race(laps: u32, seed: u64) -> Self {
        Self { laps, seed, qualifying: 0 }
    }

    /// Qualifying for `seconds`.
    pub fn qualifying(seconds: u32) -> Self {
        Self { laps: 0, seed: 0, qualifying: seconds }
    }

    pub fn is_qualifying(&self) -> bool {
        self.qualifying > 0
    }

    /// When the lights go out [s of the session] (qualifying: at once).
    pub fn go(&self) -> f64 {
        if self.is_qualifying() {
            return 0.0;
        }
        let mut x = self.seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0x5EED;
        x ^= x >> 31;
        x = x.wrapping_mul(0xBF58_476D_1CE4_E5B9);
        x ^= x >> 27;
        let u = (x >> 11) as f64 / (1u64 << 53) as f64;
        GRID_TIME + 4.0 + HOLD_MIN + (HOLD_MAX - HOLD_MIN) * u
    }

    /// What the lights show at `t` [s of the session].
    pub fn lights(&self, t: f64) -> StartLights {
        if self.is_qualifying() || t < GRID_TIME || t >= self.go() {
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
    /// Where it was on the lap at the last step [m], and across [m, left
    /// positive].
    last_s: Option<f64>,
    offset: f64,
    /// When it last passed each timing mark [s] (`MARK` apart from the
    /// line; -inf: not yet).
    marks: Vec<f64>,
    /// Where it stood on the grid [m].
    grid: Option<f64>,
    pub jumped: bool,
    /// Laps completed, their times [s] and whether each counts (within
    /// the track limits).
    pub laps: Vec<f64>,
    pub valid: Vec<bool>,
    lap_start: Option<f64>,
    lap_ok: bool,
    /// Qualifying: when it may leave the grid [s].
    release: f64,
    /// When it finished [s of the session] (at the line after the flag).
    pub finished: Option<f64>,
    /// The line it must reach to finish [m of progress] (set at the flag).
    finish_line: Option<f64>,
    /// Along the track [m/s] (the last step).
    speed: f64,
    /// Stopped now (a yellow flag for the cars coming up), and beyond the
    /// track limits now.
    pub stopped: bool,
    beyond: bool,
    /// Track-limits strikes, and when the last was [s].
    pub strikes: u32,
    pub last_strike: f64,
    /// Time penalties [s], and when the last was given [s].
    pub penalty: f64,
    pub last_penalty: f64,
    /// The flag shown to it now.
    pub flag: Flag,
}

impl Entry {
    pub fn best(&self) -> Option<f64> {
        self.laps.iter().copied().reduce(f64::min)
    }

    /// Its best lap that counts.
    pub fn best_valid(&self) -> Option<f64> {
        self.laps.iter().zip(&self.valid).filter(|(_, v)| **v).map(|(t, _)| *t).reduce(f64::min)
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
    /// The track's half width at each station [m], for the limits (None:
    /// every lap counts).
    limits: Option<Arc<Vec<f64>>>,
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
            entries: numbers.iter().map(|&number| Entry { number, marks: vec![f64::NEG_INFINITY; (length / MARK).floor().max(1.0) as usize], ..Entry::default() }).collect(),
            time: 0.0,
            chequered: None,
            events: Vec::new(),
            limits: None,
        }
    }

    /// Laps count only within the track limits: `half_widths`, the track's
    /// half width at stations spread evenly round the lap [m].
    pub fn with_limits(mut self, half_widths: Arc<Vec<f64>>) -> Self {
        self.limits = Some(half_widths);
        self
    }

    pub fn is_qualifying(&self) -> bool {
        self.setup.is_qualifying()
    }

    /// One step, every car where `traffic` has it (none: the step's
    /// traffic was not to be had, only the clock runs on).
    pub fn step(&mut self, traffic: &[Traffic]) {
        self.steps += 1;
        self.time = self.steps as f64 * self.dt;
        let t = self.time;
        let length = self.length;
        let go = self.setup.go();
        let total = if self.is_qualifying() { f64::INFINITY } else { self.setup.distance(self.length) };
        let was = self.phase;
        let limits = self.limits.clone();
        let qualifying = self.is_qualifying();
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
            e.offset = tr.offset;
            e.speed = tr.speed;
            // Timing marks passed (forwards) this step.
            if e.progress > before {
                let n = e.marks.len();
                let from = before.rem_euclid(length);
                let span = e.progress - before;
                for k in 0..n.min(8) {
                    let i = ((from / MARK).floor() as usize + 1 + k) % n;
                    let d = (i as f64 * MARK - from).rem_euclid(length);
                    if d > span {
                        break;
                    }
                    e.marks[i] = t;
                }
            }
            if let Some(w) = &limits {
                let i = ((tr.s / length * w.len() as f64) as usize).min(w.len() - 1);
                let past = tr.offset.abs() - w[i];
                if past > LIMITS {
                    e.lap_ok = false;
                    // A race strike, once per excursion.
                    if !e.beyond && !qualifying && t > go && e.finished.is_none() {
                        e.strikes += 1;
                        e.last_strike = t;
                        if e.strikes > WARNINGS {
                            e.penalty += PENALTY;
                            e.last_penalty = t;
                            self.events.push(format!("#{} {PENALTY:.0} s penalty: track limits ({} times)", e.number, e.strikes));
                        } else if e.strikes == WARNINGS {
                            self.events.push(format!("#{} black and white flag: track limits ({} times)", e.number, e.strikes));
                        } else {
                            self.events.push(format!("#{} track limits warning {}", e.number, e.strikes));
                        }
                    }
                    e.beyond = true;
                } else if past < LIMITS - LIMITS_BACK {
                    e.beyond = false;
                }
            }
            let grid = *e.grid.get_or_insert(e.progress);
            if t < go && (e.progress - grid).abs() > JUMP_DISTANCE && !e.jumped {
                e.jumped = true;
                e.penalty += PENALTY;
                e.last_penalty = t;
                self.events.push(format!("#{} jumped the start: {PENALTY:.0} s penalty", e.number));
            }
            if e.finished.is_some() {
                continue;
            }
            // Over the line: a lap done (the first crossing starts lap 1).
            let line = |p: f64| (p / length).floor();
            if line(e.progress) > line(before) && t > go {
                if let Some(start) = e.lap_start {
                    e.laps.push(t - start);
                    e.valid.push(e.lap_ok);
                }
                e.lap_start = Some(t);
                e.lap_ok = true;
            }
            if let Some(f) = e.finish_line
                && e.progress >= f
            {
                e.finished = Some(t);
            } else if e.finish_line.is_none() && e.progress >= total {
                e.finished = Some(t);
            }
        }
        // Qualifying: the cars leave the grid one by one, the front first.
        if self.is_qualifying() && self.steps == 1 {
            let mut by_grid: Vec<usize> = (0..self.entries.len()).collect();
            by_grid.sort_by(|&a, &b| self.entries[b].progress.total_cmp(&self.entries[a].progress));
            for (rank, &k) in by_grid.iter().enumerate() {
                self.entries[k].release = rank as f64 * RELEASE_GAP;
            }
        }
        // The leader across the finish (qualifying: the time up): the
        // flag; everyone else finishes at their next crossing of the line.
        let flag = if self.is_qualifying() { t >= f64::from(self.setup.qualifying) } else { self.entries.iter().any(|e| e.finished.is_some()) };
        if self.chequered.is_none() && flag {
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
        self.phase = if t < GRID_TIME && !self.is_qualifying() {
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
            self.events.push(if self.is_qualifying() { format!("qualifying: {:.0} minutes", f64::from(self.setup.qualifying) / 60.0) } else { "lights out".into() });
        }
        if self.chequered == Some(t) {
            match done.first() {
                Some(d) => self.events.push(format!("chequered flag: #{} wins", d.1)),
                None => self.events.push("chequered flag: the session is over, finish your lap".into()),
            }
        }
        for e in &self.entries {
            if e.finished == Some(t) && (self.chequered != Some(t) || self.is_qualifying()) {
                if self.is_qualifying() {
                    self.events.push(format!("#{} in, best {}", e.number, e.best_valid().map_or("--".into(), lap_text)));
                } else {
                    let pos = done.iter().position(|d| d.1 == e.number).map_or(0, |p| p + 1);
                    self.events.push(format!("#{} finished P{pos}", e.number));
                }
            }
        }
        if self.phase != was && self.phase == Phase::Over {
            self.events.push("every car has finished".into());
        }
        self.flags(traffic.len() == self.entries.len());
    }

    /// The yellow and blue flags from where the cars are now (`fresh`:
    /// this step's traffic was had; else they stay as they were).
    fn flags(&mut self, fresh: bool) {
        if !fresh {
            return;
        }
        let (t, len) = (self.time, self.length);
        let go = self.setup.go();
        // Stopped cars, each a yellow flag behind it.
        let mut news = Vec::new();
        for e in &mut self.entries {
            let racing = t > go.max(e.release) + STOPPED_AFTER && e.finished.is_none() && self.phase != Phase::Grid;
            let stopped = racing && e.speed < STOPPED_SPEED;
            if stopped && !e.stopped {
                news.push(format!("yellow flag: #{} stopped at {:.0} m", e.number, e.last_s.unwrap_or(0.0)));
            }
            e.stopped = stopped;
        }
        self.events.extend(news);
        let ahead = |from: f64, to: f64| (to - from + 0.5 * len).rem_euclid(len) - 0.5 * len;
        let n = self.entries.len();
        for k in 0..n {
            let me = &self.entries[k];
            let Some(s) = me.last_s else { continue };
            let mut flag = Flag::None;
            if me.finished.is_none() {
                for (j, other) in self.entries.iter().enumerate() {
                    if j == k {
                        continue;
                    }
                    let Some(o) = other.last_s else { continue };
                    let d = ahead(s, o);
                    // A stopped car just ahead (or just behind): yellow.
                    if other.stopped && d > -YELLOW_AFTER && d < YELLOW_BEFORE {
                        flag = Flag::Yellow;
                        break;
                    }
                    // A car further round the race (a lap or more up)
                    // closing from just behind: blue.
                    let reach = BLUE_TIME * other.speed.max(10.0);
                    if !self.is_qualifying() && other.finished.is_none() && other.progress > me.progress + 0.5 * len && d < 0.0 && -d < reach {
                        flag = Flag::Blue;
                    }
                }
            }
            self.entries[k].flag = flag;
        }
    }

    /// The order now: by distance covered, a finished car counted at the
    /// line it finished on (a lapped car that has finished stays behind
    /// one on the lead lap that has yet to), cars level there by when
    /// they got there; indices into the entries.
    pub fn order(&self) -> Vec<usize> {
        let mut order: Vec<usize> = (0..self.entries.len()).collect();
        if self.is_qualifying() {
            // By the best lap that counts; without one, by grid order.
            order.sort_by(|&a, &b| {
                let (ea, eb) = (&self.entries[a], &self.entries[b]);
                match (ea.best_valid(), eb.best_valid()) {
                    (Some(x), Some(y)) => x.total_cmp(&y),
                    (Some(_), None) => std::cmp::Ordering::Less,
                    (None, Some(_)) => std::cmp::Ordering::Greater,
                    (None, None) => eb.grid.unwrap_or(0.0).total_cmp(&ea.grid.unwrap_or(0.0)),
                }
            });
            return order;
        }
        // Finished: at the line, by the time with its penalties.
        let at = |e: &Entry| match e.finished {
            Some(f) => (e.laps.len() as f64 * self.length, f + e.penalty),
            None => (e.progress, f64::INFINITY),
        };
        order.sort_by(|&a, &b| {
            let ((pa, ta), (pb, tb)) = (at(&self.entries[a]), at(&self.entries[b]));
            pb.total_cmp(&pa).then(ta.total_cmp(&tb))
        });
        order
    }

    /// The gap from car `ahead` back to car `chaser`: the time since
    /// `ahead` was where `chaser` is now (from the timing marks), or laps
    /// when it is a lap or more ahead; both finished, between their
    /// finishes. None until `ahead` has been there.
    pub fn gap(&self, chaser: usize, ahead: usize) -> Gap {
        let (c, a) = (&self.entries[chaser], &self.entries[ahead]);
        if self.is_qualifying() {
            // Between their best laps.
            return match (c.best_valid(), a.best_valid()) {
                (Some(x), Some(y)) => Gap::Time(x - y),
                _ => Gap::None,
            };
        }
        let laps = |d: f64| Gap::Laps((d / self.length).floor() as u32);
        if let (Some(fc), Some(fa)) = (c.finished, a.finished) {
            return match a.laps.len().saturating_sub(c.laps.len()) {
                0 => Gap::Time(fc + c.penalty - fa - a.penalty),
                n => Gap::Laps(n as u32),
            };
        }
        let lead = match a.finished {
            Some(_) => a.laps.len() as f64 * self.length,
            None => a.progress,
        };
        if lead - c.progress >= self.length {
            return laps(lead - c.progress);
        }
        let n = a.marks.len();
        let s = c.progress.rem_euclid(self.length);
        let b = ((s / MARK).floor() as usize).min(n - 1);
        let t0 = a.marks[b];
        if !t0.is_finite() || lead < c.progress {
            return Gap::None;
        }
        // Between this mark and the next (or now, if it is not there yet).
        let next = a.marks[(b + 1) % n];
        let t1 = if next >= t0 { next } else { self.time };
        let frac = ((s - b as f64 * MARK) / MARK).clamp(0.0, 1.0);
        Gap::Time((self.time - (t0 + frac * (t1 - t0))).max(0.0))
    }

    /// The standings tower for car `me`: everyone in a small field, else
    /// the first few and the cars round `me`.
    pub fn tower(&self, me: usize) -> ([TowerRow; TOWER_ROWS], usize) {
        let order = self.order();
        let mut rows = [TowerRow::default(); TOWER_ROWS];
        let n = order.len();
        let mine = order.iter().position(|&k| k == me).unwrap_or(0);
        let shown: Vec<usize> = if n <= TOWER_ROWS {
            (0..n).collect()
        } else {
            let rest = TOWER_ROWS - TOWER_TOP;
            let from = mine.saturating_sub(rest / 2).clamp(TOWER_TOP, n - rest);
            (0..TOWER_TOP).chain(from..from + rest).collect()
        };
        for (row, &p) in rows.iter_mut().zip(&shown) {
            let k = order[p];
            let e = &self.entries[k];
            *row = TowerRow {
                position: p as u16 + 1,
                number: e.number,
                gap: if p == 0 { Gap::Leader } else { self.gap(k, order[0]) },
                me: k == me,
                finished: e.finished.is_some(),
            };
        }
        (rows, shown.len())
    }

    /// Whether a car is alongside car `k`, on its left and on its right.
    pub fn alongside(&self, k: usize) -> [bool; 2] {
        let mut sides = [false; 2];
        let Some(me) = self.entries.get(k) else { return sides };
        let Some(s) = me.last_s else { return sides };
        let len = self.length;
        for (j, e) in self.entries.iter().enumerate() {
            let Some(o) = e.last_s else { continue };
            let along = (o - s + 0.5 * len).rem_euclid(len) - 0.5 * len;
            let across = e.offset - me.offset;
            if j != k && along.abs() < ALONGSIDE_ALONG && (ALONGSIDE_ACROSS[0]..ALONGSIDE_ACROSS[1]).contains(&across.abs()) {
                sides[usize::from(across < 0.0)] = true;
            }
        }
        sides
    }

    /// The robot driving car `k`: on its brakes until the lights go out,
    /// at a cruise once it has finished.
    pub fn drive(&self, k: usize, pilot: &mut Autopilot) {
        let release = self.entries.get(k).map_or(0.0, |e| e.release);
        pilot.hold = self.time < self.setup.go().max(release);
        pilot.flag = self.entries.get(k).map_or(Flag::None, |e| e.flag);
        pilot.cruise = self.entries.get(k).and_then(|e| e.finished).map(|_| COOL_DOWN);
    }

    /// The race as car `k` sees it now.
    pub fn view(&self, k: usize) -> RaceView {
        let (tower, tower_len) = self.tower(k);
        RaceView {
            phase: self.phase,
            time: self.time,
            go: self.setup.go(),
            lights: self.setup.lights(self.time),
            standing: self.standing(k),
            jumped: self.entries.get(k).is_some_and(|e| e.jumped),
            tower,
            tower_len,
            alongside: self.alongside(k),
            qualifying: self.is_qualifying(),
            remaining: self.is_qualifying().then(|| (f64::from(self.setup.qualifying) - self.time).max(0.0)),
            results: self.result_rows(k),
            results_len: self.entries.len().min(RESULT_ROWS),
            flag: self.entries.get(k).map_or(Flag::None, |e| e.flag),
            strikes: self.entries.get(k).map_or(0, |e| e.strikes),
            last_strike: self.entries.get(k).map_or(f64::NEG_INFINITY, |e| if e.strikes > 0 { e.last_strike } else { f64::NEG_INFINITY }),
            penalty: self.entries.get(k).map_or(0.0, |e| e.penalty),
            last_penalty: self.entries.get(k).map_or(f64::NEG_INFINITY, |e| if e.penalty > 0.0 { e.last_penalty } else { f64::NEG_INFINITY }),
        }
    }

    /// The classification for the results screen, car `me` marked: up to
    /// [`RESULT_ROWS`], the last row `me` if it would fall off.
    pub fn result_rows(&self, me: usize) -> [ResultRow; RESULT_ROWS] {
        let order = self.order();
        let mut rows = [ResultRow::default(); RESULT_ROWS];
        let mine = order.iter().position(|&k| k == me).unwrap_or(0);
        let mut shown: Vec<usize> = (0..order.len().min(RESULT_ROWS)).collect();
        if mine >= RESULT_ROWS {
            shown[RESULT_ROWS - 1] = mine;
        }
        let go = self.setup.go();
        for (row, &p) in rows.iter_mut().zip(&shown) {
            let k = order[p];
            let e = &self.entries[k];
            *row = ResultRow {
                position: p as u16 + 1,
                number: e.number,
                laps: e.laps.len() as u16,
                time: if self.is_qualifying() { e.best_valid() } else { e.finished.map(|f| f - go + e.penalty) },
                gap: if p == 0 { Gap::Leader } else { self.gap(k, order[0]) },
                best: if self.is_qualifying() { e.best() } else { e.best_valid() },
                me: k == me,
                jumped: e.jumped,
                finished: e.finished.is_some(),
                penalty: e.penalty,
            };
        }
        rows
    }

    /// The grid qualifying sets: car numbers, pole first.
    pub fn grid(&self) -> Vec<u32> {
        self.order().iter().map(|&k| self.entries[k].number).collect()
    }

    /// The classification as CSV: a header, then a row a car.
    pub fn csv(&self) -> String {
        let order = self.order();
        let go = self.setup.go();
        let mut out = String::new();
        let t = |x: Option<f64>| x.map_or(String::new(), |x| format!("{x:.3}"));
        if self.is_qualifying() {
            out.push_str("position,number,best_lap_s,gap_s,laps,valid_laps\n");
            for (p, &k) in order.iter().enumerate() {
                let e = &self.entries[k];
                let gap = match self.gap(k, order[0]) {
                    Gap::Time(g) if p > 0 => format!("{g:.3}"),
                    _ => String::new(),
                };
                out.push_str(&format!("{},{},{},{gap},{},{}\n", p + 1, e.number, t(e.best_valid()), e.laps.len(), e.valid.iter().filter(|v| **v).count()));
            }
        } else {
            out.push_str("position,number,laps,time_s,gap_s,laps_down,best_lap_s,jump_start,track_limits,penalty_s\n");
            for (p, &k) in order.iter().enumerate() {
                let e = &self.entries[k];
                let (gap, down) = match (p, self.gap(k, order[0])) {
                    (0, _) => (String::new(), 0),
                    (_, Gap::Time(g)) => (format!("{g:.3}"), 0),
                    (_, Gap::Laps(n)) => (String::new(), n),
                    _ => (String::new(), 0),
                };
                out.push_str(&format!("{},{},{},{},{gap},{down},{},{},{},{:.0}\n", p + 1, e.number, e.laps.len(), t(e.finished.map(|f| f - go + e.penalty)), t(e.best_valid()), e.jumped, e.strikes, e.penalty));
            }
        }
        out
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
        if self.is_qualifying() {
            let pole = order.first().and_then(|&k| self.entries[k].best_valid());
            return order
                .iter()
                .enumerate()
                .map(|(p, &k)| {
                    let e = &self.entries[k];
                    let best = e.best_valid().map_or("no time".into(), lap_text);
                    let gap = match (e.best_valid(), pole) {
                        (Some(b), Some(pole)) if p > 0 => format!("+{:.3}", b - pole),
                        _ => String::new(),
                    };
                    let counted = e.valid.iter().filter(|v| **v).count();
                    format!("P{:<2} #{:<2} {best:>9} {gap:>8}  {} laps, {counted} within the limits", p + 1, e.number, e.laps.len())
                })
                .collect();
        }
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
                    (Some(f), Some(_)) if p == 0 => lap_text(f - go + e.penalty),
                    (Some(_), Some(_)) if down == 0 => match self.gap(k, order[0]) {
                        Gap::Time(g) => format!("+{g:.3}"),
                        g => g.text(),
                    },
                    (Some(_), _) => format!("+{down} lap{}", if down == 1 { "" } else { "s" }),
                    (None, _) => "running".into(),
                };
                let best = e.best().map_or("--".into(), lap_text);
                let jumped = if e.jumped { "  jump start" } else { "" };
                let penalty = if e.penalty > 0.0 { format!("  ({:.0} s penalty)", e.penalty) } else { String::new() };
                let limits = if e.strikes > 0 { format!("  track limits {}", e.strikes) } else { String::new() };
                format!("P{:<2} #{:<2} {:>2} laps {time:>10}  best {best}{jumped}{limits}{penalty}", p + 1, e.number, e.laps.len())
            })
            .collect()
    }

    /// Car `k`'s race now: position (from 1), the lap it is on (0 before
    /// the line), the car ahead and behind and the gaps to them, and
    /// whether the flag is out for it.
    pub fn standing(&self, k: usize) -> Standing {
        let order = self.order();
        let pos = order.iter().position(|&i| i == k).unwrap_or(0);
        let e = &self.entries[k];
        let ahead = pos.checked_sub(1).map(|p| order[p]);
        let behind = order.get(pos + 1).copied();
        Standing {
            position: pos + 1,
            cars: self.entries.len(),
            lap: if e.finished.is_some() { self.setup.laps } else { ((e.progress / self.length).floor() as i64 + 1).clamp(0, i64::from(self.setup.laps)) as u32 },
            laps: self.setup.laps,
            ahead: ahead.map(|a| (self.entries[a].number, self.gap(k, a))),
            behind: behind.map(|b| (self.entries[b].number, self.gap(b, k))),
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
    /// The standings tower: its first `tower_len` rows.
    pub tower: [TowerRow; TOWER_ROWS],
    pub tower_len: usize,
    /// A car alongside on the left, on the right.
    pub alongside: [bool; 2],
    /// Qualifying, and its time left [s].
    pub qualifying: bool,
    pub remaining: Option<f64>,
    /// The results screen: its first `results_len` rows.
    pub results: [ResultRow; RESULT_ROWS],
    pub results_len: usize,
    /// The flag shown to this car, its track-limits strikes and when the
    /// last was, its penalties [s] and when the last was given [s].
    pub flag: Flag,
    pub strikes: u32,
    pub last_strike: f64,
    pub penalty: f64,
    pub last_penalty: f64,
}

/// A row of the results screen.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ResultRow {
    pub position: u16,
    pub number: u32,
    pub laps: u16,
    /// The race time (from lights out to the flag), or the best lap that
    /// counts in qualifying [s].
    pub time: Option<f64>,
    /// To the winner (pole).
    pub gap: Gap,
    /// Best lap [s] (qualifying: counted or not).
    pub best: Option<f64>,
    pub me: bool,
    pub jumped: bool,
    pub finished: bool,
    /// Time penalties [s], in `time` already.
    pub penalty: f64,
}

/// A gap between two cars.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum Gap {
    /// Not known yet.
    #[default]
    None,
    /// This is the leader.
    Leader,
    /// [s]
    Time(f64),
    Laps(u32),
}

impl Gap {
    /// "+1.234", "+1 LAP", "LEADER", "--".
    pub fn text(self) -> String {
        match self {
            Gap::None => "--".into(),
            Gap::Leader => "LEADER".into(),
            Gap::Time(t) => format!("+{t:.3}"),
            Gap::Laps(n) => format!("+{n} LAP{}", if n == 1 { "" } else { "S" }),
        }
    }
}

/// A row of the standings tower.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct TowerRow {
    pub position: u16,
    pub number: u32,
    /// To the leader.
    pub gap: Gap,
    /// The car you are in.
    pub me: bool,
    pub finished: bool,
}

/// One car's race at a glance (the HUD's).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Standing {
    pub position: usize,
    pub cars: usize,
    /// The lap it is on (1 ..= laps; 0 on the grid).
    pub lap: u32,
    pub laps: u32,
    /// The car ahead and behind (number) and the gaps to them.
    pub ahead: Option<(u32, Gap)>,
    pub behind: Option<(u32, Gap)>,
    pub finished: bool,
    pub chequered: bool,
}

/// "1:28.901".
pub fn lap_text(t: f64) -> String {
    format!("{}:{:06.3}", (t / 60.0).floor(), t % 60.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_lights_come_on_one_a_second_and_go_out_after_a_hold() {
        let r = RaceSetup::race(3, 7);
        let go = r.go();
        assert!((GRID_TIME + 4.0 + HOLD_MIN..=GRID_TIME + 4.0 + HOLD_MAX).contains(&go));
        assert_eq!(r.lights(GRID_TIME - 0.1).reds, 0);
        assert_eq!(r.lights(GRID_TIME + 0.1).reds, 1);
        assert_eq!(r.lights(GRID_TIME + 2.5).reds, 3);
        assert_eq!(r.lights(GRID_TIME + 4.2).reds, 5);
        assert_eq!(r.lights(go - 1e-6).reds, 5);
        assert_eq!(r.lights(go).reds, 0);
        // The hold varies with the seed, the same for the same seed.
        assert_eq!(RaceSetup::race(3, 7).go(), go);
        assert!((1..20).map(|s| RaceSetup::race(3, s).go()).any(|g| (g - go).abs() > 0.2));
    }

    /// Three cars round a 1000 m lap: positions follow distance, the
    /// first to cover the laps takes the flag and the others finish as
    /// they next cross the line; a car that crept forward on the grid
    /// jumped the start.
    #[test]
    fn a_race_runs_from_lights_to_flag() {
        let setup = RaceSetup::race(2, 1);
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
        assert!(r[0].starts_with("P1  #1   2 laps") && r[2].contains("+1 lap") && r[2].contains("jump start  (5 s penalty)"), "{r:#?}");
    }

    /// Cars at steady speeds on a 1000 m lap.
    fn run(speeds: &[f64], grid: &[f64], offsets: &[f64], until: f64) -> Director {
        let setup = RaceSetup::race(50, 1);
        let numbers: Vec<u32> = (1..=speeds.len() as u32).collect();
        let mut d = Director::new(setup, 1000.0, &numbers, 0.001);
        let go = setup.go();
        let mut p = grid.to_vec();
        for k in 0..(until * 1000.0) as usize {
            let t = (k + 1) as f64 * 0.001;
            for (x, v) in p.iter_mut().zip(speeds) {
                if t > go {
                    *x += v * 0.001;
                }
            }
            let traffic: Vec<Traffic> = p.iter().zip(offsets).map(|(&x, &o)| Traffic { s: x.rem_euclid(1000.0), offset: o, speed: 0.0 }).collect();
            d.step(&traffic);
        }
        d
    }

    /// The gap is the time since the car ahead was where the chaser is:
    /// 40 m/s and 38 m/s from 10 m apart, after 60 s of racing, the
    /// leader 130 m ahead was there 3.25 s ago; a car lapped shows laps.
    #[test]
    fn gaps_are_times_from_the_timing_marks_or_laps() {
        let d = run(&[40.0, 38.0, 20.0], &[-15.0, -25.0, -35.0], &[0.0; 3], 70.0);
        let go = d.setup.go();
        let racing = 70.0 - go;
        let (p1, p2) = (-15.0 + 40.0 * racing, -25.0 + 38.0 * racing);
        let want = (p1 - p2) / 40.0;
        match d.gap(1, 0) {
            Gap::Time(g) => assert!((g - want).abs() < 0.01, "gap {g:.3} s, want {want:.3}"),
            other => panic!("{other:?}"),
        }
        assert_eq!(d.gap(2, 0), Gap::Laps(1));
        let s = d.standing(1);
        assert_eq!((s.position, s.ahead.map(|a| a.0), s.behind.map(|b| b.0)), (2, Some(1), Some(3)));
        assert_eq!(Gap::Time(1.2344).text(), "+1.234");
        assert_eq!(Gap::Laps(2).text(), "+2 LAPS");
    }

    /// The tower shows everyone in a small field; in a big one the first
    /// three and the cars round you, you marked. A car level and 2 m to
    /// the left is alongside on the left; one 10 m behind is not.
    #[test]
    fn the_tower_and_who_is_alongside() {
        let speeds: Vec<f64> = (0..20).map(|k| 40.0 - k as f64 * 0.5).collect();
        let grid: Vec<f64> = (0..20).map(|k| -10.0 - 8.0 * k as f64).collect();
        let d = run(&speeds, &grid, &[0.0; 20], 20.0);
        let (rows, n) = d.tower(14);
        assert_eq!(n, TOWER_ROWS);
        let positions: Vec<u16> = rows.iter().map(|r| r.position).collect();
        assert_eq!(positions, vec![1, 2, 3, 11, 12, 13, 14, 15, 16, 17, 18, 19]);
        assert!(rows[7].me && rows[7].number == 15 && rows[0].gap == Gap::Leader);
        let (_, n) = d.tower(0);
        assert_eq!(n, TOWER_ROWS);
        let small = run(&[40.0, 39.0], &[-10.0, -18.0], &[0.0; 2], 5.0);
        assert_eq!(small.tower(1).1, 2);

        let side = run(&[30.0, 30.0, 30.0], &[-10.0, -10.0, -20.0], &[0.0, 2.0, 0.0], 15.0);
        assert_eq!(side.alongside(0), [true, false]);
        assert_eq!(side.alongside(1), [false, true]);
        assert_eq!(side.alongside(2), [false, false]);
    }

    /// Qualifying (APE-39) on a 1000 m lap: the cars leave the grid 2 s
    /// apart, the front first; a lap with a trip over the limits does not
    /// count; at the time the flag is out and each car finishes its lap;
    /// the order and the grid go by the best lap that counts.
    #[test]
    fn qualifying_orders_by_the_best_lap_that_counts() {
        let setup = RaceSetup::qualifying(100);
        let mut d = Director::new(setup, 1000.0, &[1, 2, 3], 0.01).with_limits(Arc::new(vec![5.0; 100]));
        let mut p: [f64; 3] = [-10.0, -18.0, -26.0];
        // Car 1 fastest but wide on every lap but its first flying one
        // after 600 m; car 3 faster than car 2.
        let speeds = [40.0, 30.0, 35.0];
        let mut pilot = Autopilot::new();
        let mut released = [None; 3];
        let mut k = 0;
        while d.phase != Phase::Over && k < 100_000 {
            k += 1;
            let t = k as f64 * 0.01;
            // As in the sim: the director sees where the cars are, then
            // they drive.
            let traffic: Vec<Traffic> = (0..3)
                .map(|c| {
                    let wide = c == 0 && (p[c] / 1000.0).floor() >= 1.0 && p[c].rem_euclid(1000.0) > 600.0;
                    Traffic { s: p[c].rem_euclid(1000.0), offset: if wide { 6.5 } else { 0.0 }, speed: 0.0 }
                })
                .collect();
            d.step(&traffic);
            for c in 0..3 {
                d.drive(c, &mut pilot);
                if !pilot.hold {
                    released[c].get_or_insert(t);
                    p[c] += speeds[c] * 0.01;
                }
            }
        }
        assert_eq!(d.phase, Phase::Over);
        let r: Vec<f64> = released.iter().map(|r| r.unwrap()).collect();
        assert!(r[0] < 0.05 && (r[1] - 2.0).abs() < 0.05 && (r[2] - 4.0).abs() < 0.05, "released at {r:?}");
        let e = &d.entries[0];
        assert_eq!(e.valid.iter().filter(|v| **v).count(), 1, "{:?}", e.valid);
        assert!(e.best_valid().is_some_and(|b| (b - 25.0).abs() < 0.05));
        // Every car's laps end after the flag: none still running at 100 s.
        assert!(d.entries.iter().all(|e| e.finished.is_some_and(|f| f >= 100.0)));
        assert_eq!(d.grid(), vec![1, 3, 2]);
        let csv = d.csv();
        assert!(csv.starts_with("position,number,best_lap_s,gap_s,laps,valid_laps\n1,1,25.0"), "{csv}");
        assert!(d.results()[2].contains("#2"));
        assert_eq!(d.view(1).remaining, Some(0.0));
    }

    /// Flags and penalties (APE-40) on a 1000 m lap, 10 m wide: car 3
    /// stops at 600 m: car 2 coming up 200 m behind it is shown yellow,
    /// car 1 310 m behind is not; car 1 a lap up closing on car 2 shows car 2 blue;
    /// car 1 over the limits five times: two warnings, the black and
    /// white flag, then 5 s twice, counted in its race time.
    #[test]
    fn flags_and_penalties() {
        let setup = RaceSetup::race(5, 1);
        let mut d = Director::new(setup, 1000.0, &[1, 2, 3], 0.01).with_limits(Arc::new(vec![5.0; 100]));
        let go = setup.go();
        let step = |d: &mut Director, cars: [(f64, f64, f64); 3]| {
            let traffic: Vec<Traffic> = cars.iter().map(|&(p, offset, speed)| Traffic { s: p.rem_euclid(1000.0), offset, speed }).collect();
            d.step(&traffic);
        };
        // On the grid to the start.
        while d.time < go + 0.5 {
            step(&mut d, [(-10.0, 0.0, 0.0), (-18.0, 0.0, 0.0), (-26.0, 0.0, 0.0)]);
        }
        // Car 1 has done a lap more than car 2 (moved by hand to 1290 m);
        // car 3 stopped at 600 m, car 2 at 400 m coming up to it, car 1
        // 110 m further back.
        let mut p1 = -10.0;
        while p1 < 1290.0 {
            p1 += 2.0;
            step(&mut d, [(p1, 0.0, 40.0), (-18.0 + (p1 + 10.0) * 0.26, 0.0, 30.0), (-26.0 + (p1 + 10.0) * 0.4, 0.0, 30.0)]);
        }
        let (p2, p3) = (400.0, 600.0);
        for _ in 0..800 {
            step(&mut d, [(p1, 0.0, 40.0), (p2, 0.0, 30.0), (p3, 0.0, 0.0)]);
        }
        assert!(d.entries[2].stopped);
        assert_eq!(d.entries[1].flag, Flag::Yellow, "car 2, 200 m behind the stopped car");
        assert_eq!(d.entries[0].flag, Flag::None, "car 1 is 310 m behind it");
        assert!(d.events.iter().any(|e| e == "yellow flag: #3 stopped at 600 m"), "{:?}", d.events);
        // Car 3 going again: car 2's flag is blue (car 1 a lap up, 10 m
        // behind it).
        for _ in 0..10 {
            step(&mut d, [(1390.0, 0.0, 40.0), (400.0, 0.0, 30.0), (620.0, 0.0, 30.0)]);
        }
        assert!(d.entries[0].progress > d.entries[1].progress + 500.0);
        assert_eq!(d.entries[1].flag, Flag::Blue);
        let mut pilot = Autopilot::new();
        d.drive(1, &mut pilot);
        assert_eq!(pilot.flag, Flag::Blue);
        // Car 1 wide five times: 6 m out is beyond 5 + 0.9.
        let mut p1 = 1390.0;
        for k in 0..5 {
            for wide in [false, true, true, false] {
                p1 += 1.0;
                step(&mut d, [(p1, if wide { 6.5 } else { 0.0 }, 40.0), (400.0 + k as f64, 0.0, 30.0), (620.0 + k as f64, 0.0, 30.0)]);
            }
        }
        let e = &d.entries[0];
        assert_eq!((e.strikes, e.penalty), (5, 10.0));
        assert!(d.events.iter().any(|e| e.contains("#1 black and white flag")), "{:?}", d.events);
        assert!(d.events.iter().filter(|e| e.contains("#1 5 s penalty")).count() == 2);
        assert!(d.csv().lines().any(|l| l.starts_with("1,1,") && l.ends_with(",5,10")), "{}", d.csv());
    }
}
