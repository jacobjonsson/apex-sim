//! The robot learns its speed profile lap to lap (APE-233).
//!
//! The speed profile is planned before the robot drives; the car never
//! quite drives it (the FF1600's lap was 1.1 s off its prediction at Apex
//! Park after APE-20, 3.4 s at Spa). So the robot keeps a speed factor per
//! stretch of [`STRETCH`] metres and, at the end of each lap, moves each
//! stretch's factor by what it saw there:
//!
//! - **down** by [`DOWN`] where it got into trouble: the front slid past
//!   its peak slip by [`FRONT_OVER`], the rear stepped out by
//!   [`REAR_BAD`], a wheel locked to [`LOCK_BAD`], the car ran
//!   [`ERROR_BAD`] off its line or its outer tires came within
//!   [`EDGE_BAD`] of the track's edge, each only when also worse than on
//!   the first lap it learned there (at the planned speed: where it ran
//!   wide at that speed already, slowing down did not help it, it only
//!   sank the factor), or past [`EDGE_WORST`] in any case. The stretch
//!   before goes down by half as much (the trouble is often the braking
//!   into it);
//! - **up** elsewhere by [`CATCH_UP`] times the share of the time it lost
//!   to the plan there (most of the lap's gap to its prediction is in the
//!   braking zones and slow corners, the controller running behind the
//!   plan, with the front far from its peak), and by [`UP`] more where it
//!   stayed well inside every limit (the [`FRONT_EASY`] .. [`LOCK_EASY`]
//!   ones). Time flat out does not count as lost: asking for more speed
//!   cannot make a car at full throttle faster, and a stretch driven flat
//!   out for more than [`FLAT_OUT`] of it learns nothing (APE-442: on
//!   Zandvoort's straight before T8 the factor rose 1.5 % a lap, and
//!   being smooth along the lap, it moved the braking point into T8 later
//!   each lap until the car left the track there);
//!
//! within [`FACTOR_MIN`] .. [`FACTOR_MAX`], and never past the plan's
//! ceiling ([`Learning::ceiling`], APE-442): a factor f asks for about
//! f^2 of the grip the plan was made at, so a plan at the car's own grip
//! learns only down. A stretch where traffic, a
//! flag, the grid or the cool-down changed what the robot did, or one it
//! drove only partly, learns nothing that lap; nor does the first lap from
//! rest. The factor is smooth along the lap (linear between the stretches'
//! middles). Everything comes from the car's own state, so a replay drives
//! the same laps again.

/// Length of a stretch [m].
pub const STRETCH: f64 = 50.0;
/// Trouble: the front's slip over its peak slip [-], line error [m],
/// outer tire to the edge [m].
pub const FRONT_OVER: f64 = 1.15;
pub const ERROR_BAD: f64 = 1.0;
pub const EDGE_BAD: f64 = 0.1;
/// Trouble: the rear's slip angle over the front's [rad], the most
/// locked wheel's slip ratio [-].
pub const REAR_BAD: f64 = 0.05;
pub const LOCK_BAD: f64 = 0.3;
/// Where it was past a limit at the planned speed already, trouble is
/// this much worse than that [as each measure].
pub const WORSE_FRONT: f64 = 0.1;
pub const WORSE_REAR: f64 = 0.02;
pub const WORSE_LOCK: f64 = 0.1;
pub const WORSE_ERROR: f64 = 0.25;
pub const WORSE_EDGE: f64 = 0.1;
/// Trouble however it was before: the outer tire's centre this far past
/// the edge [m].
pub const EDGE_WORST: f64 = -0.4;
/// Easy: the front's slip under this share of its peak, line error under
/// this [m], at least this far from the edge [m].
pub const FRONT_EASY: f64 = 0.9;
pub const ERROR_EASY: f64 = 0.35;
pub const EDGE_EASY: f64 = 0.25;
pub const REAR_EASY: f64 = 0.03;
pub const LOCK_EASY: f64 = 0.15;
/// A lap's step down and up [share of the planned speed].
pub const DOWN: f64 = 0.015;
pub const UP: f64 = 0.003;
/// Behind the plan, up by this times the share of time lost, at most
/// this much a lap [-].
pub const CATCH_UP: f64 = 0.5;
pub const CATCH_UP_MAX: f64 = 0.012;
/// Bounds on the factor [-].
pub const FACTOR_MIN: f64 = 0.9;
pub const FACTOR_MAX: f64 = 1.08;
/// A stretch driven flat out for more than this share of it learns
/// nothing [-].
pub const FLAT_OUT: f64 = 0.8;

/// What the robot saw at one step.
#[derive(Debug, Clone, Copy)]
pub struct Sight {
    /// The front tires' slip angle over their peak slip [-].
    pub front: f64,
    /// The rear's slip angle over the front's [rad] (stepping out).
    pub rear_out: f64,
    /// The most locked wheel's slip ratio, braking positive [-].
    pub lock: f64,
    /// Off its line [m].
    pub error: f64,
    /// The outer tires from the track's edge [m] (negative: past it).
    pub edge: f64,
    /// Traffic, a flag, the grid or the cool-down changed its driving.
    pub disturbed: bool,
    /// At full throttle, off the brakes: it could not have gone faster
    /// by asking.
    pub flat_out: bool,
    /// The planned speed here, and the car's [m/s].
    pub planned: f64,
    pub speed: f64,
}

/// One stretch on one lap.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Seen {
    steps: u32,
    disturbed: bool,
    /// Steps flat out.
    flat: u32,
    front: f64,
    rear_out: f64,
    lock: f64,
    error: f64,
    edge: f64,
    /// Time over the stretch at the planned and at the car's speed [s
    /// per step of 1 s].
    planned_time: f64,
    time: f64,
}

impl Default for Seen {
    fn default() -> Self {
        Self { steps: 0, disturbed: false, flat: 0, front: 0.0, rear_out: f64::NEG_INFINITY, lock: 0.0, error: 0.0, edge: f64::INFINITY, planned_time: 0.0, time: 0.0 }
    }
}

/// The robot's speed factors along the lap and what it has seen this lap.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Learning {
    /// One per stretch (empty until it has seen the track).
    factor: Vec<f64>,
    seen: Vec<Seen>,
    /// What it saw on the first lap it learned from a stretch, at the
    /// planned speed: trouble is worse than that.
    reference: Vec<Option<Seen>>,
    /// Stretches entered this lap, in order (the first and the last are
    /// only partly driven).
    entered: Vec<usize>,
    length: f64,
    /// Laps learned from.
    pub laps: u32,
    /// The highest factor it may learn (APE-442: the plan's
    /// `learn_ceiling`, from the car's grip over the plan's pace); None:
    /// [`FACTOR_MAX`].
    pub ceiling: Option<f64>,
}

impl Learning {
    fn ready(&mut self, length: f64) {
        if self.factor.is_empty() {
            let n = (length / STRETCH).ceil().max(1.0) as usize;
            self.factor = vec![1.0; n];
            self.seen = vec![Seen::default(); n];
            self.reference = vec![None; n];
            // Room for a lap's stretches and some entered twice, so
            // seeing one does not grow it mid-lap (APE-318).
            self.entered = Vec::with_capacity(2 * n);
            self.length = length;
        }
    }

    fn stretch(&self, s: f64) -> usize {
        ((s.rem_euclid(self.length) / STRETCH) as usize).min(self.factor.len() - 1)
    }

    /// The factor at `s` on a lap of `length` [m] (1 until it has learned).
    pub fn factor_at(&self, s: f64) -> f64 {
        if self.factor.is_empty() {
            return 1.0;
        }
        let n = self.factor.len();
        // Linear between the stretches' middles, round the lap.
        let u = s.rem_euclid(self.length) / STRETCH - 0.5;
        let k = u.floor();
        let f = u - k;
        let at = |k: f64| self.factor[(k as isize).rem_euclid(n as isize) as usize];
        at(k) * (1.0 - f) + at(k + 1.0) * f
    }

    /// What it saw at `s` on a lap of `length` [m].
    pub fn see(&mut self, s: f64, length: f64, sight: Sight) {
        self.ready(length);
        let k = self.stretch(s);
        if self.entered.last() != Some(&k) {
            self.entered.push(k);
        }
        let w = &mut self.seen[k];
        w.steps += 1;
        w.disturbed |= sight.disturbed;
        w.front = w.front.max(sight.front);
        w.rear_out = w.rear_out.max(sight.rear_out);
        w.lock = w.lock.max(sight.lock);
        w.error = w.error.max(sight.error);
        w.edge = w.edge.min(sight.edge);
        if sight.flat_out {
            w.flat += 1;
        } else {
            w.time += 1.0;
            w.planned_time += sight.speed / sight.planned.max(1.0);
        }
    }

    /// A lap is done: learn from it (`learn`: false for a lap to forget,
    /// the first from rest), then start the next.
    pub fn end_lap(&mut self, learn: bool) {
        if self.factor.is_empty() {
            return;
        }
        let n = self.factor.len();
        // Whole stretches only: not the first and last entered (the lap
        // begins and ends inside them), nor any entered twice.
        let whole = |k: usize| self.entered.iter().filter(|&&e| e == k).count() == 1 && self.entered.first() != Some(&k) && self.entered.last() != Some(&k);
        let mut step = vec![0.0; n];
        if learn {
            for k in 0..n {
                let w = self.seen[k];
                if w.steps == 0 || w.disturbed || !whole(k) {
                    continue;
                }
                // Trouble: past a limit and worse than at the planned
                // speed (where the robot was there already, slowing down
                // does not help it), or past the hard edge limit.
                let r = *self.reference[k].get_or_insert(w);
                let trouble = (w.front > FRONT_OVER && w.front > r.front + WORSE_FRONT)
                    || (w.rear_out > REAR_BAD && w.rear_out > r.rear_out + WORSE_REAR)
                    || (w.lock > LOCK_BAD && w.lock > r.lock + WORSE_LOCK)
                    || (w.error > ERROR_BAD && w.error > r.error + WORSE_ERROR)
                    || (w.edge < EDGE_BAD && w.edge < r.edge - WORSE_EDGE)
                    || w.edge < EDGE_WORST;
                let easy = w.front < FRONT_EASY && w.rear_out < REAR_EASY && w.lock < LOCK_EASY && w.error < ERROR_EASY && w.edge > EDGE_EASY;
                if trouble {
                    step[k] = f64::min(step[k], -DOWN);
                    let before = (k + n - 1) % n;
                    step[before] = f64::min(step[before], -0.5 * DOWN);
                } else if step[k] == 0.0 && f64::from(w.flat) <= FLAT_OUT * f64::from(w.steps) {
                    // Behind the plan here, off full throttle: the share
                    // of the time lost.
                    let behind = if w.time > 0.0 { ((w.time - w.planned_time) / w.time).max(0.0) } else { 0.0 };
                    step[k] = (CATCH_UP * behind).min(CATCH_UP_MAX) + if easy { UP } else { 0.0 };
                }
            }
            let max = self.ceiling.map_or(FACTOR_MAX, |c| c.min(FACTOR_MAX)).max(FACTOR_MIN);
            for k in 0..n {
                self.factor[k] = (self.factor[k] + step[k]).clamp(FACTOR_MIN, max);
            }
            self.laps += 1;
        }
        self.seen.fill(Seen::default());
        self.entered.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn calm() -> Sight {
        Sight { front: 0.5, rear_out: 0.0, lock: 0.05, error: 0.1, edge: 1.0, disturbed: false, flat_out: false, planned: 30.0, speed: 30.0 }
    }

    /// Easy stretches creep up, and faster where it was behind the plan;
    /// troubled ones (and the one before) come down, but not where it was
    /// as troubled at the planned speed (unless past the edge); disturbed
    /// or partly driven ones stay; all within bounds; the factor is smooth
    /// between stretches.
    #[test]
    fn factors_move_by_what_it_saw() {
        let mut l = Learning::default();
        let len = 1000.0;
        let mut after_one = 0.0;
        for lap in 0..30 {
            // From 10 m into the lap round to 10 m past the line.
            for i in 0..1000 {
                let s = 10.0 + i as f64;
                let mut sight = calm();
                // Sliding at the planned speed already.
                if (300.0..350.0).contains(&s) {
                    sight.front = 1.3;
                }
                // Sliding once it has sped up.
                if (500.0..550.0).contains(&s) && lap >= 5 {
                    sight.front = 1.3;
                }
                // Past the edge.
                if (600.0..650.0).contains(&s) {
                    sight.edge = -0.5;
                }
                if (700.0..750.0).contains(&s) {
                    sight.disturbed = true;
                }
                // 1 % behind the plan.
                if (850.0..900.0).contains(&s) {
                    sight.speed = 29.7;
                }
                l.see(s, len, sight);
            }
            l.end_lap(lap > 0);
            if lap == 1 {
                after_one = l.factor[(875.0 / STRETCH) as usize] - l.factor[(225.0 / STRETCH) as usize];
            }
        }
        let at = |s: f64| l.factor[(s / STRETCH) as usize];
        assert!((after_one - CATCH_UP * 0.01).abs() < 1e-9, "behind the plan: {after_one} more");
        assert_eq!(at(325.0), 1.0, "as at the planned speed");
        assert_eq!(at(525.0), FACTOR_MIN);
        assert_eq!(at(475.0), FACTOR_MIN);
        assert_eq!(at(625.0), FACTOR_MIN);
        assert_eq!(at(725.0), 1.0);
        assert_eq!(at(25.0), 1.0, "partly driven every lap");
        assert_eq!(at(225.0), FACTOR_MAX);
        assert_eq!(l.laps, 29);
        // Smooth: the middle of a stretch is its factor, the boundary the mean.
        assert!((l.factor_at(225.0) - FACTOR_MAX).abs() < 1e-12);
        assert!((l.factor_at(500.0) - FACTOR_MIN).abs() < 1e-12);
        assert!((l.factor_at(450.0) - 0.5 * (at(425.0) + at(475.0))).abs() < 1e-12);
        assert_eq!(Learning::default().factor_at(123.0), 1.0);
    }

    /// Flat out and behind the plan (APE-442: a straight the car cannot
    /// take faster), a stretch learns nothing; partly flat out, only the
    /// time off full throttle counts as lost.
    #[test]
    fn flat_out_is_not_behind_the_plan() {
        let mut l = Learning::default();
        let len = 1000.0;
        for lap in 0..5 {
            for i in 0..1000 {
                let s = 10.0 + i as f64;
                let mut sight = calm();
                // 5 % behind the plan, flat out.
                if (200.0..250.0).contains(&s) {
                    sight = Sight { flat_out: true, speed: 28.5, ..sight };
                }
                // 5 % behind, flat out for half of it and 1 % behind in
                // the rest.
                if (400.0..450.0).contains(&s) {
                    sight = if s < 425.0 { Sight { flat_out: true, speed: 28.5, ..sight } } else { Sight { speed: 29.7, ..sight } };
                }
                l.see(s, len, sight);
            }
            l.end_lap(lap > 0);
        }
        let at = |s: f64| l.factor[(s / STRETCH) as usize];
        assert_eq!(at(225.0), 1.0, "flat out: nothing to learn");
        let calm_step = UP;
        assert!((at(425.0) - 1.0 - 4.0 * (CATCH_UP * 0.01 + calm_step)).abs() < 1e-9, "{}", at(425.0));
    }
}
