pub const STRETCH: f64 = 50.0;
pub const FRONT_OVER: f64 = 1.15;
pub const ERROR_BAD: f64 = 1.0;
pub const EDGE_BAD: f64 = 0.1;
pub const REAR_BAD: f64 = 0.05;
pub const LOCK_BAD: f64 = 0.3;
pub const WORSE_FRONT: f64 = 0.1;
pub const WORSE_REAR: f64 = 0.02;
pub const WORSE_LOCK: f64 = 0.1;
pub const WORSE_ERROR: f64 = 0.25;
pub const WORSE_EDGE: f64 = 0.1;
pub const EDGE_WORST: f64 = -0.4;
pub const FRONT_EASY: f64 = 0.9;
pub const ERROR_EASY: f64 = 0.35;
pub const EDGE_EASY: f64 = 0.25;
pub const REAR_EASY: f64 = 0.03;
pub const LOCK_EASY: f64 = 0.15;
pub const DOWN: f64 = 0.015;
pub const UP: f64 = 0.003;
pub const CATCH_UP: f64 = 0.5;
pub const CATCH_UP_MAX: f64 = 0.012;
pub const FACTOR_MIN: f64 = 0.9;
pub const FACTOR_MAX: f64 = 1.08;
pub const FLAT_OUT: f64 = 0.8;

#[derive(Debug, Clone, Copy)]
pub struct Sight {
    pub front: f64,
    pub rear_out: f64,
    pub lock: f64,
    pub error: f64,
    pub edge: f64,
    pub disturbed: bool,
    pub flat_out: bool,
    pub planned: f64,
    pub speed: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Seen {
    steps: u32,
    disturbed: bool,
    flat: u32,
    front: f64,
    rear_out: f64,
    lock: f64,
    error: f64,
    edge: f64,
    planned_time: f64,
    time: f64,
}

impl Default for Seen {
    fn default() -> Self {
        Self { steps: 0, disturbed: false, flat: 0, front: 0.0, rear_out: f64::NEG_INFINITY, lock: 0.0, error: 0.0, edge: f64::INFINITY, planned_time: 0.0, time: 0.0 }
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Learning {
    factor: Vec<f64>,
    seen: Vec<Seen>,
    reference: Vec<Option<Seen>>,
    entered: Vec<usize>,
    length: f64,
    pub laps: u32,
    pub ceiling: Option<f64>,
}

impl Learning {
    fn ready(&mut self, length: f64) {
        if self.factor.is_empty() {
            let n = (length / STRETCH).ceil().max(1.0) as usize;
            self.factor = vec![1.0; n];
            self.seen = vec![Seen::default(); n];
            self.reference = vec![None; n];
            self.entered = Vec::with_capacity(2 * n);
            self.length = length;
        }
    }

    fn stretch(&self, s: f64) -> usize {
        ((s.rem_euclid(self.length) / STRETCH) as usize).min(self.factor.len() - 1)
    }

    pub fn factor_at(&self, s: f64) -> f64 {
        if self.factor.is_empty() {
            return 1.0;
        }
        let n = self.factor.len();
        let u = s.rem_euclid(self.length) / STRETCH - 0.5;
        let k = u.floor();
        let f = u - k;
        let at = |k: f64| self.factor[(k as isize).rem_euclid(n as isize) as usize];
        at(k) * (1.0 - f) + at(k + 1.0) * f
    }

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

    pub fn end_lap(&mut self, learn: bool) {
        if self.factor.is_empty() {
            return;
        }
        let n = self.factor.len();
        let whole = |k: usize| self.entered.iter().filter(|&&e| e == k).count() == 1 && self.entered.first() != Some(&k) && self.entered.last() != Some(&k);
        let mut step = vec![0.0; n];
        if learn {
            for k in 0..n {
                let w = self.seen[k];
                if w.steps == 0 || w.disturbed || !whole(k) {
                    continue;
                }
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

    #[test]
    fn factors_move_by_what_it_saw() {
        let mut l = Learning::default();
        let len = 1000.0;
        let mut after_one = 0.0;
        for lap in 0..30 {
            for i in 0..1000 {
                let s = 10.0 + i as f64;
                let mut sight = calm();
                if (300.0..350.0).contains(&s) {
                    sight.front = 1.3;
                }
                if (500.0..550.0).contains(&s) && lap >= 5 {
                    sight.front = 1.3;
                }
                if (600.0..650.0).contains(&s) {
                    sight.edge = -0.5;
                }
                if (700.0..750.0).contains(&s) {
                    sight.disturbed = true;
                }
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
        assert!((l.factor_at(225.0) - FACTOR_MAX).abs() < 1e-12);
        assert!((l.factor_at(500.0) - FACTOR_MIN).abs() < 1e-12);
        assert!((l.factor_at(450.0) - 0.5 * (at(425.0) + at(475.0))).abs() < 1e-12);
        assert_eq!(Learning::default().factor_at(123.0), 1.0);
    }

    #[test]
    fn flat_out_is_not_behind_the_plan() {
        let mut l = Learning::default();
        let len = 1000.0;
        for lap in 0..5 {
            for i in 0..1000 {
                let s = 10.0 + i as f64;
                let mut sight = calm();
                if (200.0..250.0).contains(&s) {
                    sight = Sight { flat_out: true, speed: 28.5, ..sight };
                }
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
