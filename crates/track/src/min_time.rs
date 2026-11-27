use crate::Track;
use crate::racing_line::{GripLimits, RacingLine, SLOPE_SPAN, line_point, run_at, slope_at, turn_at};

pub const CORNER_RADIUS: f64 = 250.0;
const CORNER_GAP: f64 = 40.0;
const HALF_LENGTHS: [f64; 3] = [120.0, 60.0, 30.0];
const AMPLITUDES: [f64; 3] = [1.0, 0.5, 0.25];
const GAIN: f64 = 1e-4;
const SAME: f64 = 1e-9;
const STEERING_SHARE: f64 = 0.99;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Refinement {
    pub corners: usize,
    pub tried: usize,
    pub kept: usize,
    pub before: f64,
    pub after: f64,
}

impl RacingLine {
    pub fn minimum_time(&self, track: &Track, inset: f64, grip: &GripLimits, power: impl Fn(f64) -> f64, drag: impl Fn(f64) -> f64) -> (RacingLine, Refinement) {
        self.minimum_time_within(track, inset, &[], grip, power, drag)
    }

    pub fn minimum_time_within(&self, track: &Track, inset: f64, widen: &[[f64; 2]], grip: &GripLimits, power: impl Fn(f64) -> f64, drag: impl Fn(f64) -> f64) -> (RacingLine, Refinement) {
        let before = self.speed_profile(grip, &power, &drag).lap_time(self);
        let mut work = Work::new(self, track, inset, widen, grip, &power, &drag);
        let corners = corners(self, track);
        let ds = track.length() / track.stations().len() as f64;
        let (mut tried, mut kept) = (0, 0);
        for amplitude in AMPLITUDES {
            for &apex in &corners {
                for half in HALF_LENGTHS {
                    let l = (half / ds).round().max(4.0) as isize;
                    for centre in [apex - l, apex - l / 2, apex, apex + l / 2] {
                        for sign in [1.0, -1.0] {
                            for _ in 0..4 {
                                tried += 1;
                                match work.try_bump(centre, l, sign * amplitude) {
                                    Some(gain) if gain < -GAIN && work.steerable() => {
                                        work.accept();
                                        kept += 1;
                                    }
                                    _ => {
                                        work.reject();
                                        break;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        let line = RacingLine::from_offsets(track, work.line.offsets);
        let after = line.speed_profile(grip, &power, &drag).lap_time(&line);
        let report = Refinement { corners: corners.len(), tried, kept, before, after };
        if after < before { (line, report) } else { (self.clone(), Refinement { after: before, ..report }) }
    }
}

fn corners(line: &RacingLine, track: &Track) -> Vec<isize> {
    let n = line.curvature.len();
    let ds = track.length() / n as f64;
    let gap = (CORNER_GAP / ds).round().max(1.0) as isize;
    let k = |i: isize| line.curvature[i.rem_euclid(n as isize) as usize].abs();
    let mut peaks: Vec<isize> = (0..n as isize).filter(|&i| k(i) > 1.0 / CORNER_RADIUS && (-gap..=gap).all(|d| d == 0 || k(i + d) < k(i) || (k(i + d) == k(i) && d > 0))).collect();
    peaks.sort_unstable();
    peaks
}

struct Work<'a, P, D> {
    line: RacingLine,
    stations: &'a [crate::Station],
    band: Vec<[f64; 2]>,
    seg: Vec<f64>,
    corner: Vec<f64>,
    back: Vec<f64>,
    speed: Vec<f64>,
    seg_kept: Vec<f64>,
    back_kept: Vec<f64>,
    speed_kept: Vec<f64>,
    grip: &'a GripLimits,
    power: &'a P,
    drag: &'a D,
    geometry: Vec<(usize, Geometry)>,
    passes: Vec<usize>,
    steering_limit: f64,
    steering_kept: Vec<f64>,
    window: (isize, isize),
}

#[derive(Clone, Copy)]
struct Geometry {
    offset: f64,
    point: apex_core::math::Vec3,
    tangent: apex_core::math::Vec3,
    curvature: f64,
    grade: f64,
    vertical_curvature: f64,
    bank: f64,
    corner: f64,
}

impl<'a, P: Fn(f64) -> f64, D: Fn(f64) -> f64> Work<'a, P, D> {
    fn new(line: &RacingLine, track: &'a Track, inset: f64, widen: &[[f64; 2]], grip: &'a GripLimits, power: &'a P, drag: &'a D) -> Self {
        let stations = track.stations();
        let n = stations.len();
        let line = line.clone();
        let seg: Vec<f64> = (0..n).map(|i| run_at(&line.points, i)).collect();
        let corner: Vec<f64> = (0..n).map(|i| grip.corner_speed(&line, i)).collect();
        let mut back = corner.clone();
        for step in 0..2 * n {
            let i = (2 * n - 1 - step) % n;
            back[i] = back[i].min(line.braked(grip, drag, i, back[(i + 1) % n], seg[i]));
        }
        let mut speed = back.clone();
        for step in 0..2 * n {
            let i = step % n;
            let j = (i + 1) % n;
            speed[j] = speed[j].min(line.driven(grip, power, drag, i, speed[i], seg[i]));
        }
        assert!(widen.is_empty() || widen.len() == n, "one widening per station");
        let band = stations
            .iter()
            .enumerate()
            .map(|(i, s)| {
                let w = (s.half_width - inset).max(0.0);
                let [right, left] = widen.get(i).copied().unwrap_or([0.0; 2]);
                [-(w + right), w + left]
            })
            .collect();
        Self {
            line,
            stations,
            band,
            seg_kept: seg.clone(),
            back_kept: back.clone(),
            speed_kept: speed.clone(),
            seg,
            corner,
            back,
            speed,
            grip,
            power,
            drag,
            geometry: Vec::new(),
            passes: Vec::new(),
            steering_limit: 0.0,
            steering_kept: Vec::new(),
            window: (0, -1),
        }
        .with_steering_limit()
    }

    fn with_steering_limit(mut self) -> Self {
        self.steering_kept = (0..self.n()).map(|k| self.steering(k)).collect();
        let mut all = self.steering_kept.clone();
        all.sort_by(f64::total_cmp);
        self.steering_limit = all[((all.len() - 1) as f64 * STEERING_SHARE) as usize];
        self
    }

    fn steering(&self, k: usize) -> f64 {
        let n = self.n();
        let (before, after) = ((k + n - 1) % n, (k + 1) % n);
        let turn = (self.line.curvature[after] - self.line.curvature[before]) / (self.seg[before] + self.seg[k]).max(1e-9);
        self.speed[k] * self.speed[k] * turn.abs()
    }

    fn touched(&self) -> impl Iterator<Item = usize> + '_ {
        let (from, to) = self.window;
        (from..=to).map(|i| self.idx(i)).chain(self.passes.iter().copied())
    }

    fn steerable(&self) -> bool {
        self.touched().all(|k| self.steering(k) <= self.steering_limit.max(self.steering_kept[k]))
    }

    fn n(&self) -> usize {
        self.stations.len()
    }

    fn idx(&self, i: isize) -> usize {
        i.rem_euclid(self.n() as isize) as usize
    }

    fn time(&self, k: usize) -> f64 {
        let j = (k + 1) % self.n();
        self.seg[k] / (0.5 * (self.speed[k] + self.speed[j])).max(0.1)
    }

    fn time_kept(&self, k: usize) -> f64 {
        let j = (k + 1) % self.n();
        self.seg_kept[k] / (0.5 * (self.speed_kept[k] + self.speed_kept[j])).max(0.1)
    }

    fn try_bump(&mut self, centre: isize, half: isize, amplitude: f64) -> Option<f64> {
        let n = self.n() as isize;
        if 2 * (half + SLOPE_SPAN as isize + 2) >= n {
            return None;
        }
        let (g0, g1) = (centre - half - SLOPE_SPAN as isize - 1, centre + half + SLOPE_SPAN as isize);
        for i in g0..=g1 {
            let k = self.idx(i);
            let l = &self.line;
            let old = Geometry { offset: l.offsets[k], point: l.points[k], tangent: l.tangents[k], curvature: l.curvature[k], grade: l.grade[k], vertical_curvature: l.vertical_curvature[k], bank: l.bank[k], corner: self.corner[k] };
            self.geometry.push((k, old));
        }
        let mut moved = false;
        for i in centre - half + 1..centre + half {
            let k = self.idx(i);
            let x = (i - centre) as f64 / half as f64;
            let o = (self.line.offsets[k] + amplitude * (1.0 - x * x).powi(3)).clamp(self.band[k][0], self.band[k][1]);
            moved |= (o - self.line.offsets[k]).abs() > 1e-9;
            self.line.offsets[k] = o;
            self.line.points[k] = line_point(&self.stations[k], o);
            self.line.bank[k] = self.stations[k].bank_at(o);
        }
        if !moved {
            return None;
        }
        for i in g0..=g1 {
            let k = self.idx(i);
            (self.line.tangents[k], self.line.curvature[k]) = turn_at(&self.line.points, k);
            (self.line.grade[k], self.line.vertical_curvature[k]) = slope_at(&self.line.points, k);
            self.seg[k] = run_at(&self.line.points, k);
        }
        for i in g0..=g1 {
            let k = self.idx(i);
            self.corner[k] = self.grip.corner_speed(&self.line, k);
        }
        let mut lo = g0;
        let mut i = g1;
        loop {
            if g1 - i >= n {
                return None;
            }
            let k = self.idx(i);
            let next = self.back[(k + 1) % self.n()];
            let v = self.corner[k].min(self.line.braked(self.grip, self.drag, k, next, self.seg[k]));
            if (v - self.back[k]).abs() <= SAME {
                if i < g0 {
                    break;
                }
            } else {
                self.passes.push(k);
                self.back[k] = v;
                lo = lo.min(i);
            }
            i -= 1;
        }
        let start = lo - 1;
        let mut gain = 0.0;
        let mut i = start;
        loop {
            if i - start >= n {
                return None;
            }
            let k = self.idx(i);
            let j = (k + 1) % self.n();
            let v = self.back[j].min(self.line.driven(self.grip, self.power, self.drag, k, self.speed[k], self.seg[k]));
            let changed = (v - self.speed[j]).abs() > SAME;
            if changed {
                self.passes.push(j);
                self.speed[j] = v;
            }
            gain += self.time(k) - self.time_kept(k);
            if i >= g1 && !changed {
                break;
            }
            i += 1;
        }
        self.window = (g0 - 1, g1 + 1);
        Some(gain)
    }

    fn accept(&mut self) {
        let (from, to) = self.window;
        for i in from..=to {
            let k = self.idx(i);
            self.steering_kept[k] = self.steering(k);
        }
        for j in 0..self.passes.len() {
            let k = self.passes[j];
            self.steering_kept[k] = self.steering(k);
        }
        for &(k, _) in &self.geometry {
            self.seg_kept[k] = self.seg[k];
        }
        for &k in &self.passes {
            self.back_kept[k] = self.back[k];
            self.speed_kept[k] = self.speed[k];
        }
        self.geometry.clear();
        self.passes.clear();
    }

    fn reject(&mut self) {
        for &(k, g) in self.geometry.iter().rev() {
            self.line.offsets[k] = g.offset;
            self.line.points[k] = g.point;
            self.line.tangents[k] = g.tangent;
            self.line.curvature[k] = g.curvature;
            self.line.grade[k] = g.grade;
            self.line.vertical_curvature[k] = g.vertical_curvature;
            self.line.bank[k] = g.bank;
            self.corner[k] = g.corner;
            self.seg[k] = self.seg_kept[k];
        }
        for &k in &self.passes {
            self.back[k] = self.back_kept[k];
            self.speed[k] = self.speed_kept[k];
        }
        self.geometry.clear();
        self.passes.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;
    use std::time::Instant;

    fn track(id: &str) -> Track {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        Track::load(&data, &format!("tracks/{id}.toml")).expect("track")
    }

    fn car() -> (GripLimits, impl Fn(f64) -> f64, impl Fn(f64) -> f64) {
        let g = 1.1 * 9.81;
        (GripLimits::uniform(g, g, 0.6 * g, 60.0, 0.0), |v: f64| 72e3 / (500.0 * v.max(5.0)), |v: f64| 0.5 * 1.2 * 0.55 * v * v / 500.0 + 0.15)
    }

    #[test]
    fn a_bump_costs_what_a_whole_profile_says() {
        let track = track("zandvoort");
        let line = RacingLine::minimum_curvature(&track, 1.2);
        let (grip, power, drag) = car();
        let base = line.speed_profile(&grip, &power, &drag).lap_time(&line);
        let mut work = Work::new(&line, &track, 1.2, &[], &grip, &power, &drag);
        let n = track.stations().len() as isize;
        for (centre, half, amplitude) in [(300, 40, 0.8), (900, 120, -1.0), (5, 30, 0.5), (n - 10, 60, -0.6), (1500, 20, 1.0)] {
            let gain = work.try_bump(centre, half, amplitude).expect("moved");
            let moved = RacingLine::from_offsets(&track, work.line.offsets.clone());
            let whole = moved.speed_profile(&grip, &power, &drag).lap_time(&moved) - base;
            println!("bump at {centre} +-{half} by {amplitude} m: {gain:+.6} s incremental, {whole:+.6} s whole");
            assert!((gain - whole).abs() < 1e-6, "{gain} vs {whole}");
            work.reject();
        }
        assert_eq!(work.line.offsets, line.offsets);
        assert_eq!(work.speed, work.speed_kept);
    }

    #[test]
    fn a_bump_the_car_cannot_steer_is_refused_and_the_refined_line_steers_no_harder() {
        let track = track("zandvoort");
        let line = RacingLine::minimum_curvature(&track, 1.2);
        let (grip, power, drag) = car();
        let mut work = Work::new(&line, &track, 1.2, &[], &grip, &power, &drag);
        let limit = work.steering_limit;
        assert!(limit > 0.0 && limit.is_finite());
        work.try_bump(2000, 4, 1.0).expect("moved");
        assert!(!work.steerable(), "a kink 8 m long");
        work.reject();
        let (refined, report) = line.minimum_time(&track, 1.2, &grip, &power, &drag);
        assert!(report.kept > 0 && report.after < report.before, "{report:?}");
        let start = Work::new(&line, &track, 1.2, &[], &grip, &power, &drag);
        let check = Work::new(&refined, &track, 1.2, &[], &grip, &power, &drag);
        let speed = refined.speed_profile(&grip, &power, &drag).speed;
        let check = Work { speed, ..check };
        let harder = (0..check.n()).filter(|&k| check.steering(k) > limit.max(start.steering(k)) * (1.0 + 1e-6) + 1e-9).count();
        assert_eq!(harder, 0, "stations where the refined line asks more steering than {limit:.3} and than the minimum-curvature line there");
    }

    #[test]
    fn a_widened_band_is_kept_and_used() {
        let track = track("zandvoort");
        let n = track.stations().len();
        let ds = track.length() / n as f64;
        let widen: Vec<[f64; 2]> = (0..n)
            .map(|i| {
                let s = i as f64 * ds;
                [if (250.0..400.0).contains(&s) { 1.0 } else { 0.0 }, if (2200.0..2500.0).contains(&s) { 0.5 } else { 0.0 }]
            })
            .collect();
        let line = RacingLine::minimum_curvature_within(&track, 1.2, &widen);
        let (grip, power, drag) = car();
        let (fast, r) = line.minimum_time_within(&track, 1.2, &widen, &grip, &power, &drag);
        println!("widened: {r:?}");
        for l in [&line, &fast] {
            let mut beyond = [0usize; 2];
            for ((s, o), w) in track.stations().iter().zip(&l.offsets).zip(&widen) {
                let band = (s.half_width - 1.2).max(0.0);
                assert!(*o >= -(band + w[0]) - 1e-9 && *o <= band + w[1] + 1e-9, "{o} at {:.0} m", s.s);
                if -*o > band + 1e-6 {
                    beyond[0] += 1;
                }
                if *o > band + 1e-6 {
                    beyond[1] += 1;
                }
            }
            assert!(beyond[0] > 0, "the right-hand room is not used: {beyond:?}");
        }
        assert_eq!(RacingLine::minimum_curvature_within(&track, 1.2, &[]).offsets, RacingLine::minimum_curvature(&track, 1.2).offsets);
    }

    #[test]
    fn the_refined_line_is_faster_and_inside() {
        let id = "zandvoort";
        let track = track(id);
        let line = RacingLine::minimum_curvature(&track, 1.2);
        let (grip, power, drag) = car();
        let t = Instant::now();
        let (fast, r) = line.minimum_time(&track, 1.2, &grip, &power, &drag);
        let took = t.elapsed().as_secs_f64();
        println!("{id}: {r:?} in {took:.3} s");
        assert!(r.after < r.before - 0.05, "{r:?}");
        let check = fast.speed_profile(&grip, &power, &drag).lap_time(&fast);
        assert!((check - r.after).abs() < 1e-9);
        for (s, o) in track.stations().iter().zip(&fast.offsets) {
            assert!(o.abs() <= (s.half_width - 1.2).max(0.0) + 1e-9);
        }
    }
}
