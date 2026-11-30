use apex_core::fmath::PortableMath;
use crate::Track;
use apex_core::math::Vec3;

const GRAVITY: f64 = 9.81;
const MIN_LOAD: f64 = 0.05;

#[derive(Debug, Clone)]
pub struct RacingLine {
    pub offsets: Vec<f64>,
    pub points: Vec<Vec3>,
    pub tangents: Vec<Vec3>,
    pub curvature: Vec<f64>,
    pub distance: Vec<f64>,
    pub grade: Vec<f64>,
    pub vertical_curvature: Vec<f64>,
    pub bank: Vec<f64>,
    pub length: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct GripLimits {
    pub lateral: f64,
    pub braking: f64,
    pub traction: f64,
    pub top_speed: f64,
    pub front: AxleGrip,
    pub rear: AxleGrip,
    pub weight_front: f64,
    pub drive_front: f64,
    pub crest: f64,
    pub transfer: f64,
    pub brake_front: Option<f64>,
    pub scrub: Scrub,
    pub fade: Fade,
}

pub const SCRUB_POINTS: usize = 11;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Scrub {
    pub slip: [f64; SCRUB_POINTS],
    pub rolling: [f64; 2],
}

impl Scrub {
    pub const NONE: Self = Self { slip: [0.0; SCRUB_POINTS], rolling: [0.0; 2] };

    pub fn constant(slip: f64) -> Self {
        Self { slip: [slip; SCRUB_POINTS], rolling: [0.0; 2] }
    }

    pub fn per_lateral(&self, share: f64, v: f64) -> f64 {
        let last = (SCRUB_POINTS - 1) as f64;
        let x = (share.max(0.0) * last).min(last);
        let i = (x.floor() as usize).min(SCRUB_POINTS - 2);
        let slip = self.slip[i] + (x - i as f64) * (self.slip[i + 1] - self.slip[i]);
        slip + self.rolling[0] + self.rolling[1] * v * v
    }
}

pub const FADE_POINTS: usize = 5;
pub const FADE_FROM: f64 = 20.0;
pub const FADE_STEP: f64 = 10.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fade {
    pub at: [f64; FADE_POINTS],
}

impl Fade {
    pub const NONE: Self = Self { at: [1.0; FADE_POINTS] };

    pub fn speed(k: usize) -> f64 {
        FADE_FROM + FADE_STEP * k as f64
    }

    pub fn of(&self, v: f64) -> f64 {
        let last = (FADE_POINTS - 1) as f64;
        let x = ((v - FADE_FROM) / FADE_STEP).clamp(0.0, last);
        let i = (x.floor() as usize).min(FADE_POINTS - 2);
        self.at[i] + (x - i as f64) * (self.at[i + 1] - self.at[i])
    }
}

impl Default for Fade {
    fn default() -> Self {
        Self::NONE
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AxleGrip {
    pub downforce: f64,
    pub growth: f64,
    pub sensitivity: f64,
}

impl AxleGrip {
    pub const PLAIN: Self = Self { downforce: 0.0, growth: 0.0, sensitivity: 0.0 };

    pub fn downforce_at(&self, v: f64) -> f64 {
        self.downforce * (1.0 + self.growth * v * v) * v * v
    }

    pub fn grip(&self, load: f64) -> f64 {
        load * (1.0 + self.sensitivity * (load - 1.0)).max(0.2)
    }
}

fn bank_into(line: &RacingLine, i: usize) -> f64 {
    -line.bank[i] * line.curvature[i].signum()
}

impl GripLimits {
    pub fn uniform(lateral: f64, braking: f64, traction: f64, top_speed: f64, downforce: f64) -> Self {
        let axle = AxleGrip { downforce, ..AxleGrip::PLAIN };
        Self { lateral, braking, traction, top_speed, front: axle, rear: axle, weight_front: 0.5, drive_front: 0.0, crest: 1.0, transfer: 0.0, brake_front: None, scrub: Scrub::NONE, fade: Fade::NONE }
    }

    pub fn loads(&self, line: &RacingLine, i: usize, v: f64) -> [f64; 2] {
        let cos = 1.0 / (1.0 + line.grade[i] * line.grade[i]).sqrt();
        let kv = line.vertical_curvature[i];
        let kv = if kv < 0.0 { kv * self.crest } else { kv };
        let into = bank_into(line, i);
        let body = cos * into.pcos() + v * v * (kv + line.curvature[i].abs() * into.psin()) / GRAVITY;
        [self.front, self.rear].map(|a| (body + a.downforce_at(v) / GRAVITY).max(MIN_LOAD))
    }

    pub fn lateral_of(&self, v: f64) -> f64 {
        self.lateral * self.fade.of(v)
    }

    pub fn lateral_at(&self, line: &RacingLine, i: usize, v: f64) -> f64 {
        let [f, r] = self.loads(line, i, v);
        let into = bank_into(line, i);
        let mu = self.lateral_of(v);
        ((mu * self.front.grip(f).min(self.rear.grip(r)) + GRAVITY * into.psin()) / into.pcos()).max(MIN_LOAD * mu)
    }

    fn demand(&self, line: &RacingLine, i: usize, v: f64) -> f64 {
        let into = bank_into(line, i);
        (v * v * line.curvature[i].abs() * into.pcos() - GRAVITY * into.psin()).max(0.0)
    }

    fn loads_at(&self, line: &RacingLine, i: usize, v: f64, a: f64) -> [f64; 2] {
        let [f, r] = self.loads(line, i, v);
        let moved = self.transfer * a / GRAVITY;
        [(f - moved / self.weight_front).max(MIN_LOAD), (r + moved / (1.0 - self.weight_front)).max(MIN_LOAD)]
    }

    fn left(&self, loads: [f64; 2], ay: f64, v: f64) -> Option<[f64; 2]> {
        let mu = self.lateral_of(v);
        let mut out = [0.0; 2];
        for (k, axle) in [self.front, self.rear].iter().enumerate() {
            let grip = axle.grip(loads[k]);
            let used = ay / (mu * grip);
            if used > 1.0 + 1e-9 {
                return None;
            }
            out[k] = grip * (1.0 - used.min(1.0).powi(2)).sqrt();
        }
        Some(out)
    }

    fn largest(hi: f64, ok: impl Fn(f64) -> bool) -> f64 {
        if !ok(0.0) {
            return 0.0;
        }
        if ok(hi) {
            return hi;
        }
        let (mut lo, mut hi) = (0.0, hi);
        for _ in 0..30 {
            let mid = 0.5 * (lo + hi);
            if ok(mid) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    }

    pub fn braking_at(&self, line: &RacingLine, i: usize, v: f64) -> f64 {
        let ay = self.demand(line, i, v);
        let wf = self.weight_front;
        Self::largest(4.0 * self.braking, |b| {
            self.left(self.loads_at(line, i, v, -b), ay, v).is_some_and(|[f, r]| match self.brake_front {
                Some(bf) => bf * b <= self.braking * wf * f && (1.0 - bf) * b <= self.braking * (1.0 - wf) * r,
                None => b <= self.braking * (wf * f + (1.0 - wf) * r),
            })
        })
    }

    pub fn traction_at(&self, line: &RacingLine, i: usize, v: f64) -> f64 {
        let ay = self.demand(line, i, v);
        let df = self.drive_front;
        Self::largest(4.0 * self.traction, |a| {
            self.left(self.loads_at(line, i, v, a), ay, v).is_some_and(|[f, r]| a <= self.traction * (df * f + (1.0 - df) * r))
        })
    }

    pub fn cornering_drag(&self, line: &RacingLine, i: usize, v: f64) -> f64 {
        let demand = self.demand(line, i, v);
        if demand <= 0.0 {
            return 0.0;
        }
        let [f, r] = self.loads(line, i, v);
        let held = self.lateral_of(v) * self.front.grip(f).min(self.rear.grip(r));
        demand * self.scrub.per_lateral(demand / held.max(1e-9), v)
    }

    pub(crate) fn corner_speed(&self, line: &RacingLine, i: usize) -> f64 {
        let k = line.curvature[i].abs().max(1e-6);
        let spare = |v: f64| self.lateral_at(line, i, v) - v * v * k;
        let mut lo: f64 = 0.0;
        while lo < self.top_speed && spare((lo + 1.0).min(self.top_speed)) > 0.0 {
            lo = (lo + 1.0).min(self.top_speed);
        }
        if lo >= self.top_speed {
            return self.top_speed;
        }
        let mut hi = (lo + 1.0).min(self.top_speed);
        for _ in 0..40 {
            let mid = 0.5 * (lo + hi);
            if spare(mid) > 0.0 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    }
}

#[derive(Debug, Clone)]
pub struct SpeedProfile {
    pub speed: Vec<f64>,
    pub accel: Vec<f64>,
}

impl SpeedProfile {
    pub fn lap_time(&self, line: &RacingLine) -> f64 {
        let n = self.speed.len();
        (0..n).map(|i| line.segment(i) / (0.5 * (self.speed[i] + self.speed[(i + 1) % n])).max(0.1)).sum()
    }
}

impl RacingLine {
    pub fn centreline(track: &Track) -> Self {
        Self::from_offsets(track, vec![0.0; track.stations().len()])
    }

    pub fn minimum_curvature(track: &Track, inset: f64) -> Self {
        Self::minimum_curvature_within(track, inset, &[])
    }

    pub fn minimum_curvature_within(track: &Track, inset: f64, widen: &[[f64; 2]]) -> Self {
        let st = track.stations();
        let n = st.len();
        assert!(widen.is_empty() || widen.len() == n, "one widening per station");
        let length = track.length();
        let band = |half_width: f64| (half_width - inset).max(0.0);
        let sides: [Vec<f64>; 2] = std::array::from_fn(|side| widen.iter().map(|w| w[side]).collect());
        let wider = |u: f64, side: usize| if widen.is_empty() { 0.0 } else { interp_closed(&sides[side], u) };
        let mut coarse: Option<(Vec<f64>, f64)> = None;
        let fine_ds = length / n as f64;
        for h in [32.0, 16.0, 8.0, 4.0, 2.0, fine_ds] {
            let m = if h == fine_ds { n } else { (length / h).round().max(8.0) as usize };
            let ds = length / m as f64;
            let (centre, left, w): (Vec<Vec3>, Vec<Vec3>, Vec<f64>) = if m == n {
                (st.iter().map(|s| s.centre).collect(), st.iter().map(|s| s.left).collect(), st.iter().map(|s| band(s.half_width)).collect())
            } else {
                let samples: Vec<(Vec3, Vec3, f64)> = (0..m).map(|j| sample_station(track, j as f64 * ds)).collect();
                (samples.iter().map(|q| q.0).collect(), samples.iter().map(|q| q.1).collect(), samples.iter().map(|q| band(q.2)).collect())
            };
            let u = |j: usize| j as f64 * ds / fine_ds;
            let lo: Vec<f64> = (0..m).map(|j| -(w[j] + wider(u(j), 0))).collect();
            let hi: Vec<f64> = (0..m).map(|j| w[j] + wider(u(j), 1)).collect();
            let mut off: Vec<f64> = match &coarse {
                None => vec![0.0; m],
                Some((o, cds)) => (0..m).map(|j| interp_closed(o, j as f64 * ds / cds).clamp(lo[j], hi[j])).collect(),
            };
            solve_min_curvature(&centre, &left, &mut off, &lo, &hi, if m == n { 4000 } else { 3000 });
            coarse = Some((off, ds));
        }
        let (off, _) = coarse.expect("at least one level");
        Self::from_offsets(track, off)
    }

    pub fn from_offsets(track: &Track, offsets: Vec<f64>) -> Self {
        let st = track.stations();
        let n = st.len();
        assert_eq!(offsets.len(), n, "one offset per station");
        let points: Vec<Vec3> = st.iter().zip(&offsets).map(|(s, &o)| line_point(s, o)).collect();
        let (tangents, curvature) = (0..n).map(|i| turn_at(&points, i)).unzip();
        let mut distance = Vec::with_capacity(n);
        let mut d = 0.0;
        for i in 0..n {
            distance.push(d);
            d += run_at(&points, i);
        }
        let (grade, vertical_curvature) = (0..n).map(|i| slope_at(&points, i)).unzip();
        let bank = st.iter().zip(&offsets).map(|(s, &o)| s.bank_at(o)).collect();
        Self { offsets, points, tangents, curvature, distance, grade, vertical_curvature, bank, length: d }
    }

    pub fn segment(&self, i: usize) -> f64 {
        let n = self.distance.len();
        if i + 1 < n {
            self.distance[i + 1] - self.distance[i]
        } else {
            self.length - self.distance[n - 1]
        }
    }

    pub fn speed_profile(&self, grip: &GripLimits, power: impl Fn(f64) -> f64, drag: impl Fn(f64) -> f64) -> SpeedProfile {
        let n = self.curvature.len();
        let mut v: Vec<f64> = (0..n).map(|i| grip.corner_speed(self, i)).collect();
        for step in 0..2 * n {
            let i = (2 * n - 1 - step) % n;
            v[i] = v[i].min(self.braked(grip, &drag, i, v[(i + 1) % n], self.segment(i)));
        }
        for step in 0..2 * n {
            let i = step % n;
            let j = (i + 1) % n;
            v[j] = v[j].min(self.driven(grip, &power, &drag, i, v[i], self.segment(i)));
        }
        let accel = (0..n).map(|i| (v[(i + 1) % n].powi(2) - v[i].powi(2)) / (2.0 * self.segment(i).max(1e-6))).collect();
        SpeedProfile { speed: v, accel }
    }

    pub(crate) fn braked(&self, grip: &GripLimits, drag: &impl Fn(f64) -> f64, i: usize, v_next: f64, seg: f64) -> f64 {
        let j = (i + 1) % self.curvature.len();
        let a = grip.braking_at(self, j, v_next) + drag(v_next) + self.climb(i);
        (v_next * v_next + 2.0 * a.max(0.0) * seg).sqrt()
    }

    pub(crate) fn driven(&self, grip: &GripLimits, power: &impl Fn(f64) -> f64, drag: &impl Fn(f64) -> f64, i: usize, v: f64, seg: f64) -> f64 {
        let a = grip.traction_at(self, i, v).min(power(v) - grip.cornering_drag(self, i, v)) - drag(v) - self.climb(i);
        (v * v + 2.0 * a * seg).max(0.0).sqrt()
    }

    fn climb(&self, i: usize) -> f64 {
        GRAVITY * self.grade[i] / (1.0 + self.grade[i] * self.grade[i]).sqrt()
    }

    pub fn curvature_energy(&self) -> f64 {
        (0..self.curvature.len()).map(|i| self.curvature[i].powi(2) * self.segment(i)).sum()
    }
}

pub(crate) fn line_point(s: &crate::Station, offset: f64) -> Vec3 {
    let p = s.centre + s.left * offset;
    Vec3::new(p.x, p.y, s.centre.z + s.surface_rise(offset))
}

pub(crate) const TURN_SPAN: usize = 3;
pub(crate) const SLOPE_SPAN: usize = 5;

fn horiz(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, 0.0)
}

fn point_at(points: &[Vec3], i: isize) -> Vec3 {
    points[i.rem_euclid(points.len() as isize) as usize]
}

pub(crate) fn turn_at(points: &[Vec3], i: usize) -> (Vec3, f64) {
    let (i, k) = (i as isize, TURN_SPAN as isize);
    let (a, b, c) = (horiz(point_at(points, i - k)), horiz(point_at(points, i)), horiz(point_at(points, i + k)));
    let tangent = (c - a).try_normalize().unwrap_or(Vec3::new(1.0, 0.0, 0.0));
    let (u, v) = (b - a, c - b);
    let cross = u.x * v.y - u.y * v.x;
    let denom = u.length() * v.length() * (c - a).length();
    (tangent, if denom > 0.0 { 2.0 * cross / denom } else { 0.0 })
}

pub(crate) fn run_at(points: &[Vec3], i: usize) -> f64 {
    let i = i as isize;
    (horiz(point_at(points, i + 1)) - horiz(point_at(points, i))).length()
}

pub(crate) fn slope_at(points: &[Vec3], i: usize) -> (f64, f64) {
    let (i, v) = (i as isize, SLOPE_SPAN as isize);
    let at = |k: isize| point_at(points, k);
    let run = |a: isize, b: isize| (horiz(at(b)) - horiz(at(a))).length().max(1e-6);
    let (h0, h1) = (run(i - v, i), run(i, i + v));
    let (g0, g1) = ((at(i).z - at(i - v).z) / h0, (at(i + v).z - at(i).z) / h1);
    let g = (at(i + v).z - at(i - v).z) / (h0 + h1);
    (g, (g1 - g0) / (0.5 * (h0 + h1)) * (1.0 + g * g).ppowf(-1.5))
}

fn sample_station(track: &Track, s: f64) -> (Vec3, Vec3, f64) {
    let st = track.stations();
    let n = st.len();
    let u = s / (track.length() / n as f64);
    let i = u.floor();
    let f = u - i;
    let (a, b) = (st[i as usize % n], st[(i as usize + 1) % n]);
    let left = (a.left * (1.0 - f) + b.left * f).try_normalize().unwrap_or(a.left);
    (a.centre * (1.0 - f) + b.centre * f, left, a.half_width * (1.0 - f) + b.half_width * f)
}

pub(crate) fn interp_closed(v: &[f64], u: f64) -> f64 {
    let n = v.len();
    let u = u.rem_euclid(n as f64);
    let i = u.floor();
    let f = u - i;
    let i = i as usize % n;
    v[i] * (1.0 - f) + v[(i + 1) % n] * f
}

fn solve_min_curvature(centre: &[Vec3], left: &[Vec3], off: &mut [f64], lo: &[f64], hi: &[f64], max_sweeps: usize) {
    let m = off.len();
    let idx = |j: isize| j.rem_euclid(m as isize) as usize;
    let p = |off: &[f64], j: isize| {
        let k = idx(j);
        let q = centre[k] + left[k] * off[k];
        (q.x, q.y)
    };
    const OMEGA: f64 = 1.7;
    for _ in 0..max_sweeps {
        let mut biggest: f64 = 0.0;
        for j in 0..m as isize {
            let k = idx(j);
            let e = |c: isize| {
                let (a, b, d) = (p(off, c - 1), p(off, c), p(off, c + 1));
                (a.0 - 2.0 * b.0 + d.0, a.1 - 2.0 * b.1 + d.1)
            };
            let (em, e0, ep) = (e(j - 1), e(j), e(j + 1));
            let l = left[k];
            let g = l.x * (em.0 - 2.0 * e0.0 + ep.0) + l.y * (em.1 - 2.0 * e0.1 + ep.1);
            let hess = 6.0 * (l.x * l.x + l.y * l.y);
            let new = (off[k] - OMEGA * g / hess).clamp(lo[k], hi[k]);
            biggest = biggest.max((new - off[k]).abs());
            off[k] = new;
        }
        if biggest < 1e-7 {
            break;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Track;
    use std::path::Path;

    fn zandvoort() -> Track {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        Track::load(&data, "tracks/zandvoort.toml").expect("track")
    }

    fn grip(g: f64) -> GripLimits {
        GripLimits::uniform(g * 9.81, g * 9.81, 0.6 * g * 9.81, 60.0, 0.0)
    }

    #[test]
    fn minimum_curvature_line_is_inside_and_straighter() {
        let track = zandvoort();
        let inset = 1.2;
        let line = RacingLine::minimum_curvature(&track, inset);
        let centre = RacingLine::centreline(&track);
        let band: Vec<f64> = track.stations().iter().map(|s| (s.half_width - inset).max(0.0)).collect();
        let over = line.offsets.iter().zip(&band).fold(f64::MIN, |a, (o, w)| a.max(o.abs() - w));
        let at_edge = line.offsets.iter().zip(&band).filter(|(o, w)| o.abs() > *w - 0.01).count();
        let (e_line, e_centre) = (line.curvature_energy(), centre.curvature_energy());
        let k_max = |l: &RacingLine| l.curvature.iter().fold(0.0f64, |a, k| a.max(k.abs()));
        println!(
            "curvature energy {e_line:.4} vs centreline {e_centre:.4}; tightest radius {:.1} vs {:.1} m; {at_edge} stations at the edge; length {:.1} vs {:.1} m",
            1.0 / k_max(&line),
            1.0 / k_max(&centre),
            line.length,
            centre.length
        );
        assert!(over <= 1e-12, "line {over} m outside its band");
        let uses = |sign: f64| line.offsets.iter().zip(&band).any(|(o, w)| sign * o > w - 0.01);
        assert!(uses(1.0) && uses(-1.0), "line does not use the width");
        assert!(e_line < 0.85 * e_centre, "curvature energy {e_line} vs centreline {e_centre}");
        let esses = |l: &RacingLine| l.curvature[1250..1400].iter().fold(0.0f64, |a, k| a.max(k.abs()));
        println!("S-bends (s 1250-1400 m) tightest radius {:.0} vs {:.0} m", 1.0 / esses(&line), 1.0 / esses(&centre));
        assert!(esses(&line) < 0.5 * esses(&centre), "S-bends not straightened");
        let n = line.curvature.len();
        let jump = (0..n).map(|i| (line.curvature[(i + 1) % n] - line.curvature[i]).abs()).fold(0.0, f64::max);
        assert!(jump < 0.01, "curvature jumps {jump} 1/m between stations");
    }

    #[test]
    fn solver_reaches_a_constrained_minimum() {
        let track = zandvoort();
        let inset = 1.2;
        let line = RacingLine::minimum_curvature(&track, inset);
        let st = track.stations();
        let (centre, left): (Vec<Vec3>, Vec<Vec3>) = st.iter().map(|s| (s.centre, s.left)).unzip();
        let objective = |off: &[f64]| {
            let m = off.len();
            let p = |j: usize| centre[j % m] + left[j % m] * off[j % m];
            (0..m)
                .map(|j| {
                    let (a, b, c) = (p(j + m - 1), p(j), p(j + 1));
                    (a.x - 2.0 * b.x + c.x).powi(2) + (a.y - 2.0 * b.y + c.y).powi(2)
                })
                .sum::<f64>()
        };
        let base = objective(&line.offsets);
        let mut worst_gain: f64 = 0.0;
        for k in (0..st.len()).step_by(7) {
            for d in [-0.01, 0.01] {
                let mut o = line.offsets.clone();
                let w = (st[k].half_width - inset).max(0.0);
                o[k] = (o[k] + d).clamp(-w, w);
                worst_gain = worst_gain.max(base - objective(&o));
            }
        }
        assert!(worst_gain < 1e-9 * base.max(1e-9) + 1e-12, "a nudge lowers the objective by {worst_gain:e} of {base:e}");
    }

    #[test]
    fn speed_profile_respects_grip_and_braking() {
        let track = zandvoort();
        let line = RacingLine::minimum_curvature(&track, 1.2);
        let g = grip(1.0);
        let prof = line.speed_profile(&g, |v| 80e3 / (500.0 * v.max(1.0)), |v| 0.5 * 1.2 * 0.55 * v * v / 500.0);
        let n = prof.speed.len();
        for i in 0..n {
            let v = prof.speed[i];
            let into = bank_into(&line, i);
            let load = (into.pcos() + v * v * (line.vertical_curvature[i] + line.curvature[i].abs() * into.psin()) / GRAVITY).max(MIN_LOAD);
            let demand = v * v * line.curvature[i].abs() * into.pcos() - GRAVITY * into.psin();
            assert!(demand <= g.lateral * load * (1.0 + 1e-6) + 1e-9, "station {i}: {v} m/s on k {}", line.curvature[i]);
            let a = prof.accel[i];
            let most = g.braking * load.max(1.2) + 0.5 * 1.2 * 0.55 * 60.0 * 60.0 / 500.0 + GRAVITY * line.grade[i].max(0.0) + 0.5;
            assert!(a >= -most, "station {i}: {a} m/s^2");
            assert!(v <= g.top_speed + 1e-9);
        }
        let t = prof.lap_time(&line);
        let centre = RacingLine::centreline(&track);
        let tc = centre.speed_profile(&g, |v| 80e3 / (500.0 * v.max(1.0)), |v| 0.5 * 1.2 * 0.55 * v * v / 500.0).lap_time(&centre);
        println!("predicted flying lap at 1.0 g: racing line {t:.2} s, centreline {tc:.2} s");
        assert!(t < tc - 1.0, "racing line {t:.2} s not faster than centreline {tc:.2} s");
        let t2 = line.speed_profile(&grip(1.2), |v| 80e3 / (500.0 * v.max(1.0)), |v| 0.5 * 1.2 * 0.55 * v * v / 500.0).lap_time(&line);
        assert!(t2 < t);
    }

    #[test]
    fn centreline_line_matches_the_track() {
        let track = zandvoort();
        let line = RacingLine::centreline(&track);
        assert!((line.length / track.length() - 1.0).abs() < 1e-3, "{} vs {}", line.length, track.length());
        let n = line.curvature.len();
        let mean = |k: &dyn Fn(usize) -> f64, i: usize| (0..5).map(|j| k((i + n + j - 2) % n)).sum::<f64>() / 5.0;
        let worst = (0..n)
            .map(|i| (mean(&|j| line.curvature[j], i) - mean(&|j| track.stations()[j].curvature, i)).abs())
            .fold(0.0, f64::max);
        assert!(worst < 2e-3, "curvature differs by {worst} 1/m");
    }

    fn ring(r: f64) -> RacingLine {
        let n = (std::f64::consts::TAU * r).round() as usize;
        let ds = std::f64::consts::TAU * r / n as f64;
        RacingLine {
            offsets: vec![0.0; n],
            points: vec![Vec3::ZERO; n],
            tangents: vec![Vec3::new(1.0, 0.0, 0.0); n],
            curvature: vec![1.0 / r; n],
            distance: (0..n).map(|i| i as f64 * ds).collect(),
            grade: vec![0.0; n],
            vertical_curvature: vec![0.0; n],
            bank: vec![0.0; n],
            length: n as f64 * ds,
        }
    }

    #[test]
    fn crests_dips_and_banking_change_the_corner_speed() {
        let g = grip(1.0);
        let speed = |line: &RacingLine| line.speed_profile(&g, |_| 50.0, |_| 0.0).speed[0];
        let flat = ring(50.0);
        let v_flat = speed(&flat);
        assert!((v_flat - (g.lateral * 50.0).sqrt()).abs() < 1e-9, "{v_flat}");
        let with = |f: &dyn Fn(&mut RacingLine)| {
            let mut l = ring(50.0);
            f(&mut l);
            speed(&l)
        };
        let crest = with(&|l| l.vertical_curvature.fill(-1.0 / 300.0));
        let expected = (g.lateral / (1.0 / 50.0 + g.lateral / GRAVITY / 300.0)).sqrt();
        assert!((crest - expected).abs() < 1e-6 && crest < v_flat, "crest {crest} vs {expected}");
        let dip = with(&|l| l.vertical_curvature.fill(1.0 / 300.0));
        assert!(dip > v_flat, "dip {dip}");
        let into = with(&|l| l.bank.fill(-5f64.to_radians()));
        let away = with(&|l| l.bank.fill(5f64.to_radians()));
        assert!(into > v_flat && away < v_flat, "into {into}, away {away}, flat {v_flat}");
        let (s, c, mu) = (5f64.to_radians().psin(), 5f64.to_radians().pcos(), g.lateral / GRAVITY);
        assert!((into * into / 50.0 - GRAVITY * (s + mu * c) / (c - mu * s)).abs() < 1e-6, "into {into}");
        assert!((away * away / 50.0 - GRAVITY * (mu * c - s) / (c + mu * s)).abs() < 1e-6, "away {away}");
    }

    #[test]
    fn grade_helps_braking_uphill() {
        let g = grip(1.0);
        let braking_zone = |grade: f64| {
            let mut line = ring(2000.0);
            let n = line.curvature.len();
            line.curvature[n - 20..].fill(1.0 / 20.0);
            line.grade.fill(grade);
            let prof = line.speed_profile(&GripLimits { top_speed: 50.0, ..g }, |_| 50.0, |_| 0.0);
            prof.speed[..n - 20].iter().rev().take_while(|&&v| v < 49.99).count()
        };
        let (level, up, down) = (braking_zone(0.0), braking_zone(0.1), braking_zone(-0.1));
        assert!(up < level && level < down, "braking zone up {up}, level {level}, down {down} m");
        let ratio = down as f64 / up as f64;
        let expected = (g.braking + 0.0995 * GRAVITY) / (g.braking - 0.0995 * GRAVITY);
        assert!((ratio / expected - 1.0).abs() < 0.1, "{ratio} vs {expected}");
    }

    #[test]
    fn the_weaker_axle_sets_the_corner_speed() {
        let speed = |g: &GripLimits, f: &dyn Fn(&mut RacingLine)| {
            let mut l = ring(300.0);
            f(&mut l);
            l.speed_profile(g, |_| 50.0, |_| 0.0).speed[0]
        };
        let flat = |_: &mut RacingLine| {};
        let plain = GripLimits { top_speed: 120.0, ..grip(1.0) };
        let v_plain = speed(&plain, &flat);
        let d = AxleGrip { downforce: 0.001, ..AxleGrip::PLAIN };
        let rear_only = GripLimits { rear: d, ..plain };
        let both = GripLimits { front: d, rear: d, ..plain };
        let (v_rear, v_both) = (speed(&rear_only, &flat), speed(&both, &flat));
        println!("ring 300 m: no wings {v_plain:.2}, rear downforce {v_rear:.2}, both {v_both:.2} m/s");
        assert!((v_rear - v_plain).abs() < 1e-6, "{v_rear} vs {v_plain}");
        assert!(v_both > v_plain + 3.0);
        let expected = (plain.lateral / (1.0 / 300.0 - plain.lateral * 0.001 / GRAVITY)).sqrt();
        assert!((v_both - expected).abs() < 1e-6, "{v_both} vs {expected}");
        let sensitive = AxleGrip { sensitivity: -0.1, ..d };
        let v_sens = speed(&GripLimits { front: sensitive, rear: sensitive, ..plain }, &flat);
        assert!(v_sens < v_both - 0.5 && v_sens > v_plain, "{v_sens}");
        let crest = |l: &mut RacingLine| l.vertical_curvature.fill(-1.0 / 400.0);
        let (q, margin) = (speed(&plain, &crest), speed(&GripLimits { crest: 1.2, ..plain }, &crest));
        assert!(margin < q && q < v_plain, "crest {q}, with margin {margin}");
    }

    #[test]
    fn load_transfer_limits_driving_and_braking_in_a_corner() {
        let mut l = ring(100.0);
        l.curvature.fill(0.0);
        let g = GripLimits { transfer: 0.1, weight_front: 0.4, traction: 0.6 * 9.81, ..grip(1.0) };
        let a = g.traction_at(&l, 0, 20.0);
        let expected = g.traction / (1.0 - 0.1 * g.traction / (GRAVITY * 0.6));
        assert!((a - expected).abs() < 1e-6, "{a} vs {expected}");
        assert!(g.braking_at(&l, 0, 20.0) > g.braking - 1e-6);
        let l = ring(100.0);
        let v = (g.lateral * 100.0).sqrt();
        assert!(g.traction_at(&l, 0, v) < 1e-6 && g.braking_at(&l, 0, v) < 1e-6);
        let v = 0.995 * v;
        let none = GripLimits { transfer: 0.0, ..g };
        let (with, without) = (g.traction_at(&l, 0, v), none.traction_at(&l, 0, v));
        assert!(with > 0.0 && with < without, "drive {with} with transfer vs {without}");
        assert!(g.braking_at(&l, 0, v) < none.braking_at(&l, 0, v));
    }

    #[test]
    fn a_fixed_brake_balance_brakes_less_in_a_corner() {
        let l = ring(100.0);
        let g = GripLimits { transfer: 0.12, weight_front: 0.4, ..grip(1.3) };
        let v = (0.8 * g.lateral * 100.0).sqrt();
        let ideal = g.braking_at(&l, 0, v);
        let fixed = GripLimits { brake_front: Some(0.55), ..g }.braking_at(&l, 0, v);
        assert!(fixed > 0.0 && fixed < ideal, "fixed {fixed} vs ideal {ideal}");
        let mut straight = ring(100.0);
        straight.curvature.fill(0.0);
        let ideal = g.braking_at(&straight, 0, 20.0);
        let matched = GripLimits { brake_front: Some(0.556), ..g }.braking_at(&straight, 0, 20.0);
        let forward = GripLimits { brake_front: Some(0.7), ..g }.braking_at(&straight, 0, 20.0);
        assert!((matched - ideal).abs() < 0.01 * ideal, "matched {matched} vs ideal {ideal}");
        assert!(forward < 0.95 * ideal, "too far forward {forward} vs {ideal}");
    }

    #[test]
    fn a_grip_fade_lowers_only_the_fast_corners() {
        let fade = Fade { at: [1.0, 1.0, 0.98, 0.96, 0.94] };
        assert_eq!(fade.of(10.0), 1.0);
        assert!((fade.of(45.0) - 0.97).abs() < 1e-12);
        assert_eq!(fade.of(90.0), 0.94);
        let d = AxleGrip { downforce: 0.001, ..AxleGrip::PLAIN };
        let plain = GripLimits { top_speed: 120.0, front: d, rear: d, ..grip(1.3) };
        let faded = GripLimits { fade, ..plain };
        let speed = |g: &GripLimits, r: f64| ring(r).speed_profile(g, |_| 50.0, |_| 0.0).speed[0];
        let (slow, fast) = (40.0, 400.0);
        assert!(speed(&plain, slow) < 25.0 && (speed(&faded, slow) - speed(&plain, slow)).abs() < 1e-9, "a slow corner keeps its speed");
        let (v, v_faded) = (speed(&plain, fast), speed(&faded, fast));
        assert!(v > 60.0 && v_faded < v, "fast corner {v_faded} against {v}");
        let held = |g: &GripLimits, v: f64| g.lateral_of(v) * g.front.grip(1.0 + g.front.downforce_at(v) / GRAVITY);
        assert!((v_faded * v_faded / fast - held(&faded, v_faded)).abs() < 1e-6, "the faded grip holds the corner");
    }

    #[test]
    fn cornering_drag_takes_from_the_power_not_the_grip() {
        let l = ring(100.0);
        let plain = GripLimits { top_speed: 120.0, ..grip(1.3) };
        let scrubbing = GripLimits { scrub: Scrub::constant(0.03), ..plain };
        let v = (0.6 * plain.lateral * 100.0).sqrt();
        let ay = v * v / 100.0;
        let gain = |g: &GripLimits, power: f64| {
            let next = l.driven(g, &|_| power, &|_| 0.0, 0, v, 1.0);
            0.5 * (next * next - v * v)
        };
        let short = 0.5;
        assert!((gain(&plain, short) - gain(&scrubbing, short) - 0.03 * ay).abs() < 1e-9, "power-limited: the drag comes off");
        let ample = 50.0;
        assert!((gain(&plain, ample) - gain(&scrubbing, ample)).abs() < 1e-9, "grip-limited: the friction circle already holds it");
        let mut straight = ring(100.0);
        straight.curvature.fill(0.0);
        assert_eq!(scrubbing.cornering_drag(&straight, 0, v), 0.0);
    }

    #[test]
    fn cornering_drag_follows_the_share_of_the_grip_used_and_the_rolling_loss() {
        let l = ring(100.0);
        let slip = std::array::from_fn(|k| 0.05 * (k as f64 / (SCRUB_POINTS - 1) as f64).powi(2));
        let g = GripLimits { top_speed: 120.0, scrub: Scrub { slip, rolling: [0.01, 1e-5] }, ..grip(1.3) };
        let drag_at = |share: f64| {
            let v = (share * g.lateral * 100.0).sqrt();
            let ay = v * v / 100.0;
            (g.cornering_drag(&l, 0, v) / ay, 0.05 * share * share + 0.01 + 1e-5 * v * v)
        };
        for share in [0.3, 0.6, 0.9] {
            let (got, want) = drag_at(share);
            assert!((got - want).abs() < 2e-3, "share {share}: {got} per lateral m/s^2 against {want}");
        }
        assert!(drag_at(0.9).0 > 2.0 * drag_at(0.3).0, "near the limit the tires slip more for each m/s^2");
    }
}
