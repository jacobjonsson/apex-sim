use std::collections::HashMap;

type P = (f64, f64);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum What {
    Height,
    Bank,
}

impl What {
    pub fn name(self) -> &'static str {
        match self {
            Self::Height => "height",
            Self::Bank => "bank",
        }
    }

    pub fn unit(self) -> &'static str {
        match self {
            Self::Height => "m",
            Self::Bank => "deg",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Set,
    Shift,
}

impl Mode {
    pub fn name(self) -> &'static str {
        match self {
            Self::Set => "set",
            Self::Shift => "shift",
        }
    }
}

pub const DEFAULT_BLEND: f64 = 30.0;
pub const BLEND_RANGE: [f64; 2] = [5.0, 1000.0];
pub const DEFAULT_VERGE: f64 = 25.0;
pub const VERGE_RANGE: [f64; 2] = [0.0, 200.0];
pub const BANK_LIMIT: f64 = 35.0;
pub const SHIFT_LIMIT: f64 = 30.0;
pub const HEIGHT_RANGE: [f64; 2] = [-500.0, 6000.0];
pub const MIN_SPACING: f64 = 2.0;
pub const MAX_SPAN: f64 = 0.5;
pub const FULL_BEYOND: f64 = 2.0;

#[derive(Debug, Clone, PartialEq)]
pub struct Edit {
    pub id: String,
    pub what: What,
    pub mode: Mode,
    pub points: Vec<[f64; 3]>,
    pub blend: f64,
    pub verge: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Done {
    pub from: f64,
    pub to: f64,
    pub points: Vec<[f64; 3]>,
    pub max_change: f64,
    pub max_at: f64,
    pub stations: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Applied {
    pub id: String,
    pub what: What,
    pub mode: Mode,
    pub result: Result<Done, String>,
}

impl Applied {
    pub fn message(&self) -> String {
        match &self.result {
            Err(e) => e.clone(),
            Ok(d) => {
                let u = self.what.unit();
                let pts: Vec<String> = d.points.iter().map(|p| format!("s {:.0}: {:.2} -> {:.2}", p[0], p[1], p[2])).collect();
                format!(
                    "{} {} at {} point(s), s {:.1} .. {:.1} m; {} stations changed, at most {:+.2} {u} (s {:.0}); {u}: {}",
                    self.what.name(),
                    self.mode.name(),
                    d.points.len(),
                    d.from,
                    d.to,
                    d.stations,
                    d.max_change,
                    d.max_at,
                    pts.join(", ")
                )
            }
        }
    }
}

pub fn slopes(u: &[f64], d: &[f64]) -> Vec<f64> {
    let n = u.len();
    let mut m = vec![0.0; n];
    for k in 1..n.saturating_sub(1) {
        let (h0, h1) = (u[k] - u[k - 1], u[k + 1] - u[k]);
        let (s0, s1) = ((d[k] - d[k - 1]) / h0, (d[k + 1] - d[k]) / h1);
        if s0 * s1 > 0.0 {
            let (w0, w1) = (2.0 * h1 + h0, h1 + 2.0 * h0);
            m[k] = (w0 + w1) / (w0 / s0 + w1 / s1);
        }
    }
    m
}

pub fn fade(t: f64) -> f64 {
    if t <= 0.0 {
        return 1.0;
    }
    if t >= 1.0 {
        return 0.0;
    }
    1.0 - t * t * t * (t * (6.0 * t - 15.0) + 10.0)
}

pub fn offset_at(u: &[f64], d: &[f64], m: &[f64], blend: f64, x: f64) -> f64 {
    let n = u.len();
    let last = u[n - 1];
    if x <= 0.0 {
        return d[0] * fade(-x / blend);
    }
    if x >= last {
        return d[n - 1] * fade((x - last) / blend);
    }
    let k = u.partition_point(|&v| v <= x).clamp(1, n - 1) - 1;
    let h = u[k + 1] - u[k];
    let t = (x - u[k]) / h;
    let (t2, t3) = (t * t, t * t * t);
    (2.0 * t3 - 3.0 * t2 + 1.0) * d[k] + (t3 - 2.0 * t2 + t) * h * m[k] + (-2.0 * t3 + 3.0 * t2) * d[k + 1] + (t3 - t2) * h * m[k + 1]
}

fn value_at(v: &[f64], s: &[f64], length: f64, x: f64) -> f64 {
    let n = s.len();
    let x = x.rem_euclid(length);
    let k = s.partition_point(|&a| a <= x).max(1) - 1;
    let (s1, v1) = if k + 1 < n { (s[k + 1], v[k + 1]) } else { (length, v[0]) };
    let h = (s1 - s[k]).max(1e-9);
    v[k] + (v1 - v[k]) * (x - s[k]) / h
}

pub fn s_of(centre: &[P], lefts: &[P], s: &[f64], length: f64, p: P) -> f64 {
    let j = (0..centre.len()).min_by(|&a, &b| dist(centre[a], p).total_cmp(&dist(centre[b], p))).unwrap_or(0);
    let t = (lefts[j].1, -lefts[j].0);
    (s[j] + (p.0 - centre[j].0) * t.0 + (p.1 - centre[j].1) * t.1).rem_euclid(length)
}

fn dist(a: P, b: P) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

#[derive(Debug, Clone, Copy)]
pub struct Lap<'a> {
    pub centre: &'a [P],
    pub lefts: &'a [P],
    pub s: &'a [f64],
    pub length: f64,
}

pub fn apply(edits: &[Edit], lap: &Lap, height: &mut [f64], bank: &mut [f64]) -> (Vec<Applied>, Vec<Vec<String>>, Vec<f64>) {
    let m = lap.s.len();
    let mut by = vec![Vec::new(); m];
    let mut verge = vec![0.0f64; m];
    let mut out = Vec::new();
    for e in edits {
        let values = if e.what == What::Height { &mut *height } else { &mut *bank };
        let result = apply_one(e, lap, values).map(|(done, changed)| {
            for j in changed {
                by[j].push(e.id.clone());
                verge[j] = verge[j].max(e.verge);
            }
            done
        });
        out.push(Applied { id: e.id.clone(), what: e.what, mode: e.mode, result });
    }
    (out, by, verge)
}

fn apply_one(e: &Edit, lap: &Lap, v: &mut [f64]) -> Result<(Done, Vec<usize>), String> {
    let (s, length) = (lap.s, lap.length);
    if e.points.is_empty() {
        return Err("no points".into());
    }
    let at: Vec<f64> = e.points.iter().map(|p| s_of(lap.centre, lap.lefts, s, length, (p[0], p[1]))).collect();
    let u: Vec<f64> = at.iter().map(|&a| (a - at[0]).rem_euclid(length)).collect();
    for k in 1..u.len() {
        if u[k] - u[k - 1] < MIN_SPACING {
            return Err(format!(
                "its points are not in driving order {MIN_SPACING} m apart or more: point {} (s {:.1}) is {:.1} m on from point {} (s {:.1})",
                k + 1,
                at[k],
                u[k] - u[k - 1],
                k,
                at[k - 1]
            ));
        }
    }
    let span = u[u.len() - 1];
    if span > MAX_SPAN * length || span + 2.0 * e.blend > length - 1.0 {
        return Err(format!(
            "from its first point to its last is {span:.0} m in driving order (with 2 x {:.0} m of blend), over half the {length:.0} m lap: are its points in driving order? (a longer edit: make it two)",
            e.blend
        ));
    }
    let before: Vec<f64> = at.iter().map(|&x| value_at(v, s, length, x)).collect();
    let d: Vec<f64> = e.points.iter().zip(&before).map(|(p, b)| if e.mode == Mode::Set { p[2] - b } else { p[2] }).collect();
    let slope = slopes(&u, &d);
    let mut changed = Vec::new();
    let (mut max_change, mut max_at) = (0.0f64, at[0]);
    for (j, value) in v.iter_mut().enumerate() {
        let mut x = (s[j] - at[0]).rem_euclid(length);
        if x > span + e.blend {
            x -= length;
            if x < -e.blend {
                continue;
            }
        }
        let off = offset_at(&u, &d, &slope, e.blend, x);
        if off != 0.0 {
            *value += off;
            changed.push(j);
            if off.abs() > max_change.abs() {
                (max_change, max_at) = (off, s[j]);
            }
        }
    }
    let points = at.iter().zip(&before).map(|(&x, &b)| [x, b, value_at(v, s, length, x)]).collect();
    Ok((Done { from: at[0], to: at[at.len() - 1], points, max_change, max_at, stations: changed.len() }, changed))
}

#[derive(Debug, Clone, Default)]
pub struct Lift {
    pos: Vec<P>,
    left: Vec<P>,
    full: Vec<f64>,
    dz: Vec<f64>,
    dt: Vec<f64>,
    reach: Vec<f64>,
    bbox: [f64; 4],
    cell: f64,
    buckets: HashMap<(i64, i64), Vec<usize>>,
    radius: f64,
}

const LIFT_CELL: f64 = 10.0;

impl Lift {
    pub fn none() -> Self {
        Self::default()
    }

    pub fn is_empty(&self) -> bool {
        self.buckets.is_empty()
    }

    pub fn new(centre: &[P], lefts: &[P], width: &[f64], dz: &[f64], dt: &[f64], verge: &[f64]) -> Self {
        let m = centre.len();
        let edited: Vec<usize> = (0..m).filter(|&j| dz[j] != 0.0 || dt[j] != 0.0).collect();
        if edited.is_empty() {
            return Self::none();
        }
        let full: Vec<f64> = width.iter().map(|w| 0.5 * w + FULL_BEYOND).collect();
        let along = |a: usize, b: usize| {
            let k = a.abs_diff(b);
            k.min(m - k) as f64
        };
        let mut reach = vec![0.0; m];
        for &j in &edited {
            let gap = (0..m).filter(|&i| along(i, j) > 20.0 && along(i, j) > 3.0 * dist(centre[i], centre[j])).map(|i| dist(centre[i], centre[j])).fold(f64::INFINITY, f64::min);
            reach[j] = verge[j].min((0.5 * gap - full[j]).max(0.5));
        }
        let radius = edited.iter().map(|&j| full[j] + reach[j]).fold(0.0, f64::max);
        let (mut w, mut s, mut e, mut n) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
        for &j in &edited {
            let r = full[j] + reach[j];
            (w, s, e, n) = (w.min(centre[j].0 - r), s.min(centre[j].1 - r), e.max(centre[j].0 + r), n.max(centre[j].1 + r));
        }
        let mut buckets: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        for (j, p) in centre.iter().enumerate() {
            if p.0 >= w - radius && p.0 <= e + radius && p.1 >= s - radius && p.1 <= n + radius {
                buckets.entry(((p.0 / LIFT_CELL).floor() as i64, (p.1 / LIFT_CELL).floor() as i64)).or_default().push(j);
            }
        }
        Self { pos: centre.to_vec(), left: lefts.to_vec(), full, dz: dz.to_vec(), dt: dt.to_vec(), reach, bbox: [w, s, e, n], cell: LIFT_CELL, buckets, radius }
    }

    pub fn at(&self, e: f64, n: f64) -> Option<f64> {
        let b = self.bbox;
        if self.buckets.is_empty() || e < b[0] || e > b[2] || n < b[1] || n > b[3] {
            return None;
        }
        let r = (self.radius / self.cell).ceil() as i64;
        let (kx, ky) = ((e / self.cell).floor() as i64, (n / self.cell).floor() as i64);
        let mut best: Option<(usize, f64)> = None;
        for bx in kx - r..=kx + r {
            for by in ky - r..=ky + r {
                for &j in self.buckets.get(&(bx, by)).into_iter().flatten() {
                    let d = dist(self.pos[j], (e, n));
                    if best.is_none_or(|(_, bd)| d < bd) {
                        best = Some((j, d));
                    }
                }
            }
        }
        let (j, d) = best?;
        if d > self.radius || (self.dz[j] == 0.0 && self.dt[j] == 0.0) {
            return None;
        }
        let off = (e - self.pos[j].0) * self.left[j].0 + (n - self.pos[j].1) * self.left[j].1;
        let full = self.full[j];
        let w = if off.abs() <= full { 1.0 } else { fade((off.abs() - full) / self.reach[j].max(1e-9)) };
        let change = w * (self.dz[j] + self.dt[j] * off.clamp(-full, full));
        (change != 0.0).then_some(change)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn circle(r: f64) -> (Vec<P>, Vec<P>, Vec<f64>, f64) {
        let length = std::f64::consts::TAU * r;
        let m = length.round() as usize;
        let ds = length / m as f64;
        let a = |j: usize| j as f64 * ds / r;
        let centre = (0..m).map(|j| (r * a(j).cos(), r * a(j).sin())).collect();
        let lefts = (0..m).map(|j| (-a(j).cos(), -a(j).sin())).collect();
        let s = (0..m).map(|j| j as f64 * ds).collect();
        (centre, lefts, s, length)
    }

    fn at_s(r: f64, x: f64) -> [f64; 2] {
        let a = x / r;
        [r * a.cos(), r * a.sin()]
    }

    fn edit(what: What, mode: Mode, pts: &[(f64, f64)], r: f64, blend: f64) -> Edit {
        Edit { id: "z1".into(), what, mode, points: pts.iter().map(|&(x, v)| { let g = at_s(r, x); [g[0], g[1], v] }).collect(), blend, verge: 20.0 }
    }

    #[test]
    fn set_hits_its_values_and_fades_out() {
        let r = 400.0;
        let (centre, lefts, s, length) = circle(r);
        let lap = Lap { centre: &centre, lefts: &lefts, s: &s, length };
        let measured: Vec<f64> = s.iter().map(|x| 100.0 + 2.0 * (x / 50.0).sin()).collect();
        let mut h = measured.clone();
        let mut b = vec![0.0; s.len()];
        let e = edit(What::Height, Mode::Set, &[(500.0, 110.0), (800.0, 104.0), (1100.0, 107.5)], r, 40.0);
        let (out, by, verge) = apply(&[e], &lap, &mut h, &mut b);
        let done = out[0].result.as_ref().unwrap();
        for (p, want) in done.points.iter().zip([110.0, 104.0, 107.5]) {
            assert!((p[2] - want).abs() < 1e-3, "{p:?}");
        }
        for (j, x) in s.iter().enumerate() {
            if *x < 460.0 - 0.5 || *x > 1140.0 + 0.5 {
                assert_eq!(h[j], measured[j], "s {x}");
                assert!(by[j].is_empty() && verge[j] == 0.0);
            }
        }
        assert!(b.iter().all(|&v| v == 0.0));
    }

    #[test]
    fn the_blend_is_smooth_at_both_ends() {
        let (u, d) = ([0.0, 100.0, 250.0], [3.0, -1.0, 2.0]);
        let m = slopes(&u, &d);
        let blend = 30.0;
        let f = |x: f64| offset_at(&u, &d, &m, blend, x);
        let h = 1e-4;
        for x in [-blend, 0.0, 100.0, 250.0, 250.0 + blend] {
            let (a, b) = (f(x - h), f(x + h));
            assert!((a - b).abs() < 1e-6, "step at {x}: {a} {b}");
            let (sa, sb) = ((f(x) - f(x - h)) / h, (f(x + h) - f(x)) / h);
            assert!((sa - sb).abs() < 1e-3, "slope jump at {x}: {sa} {sb}");
        }
        assert!((f(0.0) - 3.0).abs() < 1e-12 && (f(100.0) + 1.0).abs() < 1e-12 && (f(250.0) - 2.0).abs() < 1e-12);
        assert_eq!(f(-blend - 0.1), 0.0);
        assert_eq!(f(250.0 + blend + 0.1), 0.0);
        for k in 0..=250 {
            let v = f(f64::from(k));
            assert!((-1.0 - 1e-9..=3.0 + 1e-9).contains(&v), "{k}: {v}");
        }
    }

    #[test]
    fn an_edit_runs_across_the_start_line() {
        let r = 300.0;
        let (centre, lefts, s, length) = circle(r);
        let lap = Lap { centre: &centre, lefts: &lefts, s: &s, length };
        let mut h = vec![50.0; s.len()];
        let mut b = vec![2.0; s.len()];
        let e = edit(What::Bank, Mode::Set, &[(length - 60.0, 8.0), (40.0, 8.0)], r, 20.0);
        let (out, _, _) = apply(&[e], &lap, &mut h, &mut b);
        let done = out[0].result.as_ref().unwrap();
        assert!((done.from - (length - 60.0)).abs() < 0.01 && (done.to - 40.0).abs() < 0.01, "{done:?}");
        let at = |x: f64| b[s.partition_point(|&v| v < x.rem_euclid(length)) % s.len()];
        for x in [-59.0, -30.0, 0.0, 20.0, 39.0] {
            assert!((at(x) - 8.0).abs() < 1e-6, "s {x}: {}", at(x));
        }
        assert!((at(-90.0) - 2.0).abs() < 1e-9 && (at(70.0) - 2.0).abs() < 1e-9);
        assert!(h.iter().all(|&v| v == 50.0));
    }

    #[test]
    fn one_point_shifts_and_bad_orders() {
        let r = 200.0;
        let (centre, lefts, s, length) = circle(r);
        let lap = Lap { centre: &centre, lefts: &lefts, s: &s, length };
        let mut h = vec![10.0; s.len()];
        let mut b = vec![0.0; s.len()];
        let bump = edit(What::Height, Mode::Shift, &[(300.0, 1.5)], r, 30.0);
        let (out, by, _) = apply(&[bump], &lap, &mut h, &mut b);
        let d = out[0].result.as_ref().unwrap();
        assert!((d.max_change - 1.5).abs() < 1e-3 && d.stations >= 58 && d.stations <= 61, "{d:?}");
        assert!(by.iter().filter(|v| !v.is_empty()).count() == d.stations);
        for (bad, says) in [
            (edit(What::Height, Mode::Shift, &[(300.0, 1.0), (250.0, 1.0)], r, 30.0), "driving order"),
            (edit(What::Height, Mode::Shift, &[(300.0, 1.0), (301.0, 1.0)], r, 30.0), "driving order"),
            (edit(What::Height, Mode::Shift, &[(0.0, 1.0), (700.0, 1.0)], r, 30.0), "over half"),
        ] {
            let (out, _, _) = apply(&[bad], &lap, &mut h, &mut b);
            assert!(out[0].result.as_ref().unwrap_err().contains(says), "{:?}", out[0]);
        }
    }

    #[test]
    fn the_ground_follows_the_road() {
        let m = 400;
        let centre: Vec<P> = (0..m).map(|j| (j as f64, 0.0)).collect();
        let lefts = vec![(0.0, 1.0); m];
        let width = vec![10.0; m];
        let dz: Vec<f64> = (0..m).map(|j| if (100..200).contains(&j) { 2.0 } else { 0.0 }).collect();
        let dt: Vec<f64> = (0..m).map(|j| if (100..200).contains(&j) { 0.1 } else { 0.0 }).collect();
        let verge: Vec<f64> = (0..m).map(|j| if (100..200).contains(&j) { 20.0 } else { 0.0 }).collect();
        let lift = Lift::new(&centre, &lefts, &width, &dz, &dt, &verge);
        assert!(!lift.is_empty());
        assert!((lift.at(150.0, 0.0).unwrap() - 2.0).abs() < 1e-9);
        assert!((lift.at(150.0, 5.0).unwrap() - 2.5).abs() < 1e-9);
        assert!((lift.at(150.0, -7.0).unwrap() - 1.3).abs() < 1e-9);
        assert!((lift.at(150.0, 17.0).unwrap() - 0.5 * 2.7).abs() < 1e-9);
        assert_eq!(lift.at(150.0, 27.5), None);
        let (a, b) = (lift.at(150.0, 26.999).unwrap_or(0.0), lift.at(150.0, 27.001).unwrap_or(0.0));
        assert!((a - b).abs() < 1e-6);
        assert_eq!(lift.at(250.0, 0.0), None);
        assert_eq!(Lift::new(&centre, &lefts, &width, &vec![0.0; m], &vec![0.0; m], &vec![0.0; m]).at(150.0, 0.0), None);

        let mut c2 = centre.clone();
        let mut l2 = lefts.clone();
        c2.extend((0..m).map(|j| ((m - 1 - j) as f64, 30.0)));
        l2.extend(vec![(0.0, -1.0); m]);
        let pad = |v: &[f64]| v.iter().copied().chain(std::iter::repeat_n(0.0, m)).collect::<Vec<f64>>();
        let lift = Lift::new(&c2, &l2, &[width.clone(), width].concat(), &pad(&dz), &pad(&dt), &pad(&verge));
        assert!(lift.at(150.0, 14.9).unwrap_or(0.0).abs() < 1e-3, "{:?}", lift.at(150.0, 14.9));
        assert_eq!(lift.at(150.0, 15.1), None);
        assert!(lift.at(150.0, 9.0).unwrap() > 0.5);
    }
}
