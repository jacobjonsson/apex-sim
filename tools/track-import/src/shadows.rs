use crate::geotiff::{Photo, Raster};

const CELL: f64 = 0.5;
const RAISED: f64 = 1.0;
const CLEAR: f64 = 2.0;
const REACH: f64 = 50.0;
const MIN_SIDE: usize = 40;
const BEARINGS: [f64; 2] = [60.0, 200.0];
const COARSE: f64 = 2.0;
const FINE: f64 = 0.25;
const STEP: f64 = 0.1;
const ACROSS: [f64; 5] = [-0.4, -0.2, 0.0, 0.2, 0.4];
const EDGE_WINDOW: f64 = 1.5;
const START: f64 = 0.5;
const LIT_OVER_SHADE: f64 = 1.7;
const SHADED_SHARE: f64 = 0.85;
const SHADE_LUMA: f64 = 100.0;
const SHADE_BLUE: f64 = 10.0;
const RAY_SPACING: f64 = 1.0;
const RAY_INSET: f64 = 3.0;
const OBSTACLE: f64 = 1.5;
const OBSTACLE_STEP: f64 = 0.5;
const PAST_END: f64 = 3.0;
const BACK_SHARE: f64 = 0.5;
const PAST_FRONT_ROW: f64 = 1.0;
const PER_METRE: [f64; 2] = [0.4, 4.0];
const CALIBRATION_STEPS: usize = 24;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sun {
    pub bearing: f64,
    pub per_metre: f64,
}

impl Sun {
    pub fn elevation(&self) -> f64 {
        (1.0 / self.per_metre).atan().to_degrees()
    }

    pub fn toward(&self) -> [f64; 2] {
        let b = self.bearing.to_radians();
        [b.sin(), b.cos()]
    }

    fn away(&self) -> [f64; 2] {
        let t = self.toward();
        [-t[0], -t[1]]
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Fit {
    pub sun: Sun,
    pub score: f64,
    pub pixels: usize,
    pub at_edge: bool,
}

pub struct Ground<'a> {
    pub dtm: &'a Raster,
    pub dsm: &'a Raster,
    pub photo: &'a Photo,
}

impl Ground<'_> {
    fn above_ground(&self, p: [f64; 2]) -> Option<f64> {
        Some(self.dsm.sample(p[0], p[1])? - self.dtm.sample(p[0], p[1])?)
    }
}

pub fn luma([r, g, b]: [u8; 3]) -> f64 {
    0.299 * f64::from(r) + 0.587 * f64::from(g) + 0.114 * f64::from(b)
}

struct Window {
    cols: usize,
    rows: usize,
    surface: Vec<f32>,
    luma: Vec<f32>,
    valid: Vec<bool>,
}

impl Window {
    fn read(g: &Ground, lo: [f64; 2], hi: [f64; 2], blocked: &impl Fn([f64; 2]) -> bool) -> Option<Self> {
        let cols = ((hi[0] - lo[0]) / CELL).floor() as usize;
        let rows = ((hi[1] - lo[1]) / CELL).floor() as usize;
        if cols < MIN_SIDE || rows < MIN_SIDE {
            return None;
        }
        let mut surface = vec![f32::NAN; cols * rows];
        let mut luma_at = vec![f32::NAN; cols * rows];
        let mut raised = vec![false; cols * rows];
        for r in 0..rows {
            for c in 0..cols {
                let p = [lo[0] + (c as f64 + 0.5) * CELL, lo[1] + (r as f64 + 0.5) * CELL];
                let k = r * cols + c;
                if let (Some(s), Some(t)) = (g.dsm.sample(p[0], p[1]), g.dtm.sample(p[0], p[1])) {
                    surface[k] = s as f32;
                    raised[k] = s - t > RAISED;
                }
                if let Some(l) = cell_luma(g.photo, p).filter(|_| !blocked(p)) {
                    luma_at[k] = l as f32;
                }
            }
        }
        let reach = (CLEAR / CELL).ceil() as isize;
        let mut valid = vec![false; cols * rows];
        for r in 0..rows {
            for c in 0..cols {
                let k = r * cols + c;
                if !surface[k].is_finite() || !luma_at[k].is_finite() {
                    continue;
                }
                let near_raised = (-reach..=reach).any(|dr| {
                    (-reach..=reach).any(|dc| {
                        let (rr, cc) = (r as isize + dr, c as isize + dc);
                        rr >= 0 && cc >= 0 && (rr as usize) < rows && (cc as usize) < cols && raised[rr as usize * cols + cc as usize]
                    })
                });
                valid[k] = !near_raised;
            }
        }
        Some(Self { cols, rows, surface, luma: luma_at, valid })
    }

    fn horizon(&self, toward: [f64; 2]) -> Vec<(f32, f32)> {
        let steps = (REACH / CELL) as usize;
        let mut out = Vec::new();
        for r in 0..self.rows {
            for c in 0..self.cols {
                let k = r * self.cols + c;
                if !self.valid[k] {
                    continue;
                }
                let z = self.surface[k];
                let mut best = 0.0f32;
                for j in 2..steps {
                    let (cc, rr) = ((c as f64 + toward[0] * j as f64).round(), (r as f64 + toward[1] * j as f64).round());
                    if cc < 0.0 || rr < 0.0 || cc as usize >= self.cols || rr as usize >= self.rows {
                        break;
                    }
                    let v = self.surface[rr as usize * self.cols + cc as usize];
                    if v.is_finite() {
                        best = best.max((v - z) / (j as f64 * CELL) as f32);
                    }
                }
                out.push((best, self.luma[k]));
            }
        }
        out
    }

    fn split(&self, bearing: f64) -> Option<(f64, f64, usize)> {
        let b = bearing.to_radians();
        let mut pairs = self.horizon([b.sin(), b.cos()]);
        pairs.sort_by(|a, b| b.0.total_cmp(&a.0));
        let n = pairs.len();
        if n < 2 * MIN_SIDE {
            return None;
        }
        let (sum, sq) = pairs.iter().fold((0.0, 0.0), |(s, q), p| (s + f64::from(p.1), q + f64::from(p.1) * f64::from(p.1)));
        let sd = (sq / n as f64 - (sum / n as f64).powi(2)).max(1e-9).sqrt();
        let mut shade = 0.0;
        let mut best: Option<(f64, f64)> = None;
        for m in 1..n {
            shade += f64::from(pairs[m - 1].1);
            if m < MIN_SIDE || n - m < MIN_SIDE || pairs[m - 1].0 <= pairs[m].0 || pairs[m].0 <= 0.0 {
                continue;
            }
            let (n1, n0) = (m as f64, (n - m) as f64);
            let r = ((sum - shade) / n0 - shade / n1) / sd * (n1 * n0).sqrt() / n as f64;
            if best.is_none_or(|b| r > b.0) {
                best = Some((r, 0.5 * f64::from(pairs[m - 1].0 + pairs[m].0)));
            }
        }
        best.map(|(r, tan)| (r, tan, n))
    }
}

fn cell_luma(p: &Photo, at: [f64; 2]) -> Option<f64> {
    let offsets = [-0.15, 0.0, 0.15];
    let mut sum = 0.0;
    for dy in offsets {
        for dx in offsets {
            sum += luma(p.at(at[0] + dx, at[1] + dy)?);
        }
    }
    Some(sum / 9.0)
}

pub fn fit(g: &Ground, lo: [f64; 2], hi: [f64; 2], blocked: impl Fn([f64; 2]) -> bool) -> Option<Fit> {
    let w = Window::read(g, lo, hi, &blocked)?;
    let scan = |from: f64, to: f64, step: f64, seed: Option<(f64, f64, f64, usize)>| {
        let mut best = seed;
        let mut b = from;
        while b <= to + 1e-9 {
            if let Some((r, tan, n)) = w.split(b)
                && best.is_none_or(|x| r > x.0)
            {
                best = Some((r, b, tan, n));
            }
            b += step;
        }
        best
    };
    let coarse = scan(BEARINGS[0], BEARINGS[1], COARSE, None)?;
    let (score, bearing, tan, pixels) = scan(coarse.1 - COARSE, coarse.1 + COARSE, FINE, Some(coarse))?;
    let at_edge = bearing <= BEARINGS[0] + COARSE || bearing >= BEARINGS[1] - COARSE;
    Some(Fit { sun: Sun { bearing, per_metre: 1.0 / tan }, score, pixels, at_edge })
}

pub fn shadow_end(photo: &Photo, from: [f64; 2], dir: [f64; 2], reach: f64) -> Option<f64> {
    let across = [-dir[1], dir[0]];
    let n = (reach / STEP) as usize;
    let mut profile = Vec::with_capacity(n);
    let mut blue = Vec::with_capacity(n);
    'along: for i in 0..n {
        let t = i as f64 * STEP;
        let (mut sum, mut excess) = (0.0, 0.0);
        for a in ACROSS {
            let Some(c) = photo.at(from[0] + dir[0] * t + across[0] * a, from[1] + dir[1] * t + across[1] * a) else {
                break 'along;
            };
            sum += luma(c);
            excess += f64::from(c[2]) - f64::from(c[0]);
        }
        profile.push(sum / ACROSS.len() as f64);
        blue.push(excess / ACROSS.len() as f64);
    }
    let w = (EDGE_WINDOW / STEP).round() as usize;
    let start = (START / STEP).round() as usize;
    let mean = |a: usize, b: usize| profile[a..b].iter().sum::<f64>() / (b - a) as f64;
    for i in (start + w)..profile.len().saturating_sub(w) {
        let (dark, lit) = (mean(i - w, i), mean(i, i + w));
        if lit < LIT_OVER_SHADE * dark {
            continue;
        }
        let mid = 0.5 * (dark + lit);
        let shaded = profile[start..i].iter().filter(|&&l| l < mid).count() as f64 / (i - start) as f64;
        let bluish = blue[start..i].iter().sum::<f64>() / (i - start) as f64;
        if shaded < SHADED_SHARE || dark > SHADE_LUMA || bluish < SHADE_BLUE {
            return None;
        }
        let cross = (i - w..i + w).find(|&j| profile[j] >= mid)?;
        return Some(cross as f64 * STEP);
    }
    None
}

pub fn surface_end(g: &Ground, sun: &Sun, from: [f64; 2], reach: f64) -> Option<f64> {
    let d = sun.away();
    let mut t = 0.0;
    while t <= reach {
        let p = [from[0] + d[0] * t, from[1] + d[1] * t];
        let z = g.dsm.sample(p[0], p[1])?;
        let shaded = (1..=(REACH / STEP) as usize).any(|j| {
            let u = j as f64 * STEP;
            g.dsm.sample(p[0] - d[0] * u, p[1] - d[1] * u).is_some_and(|v| v - z > u / sun.per_metre)
        });
        if !shaded {
            return Some(t);
        }
        t += STEP;
    }
    None
}

pub fn calibrate(g: &Ground, bearing: f64, lengths: &[([f64; 2], f64)], reach: f64) -> Option<f64> {
    let miss = |k: f64| {
        let sun = Sun { bearing, per_metre: k };
        let m: Vec<f64> = lengths.iter().filter_map(|(from, l)| Some(l - surface_end(g, &sun, *from, reach)?)).collect();
        spread(&m).map(|s| s.median)
    };
    let (mut lo, mut hi) = (PER_METRE[0], PER_METRE[1]);
    if miss(lo)? < 0.0 || miss(hi)? > 0.0 {
        return None;
    }
    for _ in 0..CALIBRATION_STEPS {
        let mid = 0.5 * (lo + hi);
        if miss(mid)? > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    Some(0.5 * (lo + hi))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Why {
    Read,
    NoEdge,
    Obstacle,
    OnAnother,
    FrontRow,
}

#[derive(Debug, Clone, Copy)]
pub struct Ray {
    pub from: [f64; 2],
    pub to: Option<[f64; 2]>,
    pub height: Option<f64>,
    pub shift: Option<f64>,
    pub why: Why,
}

pub struct Caster<'a, F: Fn([f64; 2]) -> f64> {
    pub footprint: &'a [[f64; 2]],
    pub others: &'a [Vec<[f64; 2]>],
    pub front: f64,
    pub share: F,
    pub reach: f64,
    pub seek: f64,
}

pub fn rays<F: Fn([f64; 2]) -> f64>(g: &Ground, sun: &Sun, c: &Caster<F>) -> Vec<Ray> {
    let d = sun.away();
    let w = [-d[1], d[0]];
    let fp = c.footprint;
    let dot = |p: [f64; 2], u: [f64; 2]| p[0] * u[0] + p[1] * u[1];
    let (w0, w1) = fp.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| (lo.min(dot(*p, w)), hi.max(dot(*p, w))));
    let mut out = Vec::new();
    let mut v = w0 + RAY_INSET;
    while v <= w1 - RAY_INSET {
        if let Some(r) = ray(g, sun, c, [w[0] * v, w[1] * v], d) {
            out.push(r);
        }
        v += RAY_SPACING;
    }
    out
}

pub fn top_edges(photo: &Photo, from: [f64; 2], dir: [f64; 2], seek: f64) -> Vec<f64> {
    if seek <= 0.0 {
        return vec![0.0];
    }
    let w = (EDGE_WINDOW / STEP).round() as usize;
    let n = (2.0 * seek / STEP).round() as usize + 2 * w;
    let first = -seek - EDGE_WINDOW;
    let Some(profile) = (0..=n).map(|i| photo.at(from[0] + dir[0] * (first + i as f64 * STEP), from[1] + dir[1] * (first + i as f64 * STEP)).map(luma)).collect::<Option<Vec<f64>>>() else {
        return Vec::new();
    };
    let mean = |a: usize, b: usize| profile[a..b].iter().sum::<f64>() / (b - a) as f64;
    let contrast = |i: usize| {
        let (lit, dark) = (mean(i - w, i), mean(i, i + w));
        (dark <= SHADE_LUMA).then(|| lit / dark.max(1.0)).filter(|&r| r >= LIT_OVER_SHADE)
    };
    let mut found: Vec<f64> = Vec::new();
    let mut run: Option<(usize, f64)> = None;
    for i in w..=n - w {
        match (contrast(i), run) {
            (Some(r), Some((_, best))) if r <= best => {}
            (Some(r), _) => run = Some((i, r)),
            (None, Some((j, _))) => {
                found.push(first + j as f64 * STEP);
                run = None;
            }
            (None, None) => {}
        }
    }
    found.extend(run.map(|(j, _)| first + j as f64 * STEP));
    found.sort_by(|a, b| a.abs().total_cmp(&b.abs()));
    found
}

fn ray<F: Fn([f64; 2]) -> f64>(g: &Ground, sun: &Sun, c: &Caster<F>, o: [f64; 2], d: [f64; 2]) -> Option<Ray> {
    let (entry, exit) = crossing(c.footprint, o, d)?;
    let at = |s: f64| [o[0] + d[0] * s, o[1] + d[1] * s];
    let read = top_edges(g.photo, at(exit), d, c.seek).into_iter().find_map(|shift| Some((exit + shift, shadow_end(g.photo, at(exit + shift), d, c.reach)?)));
    let Some((back, end)) = read else {
        return Some(Ray { from: at(exit), to: None, height: None, shift: None, why: Why::NoEdge });
    };
    let from = at(back);
    let shift = Some(back - exit);
    let to = at(back + end);
    let mut t = START;
    while t <= end + PAST_END {
        let p = at(back + t);
        if g.above_ground(p).is_some_and(|h| h > OBSTACLE) {
            return Some(Ray { from, to: Some(to), height: None, shift, why: Why::Obstacle });
        }
        if c.others.iter().any(|o| apex_track::scenery::point_in_polygon(o, p[0], p[1])) {
            return Some(Ray { from, to: Some(to), height: None, shift, why: Why::OnAnother });
        }
        t += OBSTACLE_STEP;
    }
    let drop = g.dtm.sample(from[0], from[1])? - g.dtm.sample(to[0], to[1])?;
    let k = sun.per_metre;
    let ends = [(entry - back, (c.share)(at(entry))), (0.0, (c.share)(at(exit)))];
    let (height, share) = ends
        .iter()
        .filter(|e| e.1 > 1e-3)
        .map(|&(s, f)| ((end - s - k * (c.front * (1.0 - f) + drop)) / (k * f), f))
        .min_by(|a, b| a.0.total_cmp(&b.0))?;
    let front_row = k * (c.front + drop);
    if share < BACK_SHARE || end < front_row + PAST_FRONT_ROW {
        return Some(Ray { from, to: Some(to), height: None, shift, why: Why::FrontRow });
    }
    Some(Ray { from, to: Some(to), height: Some(height), shift, why: Why::Read })
}

fn crossing(fp: &[[f64; 2]], o: [f64; 2], d: [f64; 2]) -> Option<(f64, f64)> {
    let n = fp.len();
    let mut lo = f64::MAX;
    let mut hi = f64::MIN;
    for i in 0..n {
        let (a, b) = (fp[i], fp[(i + 1) % n]);
        let e = [b[0] - a[0], b[1] - a[1]];
        let den = d[0] * e[1] - d[1] * e[0];
        if den.abs() < 1e-12 {
            continue;
        }
        let q = [a[0] - o[0], a[1] - o[1]];
        let s = (q[0] * e[1] - q[1] * e[0]) / den;
        let u = (q[0] * d[1] - q[1] * d[0]) / den;
        if (0.0..=1.0).contains(&u) {
            lo = lo.min(s);
            hi = hi.max(s);
        }
    }
    (hi > lo).then_some((lo, hi))
}

#[derive(Debug, Clone, Copy)]
pub struct Spread {
    pub median: f64,
    pub low: f64,
    pub high: f64,
    pub count: usize,
}

pub fn spread(values: &[f64]) -> Option<Spread> {
    let mut v: Vec<f64> = values.iter().copied().filter(|x| x.is_finite()).collect();
    if v.is_empty() {
        return None;
    }
    v.sort_by(f64::total_cmp);
    let q = |p: f64| v[((v.len() - 1) as f64 * p).round() as usize];
    Some(Spread { median: q(0.5), low: q(0.25), high: q(0.75), count: v.len() })
}

#[cfg(test)]
mod tests {
    use super::*;

    const ORIGIN: (f64, f64) = (1000.0, 2000.0);
    const SIZE: f64 = 120.0;
    const BOX: [[f64; 2]; 4] = [[1040.0, 1940.0], [1060.0, 1940.0], [1060.0, 1980.0], [1040.0, 1980.0]];

    fn raster(height: impl Fn(f64, f64) -> f64) -> Raster {
        let n = (SIZE / CELL) as usize;
        let mut data = vec![0.0f32; n * n];
        for r in 0..n {
            for c in 0..n {
                let (x, y) = (ORIGIN.0 + (c as f64 + 0.5) * CELL, ORIGIN.1 - (r as f64 + 0.5) * CELL);
                data[r * n + c] = height(x, y) as f32;
            }
        }
        Raster { cols: n, rows: n, origin: ORIGIN, pixel: (CELL, CELL), data, nodata: None, epsg: None }
    }

    fn inside(p: [f64; 2], fp: &[[f64; 2]]) -> bool {
        apex_track::scenery::point_in_polygon(fp, p[0], p[1])
    }

    fn photo(sun: &Sun, fp: &[[f64; 2]], top: impl Fn([f64; 2]) -> f64) -> Photo {
        let px = 0.2;
        let n = (SIZE / px) as usize;
        let mut p = Photo::blank(n, n, ORIGIN, px, None);
        let t = sun.toward();
        for r in 0..n {
            for c in 0..n {
                let q = [ORIGIN.0 + (c as f64 + 0.5) * px, ORIGIN.1 - (r as f64 + 0.5) * px];
                let lit_ground = if ((q[0] / 7.0).floor() as i64 + (q[1] / 11.0).floor() as i64) % 2 == 0 { [120, 118, 110] } else { [90, 92, 88] };
                let rgb = if inside(q, fp) {
                    [220, 220, 225]
                } else {
                    let shaded = (1..400).any(|j| {
                        let s = j as f64 * 0.1;
                        let a = [q[0] + t[0] * s, q[1] + t[1] * s];
                        inside(a, fp) && top(a) > s / sun.per_metre
                    });
                    if shaded { [30, 36, 48] } else { lit_ground }
                };
                p.rgb[3 * (r * n + c)..3 * (r * n + c) + 3].copy_from_slice(&rgb);
            }
        }
        p
    }

    #[test]
    fn a_block_s_shadow_gives_the_sun_it_was_drawn_with() {
        let sun = Sun { bearing: 115.0, per_metre: 1.3 };
        let height = 12.0;
        let dtm = raster(|_, _| 3.0);
        let dsm = raster(|x, y| if inside([x, y], &BOX) { 3.0 + height } else { 3.0 });
        let p = photo(&sun, &BOX, |_| height);
        let g = Ground { dtm: &dtm, dsm: &dsm, photo: &p };
        let f = fit(&g, [ORIGIN.0 + 1.0, ORIGIN.1 - SIZE + 1.0], [ORIGIN.0 + SIZE - 1.0, ORIGIN.1 - 1.0], |_| false).expect("a fit");
        assert!((f.sun.bearing - sun.bearing).abs() < 2.0, "bearing {:.2}, drawn {:.2}", f.sun.bearing, sun.bearing);
        assert!((f.sun.per_metre - sun.per_metre).abs() < 0.08, "{:.3} m a metre, drawn {:.3}", f.sun.per_metre, sun.per_metre);
        assert!(f.score > 0.5, "score {:.2}", f.score);
    }

    #[test]
    fn a_block_not_in_the_surface_model_is_measured_from_its_shadow() {
        let sun = Sun { bearing: 110.0, per_metre: 1.2 };
        let height = 9.0;
        let dtm = raster(|_, _| 3.0);
        let p = photo(&sun, &BOX, |_| height);
        let g = Ground { dtm: &dtm, dsm: &dtm, photo: &p };
        let c = Caster { footprint: &BOX, others: &[], front: 0.0, share: |_| 1.0, reach: 40.0, seek: 0.0 };
        let r = rays(&g, &sun, &c);
        let h: Vec<f64> = r.iter().filter_map(|r| r.height).collect();
        let s = spread(&h).expect("rays read");
        assert!(s.count >= 15, "{} of {} rays read", s.count, r.len());
        assert!((s.median - height).abs() < 0.3, "median {:.2} m, drawn {height} m", s.median);
        assert!(s.high - s.low < 0.4, "quartiles {:.2}..{:.2}", s.low, s.high);
    }

    #[test]
    fn a_raked_stand_is_measured_at_its_back_rail_and_its_front_row_is_left_out() {
        let sun = Sun { bearing: 100.0, per_metre: 1.4 };
        let (front, back) = (2.0, 15.0);
        let share = |p: [f64; 2]| ((p[0] - 1040.0) / 20.0).clamp(0.0, 1.0);
        let top = |p: [f64; 2]| front + (back - front) * (1.0 - share(p));
        let dtm = raster(|_, _| 3.0);
        let p = photo(&sun, &BOX, top);
        let g = Ground { dtm: &dtm, dsm: &dtm, photo: &p };
        let c = Caster { footprint: &BOX, others: &[], front, share: |q| 1.0 - share(q), reach: 40.0, seek: 0.0 };
        let h: Vec<f64> = rays(&g, &sun, &c).iter().filter_map(|r| r.height).collect();
        let s = spread(&h).expect("rays read");
        assert!((s.median - back).abs() < 0.4, "median {:.2} m, drawn {back} m", s.median);

        let facing_the_sun = Caster { footprint: &BOX, others: &[], front, share: |q| share(q), reach: 40.0, seek: 0.0 };
        let p2 = photo(&sun, &BOX, |q| front + (back - front) * share(q));
        let g2 = Ground { dtm: &dtm, dsm: &dtm, photo: &p2 };
        let r2 = rays(&g2, &sun, &facing_the_sun);
        assert!(r2.iter().all(|r| r.height.is_none()), "a stand whose back faces the sun casts only its front row's shadow past it");
    }

    #[test]
    fn a_traced_outline_off_the_photo_s_edge_is_read_from_the_edge_the_photo_shows() {
        let sun = Sun { bearing: 90.0, per_metre: 1.4 };
        let height = 8.0;
        let dtm = raster(|_, _| 3.0);
        let p = photo(&sun, &BOX, |_| height);
        let g = Ground { dtm: &dtm, dsm: &dtm, photo: &p };
        for (shift, label) in [(-3.0, "into the shade"), (3.0, "short of the top's edge")] {
            let traced: Vec<[f64; 2]> = vec![[1040.0 + shift, 1940.0], [1060.0, 1940.0], [1060.0, 1980.0], [1040.0 + shift, 1980.0]];
            let read = |seek: f64| {
                let c = Caster { footprint: &traced, others: &[], front: 0.0, share: |_| 1.0, reach: 40.0, seek };
                let r = rays(&g, &sun, &c);
                (spread(&r.iter().filter_map(|r| r.height).collect::<Vec<_>>()), spread(&r.iter().filter(|r| r.why == Why::Read).filter_map(|r| r.shift).collect::<Vec<_>>()))
            };
            let (h, s) = read(6.0);
            let (h, s) = (h.expect("rays read"), s.expect("shifts"));
            assert!((h.median - height).abs() < 0.3, "traced {label}: median {:.2} m, drawn {height} m", h.median);
            assert!((s.median - shift).abs() < 0.3, "traced {label}: edge {:+.2} m past the trace, drawn {shift:+.1}", s.median);
            let unsought = read(0.0).0.map(|h| h.median);
            assert!(unsought.is_none_or(|m| (m - height).abs() > 1.0), "traced {label}: without seeking it reads {unsought:?}");
        }
    }

    #[test]
    fn a_shadow_that_runs_into_another_footprint_is_not_read() {
        let sun = Sun { bearing: 90.0, per_metre: 1.5 };
        let dtm = raster(|_, _| 3.0);
        let p = photo(&sun, &BOX, |_| 10.0);
        let g = Ground { dtm: &dtm, dsm: &dtm, photo: &p };
        let other = vec![vec![[1025.0, 1930.0], [1032.0, 1930.0], [1032.0, 1990.0], [1025.0, 1990.0]]];
        let c = Caster { footprint: &BOX, others: &other, front: 0.0, share: |_| 1.0, reach: 40.0, seek: 0.0 };
        let r = rays(&g, &sun, &c);
        assert!(!r.is_empty() && r.iter().all(|r| r.why == Why::OnAnother), "{:?}", r.iter().map(|r| r.why).collect::<Vec<_>>());
    }

    #[test]
    fn the_surface_model_casts_a_block_s_shadow_its_height_times_the_length_a_metre() {
        let sun = Sun { bearing: 90.0, per_metre: 1.3 };
        let dtm = raster(|_, _| 3.0);
        let dsm = raster(|x, y| if inside([x, y], &BOX) { 13.0 } else { 3.0 });
        let p = Photo::blank(1, 1, ORIGIN, 0.2, None);
        let g = Ground { dtm: &dtm, dsm: &dsm, photo: &p };
        let end = surface_end(&g, &sun, [1040.0, 1960.0], 40.0).expect("an end");
        assert!((end - 13.0).abs() < 0.6, "{end:.2} m, 10 m at 1.3 m a metre is 13 m");
    }

    #[test]
    fn shadow_lengths_on_the_photo_calibrate_the_length_a_metre_against_the_surface_model() {
        let sun = Sun { bearing: 90.0, per_metre: 1.3 };
        let dtm = raster(|_, _| 3.0);
        let dsm = raster(|x, y| if inside([x, y], &BOX) { 13.0 } else { 3.0 });
        let p = Photo::blank(1, 1, ORIGIN, 0.2, None);
        let g = Ground { dtm: &dtm, dsm: &dsm, photo: &p };
        let lengths: Vec<([f64; 2], f64)> = (0..10).map(|j| ([1040.0, 1945.0 + 3.0 * j as f64], 10.0 * sun.per_metre)).collect();
        let k = calibrate(&g, sun.bearing, &lengths, 40.0).expect("a length a metre");
        assert!((k - sun.per_metre).abs() < 0.05, "{k:.3} m a metre, drawn {:.3}", sun.per_metre);
    }

    #[test]
    fn no_shadow_edge_on_even_ground() {
        let mut p = Photo::blank(200, 200, ORIGIN, 0.2, None);
        p.rgb.fill(110);
        assert_eq!(shadow_end(&p, [1010.0, 1980.0], [1.0, 0.0], 20.0), None);
    }
}
