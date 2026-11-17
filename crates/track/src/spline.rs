//! Closed centripetal Catmull-Rom spline, resampled at even arc length.
//!
//! Centripetal parameterisation (alpha = 0.5) never forms cusps or loops
//! between control points, unlike uniform Catmull-Rom, so a hand-placed
//! centreline stays well-behaved.

/// A control point: x, y, z [m], bank [rad] and asphalt width [m]. Only
/// xyz set the spacing. The resampling takes any number of values per
/// point after xyz (the lap's carry its cross-section profile too).
pub type Knot = [f64; 5];

fn dist<const N: usize>(a: &[f64; N], b: &[f64; N]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

fn lerp<const N: usize>(a: &[f64; N], b: &[f64; N], ta: f64, tb: f64, u: f64) -> [f64; N] {
    let w = if (tb - ta).abs() < 1e-12 { 0.0 } else { (u - ta) / (tb - ta) };
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * w)
}

/// Point at `t` in [0, 1] on the segment p1 -> p2 (Barry-Goldman pyramid).
fn segment<const N: usize>(p: [&[f64; N]; 4], t: f64) -> [f64; N] {
    let t0 = 0.0;
    let t1 = t0 + dist(p[0], p[1]).sqrt().max(1e-6);
    let t2 = t1 + dist(p[1], p[2]).sqrt().max(1e-6);
    let t3 = t2 + dist(p[2], p[3]).sqrt().max(1e-6);
    let u = t1 + t * (t2 - t1);
    let a1 = lerp(p[0], p[1], t0, t1, u);
    let a2 = lerp(p[1], p[2], t1, t2, u);
    let a3 = lerp(p[2], p[3], t2, t3, u);
    let b1 = lerp(&a1, &a2, t0, t2, u);
    let b2 = lerp(&a2, &a3, t1, t3, u);
    lerp(&b1, &b2, t1, t2, u)
}

/// Samples of the closed curve through `knots`, `spacing` apart along the
/// curve (adjusted so a whole number fit). Returns the samples (the first
/// is the first knot; the last is one spacing before it) and the length.
pub fn resample_closed<const N: usize>(knots: &[[f64; N]], spacing: f64) -> (Vec<[f64; N]>, f64) {
    const SUB: usize = 64;
    let n = knots.len();
    let mut dense = Vec::with_capacity(n * SUB + 1);
    for i in 0..n {
        let p = [&knots[(i + n - 1) % n], &knots[i], &knots[(i + 1) % n], &knots[(i + 2) % n]];
        for k in 0..SUB {
            dense.push(segment(p, k as f64 / SUB as f64));
        }
    }
    dense.push(knots[0]);
    let mut cumulative = vec![0.0; dense.len()];
    for i in 1..dense.len() {
        cumulative[i] = cumulative[i - 1] + dist(&dense[i - 1], &dense[i]);
    }
    let length = cumulative[dense.len() - 1];
    let count = (length / spacing).round().max(3.0) as usize;
    let ds = length / count as f64;
    let mut out = Vec::with_capacity(count);
    let mut j = 0;
    for k in 0..count {
        let s = k as f64 * ds;
        while cumulative[j + 1] < s {
            j += 1;
        }
        out.push(lerp(&dense[j], &dense[j + 1], cumulative[j], cumulative[j + 1], s));
    }
    (out, length)
}

/// Samples of the open curve through `knots` (ends extended straight),
/// `spacing` apart (adjusted so a whole number fit), from the first knot to
/// the last inclusive. Returns the samples and the length.
pub fn resample_open(knots: &[Knot], spacing: f64) -> (Vec<Knot>, f64) {
    const SUB: usize = 64;
    let n = knots.len();
    let mirror = |a: &Knot, b: &Knot| -> Knot { std::array::from_fn(|k| 2.0 * a[k] - b[k]) };
    let (head, tail) = (mirror(&knots[0], &knots[1]), mirror(&knots[n - 1], &knots[n - 2]));
    let at = |i: isize| if i < 0 { &head } else if i as usize >= n { &tail } else { &knots[i as usize] };
    let mut dense = Vec::with_capacity((n - 1) * SUB + 1);
    for i in 0..n as isize - 1 {
        let p = [at(i - 1), at(i), at(i + 1), at(i + 2)];
        for k in 0..SUB {
            dense.push(segment(p, k as f64 / SUB as f64));
        }
    }
    dense.push(knots[n - 1]);
    let mut cumulative = vec![0.0; dense.len()];
    for i in 1..dense.len() {
        cumulative[i] = cumulative[i - 1] + dist(&dense[i - 1], &dense[i]);
    }
    let length = cumulative[dense.len() - 1];
    let count = (length / spacing).round().max(1.0) as usize;
    let ds = length / count as f64;
    let mut out = Vec::with_capacity(count + 1);
    let mut j = 0;
    for k in 0..count {
        let s = k as f64 * ds;
        while cumulative[j + 1] < s {
            j += 1;
        }
        out.push(lerp(&dense[j], &dense[j + 1], cumulative[j], cumulative[j + 1], s));
    }
    out.push(knots[n - 1]);
    (out, length)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    #[test]
    fn circle_through_knots_has_circle_length() {
        let r = 100.0;
        let knots: Vec<Knot> = (0..12)
            .map(|i| {
                let a = TAU * f64::from(i) / 12.0;
                [r * a.cos(), r * a.sin(), 0.0, 0.0, 10.0]
            })
            .collect();
        let (samples, length) = resample_closed(&knots, 1.0);
        assert!((length / (TAU * r) - 1.0).abs() < 2e-3, "length {length}");
        assert_eq!(samples.len(), (length).round() as usize);
        for p in &samples {
            let radius = (p[0] * p[0] + p[1] * p[1]).sqrt();
            assert!((radius - r).abs() < 0.3, "radius {radius}");
        }
    }
}
