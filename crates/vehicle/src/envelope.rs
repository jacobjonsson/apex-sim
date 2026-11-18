//! Tire enveloping: the road a tire feels is not the height under one point.
//!
//! A tire bridges features shorter than its contact patch and starts to rise
//! before its centre reaches a step. Point contact felt every bump at full
//! height and every step as an instant jump in height (an impulse in the
//! unsprung mass's velocity). This module filters the road over the patch
//! with Schmeitz's tandem elliptical cams (Pacejka, *Tire and Vehicle
//! Dynamics*, ch. 10), in the wheel's plane:
//!
//! - Two cams, `l_s` apart along the wheel's heading, centred on the contact
//!   point. Each is the lower half of a super-ellipse with half-length a_e,
//!   height b_e and exponent c_e, and rests on the road: its lowest point
//!   sits at the highest `road(x) - drop(x - x_cam)`, where `drop(u)` is how
//!   far the cam's surface is above its lowest point at offset u.
//! - Effective height = mean of the two cams; effective slope = their
//!   difference over `l_s`. The effective plane replaces the point contact's
//!   (its lateral tilt is kept: the cams are 2-D, in the wheel's plane).
//!
//! The road is sampled every ~2 cm along the heading, at points fixed on the
//! ground (multiples of the spacing along the heading line, not offsets from
//! the moving wheel), and taken as straight between samples. Each cam's rest
//! height on that polyline is found exactly: the drop is convex, so on each
//! segment the gap is concave and peaks where the drop's slope matches the
//! segment's, in closed form. Rolling straight over an edge, the polyline
//! stays put and the cams move continuously; samples that moved with the
//! wheel would re-cut the edge every 2 cm and climb it in a staircase.
//! Heights are taken relative to the tangent plane under the contact point,
//! so a plane (any slope or bank) passes through unchanged: flat ground gives
//! exactly the point contact's results. The samples reach only as far as a
//! road point `max_step` high could touch a cam, which bounds the cost.


// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

use apex_core::math::Vec3;
use apex_core::surface::{Surface, SurfaceContact};
use apex_tire::Enveloping;

/// Most road samples one tire takes per step.
pub const MAX_SAMPLES: usize = 40;

/// Entries in the cam-drop table.
const TABLE: usize = 512;

/// Changes below this [m, -] leave the point contact as it is, so planes
/// stay bit-identical rather than picking up rounding noise.
const NEGLIGIBLE: f64 = 1e-9;

/// One super-elliptical cam: drop(u) = b (1 - (1 - (|u| / a)^c)^(1/c)).
#[derive(Debug, Clone, Copy)]
struct Cam {
    a: f64,
    b: f64,
    c: f64,
}

impl Cam {
    /// Height of the cam's surface above its lowest point at offset `u`
    /// (infinite past its ends).
    fn drop(&self, u: f64) -> f64 {
        let t = u.abs() / self.a;
        if t >= 1.0 { f64::INFINITY } else { self.b * (1.0 - (1.0 - t.powf(self.c)).powf(1.0 / self.c)) }
    }

    /// Offset where the drop's slope is `m`. d drop/du = (b/a) t^(c-1)
    /// (1 - t^c)^(1/c - 1) with t = |u|/a, so with w = t^c:
    /// (w / (1 - w))^((c-1)/c) = |m| a / b.
    fn where_slope(&self, m: f64) -> f64 {
        if m == 0.0 || self.c <= 1.0 {
            return 0.0;
        }
        let q = (m.abs() * self.a / self.b).powf(self.c / (self.c - 1.0));
        let t = (q / (1.0 + q)).powf(1.0 / self.c);
        self.a * t * m.signum()
    }
}

/// One tire's cams, fixed at its static load.
#[derive(Debug, Clone, Copy)]
pub struct TireEnvelope {
    cam: Cam,
    /// Cam spacing l_s [m].
    pub spacing: f64,
    /// Distance between road samples [m].
    step: f64,
    /// Samples reach this far either side of the contact point [m].
    half: f64,
    count: usize,
    /// Cam drop every `resolution` metres from its centre [m].
    table: [f64; TABLE],
    resolution: f64,
}

/// The effective road under a tire, relative to the plane under its centre.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Effective {
    /// Rise of the effective road above the centre's tangent plane [m].
    pub height: f64,
    /// Effective slope less the tangent plane's, along the heading [-]
    /// (positive: the road rises ahead).
    pub slope: f64,
}

impl TireEnvelope {
    /// Cams for a tire of unloaded radius `r0` whose static contact patch is
    /// `2 half_length` long.
    pub fn new(params: &Enveloping, r0: f64, half_length: f64) -> Self {
        let cam = Cam { a: params.length * r0, b: params.height * r0, c: params.order };
        let spacing = params.shift * 2.0 * half_length;
        // Farthest offset at which a road point no higher than max_step can
        // touch a cam: drop(u) = max_step.
        let h = params.max_step.min(cam.b);
        let reach = cam.a * (1.0 - (1.0 - h / cam.b).powf(cam.c)).powf(1.0 / cam.c);
        let half = 0.5 * spacing + reach;
        // The window [-half, half] holds `intervals` steps; anchoring the
        // samples to the ground takes one more.
        let intervals = (2.0 * half / params.sample_spacing).ceil().clamp(2.0, (MAX_SAMPLES - 2) as f64);
        let step = 2.0 * half / intervals;
        let count = intervals as usize + 2;
        // Farthest any sample can be from either cam.
        let resolution = (0.5 * spacing + half + step) / (TABLE - 2) as f64;
        let table = std::array::from_fn(|k| cam.drop(k as f64 * resolution));
        Self { cam, spacing, step, half, count, table, resolution }
    }

    /// The tire of `tire` at static load `fz`.
    pub fn for_tire(tire: &apex_tire::Tire, fz: f64) -> Self {
        Self::new(&tire.enveloping, tire.mf.unloaded_radius, tire.contact_half_length(fz))
    }

    /// Road samples per call.
    pub fn samples(&self) -> usize {
        self.count
    }

    /// Distance between road samples [m].
    pub fn sample_spacing(&self) -> f64 {
        self.step
    }

    /// Cam drop at offset `u` from its centre, from the table.
    fn drop(&self, u: f64) -> f64 {
        let t = u.abs() / self.resolution;
        let i = t as usize;
        if i + 1 >= TABLE {
            return f64::INFINITY;
        }
        let (d0, d1) = (self.table[i], self.table[i + 1]);
        if d1.is_infinite() {
            return f64::INFINITY;
        }
        d0 + (d1 - d0) * (t - i as f64)
    }

    /// The effective road for a contact point `along` metres down the
    /// heading line (any fixed origin: it only anchors the samples), given
    /// the road's height relative to the centre's tangent plane at an offset
    /// from the contact point (`residual(offset)`).
    pub fn effective(&self, along: f64, mut residual: impl FnMut(f64) -> f64) -> Effective {
        let n = self.count;
        let first = ((along - self.half) / self.step).floor();
        let mut x = [0.0; MAX_SAMPLES];
        let mut r = [0.0; MAX_SAMPLES];
        for k in 0..n {
            x[k] = (first + k as f64) * self.step - along;
            r[k] = residual(x[k]);
        }
        let mut rest = [0.0; 2];
        for (j, centre) in [0.5 * self.spacing, -0.5 * self.spacing].into_iter().enumerate() {
            let mut d = [0.0; MAX_SAMPLES];
            let mut best = f64::NEG_INFINITY;
            for k in 0..n {
                d[k] = self.drop(x[k] - centre);
                best = best.max(r[k] - d[k]);
            }
            for k in 0..n - 1 {
                let (u0, u1) = (x[k] - centre, x[k + 1] - centre);
                let least = if u0 <= 0.0 && u1 >= 0.0 { 0.0 } else { d[k].min(d[k + 1]) };
                // Solve only a segment that could beat the best so far.
                if r[k].max(r[k + 1]) - least <= best {
                    continue;
                }
                let m = (r[k + 1] - r[k]) / (u1 - u0);
                let u = self.cam.where_slope(m);
                if u > u0 && u < u1 {
                    best = best.max(r[k] + m * (u - u0) - self.cam.drop(u));
                }
            }
            rest[j] = best;
        }
        let slope = if self.spacing > 0.0 { (rest[0] - rest[1]) / self.spacing } else { 0.0 };
        Effective { height: 0.5 * (rest[0] + rest[1]), slope }
    }

    /// The effective ground under a tire whose point contact is `centre`
    /// (found by asking `surface` at `query`), heading along the horizontal
    /// unit vector `heading`. Each sample asks the ground for its height
    /// alone (APE-391).
    pub fn contact<S: Surface + ?Sized>(&self, surface: &S, query: Vec3, centre: &SurfaceContact, heading: Vec3) -> SurfaceContact {
        apex_core::profile_scope!("tire envelope");
        let (n, c) = (centre.normal, centre.point);
        if n.z <= 1e-6 {
            return *centre;
        }
        // Gradient of the tangent plane, and its slope along the heading.
        let (gx, gy) = (-n.x / n.z, -n.y / n.z);
        let slope0 = gx * heading.x + gy * heading.y;
        let along = c.x * heading.x + c.y * heading.y;
        let e = self.effective(along, |x| {
            // Ask from the same height above the plane as the centre query,
            // so overlapping surfaces resolve the same way.
            let p = Vec3::new(c.x + heading.x * x, c.y + heading.y * x, query.z + slope0 * x);
            surface.height(p) - (c.z + slope0 * x)
        });
        if e.height.abs() < NEGLIGIBLE && e.slope.abs() < NEGLIGIBLE {
            return *centre;
        }
        let (gx, gy) = (gx + e.slope * heading.x, gy + e.slope * heading.y);
        let normal = Vec3::new(-gx, -gy, 1.0).try_normalize().unwrap_or(n);
        SurfaceContact { point: c + Vec3::Z * e.height, normal, properties: centre.properties }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_core::surface::SurfaceProperties;

    /// Front tire of the FF1600: R0 0.2667 m, 76 mm static patch.
    fn front() -> TireEnvelope {
        TireEnvelope::new(&Enveloping::default(), 0.2667, 0.0381)
    }

    /// Road along x: z = f(x), level across.
    #[derive(Debug)]
    struct Profile(fn(f64) -> f64);

    impl Surface for Profile {
        fn contact(&self, p: Vec3) -> SurfaceContact {
            SurfaceContact { point: Vec3::new(p.x, p.y, (self.0)(p.x)), normal: Vec3::Z, properties: SurfaceProperties::ASPHALT }
        }
    }

    /// Effective height and slope with the contact point at `x`, rolling +x
    /// on a road that is level under the point (as on a step or bump).
    fn at(env: &TireEnvelope, road: &dyn Fn(f64) -> f64, x: f64) -> (f64, f64) {
        let e = env.effective(x, |u| road(x + u) - road(x));
        (road(x) + e.height, e.slope)
    }

    #[test]
    fn samples_cover_both_cams_and_the_search_reach() {
        let env = front();
        assert!((env.spacing - 0.061).abs() < 1e-3, "l_s {}", env.spacing);
        assert!((15..=MAX_SAMPLES).contains(&env.samples()), "{} samples", env.samples());
        assert!(env.sample_spacing() <= 0.02, "samples {} m apart", env.sample_spacing());
        // Every sample offset, wherever the wheel is: the window always
        // reaches 0.12 m past both cams (a 50 mm step touches a cam there).
        for along in [0.0, 0.003, 0.0101, 123.4567] {
            let mut o = vec![];
            env.effective(along, |u| {
                o.push(u);
                0.0
            });
            assert!(o[0] < -0.5 * env.spacing - 0.12 && *o.last().unwrap() > 0.5 * env.spacing + 0.12, "{o:?}");
        }
        assert!(env.drop(0.0) == 0.0 && env.drop(0.05) > 0.0);
        let rel = (env.drop(0.1) - env.cam.drop(0.1)) / env.cam.drop(0.1);
        assert!(rel.abs() < 1e-4, "drop table off by {rel}");
    }

    #[test]
    fn cam_slope_inverse_matches_the_drop() {
        let cam = Cam { a: 0.27, b: 0.27, c: 1.8 };
        for m in [-1.5, -0.3, -0.01, 0.002, 0.1, 0.8] {
            let u = cam.where_slope(m);
            let h = 1e-7;
            let slope = (cam.drop(u + h) - cam.drop(u - h)) / (2.0 * h);
            assert!((slope - m).abs() < 1e-5 * (1.0 + m.abs()), "m {m}: drop slope {slope} at {u}");
        }
    }

    #[test]
    fn planes_pass_through_unchanged() {
        let env = front();
        let flat = apex_core::surface::FlatGround;
        let c = flat.contact(Vec3::new(3.0, 1.0, 0.3));
        assert_eq!(env.contact(&flat, Vec3::new(3.0, 1.0, 0.3), &c, Vec3::new(0.6, 0.8, 0.0)), c);
        // A 10 % grade along x, the tire heading 30 deg off it.
        let n = Vec3::new(-0.1, 0.0, 1.0).try_normalize().unwrap();
        let slope = Profile(|x: f64| 0.1 * x);
        let c = SurfaceContact { point: Vec3::new(3.0, 1.0, 0.3), normal: n, properties: SurfaceProperties::ASPHALT };
        let h = Vec3::new(30f64.to_radians().cos(), 30f64.to_radians().sin(), 0.0);
        assert_eq!(env.contact(&slope, Vec3::new(3.0, 1.0, 0.6), &c, h), c);
    }

    /// A 20 mm square step: point contact jumps; the cams rise smoothly,
    /// starting well before the contact point reaches the edge, with no
    /// overshoot and a bounded slope.
    #[test]
    fn step_is_spread_over_the_patch_and_cams() {
        let env = front();
        let road = |x: f64| if x >= 0.0 { 0.02 } else { 0.0 };
        let xs: Vec<f64> = (-400..=400).map(|k| k as f64 * 1e-3).collect();
        let z: Vec<(f64, f64)> = xs.iter().map(|&x| at(&env, &road, x)).collect();
        let first = xs[z.iter().position(|e| e.0 > 1e-4).unwrap()];
        let full = xs[z.iter().position(|e| e.0 > 0.02 - 1e-4).unwrap()];
        let steepest = z.iter().map(|e| e.1).fold(0.0, f64::max);
        let biggest_rise = z.windows(2).map(|w| w[1].0 - w[0].0).fold(0.0, f64::max);
        println!("20 mm step: rises from {first:+.3} m to {full:+.3} m, steepest slope {steepest:.3}, largest rise per mm {:.2} mm", biggest_rise * 1e3);
        assert!(z.windows(2).all(|w| w[1].0 >= w[0].0 - 1e-12), "not monotonic");
        assert!(z.iter().all(|e| e.0 <= 0.02 + 1e-12), "overshoot");
        // The front cam meets the edge ~0.1 m before the contact point does;
        // the rear cam is fully up once its centre (l_s / 2 behind the
        // contact point) is over the edge.
        assert!((-0.16..-0.08).contains(&first), "starts rising at {first}");
        assert!((full - 0.5 * env.spacing).abs() < 0.008, "fully up at {full}");
        assert!(steepest < 0.5, "steepest effective slope {steepest}");
        // Point contact puts all 20 mm into one 1 mm move. The samples are
        // fixed on the ground, so the edge is climbed continuously.
        assert!(biggest_rise < 0.0005, "rise per mm {biggest_rise}");
    }

    /// Rolling over a continuous road moves the effective height
    /// continuously: no jumps as the window gains and loses samples.
    #[test]
    fn rolling_is_continuous() {
        let env = front();
        let road = |x: f64| 0.004 * (x / 0.3).sin() + 0.002 * (x / 0.07).cos();
        let z: Vec<f64> = (0..20000).map(|k| at(&env, &road, k as f64 * 1e-4).0).collect();
        let jump = z.windows(2).map(|w| (w[1] - w[0]).abs()).fold(0.0, f64::max);
        // The road itself changes by up to 0.03 mm per 0.1 mm.
        assert!(jump < 3e-5, "effective height jumps {jump} m in 0.1 mm of travel");
    }

    /// A smooth (1 - cos) bump 10 mm high: short bumps are bridged, long ones
    /// followed. Peak effective height over the bump height, by bump length.
    /// Bumps shorter than about two sample spacings (~30 mm) are not resolved
    /// at all; the track has no road detail that short.
    #[test]
    fn short_bumps_are_bridged() {
        let env = front();
        let peak = |len: f64| {
            let road = move |x: f64| if (0.0..len).contains(&x) { 0.005 * (1.0 - (std::f64::consts::TAU * x / len).cos()) } else { 0.0 };
            (-600..=600 + (len * 1e3) as i64).map(|k| at(&env, &road, k as f64 * 1e-3).0).fold(0.0, f64::max) / 0.01
        };
        let lengths = [0.05, 0.1, 0.2, 0.5, 1.0, 2.0];
        let ratios: Vec<f64> = lengths.iter().map(|&l| peak(l)).collect();
        for (l, r) in lengths.iter().zip(&ratios) {
            println!("bump {:>4.0} mm long: effective peak {:.2} of its height (point contact 1.00)", l * 1e3, r);
        }
        assert!(ratios.windows(2).all(|w| w[1] >= w[0] - 1e-9), "not monotonic in length: {ratios:?}");
        assert!(ratios[0] < 0.7, "50 mm bump {:.2}", ratios[0]);
        assert!(ratios[1] < 0.85, "100 mm bump {:.2}", ratios[1]);
        assert!(ratios[4] > 0.97, "1 m bump {:.2}", ratios[4]);
        assert!(ratios[5] > 0.99, "2 m bump {:.2}", ratios[5]);
    }

    /// Sinusoidal road, amplitude 3 mm: the effective height's peak-to-peak
    /// over the road's, by wavelength (the kerb ridges are 0.5 m).
    #[test]
    fn sine_road_is_attenuated_below_the_patch_scale() {
        let env = front();
        let ratio = |wavelength: f64| {
            let road = move |x: f64| 0.003 * (std::f64::consts::TAU * x / wavelength).sin();
            // Absolute heights: the residual is relative to the level plane.
            let z: Vec<f64> = (0..4000)
                .map(|k| {
                    let x = k as f64 * 1e-3;
                    road(x) + env.effective(x, |u| road(x + u) - road(x)).height
                })
                .collect();
            let (lo, hi) = z.iter().fold((f64::MAX, f64::MIN), |(lo, hi), &v| (lo.min(v), hi.max(v)));
            (hi - lo) / 0.006
        };
        let waves = [0.1, 0.25, 0.5, 1.0, 2.0];
        let r: Vec<f64> = waves.iter().map(|&w| ratio(w)).collect();
        for (w, v) in waves.iter().zip(&r) {
            println!("wavelength {:>4.0} mm: effective peak-to-peak {:.2} of the road's", w * 1e3, v);
        }
        assert!(r.windows(2).all(|w| w[1] > w[0]), "not monotonic: {r:?}");
        assert!(r[0] < 0.4, "0.1 m waves {:.2}", r[0]);
        assert!(r[2] > 0.85 && r[2] < 0.97, "0.5 m waves {:.2}", r[2]);
        assert!(r[4] > 0.99, "2 m waves {:.2}", r[4]);
    }

    /// A narrow gap (shorter than the patch) is bridged: the tire barely
    /// drops into it.
    #[test]
    fn narrow_gaps_are_bridged() {
        let env = front();
        let road = |x: f64| if (0.0..0.03).contains(&x) { -0.02 } else { 0.0 };
        let lowest = (-300..=300).map(|k| at(&env, &road, k as f64 * 1e-3).0).fold(0.0, f64::min);
        println!("30 mm gap, 20 mm deep: lowest effective height {:.2} mm", lowest * 1e3);
        assert!(lowest > -0.002, "dropped {lowest} into a 30 mm gap 20 mm deep");
    }
}
