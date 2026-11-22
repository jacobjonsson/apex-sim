use crate::Mat4;
use apex_core::math::Vec3;

pub const SUN: Vec3 = Vec3::new(0.33, 0.44, 0.83);

pub fn sun_direction() -> Vec3 {
    SUN.try_normalize().unwrap_or(Vec3::Z)
}

pub const SHADOW_MAP_SIZE: u32 = 2048;

pub const CASCADE_RADII: [f64; CASCADES] = [3.5, 40.0, 400.0];

pub const CASCADE_HALF_DEPTHS: [f64; CASCADES] = [30.0, 150.0, 1500.0];

pub const CASCADE_HEIGHTS: [f64; CASCADES] = [3.0, 30.0, 80.0];

pub const GROUND_CASCADES: std::ops::Range<usize> = 1..CASCADES;

const TIGHT: [bool; CASCADES] = [true, false, false];

pub const TALLEST: f64 = 80.0;

pub const CAR_REACH: f64 = 6.0;

pub const SHARP_LEAVES: f64 = 20.0;

pub const GROUND_BELOW: f64 = 15.0;

const LOWEST_SUN: f64 = 0.03;

pub const CASCADES: usize = 3;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cascade {
    pub view_proj: Mat4,
    pub texel: f64,
    pub depth_per_metre: f64,
    pub center: Vec3,
    pub right: Vec3,
    pub up: Vec3,
    pub radius: f64,
    pub sun: Vec3,
    pub half_depth: f64,
    pub reach: f64,
}

impl Cascade {
    pub fn new(focus: Vec3, radius: f64, half_depth: f64, camera: Vec3, size: u32, sun: Vec3) -> Self {
        let d = sun;
        let helper = if d.z.abs() < 0.99 { Vec3::Z } else { Vec3::X };
        let right = helper.cross(d).try_normalize().unwrap_or(Vec3::X);
        let up = d.cross(right);
        let texel = 2.0 * radius / f64::from(size.max(1));
        let snap = |v: f64| (v / texel).round() * texel;
        let center = right * snap(focus.dot(right)) + up * snap(focus.dot(up)) + d * focus.dot(d);
        let c = center - camera;
        let (sx, sz) = (1.0 / radius, 0.5 / half_depth);
        let row = |a: Vec3, s: f64, w: f64| [(a.x * s) as f32, (a.y * s) as f32, (a.z * s) as f32, w as f32];
        let r0 = row(right, sx, -right.dot(c) * sx);
        let r1 = row(up, sx, -up.dot(c) * sx);
        let r2 = row(d, sz, 0.5 - d.dot(c) * sz);
        let view_proj = [
            r0[0], r0[1], r0[2], r0[3],
            r1[0], r1[1], r1[2], r1[3],
            r2[0], r2[1], r2[2], r2[3],
            0.0, 0.0, 0.0, 1.0,
        ];
        Self { view_proj, texel, depth_per_metre: sz, center, right, up, radius, sun: d, half_depth, reach: f64::INFINITY }
    }

    pub fn half_depth(k: usize, sun: Vec3) -> f64 {
        let sin = sun.z.clamp(LOWEST_SUN, 1.0);
        let cos = (1.0 - sin * sin).sqrt();
        let along = if TIGHT[k] { cos } else { cos / sin };
        (CASCADE_RADII[k] * along + CASCADE_HEIGHTS[k] * sin).min(CASCADE_HALF_DEPTHS[k])
    }

    pub fn reach(k: usize, sun: Vec3) -> f64 {
        if k == 0 { CAR_REACH } else { TALLEST / sun.z.clamp(LOWEST_SUN, 1.0) }
    }

    pub fn fit(focus: Vec3, camera: Vec3, sun: Vec3, size: u32) -> [Self; CASCADES] {
        std::array::from_fn(|k| Self { reach: Self::reach(k, sun), ..Self::new(focus, CASCADE_RADII[k], Self::half_depth(k, sun), camera, size, sun) })
    }

    pub fn resolves(&self, radius: f64) -> bool {
        2.0 * radius >= 0.5 * self.texel
    }

    pub fn may_cast(&self, center: Vec3, radius: f64) -> bool {
        let p = center - self.center;
        let depth = p.dot(self.sun);
        p.dot(self.right).abs() <= self.radius + radius
            && p.dot(self.up).abs() <= self.radius + radius
            && depth + radius >= -self.half_depth
            && depth - radius <= self.half_depth + self.reach
    }
}

pub fn bounding_sphere(points: impl Iterator<Item = [f32; 3]> + Clone) -> ([f32; 3], f32) {
    let mut lo = [f32::MAX; 3];
    let mut hi = [f32::MIN; 3];
    let mut any = false;
    for p in points.clone() {
        any = true;
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    if !any {
        return ([0.0; 3], 0.0);
    }
    let c = [0, 1, 2].map(|k| 0.5 * (lo[k] + hi[k]));
    let r = points.map(|p| (0..3).map(|k| (p[k] - c[k]).powi(2)).sum::<f32>()).fold(0.0f32, f32::max).sqrt();
    (c, r)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn apply(m: &Mat4, p: Vec3) -> [f64; 4] {
        let v = [p.x, p.y, p.z, 1.0];
        std::array::from_fn(|i| (0..4).map(|j| f64::from(m[i * 4 + j]) * v[j]).sum())
    }

    #[test]
    fn focus_maps_to_the_centre_at_half_depth() {
        let focus = Vec3::new(1234.5, -876.25, 12.0);
        let camera = focus + Vec3::new(-6.5, 0.3, 2.3);
        let c = Cascade::new(focus, 3.5, 30.0, camera, 2048, sun_direction());
        let p = apply(&c.view_proj, focus - camera);
        assert!(p[0].abs() <= 0.5 * c.texel / 3.5 + 1e-5 && p[1].abs() <= 0.5 * c.texel / 3.5 + 1e-5, "{p:?}");
        assert!((p[2] - 0.5).abs() < 1e-5 && p[3] == 1.0, "{p:?}");
        assert!((c.texel - 7.0 / 2048.0).abs() < 1e-12);
    }

    #[test]
    fn nearer_the_sun_is_deeper_and_points_along_the_sun_share_a_texel() {
        let focus = Vec3::new(10.0, 20.0, 0.0);
        let c = Cascade::new(focus, 3.5, 30.0, Vec3::ZERO, 2048, sun_direction());
        let d = sun_direction();
        let ground = apply(&c.view_proj, focus);
        let above = apply(&c.view_proj, focus + d * 1.0);
        assert!(above[2] > ground[2], "reverse-Z: nearer the sun is larger");
        assert!((above[2] - ground[2] - c.depth_per_metre).abs() < 1e-5);
        assert!((above[0] - ground[0]).abs() < 1e-6 && (above[1] - ground[1]).abs() < 1e-6, "same spot in the map");
        let side = apply(&c.view_proj, focus + c.right);
        assert!((side[0] - ground[0] - 1.0 / 3.5).abs() < 1e-5);
        let top = apply(&c.view_proj, c.center + d * 30.0);
        let bottom = apply(&c.view_proj, c.center - d * 30.0);
        assert!((top[2] - 1.0).abs() < 1e-5 && bottom[2].abs() < 1e-5);
    }

    #[test]
    fn the_sun_basis_is_orthonormal_and_shadows_fall_away_from_the_sun() {
        let c = Cascade::new(Vec3::ZERO, 3.5, 30.0, Vec3::ZERO, 2048, sun_direction());
        let d = sun_direction();
        for (a, b) in [(c.right, c.up), (c.right, d), (c.up, d)] {
            assert!(a.dot(b).abs() < 1e-12);
        }
        for a in [c.right, c.up, d] {
            assert!((a.length() - 1.0).abs() < 1e-12);
        }
        let top = Vec3::new(0.0, 0.0, 1.0);
        let shadow = top - d * (1.0 / d.z);
        assert!(shadow.z.abs() < 1e-12 && shadow.x < 0.0 && shadow.y < 0.0);
        let (a, b) = (apply(&c.view_proj, top), apply(&c.view_proj, shadow));
        assert!((a[0] - b[0]).abs() < 1e-6 && (a[1] - b[1]).abs() < 1e-6);
        assert!((shadow.length() - 0.663).abs() < 0.005, "{}", shadow.length());
    }

    #[test]
    fn cascades_move_in_whole_texels() {
        let camera = Vec3::new(500.0, 500.0, 2.0);
        let fixed = Vec3::new(503.0, 498.0, 0.0);
        let at = |f: Vec3| {
            let c = Cascade::new(f, 3.5, 30.0, camera, 2048, sun_direction());
            let p = apply(&c.view_proj, fixed - camera);
            (p[0] * 1024.0, p[1] * 1024.0, c.texel)
        };
        let base = at(Vec3::new(501.0, 499.0, 0.3));
        for k in 1..50 {
            let f = Vec3::new(501.0 + 0.0123 * f64::from(k), 499.0 - 0.0071 * f64::from(k), 0.3 + 0.01 * f64::from(k));
            let p = at(f);
            for (a, b) in [(p.0, base.0), (p.1, base.1)] {
                let shift = a - b;
                assert!((shift - shift.round()).abs() < 0.02, "moved {shift} texels");
            }
        }
    }

    #[test]
    fn casters_are_culled_by_their_bounds() {
        let c = Cascade::new(Vec3::ZERO, 3.5, 30.0, Vec3::ZERO, 2048, sun_direction());
        assert!(c.may_cast(Vec3::new(0.5, 0.0, 0.3), 0.3));
        assert!(c.may_cast(sun_direction() * 20.0, 0.1));
        assert!(!c.may_cast(Vec3::new(10.0, 0.0, 0.0), 1.0));
        assert!(c.may_cast(Vec3::new(10.0, 0.0, 0.0), 8.0));
        let fit = Cascade::fit(Vec3::ZERO, Vec3::ZERO, sun_direction(), SHADOW_MAP_SIZE);
        assert!(fit[1].may_cast(Vec3::new(10.0, 0.0, 0.0), 1.0), "the wider cascade takes it");
        assert!(!fit[1].may_cast(Vec3::new(300.0, 0.0, 5.0), 10.0) && fit[2].may_cast(Vec3::new(300.0, 0.0, 5.0), 10.0));
        assert!((fit[2].texel - 800.0 / 2048.0).abs() < 1e-12);
        assert!(fit[0].resolves(0.02) && fit[1].resolves(0.02) && !fit[2].resolves(0.02));
        assert!(fit[2].resolves(0.3));
        let half = Cascade::fit(Vec3::ZERO, Vec3::ZERO, sun_direction(), 1024);
        assert!((half[2].texel - 2.0 * fit[2].texel).abs() < 1e-12);
    }

    #[test]
    fn a_low_sun_culls_casters_by_depth() {
        let e = 13.6f64.to_radians();
        let sun = Vec3::new(0.0, e.cos(), e.sin());
        let ground = |y: f64, z: f64| Vec3::new(0.0, y, z);
        let fit = Cascade::fit(Vec3::ZERO, Vec3::ZERO, sun, SHADOW_MAP_SIZE);
        assert!((fit[0].half_depth - (3.5 * e.cos() + 3.0 * e.sin())).abs() < 1e-9 && fit[0].half_depth < 5.0);
        assert!(fit[1].half_depth == 150.0 && fit[2].half_depth == 1500.0, "{:?}", fit.map(|c| c.half_depth));
        let high = Cascade::fit(Vec3::ZERO, Vec3::ZERO, sun_direction(), SHADOW_MAP_SIZE);
        assert!(high[1].half_depth < 60.0 && high[2].half_depth < 400.0, "{:?}", high.map(|c| c.half_depth));
        for (k, c) in Cascade::fit(Vec3::ZERO, Vec3::ZERO, Vec3::Z, SHADOW_MAP_SIZE).iter().enumerate() {
            assert!(c.half_depth <= CASCADE_HALF_DEPTHS[k]);
        }
        let down = ground(-2000.0, -2000.0 * e.tan());
        assert!(fit.iter().all(|c| !c.may_cast(down, 10.0)));
        let crown = sun * (60.0 / e.cos());
        assert!(!fit[0].may_cast(crown, 4.0) && fit[1].may_cast(crown, 4.0) && fit[2].may_cast(crown, 4.0));
        assert!(fit[0].may_cast(ground(3.0, 0.5), 0.6));
        let beyond = sun * (fit[2].half_depth + 80.0 / e.sin() + 50.0);
        assert!(!fit[2].may_cast(beyond, 20.0) && fit[2].may_cast(sun * (fit[2].half_depth + 60.0 / e.sin()), 20.0));
    }

    #[test]
    fn bounding_sphere_holds_every_point() {
        let pts = [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [1.0, 1.0, 0.5], [0.5, -1.0, 0.0]];
        let (c, r) = bounding_sphere(pts.iter().copied());
        for p in pts {
            let d = (0..3).map(|k| (p[k] - c[k]).powi(2)).sum::<f32>().sqrt();
            assert!(d <= r + 1e-6);
        }
        assert!(r <= 1.6, "{r}");
        assert_eq!(bounding_sphere(std::iter::empty()), ([0.0; 3], 0.0));
    }
}
