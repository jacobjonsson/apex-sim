//! Sun shadows: where the shadow map's cascades are and how a camera-
//! relative point lands in them.
//!
//! The sun is a directional light, so each cascade is an orthographic view
//! down the sun direction. Cascade 0 is fitted tightly around the focus (the
//! car: ~3.5 mm per texel at 2048^2, enough for the wheels, suspension and
//! cockpit to shadow themselves); cascade 1 covers the track around it, and
//! cascade 2 the circuit within 400 m (buildings, trees, barriers, and the
//! hills themselves once the sun is low). The pixel shader uses the finest
//! cascade a point falls in, blending into the next over the last 20 % of
//! each; past the last, nothing is shadowed.
//!
//! The sun is the sky's ([`crate::sky::SkySettings`]); [`SUN`] is where it
//! is by default.
//!
//! A low sun (APE-141, January at Brands Hatch: 13.6 deg up) stretches
//! each cascade's square into a strip along the ground, 1 / sin(elevation)
//! times as long, and everything standing in the strip was drawn into it.
//! Three things now keep that in hand:
//!
//! - Depth follows the sun. The car's cascade is only as deep as the car
//!   and the ground within its radius (a point beyond uses the track's
//!   cascade, as at its sides); the others as deep as their strip reaches
//!   along the ground (at most [`CASCADE_HALF_DEPTHS`], as before), so what
//!   they shade is as it was. Casters deeper than every receiver are
//!   culled, and those further up the sun than the tallest caster could
//!   throw a shadow onto a receiver ([`TALLEST`]).
//! - The car's cascade draws only what is within [`CAR_REACH`] up the sun
//!   of its receivers; they find the shadows of anything further in the
//!   track's (`sun_visibility` in the shaders). A tree 40 m away that the
//!   low sun put on the line to the car drew its leaf cards into the car's
//!   3.4 mm texels, a million texels a card, where the sun's own width
//!   (0.53 deg) blurs a shadow over 0.4 m anyway: 0.5 ms a frame there.
//! - Leaf cards are culled one by one in the vertex shader: below the far
//!   plane, beyond the reach, or with a shadow that meets the ground before
//!   it reaches the cascade's receivers; far up the sun they draw their
//!   mean cover, fewer of them ([`SHARP_LEAVES`]).
//!
//! The ground (APE-144): the terrain and the far land as drawn cast
//! nothing; a coarse copy a little under them (`apex_track::caster`, 8 m
//! cells, its nearly level triangles left out) is drawn into the track's
//! and the circuit's cascades ([`GROUND_CASCADES`]), before the leaf cards
//! so that the depth test spares the cards behind a hill. Its back faces
//! are the slopes steeper than the sun is high, turned from it: the slopes
//! that shade what lies beyond them. Lying under the ground, it never
//! shadows the ground itself. The terrain as drawn (4 m cells) used to
//! cast its own back faces into all three cascades, and the far land not
//! at all; the coarse copy is a tenth of the triangles.
//!
//! Depth is reverse-Z like the main view: 1 nearest the sun, 0 farthest,
//! cleared to 0, depth test GREATER, and a receiver is lit when its depth is
//! at least the stored one. The centre of each cascade is snapped to whole
//! texels along the light's axes in world space (f64), so shadows of things
//! that do not move stay still while the cascade follows the car.

use crate::Mat4;
use apex_core::math::Vec3;

/// Towards the default sun (56 deg up, to the north-east), not
/// normalised.
pub const SUN: Vec3 = Vec3::new(0.33, 0.44, 0.83);

/// Unit vector towards the default sun.
pub fn sun_direction() -> Vec3 {
    SUN.try_normalize().unwrap_or(Vec3::Z)
}

/// Shadow map size per cascade by default [texels] (the quality presets
/// can lower it: `RenderOptions::shadow_map_size`).
pub const SHADOW_MAP_SIZE: u32 = 2048;

/// Half widths of the cascades [m]: the car with its shadow (the sun is
/// 56 deg up, so a 1 m tall car throws 0.7 m), the track near it, then the
/// circuit around it (0.39 m texels: a tree's or a stand's shadow).
pub const CASCADE_RADII: [f64; CASCADES] = [3.5, 40.0, 400.0];

/// Largest half depths of the cascades along the sun [m]: casters this far
/// towards the sun from the focus still land in the map (and anything
/// beyond is clamped onto the near plane, not lost: the pass does not
/// depth-clip).
pub const CASCADE_HALF_DEPTHS: [f64; CASCADES] = [30.0, 150.0, 1500.0];

/// How tall the receivers each cascade must hold are, above or below the
/// focus [m]: the car (and the kerb under it); the barriers, stands and
/// trees by the track; the circuit's buildings and woods on its hills.
pub const CASCADE_HEIGHTS: [f64; CASCADES] = [3.0, 30.0, 80.0];

/// The cascades the ground's coarse shadow caster is drawn into
/// (`StaticMesh::shadow_only`, APE-144): the track's and the circuit's.
/// The track's draws whatever stands up to [`TALLEST`] / sin(elevation)
/// up the sun (a tree on a hillside), so it needs the hill between it and
/// the road too; the car's receivers find both there.
pub const GROUND_CASCADES: std::ops::Range<usize> = 1..CASCADES;

/// Cascades that shade only the ground within their radius of the focus
/// along the sun too (the car's); the others shade as far along the ground
/// as their square reaches.
const TIGHT: [bool; CASCADES] = [true, false, false];

/// How far above its receivers the tallest caster stands [m]: a 35 m tree
/// on a hill 45 m above the ground it shadows. Its shadow is at most this
/// over the sine of the sun's elevation long.
pub const TALLEST: f64 = 80.0;

/// The car's cascade draws casters within this far up the sun of its
/// receivers [m]; their receivers find the shadows of anything further in
/// the track's cascade. The car and anything beside it (a barrier, the
/// next car) stay in its fine texels.
pub const CAR_REACH: f64 = 6.0;

/// Leaf cards further up the sun than this beyond a cascade's near plane
/// [m] draw their mean cover into it, not each leaf: at 20 m the sun's
/// width (0.53 deg) blurs a shadow over 0.19 m, a leaf's length, and the
/// leaves' shadows run together. Further still, only a share of the cards
/// (this over the distance), each the darker: the same shade from fewer
/// texels. In January's low sun the cards of the bare trees 70 m and more
/// up the sun from the car were 0.15 ms of the track cascade's 0.27 ms.
pub const SHARP_LEAVES: f64 = 20.0;

/// How far below the focus the ground within the cascades holding leaf
/// cards may lie [m]: a card whose shadow would meet ground this low
/// before it reached a cascade's receivers is not drawn into it.
pub const GROUND_BELOW: f64 = 15.0;

/// The sun's elevation is taken as at least this (its sine) for the
/// cascades' depths: a sun on the horizon throws shadows without end.
const LOWEST_SUN: f64 = 0.03;

pub const CASCADES: usize = 3;

/// One cascade: an orthographic view along the sun.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cascade {
    /// Camera-relative world -> shadow clip space (x, y in -1..1, reverse-Z
    /// depth in 0..1).
    pub view_proj: Mat4,
    /// Size of one texel on the ground (across the sun) [m].
    pub texel: f64,
    /// Depth units per metre along the sun.
    pub depth_per_metre: f64,
    /// World-space centre (after snapping) and the light's axes, for
    /// culling casters on the CPU.
    pub center: Vec3,
    pub right: Vec3,
    pub up: Vec3,
    pub radius: f64,
    /// Unit vector towards the sun, the half depth along it and how far
    /// beyond its near plane casters are still drawn [m].
    pub sun: Vec3,
    pub half_depth: f64,
    pub reach: f64,
}

impl Cascade {
    /// Fit a cascade of half width `radius` and half depth `half_depth`
    /// around `focus` (world), for a camera at `camera` (world), looking
    /// down unit `sun` (towards the sun): the matrix takes camera-relative
    /// positions, like every other in the renderer.
    pub fn new(focus: Vec3, radius: f64, half_depth: f64, camera: Vec3, size: u32, sun: Vec3) -> Self {
        let d = sun;
        let helper = if d.z.abs() < 0.99 { Vec3::Z } else { Vec3::X };
        let right = helper.cross(d).try_normalize().unwrap_or(Vec3::X);
        let up = d.cross(right);
        let texel = 2.0 * radius / f64::from(size.max(1));
        // Snap across the sun in world space, before going camera-relative.
        let snap = |v: f64| (v / texel).round() * texel;
        let center = right * snap(focus.dot(right)) + up * snap(focus.dot(up)) + d * focus.dot(d);
        let c = center - camera;
        let (sx, sz) = (1.0 / radius, 0.5 / half_depth);
        let row = |a: Vec3, s: f64, w: f64| [(a.x * s) as f32, (a.y * s) as f32, (a.z * s) as f32, w as f32];
        let r0 = row(right, sx, -right.dot(c) * sx);
        let r1 = row(up, sx, -up.dot(c) * sx);
        // Reverse-Z: towards the sun is nearer, so deeper is smaller.
        let r2 = row(d, sz, 0.5 - d.dot(c) * sz);
        let view_proj = [
            r0[0], r0[1], r0[2], r0[3],
            r1[0], r1[1], r1[2], r1[3],
            r2[0], r2[1], r2[2], r2[3],
            0.0, 0.0, 0.0, 1.0,
        ];
        Self { view_proj, texel, depth_per_metre: sz, center, right, up, radius, sun: d, half_depth, reach: f64::INFINITY }
    }

    /// The half depth cascade `k` needs for unit `sun` [m]: the ground out
    /// to its radius along the sun (a tight cascade) or as far as its square
    /// reaches along the ground (radius / tan(elevation)), and what stands
    /// `CASCADE_HEIGHTS[k]` above or below it; at most
    /// `CASCADE_HALF_DEPTHS[k]`.
    pub fn half_depth(k: usize, sun: Vec3) -> f64 {
        let sin = sun.z.clamp(LOWEST_SUN, 1.0);
        let cos = (1.0 - sin * sin).sqrt();
        let along = if TIGHT[k] { cos } else { cos / sin };
        (CASCADE_RADII[k] * along + CASCADE_HEIGHTS[k] * sin).min(CASCADE_HALF_DEPTHS[k])
    }

    /// How far beyond its near plane cascade `k` draws casters for unit
    /// `sun` [m]: [`CAR_REACH`] for the car's, as far as the tallest
    /// caster's shadow reaches for the others.
    pub fn reach(k: usize, sun: Vec3) -> f64 {
        if k == 0 { CAR_REACH } else { TALLEST / sun.z.clamp(LOWEST_SUN, 1.0) }
    }

    /// The cascades for a frame: fitted around `focus`, seen from `camera`,
    /// for the sun along unit `sun`, in a map `size` texels square.
    pub fn fit(focus: Vec3, camera: Vec3, sun: Vec3, size: u32) -> [Self; CASCADES] {
        std::array::from_fn(|k| Self { reach: Self::reach(k, sun), ..Self::new(focus, CASCADE_RADII[k], Self::half_depth(k, sun), camera, size, sun) })
    }

    /// Whether a caster of `radius` [m] is worth drawing into this cascade:
    /// one under half a texel across leaves no shadow the filter could
    /// show (a wishbone in the 0.39 m texels of the circuit cascade).
    pub fn resolves(&self, radius: f64) -> bool {
        2.0 * radius >= 0.5 * self.texel
    }

    /// Whether a sphere (world centre, radius) can throw a shadow into this
    /// cascade: it overlaps the cascade's square seen from the sun, is not
    /// deeper than its far plane (below every receiver) nor further up the
    /// sun than its reach beyond the near plane.
    pub fn may_cast(&self, center: Vec3, radius: f64) -> bool {
        let p = center - self.center;
        let depth = p.dot(self.sun);
        p.dot(self.right).abs() <= self.radius + radius
            && p.dot(self.up).abs() <= self.radius + radius
            && depth + radius >= -self.half_depth
            && depth - radius <= self.half_depth + self.reach
    }
}

/// The smallest sphere about the bounding box's centre that holds every
/// point (centre, radius) [mesh units]; (0, 0) for none.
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
        // Snapped by at most half a texel each way.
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
        // A point 1 m across the sun moves 1 / radius in clip space.
        let side = apply(&c.view_proj, focus + c.right);
        assert!((side[0] - ground[0] - 1.0 / 3.5).abs() < 1e-5);
        // The whole depth range fits: +-half depth -> 1 .. 0.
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
        // A point 1 m up throws its shadow onto the ground at the same map
        // texel, displaced away from the sun (to -x, -y: the sun is front
        // left).
        let top = Vec3::new(0.0, 0.0, 1.0);
        let shadow = top - d * (1.0 / d.z);
        assert!(shadow.z.abs() < 1e-12 && shadow.x < 0.0 && shadow.y < 0.0);
        let (a, b) = (apply(&c.view_proj, top), apply(&c.view_proj, shadow));
        assert!((a[0] - b[0]).abs() < 1e-6 && (a[1] - b[1]).abs() < 1e-6);
        // About 0.68 m long for the 56 deg sun.
        assert!((shadow.length() - 0.663).abs() < 0.005, "{}", shadow.length());
    }

    /// Moving the focus by less than a texel leaves a fixed point at the
    /// same place in the map (no shimmer), and any move is whole texels.
    #[test]
    fn cascades_move_in_whole_texels() {
        let camera = Vec3::new(500.0, 500.0, 2.0);
        let fixed = Vec3::new(503.0, 498.0, 0.0);
        let at = |f: Vec3| {
            let c = Cascade::new(f, 3.5, 30.0, camera, 2048, sun_direction());
            let p = apply(&c.view_proj, fixed - camera);
            (p[0] * 1024.0, p[1] * 1024.0, c.texel) // in texels
        };
        let base = at(Vec3::new(501.0, 499.0, 0.3));
        for k in 1..50 {
            let f = Vec3::new(501.0 + 0.0123 * f64::from(k), 499.0 - 0.0071 * f64::from(k), 0.3 + 0.01 * f64::from(k));
            let p = at(f);
            for (a, b) in [(p.0, base.0), (p.1, base.1)] {
                let shift = a - b;
                // f32 matrices near a 500 m camera offset: a few 1e-3 texel.
                assert!((shift - shift.round()).abs() < 0.02, "moved {shift} texels");
            }
        }
    }

    #[test]
    fn casters_are_culled_by_their_bounds() {
        let c = Cascade::new(Vec3::ZERO, 3.5, 30.0, Vec3::ZERO, 2048, sun_direction());
        assert!(c.may_cast(Vec3::new(0.5, 0.0, 0.3), 0.3));
        // Straight up the sun from the focus: same spot in the map.
        assert!(c.may_cast(sun_direction() * 20.0, 0.1));
        assert!(!c.may_cast(Vec3::new(10.0, 0.0, 0.0), 1.0));
        assert!(c.may_cast(Vec3::new(10.0, 0.0, 0.0), 8.0));
        let fit = Cascade::fit(Vec3::ZERO, Vec3::ZERO, sun_direction(), SHADOW_MAP_SIZE);
        assert!(fit[1].may_cast(Vec3::new(10.0, 0.0, 0.0), 1.0), "the wider cascade takes it");
        // A building 300 m away: only the circuit's cascade.
        assert!(!fit[1].may_cast(Vec3::new(300.0, 0.0, 5.0), 10.0) && fit[2].may_cast(Vec3::new(300.0, 0.0, 5.0), 10.0));
        assert!((fit[2].texel - 800.0 / 2048.0).abs() < 1e-12);
        // A ball joint shadows the car's own cascade, not the circuit's
        // 0.39 m texels; a wheel shadows both.
        assert!(fit[0].resolves(0.02) && fit[1].resolves(0.02) && !fit[2].resolves(0.02));
        assert!(fit[2].resolves(0.3));
        // Half the map size, twice the texel.
        let half = Cascade::fit(Vec3::ZERO, Vec3::ZERO, sun_direction(), 1024);
        assert!((half[2].texel - 2.0 * fit[2].texel).abs() < 1e-12);
    }

    /// A low sun (APE-141): each cascade is only as deep as the ground
    /// within its radius needs, casters below every receiver or further up
    /// the sun than any shadow reaches are culled, and the car's keeps
    /// only what is near it up the sun.
    #[test]
    fn a_low_sun_culls_casters_by_depth() {
        let e = 13.6f64.to_radians();
        let sun = Vec3::new(0.0, e.cos(), e.sin());
        let ground = |y: f64, z: f64| Vec3::new(0.0, y, z);
        let fit = Cascade::fit(Vec3::ZERO, Vec3::ZERO, sun, SHADOW_MAP_SIZE);
        // The car's: the ground out to about its radius along the sun, not
        // the 14 m its square stretches to; the others as deep as before.
        assert!((fit[0].half_depth - (3.5 * e.cos() + 3.0 * e.sin())).abs() < 1e-9 && fit[0].half_depth < 5.0);
        assert!(fit[1].half_depth == 150.0 && fit[2].half_depth == 1500.0, "{:?}", fit.map(|c| c.half_depth));
        // A high sun: as deep as the square reaches along the ground, never
        // deeper than before.
        let high = Cascade::fit(Vec3::ZERO, Vec3::ZERO, sun_direction(), SHADOW_MAP_SIZE);
        assert!(high[1].half_depth < 60.0 && high[2].half_depth < 400.0, "{:?}", high.map(|c| c.half_depth));
        for (k, c) in Cascade::fit(Vec3::ZERO, Vec3::ZERO, Vec3::Z, SHADOW_MAP_SIZE).iter().enumerate() {
            assert!(c.half_depth <= CASCADE_HALF_DEPTHS[k]);
        }
        // A tree 2 km down the sun from the car, on the line through it
        // (its shadow falls further away still): culled from all.
        let down = ground(-2000.0, -2000.0 * e.tan());
        assert!(fit.iter().all(|c| !c.may_cast(down, 10.0)));
        // A 20 m tree 60 m up the sun whose crown is on the line to the
        // car: its shadow reaches the car, so the track's cascade draws it,
        // but not the car's own (a crown 0.4 m out of focus).
        let crown = sun * (60.0 / e.cos());
        assert!(!fit[0].may_cast(crown, 4.0) && fit[1].may_cast(crown, 4.0) && fit[2].may_cast(crown, 4.0));
        // A barrier 3 m up the sun: in the car's.
        assert!(fit[0].may_cast(ground(3.0, 0.5), 0.6));
        // Up the sun further than an 80 m caster's shadow: no cascade.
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
