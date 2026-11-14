//! Effects drawn with the scene: the weather (a wet track, rain falling,
//! drops on the helmet's visor), particles ([`crate::particles`]), rear-view
//! mirrors and the blur of a turning wheel's spokes. The geometry and the
//! formulas the shaders share live here, where they can be tested.

use crate::particles::Particle;
use crate::{Mat4, ScreenRect};
use apex_core::math::Vec3;
use std::f64::consts::TAU;

/// What a scene is drawn with besides its geometry. The default is a dry
/// day with nothing extra.
#[derive(Debug, Clone, Copy, Default)]
pub struct Effects<'a> {
    pub weather: Weather,
    /// A clock that runs with the scene [s]: rain falls and the visor's
    /// drops come and go by it.
    pub time: f64,
    /// The camera's velocity, world [m/s]: rain streaks along the air
    /// rushing past it, and drops blow off the visor.
    pub camera_velocity: Vec3,
    /// The camera looks through a helmet's visor (the cockpit view): rain
    /// leaves drops on it.
    pub visor: bool,
    pub particles: &'a [Particle],
    /// Rear-view mirrors to draw images for, at most [`MAX_MIRRORS`];
    /// meshes with [`crate::Detail::Mirror`] show them.
    pub mirrors: &'a [Mirror],
}

/// The weather the scene is drawn in.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Weather {
    /// Water on the track and ground, 0 dry .. 1 fully wet (standing water
    /// in the low spots): the track's wetness (`apex_track`). Asphalt,
    /// paint and grass darken and turn glossy, puddles form, and the
    /// rubbered line dries first as it falls.
    pub wetness: f32,
    /// Rain falling, 0 none .. 1 heavy (about 15 mm/h): streaks round the
    /// camera, ripples in the puddles, drops on the visor.
    pub rain: f32,
}

/// Rain drops drawn round the camera at full rain.
pub const MAX_RAIN_DROPS: u32 = 16_384;
/// Side of the box of rain round the camera [m]: a divisor of 1000 m, like
/// the shaders' other world patterns.
pub const RAIN_BOX: f64 = 25.0;
/// How fast the drops fall [m/s]: ~2 mm drops in still air.
pub const RAIN_FALL: f64 = 6.5;
/// The exposure a streak is drawn over [s]: what the eye blurs a falling
/// drop into (a frame at 240 Hz would show dots).
pub const RAIN_SHUTTER: f64 = 1.0 / 60.0;

/// Where the box of rain is relative to the camera at `time`: the drops'
/// world positions (falling) less the camera's, modulo the box [m].
pub fn rain_offset(camera: Vec3, time: f64) -> [f32; 3] {
    let fall = Vec3::new(0.0, 0.0, -RAIN_FALL * time);
    let o = fall - camera;
    [o.x, o.y, o.z].map(|v| v.rem_euclid(RAIN_BOX) as f32)
}

/// Screen cells per window height on the visor, each holding a drop now
/// and then (`visor_drops`).
pub const VISOR_CELLS: f64 = 18.0;
/// Most visor cells a frame looks at (and so most drops: its buffer's
/// size): enough for a window 11 times as wide as it is tall.
pub const MAX_VISOR_CELLS: usize = 4096;

/// The drops on the visor now, each drawn as a quad round it over the
/// composited image (`vs_visor_drop`): screen cells of 1/[`VISOR_CELLS`]
/// of the window's height each hold a drop now and then, coming and going
/// by the cell's own clock; more in heavier `rain` (0 .. 1). Standing
/// still they sit for seconds; at `speed` [m/s] the air blows them across
/// the visor and they come and go quickly. Worked out once per frame here:
/// the composite used to look for them at every pixel, in the nine cells
/// round it, hashing each two or three times, which with the lens code
/// alongside cost 0.26 ms a frame on triple screens (APE-121).
///
/// `out` gets the drops of the window's cells and those one cell beyond
/// its edges (they reach in): each its centre [cells from the window's
/// top left] (before the air blows it), radius [cells] and age (0 .. 1 of
/// its life). Returns how many cells were looked at: none without rain or
/// when the window has more than [`MAX_VISOR_CELLS`].
pub fn visor_drops(width: u32, height: u32, time: f64, rain: f64, speed: f64, out: &mut Vec<[f32; 4]>) -> usize {
    out.clear();
    if rain <= 0.0 || width == 0 || height == 0 {
        return 0;
    }
    let columns = (f64::from(width) / f64::from(height) * VISOR_CELLS).ceil() as i32 + 2;
    let rows = VISOR_CELLS as i32 + 2;
    if (columns * rows) as usize > MAX_VISOR_CELLS {
        return 0;
    }
    let blow = (speed / 30.0).clamp(0.0, 1.0);
    let rate = 0.25 + (2.5 - 0.25) * blow;
    let cover = (rain * 1.4).clamp(0.0, 1.0) * (0.55 + (0.3 - 0.55) * blow);
    // The shaders' clock: seconds modulo 1000, in single precision.
    let t0 = f64::from(time.rem_euclid(1000.0) as f32);
    for y in -1..rows - 1 {
        for x in -1..columns - 1 {
            let c = [(x + 4096) as u32, (y + 4096) as u32];
            let h0 = hash2(c);
            let t = t0 * rate * (0.7 + 0.6 * h0[1]) + h0[0] * 13.0;
            let generation = t.floor();
            let g = generation as u32;
            let h1 = hash2([c[0].wrapping_add(g.wrapping_mul(7919)), c[1].wrapping_add(17)]);
            if h1[0] > cover {
                continue;
            }
            let h2 = hash2([c[0].wrapping_add(g.wrapping_mul(104_729)), c[1].wrapping_add(29)]);
            let r = 0.12 + (0.3 - 0.12) * h1[1] * h1[1];
            let centre = [f64::from(x) + 0.3 + 0.4 * h2[0], f64::from(y) + 0.3 + 0.4 * h2[1]];
            out.push([centre[0] as f32, centre[1] as f32, r as f32, (t - generation) as f32]);
        }
    }
    (columns * rows) as usize
}

/// The shaders' PCG hash (`pcg`).
fn pcg(v: u32) -> u32 {
    let state = v.wrapping_mul(747_796_405).wrapping_add(2_891_336_453);
    let word = ((state >> ((state >> 28) + 4)) ^ state).wrapping_mul(277_803_737);
    (word >> 22) ^ word
}

/// The shaders' `hash2`: two uniform numbers in 0 .. 1 for `p`.
fn hash2(p: [u32; 2]) -> [f64; 2] {
    let a = pcg(p[0].wrapping_add(pcg(p[1])));
    let b = pcg(a ^ 0x9e37_79b9);
    [f64::from(a >> 8) / 16_777_216.0, f64::from(b >> 8) / 16_777_216.0]
}

/// Rear-view mirror images drawn at most.
pub const MAX_MIRRORS: usize = 3;
/// Each mirror's image [px]: a little above what the glass covers on a
/// 1080p screen from the cockpit (~140 x 75).
pub const MIRROR_SIZE: [u32; 2] = [256, 128];
/// Share of the light the silvered glass reflects.
pub const MIRROR_REFLECTANCE: f32 = 0.85;

/// A rear-view mirror: its glass in world space. Its image is drawn from
/// the camera's reflection in the glass, looking through the glass (an
/// off-axis frustum, like a screen's), with the near plane on the glass so
/// what is behind it (its housing) is cut away: what the glass shows from
/// wherever the camera is (the driver's eye in the cockpit). Not drawn
/// while the camera is behind the glass.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mirror {
    /// Centre of the glass's face, world [m].
    pub center: Vec3,
    /// Unit vector towards the glass's right-hand edge as seen from in
    /// front of it.
    pub right: Vec3,
    /// Unit vector towards its top edge.
    pub up: Vec3,
    pub half_width: f64,
    pub half_height: f64,
}

impl Mirror {
    /// Unit normal of the glass, out of its face.
    pub fn normal(&self) -> Vec3 {
        self.right.cross(self.up)
    }

    /// Whether the glass's face can be seen from `eye`.
    pub fn faces(&self, eye: Vec3) -> bool {
        (eye - self.center).dot(self.normal()) > 1e-3
    }

    /// `eye`'s reflection in the glass's plane.
    pub fn reflected_eye(&self, eye: Vec3) -> Vec3 {
        let n = self.normal();
        eye - n * (2.0 * (eye - self.center).dot(n))
    }

    /// The glass as a screen seen from `eye`'s reflection, in world axes
    /// relative to it, and that reflection's distance to it. Seen from
    /// behind, its right is the eye's left: the image comes out mirrored,
    /// and the glass shows it at u = 1 - u (`shade_mirror`).
    pub fn screen(&self, eye: Vec3) -> (Vec3, ScreenRect, f64) {
        let eye = self.reflected_eye(eye);
        let screen = ScreenRect {
            center: self.center - eye,
            right: -self.right,
            up: self.up,
            half_width: self.half_width,
            half_height: self.half_height,
        };
        let d = screen.eye_distance();
        (eye, screen, d)
    }

    /// Clip space of the mirror's image seen from `camera`, from positions
    /// relative to the camera (which the scene's positions are), and the
    /// same from positions relative to its reflection (for the sky, which
    /// needs only directions). The near plane is the glass, a hair beyond.
    pub(crate) fn view_projection(&self, camera: Vec3) -> (Mat4, Mat4) {
        let (eye, screen, d) = self.screen(camera);
        let cam = crate::Camera { position: eye, orientation: apex_core::math::Quat::IDENTITY, vertical_fov: 1.0 };
        let p = crate::screen_projection_near(&cam, &screen, d + 0.002);
        let t = camera - eye;
        let mut m = p;
        for i in 0..4 {
            let row = &p[i * 4..i * 4 + 4];
            m[i * 4 + 3] = (f64::from(row[3]) + f64::from(row[0]) * t.x + f64::from(row[1]) * t.y + f64::from(row[2]) * t.z) as f32;
        }
        (m, p)
    }
}

/// Share of a turning wheel's spoke ring covered at `angle` [rad] (about
/// the axle, 0 on a spoke) and `radius` [m], averaged over the angle it
/// turns while a frame is seen, `swept` [rad]: `count` straight spokes
/// `half_width` [m] either side of their centre lines. At no sweep it is
/// the spokes themselves (1 on one, 0 between); swept by a whole pitch or
/// more the ring is an even blur, the spokes' share of it. The shaders
/// (`spoke_coverage`) use the same formula.
pub fn spoke_coverage(angle: f64, radius: f64, count: u32, half_width: f64, swept: f64) -> f64 {
    let pitch = TAU / f64::from(count.max(1));
    let a = (half_width / radius.max(1e-6)).min(1.0).asin().min(0.5 * pitch);
    // Spokes cover [k P - a, k P + a]: the integral of that from 0 to x.
    let covered = |x: f64| {
        let t = x + a;
        (t / pitch).floor() * 2.0 * a + t.rem_euclid(pitch).min(2.0 * a) - a
    };
    let w = swept.abs();
    if w < 1e-9 {
        let d = angle.rem_euclid(pitch);
        return if d.min(pitch - d) <= a { 1.0 } else { 0.0 };
    }
    (covered(angle + 0.5 * w) - covered(angle - 0.5 * w)) / w
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{apply_matrix, invert};
    use std::f64::consts::PI;

    fn ndc(m: &Mat4, p: Vec3) -> [f64; 3] {
        let c = apply_matrix(m, [p.x, p.y, p.z]);
        [c[0] / c[3], c[1] / c[3], c[2] / c[3]]
    }

    /// A mirror on the car's left, a little ahead of and below the eye,
    /// turned to look back along the car.
    fn eye() -> Vec3 {
        Vec3::new(1000.0, 2000.0, 1.2)
    }

    fn mirror() -> Mirror {
        let eye = eye();
        let center = eye + Vec3::new(0.57, 0.45, -0.24);
        let back = Vec3::new(-1.0, 0.05, 0.0).try_normalize().unwrap();
        let to_eye = (eye - center).try_normalize().unwrap();
        let n = (back + to_eye).try_normalize().unwrap();
        let right = Vec3::Z.cross(n).try_normalize().unwrap();
        let up = n.cross(right);
        Mirror { center, right, up, half_width: 0.042, half_height: 0.022 }
    }

    #[test]
    fn the_reflected_eye_mirrors_the_eye_in_the_glass() {
        let m = mirror();
        let e = m.reflected_eye(eye());
        let n = m.normal();
        assert!(((e + eye()) * 0.5 - m.center).dot(n).abs() < 1e-9, "midpoint on the plane");
        assert!((eye() - e).cross(n).length() < 1e-9, "along the normal");
        assert!(m.faces(eye()) && !m.faces(m.center - n * 0.5), "faces the driver, not what is behind it");
        let (_, screen, d) = m.screen(eye());
        assert!((d - (eye() - m.center).dot(n)).abs() < 1e-9);
        assert!((screen.normal() + n).length() < 1e-12, "seen from behind");
    }

    /// The image is what the driver sees in the glass: a point behind the
    /// car lands where the reflected ray through the glass shows it, at
    /// u = 1 - u (mirrored); the glass's corners are the image's.
    #[test]
    fn the_mirror_image_is_what_the_glass_reflects() {
        let m = mirror();
        let camera = eye();
        let (vp, _) = m.view_projection(camera);
        // Glass point (u, v) in 0..1, as the driver sees it.
        let glass = |u: f64, v: f64| m.center + m.right * ((2.0 * u - 1.0) * m.half_width) + m.up * ((2.0 * v - 1.0) * m.half_height);
        for (u, v) in [(0.2, 0.3), (0.8, 0.7), (0.5, 0.5), (0.05, 0.9)] {
            let g = glass(u, v);
            // The driver's line of sight to g, reflected.
            let d = (g - camera).try_normalize().unwrap();
            let n = m.normal();
            let r = d - n * (2.0 * d.dot(n));
            let q = g + r * 40.0;
            let c = ndc(&vp, q - camera);
            let (tu, tv) = (0.5 + 0.5 * c[0], 0.5 + 0.5 * c[1]);
            assert!((tu - (1.0 - u)).abs() < 1e-4 && (tv - v).abs() < 1e-4, "({u}, {v}) -> ({tu}, {tv})");
            assert!(c[2] > 0.0 && c[2] < 1.0, "in front of the near plane");
        }
        // Corners: the glass's left edge is the image's right.
        let c = ndc(&vp, glass(0.0, 1.0) + (glass(0.0, 1.0) - m.reflected_eye(camera)) * 3.0 - camera);
        assert!((c[0] - 1.0).abs() < 1e-4 && (c[1] - 1.0).abs() < 1e-4, "{c:?}");
    }

    /// The near plane is the glass: what lies between the reflected eye and
    /// the glass (the mirror's own housing, behind it) is clipped.
    #[test]
    fn the_glass_is_the_near_plane() {
        let m = mirror();
        let (vp, sky) = m.view_projection(eye());
        let n = m.normal();
        let housing = m.center - n * 0.02;
        assert!(ndc(&vp, housing - eye())[2] > 1.0, "housing clipped");
        let beyond = m.center + n * 0.05;
        let z = ndc(&vp, beyond - eye())[2];
        assert!(z > 0.0 && z < 1.0);
        // The sky's matrix (relative to the reflected eye) unprojects to
        // the same directions.
        let inv = invert(&sky);
        let p = apply_matrix(&inv, [0.3, -0.4, 1.0]);
        let dir = Vec3::new(p[0] / p[3], p[1] / p[3], p[2] / p[3]).try_normalize().unwrap();
        let q = m.reflected_eye(eye()) + dir * 100.0;
        let c = ndc(&vp, q - eye());
        assert!((c[0] - 0.3).abs() < 1e-3 && (c[1] + 0.4).abs() < 1e-3, "{c:?}");
    }

    #[test]
    fn spoke_coverage_blurs_from_spokes_to_an_even_ring() {
        let (n, hw, r): (u32, f64, f64) = (5, 0.019, 0.1);
        let pitch = TAU / 5.0;
        let a = (hw / r).asin();
        // Still: the spokes.
        assert_eq!(spoke_coverage(0.0, r, n, hw, 0.0), 1.0);
        assert_eq!(spoke_coverage(0.5 * pitch, r, n, hw, 0.0), 0.0);
        assert_eq!(spoke_coverage(3.0 * pitch + 0.9 * a, r, n, hw, 0.0), 1.0);
        // A whole pitch (or several): even, the spokes' share.
        let share = 2.0 * a / pitch;
        for k in [1.0, 2.0, 7.0] {
            for angle in [0.0, 0.3, 1.0, -2.0, PI] {
                let c = spoke_coverage(angle, r, n, hw, k * pitch);
                assert!((c - share).abs() < 1e-9, "{k} pitches at {angle}: {c} vs {share}");
            }
        }
        // A little: still a spoke at its centre, blurred at its edges, and
        // the mean over the ring stays the spokes' share whatever the sweep.
        let c = spoke_coverage(0.0, r, n, hw, 0.5 * a);
        assert!((c - 1.0).abs() < 1e-9, "{c}");
        let edge = spoke_coverage(a, r, n, hw, 0.5 * a);
        assert!((edge - 0.5).abs() < 1e-9, "{edge}");
        for swept in [0.05, 0.2, 0.6, 1.0] {
            let mean = (0..2000).map(|k| spoke_coverage(TAU * f64::from(k) / 2000.0, r, n, hw, swept)).sum::<f64>() / 2000.0;
            assert!((mean - share).abs() < 2e-3, "{swept}: {mean} vs {share}");
            assert_eq!(spoke_coverage(0.2, r, n, hw, swept), spoke_coverage(0.2, r, n, hw, -swept));
        }
    }

    /// The visor's drops: about the share of the cells (the window's and
    /// one all round) the rain covers hold one (fewer as the air blows
    /// them off), each in its cell's middle, in range; standing still they
    /// sit, at speed most come and go within half a second. No rain, or
    /// too wide a window, no drops.
    #[test]
    fn visor_drops_cover_the_cells_and_blow_away_at_speed() {
        let mut a = Vec::new();
        let mut b = Vec::new();
        assert_eq!(visor_drops(5760, 1080, 12.0, 0.0, 40.0, &mut a), 0);
        assert!(a.is_empty());
        assert_eq!(visor_drops(12000, 1000, 12.0, 0.7, 40.0, &mut a), 0, "more cells than the buffer holds");
        assert!(a.is_empty());
        for (speed, cover) in [(0.0, 0.98 * 0.55), (40.0, 0.98 * 0.3)] {
            let cells = visor_drops(5760, 1080, 123.4, 0.7, speed, &mut a);
            assert_eq!(cells, 98 * 20);
            let share = a.len() as f64 / cells as f64;
            assert!((share - cover).abs() < 0.05, "{speed} m/s: {share:.3} of the cells vs {cover:.3}");
            for d in &a {
                let (fx, fy) = (d[0] - d[0].floor(), d[1] - d[1].floor());
                assert!((0.3..0.7).contains(&fx) && (0.3..0.7).contains(&fy), "{d:?}");
                assert!((-1.0..97.0).contains(&d[0]) && (-1.0..19.0).contains(&d[1]), "{d:?}");
                assert!((0.12..=0.3).contains(&d[2]) && (0.0..1.0).contains(&d[3]), "{d:?}");
            }
            // Half a second on: the share of the drops still there.
            visor_drops(5760, 1080, 123.9, 0.7, speed, &mut b);
            let kept = a.iter().filter(|p| b.iter().any(|q| q[..3] == p[..3])).count() as f64 / a.len() as f64;
            if speed == 0.0 {
                assert!(kept > 0.8, "standing still only {kept:.2} stayed");
            } else {
                assert!(kept < 0.5, "at speed {kept:.2} stayed");
            }
        }
    }

    /// The rain's box follows the camera: the offset stays in the box and
    /// moves with the fall.
    #[test]
    fn rain_offset_wraps_in_the_box() {
        let cam = Vec3::new(123_456.7, -98_765.4, 31.0);
        for t in [0.0, 1.0, 1234.5] {
            let o = rain_offset(cam, t);
            assert!(o.iter().all(|&v| (0.0..RAIN_BOX as f32).contains(&v)), "{o:?}");
        }
        let (a, b) = (rain_offset(cam, 10.0), rain_offset(cam, 10.5));
        let dz = (f64::from(a[2]) - f64::from(b[2])).rem_euclid(RAIN_BOX);
        assert!((dz - 0.5 * RAIN_FALL).abs() < 1e-3, "{dz}");
        assert_eq!(a[0], b[0]);
    }
}
