//! Direct3D 12 renderer.
//!
//! First version: a lit-box mesh pipeline and a procedural ground grid, which
//! is enough for a proving ground (cones, skidpad, the car's own bodywork).
//!
//! Design choices that matter for a sim:
//! - **Low latency:** flip-model swapchain with a frame-latency waitable
//!   object and maximum latency 1, so a frame shows the newest physics state.
//! - **Precision:** the CPU subtracts the camera position in f64; the GPU only
//!   sees camera-relative f32. Kilometre-scale worlds don't jitter.
//! - **Depth:** reverse-Z with an infinite far plane: even precision from the
//!   cockpit to the horizon.
//!
//! Like `apex-platform`, this crate is FFI by nature and allowed `unsafe`;
//! everything public is safe.

#![allow(unsafe_code)]

#[cfg(windows)]
mod d3d12;
#[cfg(windows)]
pub use d3d12::Renderer;

use apex_core::math::{Quat, Vec3};

/// Camera pose in world space.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Camera {
    pub position: Vec3,
    /// Camera axes: x = view direction, y = left, z = up (ISO, like the car).
    pub orientation: Quat,
    /// Vertical field of view [rad].
    pub vertical_fov: f64,
}

/// An oriented, coloured box: the one primitive of the first renderer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoxInstance {
    pub center: Vec3,
    pub orientation: Quat,
    /// Full edge lengths [m].
    pub size: Vec3,
    /// Linear RGB.
    pub color: [f32; 3],
}

/// A vertex of a static mesh, relative to the mesh origin.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MeshVertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    /// Linear RGB.
    pub color: [f32; 3],
}

/// Geometry that never moves (a track), uploaded once to GPU memory.
/// Positions are f32 relative to `origin`, which keeps millimetre precision
/// across a few kilometres; the camera offset is applied in f64.
#[derive(Debug, Clone, Default)]
pub struct StaticMesh {
    pub origin: Vec3,
    pub vertices: Vec<MeshVertex>,
    pub indices: Vec<u32>,
}

#[derive(Debug, Clone, Copy)]
pub struct Scene<'a> {
    pub camera: Camera,
    pub boxes: &'a [BoxInstance],
    /// Ground beyond any static mesh: grey paving (proving ground) or grass.
    pub paved_ground: bool,
}

/// Row-major 4x4 matrix for the GPU, column-vector convention (p' = M p).
type Mat4 = [f32; 16];

/// Object-to-camera-relative-world matrix for a box.
fn box_world(b: &BoxInstance, camera: Vec3) -> Mat4 {
    let r = b.orientation.to_mat3();
    let t = b.center - camera;
    let s = [b.size.x, b.size.y, b.size.z];
    let mut m = [0.0f32; 16];
    for (i, row) in r.rows.iter().enumerate() {
        let row = [row.x, row.y, row.z];
        for j in 0..3 {
            m[i * 4 + j] = (row[j] * s[j]) as f32;
        }
    }
    m[3] = t.x as f32;
    m[7] = t.y as f32;
    m[11] = t.z as f32;
    m[15] = 1.0;
    m
}

/// Object-to-camera-relative-world matrix for a static mesh: a translation.
fn mesh_world(origin: Vec3, camera: Vec3) -> Mat4 {
    let t = origin - camera;
    let mut m = [0.0f32; 16];
    m[0] = 1.0;
    m[5] = 1.0;
    m[10] = 1.0;
    m[15] = 1.0;
    m[3] = t.x as f32;
    m[7] = t.y as f32;
    m[11] = t.z as f32;
    m
}

/// Camera-relative world to clip space: reverse-Z, infinite far plane,
/// D3D's left-handed view space (x right, y up, z into the screen).
fn view_projection(cam: &Camera, aspect: f64) -> Mat4 {
    const NEAR: f64 = 0.05;
    let f = 1.0 / (0.5 * cam.vertical_fov).tan();
    let fwd = cam.orientation.rotate(Vec3::X);
    let left = cam.orientation.rotate(Vec3::Y);
    let up = cam.orientation.rotate(Vec3::Z);
    let right = -left;
    let fa = f / aspect;
    [
        (fa * right.x) as f32, (fa * right.y) as f32, (fa * right.z) as f32, 0.0,
        (f * up.x) as f32, (f * up.y) as f32, (f * up.z) as f32, 0.0,
        0.0, 0.0, 0.0, NEAR as f32,
        fwd.x as f32, fwd.y as f32, fwd.z as f32, 0.0,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn apply(m: &Mat4, p: [f64; 3]) -> [f64; 4] {
        let v = [p[0], p[1], p[2], 1.0];
        let mut o = [0.0; 4];
        for (i, oi) in o.iter_mut().enumerate() {
            *oi = (0..4).map(|j| f64::from(m[i * 4 + j]) * v[j]).sum();
        }
        o
    }

    #[test]
    fn projection_maps_view_direction_to_centre_with_reverse_z() {
        let cam = Camera { position: Vec3::ZERO, orientation: Quat::IDENTITY, vertical_fov: 1.0 };
        let vp = view_projection(&cam, 16.0 / 9.0);
        let near = apply(&vp, [0.05, 0.0, 0.0]);
        let far = apply(&vp, [1000.0, 0.0, 0.0]);
        assert!((near[2] / near[3] - 1.0).abs() < 1e-6, "near plane depth 1");
        assert!(far[2] / far[3] < 1e-3, "far away depth -> 0");
        assert!(near[0].abs() < 1e-9 && near[1].abs() < 1e-9, "straight ahead is centre");
        // Left (+y) is screen-left (-x), up (+z) is screen-up (+y).
        let left = apply(&vp, [10.0, 1.0, 0.0]);
        let up = apply(&vp, [10.0, 0.0, 1.0]);
        assert!(left[0] < 0.0 && up[1] > 0.0);
    }

    #[test]
    fn box_world_scales_rotates_and_translates() {
        let b = BoxInstance {
            center: Vec3::new(10.0, 5.0, 1.0),
            orientation: Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2),
            size: Vec3::new(2.0, 1.0, 1.0),
            color: [1.0; 3],
        };
        let m = box_world(&b, Vec3::new(10.0, 0.0, 0.0));
        // Local +x half-extent (1 m after scaling) rotates onto world +y.
        let p = apply(&m, [0.5, 0.0, 0.0]);
        assert!((p[0] - 0.0).abs() < 1e-6 && (p[1] - 6.0).abs() < 1e-6 && (p[2] - 1.0).abs() < 1e-6, "{p:?}");
    }
}
