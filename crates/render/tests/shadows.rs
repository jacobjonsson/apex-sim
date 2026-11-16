//! GPU smoke test: sun shadows. A cube resting on the paved ground, seen
//! from straight above: with shadows on, the ground just beside its base on
//! the side away from the sun is in shadow (attached: no peter-panning) and
//! the cube's sunlit top is unchanged (no acne); with them off, that ground
//! is as bright as anywhere else. A low quality preset's smaller map
//! (1024 texels, trilinear filtering) still shadows the same ground, and the
//! draw counts see the cube in every cascade. A shadow-only mesh (how the
//! ground's coarse caster is drawn) shades the ground and is drawn into the
//! outer cascades alone.
//!
//! Needs a Direct3D 12 device and a desktop to open a (small, brief) window
//! on; without either it prints why and passes.
#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::{BoxInstance, Camera, Overlay, RenderOptions, Renderer, Scene, Screenshot, StaticMesh, mesh, shadow};
use std::f64::consts::FRAC_PI_2;

const W: u32 = 320;
const H: u32 = 200;
/// Camera height above the ground plane (the paved ground sits 5 cm below
/// z = 0) [m].
const EYE: f64 = 2.5;
const GROUND: f64 = -0.05;
const FOV: f64 = 1.0;

fn luma(shot: &Screenshot, x: u32, y: u32) -> f64 {
    let i = ((y * shot.width + x) * 4) as usize;
    (0..3).map(|k| f64::from(shot.rgba[i + k])).sum::<f64>() / 3.0
}

/// Pixel showing the point (x, y) of the plane at height `z` (camera
/// frame offsets from straight below the eye): looking down, the image's
/// up is world +x and its left world +y.
fn pixel(x: f64, y: f64, z: f64) -> (u32, u32) {
    let f = 1.0 / (0.5 * FOV).tan();
    let depth = EYE - z;
    let aspect = f64::from(W) / f64::from(H);
    let px = 0.5 * f64::from(W) * (1.0 - f * y / (depth * aspect));
    let py = 0.5 * f64::from(H) * (1.0 - f * x / depth);
    (px.round() as u32, py.round() as u32)
}

fn render(window: &mut Window, shadows: bool) -> Option<Screenshot> {
    render_with(window, RenderOptions { shadows, ..options() })
}

/// No AO: it darkens the ground by the cube a little whether or not there
/// are shadows, and this test is about the shadows alone.
fn options() -> RenderOptions {
    RenderOptions { msaa_samples: 4, ambient_occlusion: false, auto_exposure: false, ..RenderOptions::default() }
}

fn render_with(window: &mut Window, options: RenderOptions) -> Option<Screenshot> {
    let shadows = options.shadows;
    let mut renderer = match Renderer::new(window.hwnd(), W, H, &options) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("skipped: no Direct3D 12 device ({e})");
            return None;
        }
    };
    assert_eq!(renderer.shadows(), shadows);
    assert_eq!(renderer.shadow_map_size(), options.shadow_map_size);
    window.pump();
    // Far from the origin, as on a track.
    let origin = Vec3::new(2500.0, -1800.0, 0.0);
    // A 0.4 m cube standing on the ground at (0.6, 0.8): the sun is up and
    // to +x +y, so its shadow falls towards -x -y, which faces the eye.
    let cube = BoxInstance {
        center: origin + Vec3::new(0.6, 0.8, GROUND + 0.2),
        orientation: Quat::IDENTITY,
        size: Vec3::new(0.4, 0.4, 0.4),
        color: [0.5, 0.5, 0.5],
    };
    let overlay = Overlay::new();
    let scene = Scene {
        camera: Camera {
            position: origin + Vec3::new(0.0, 0.0, GROUND + EYE),
            orientation: Quat::from_axis_angle(Vec3::Y, FRAC_PI_2),
            vertical_fov: FOV,
        },
        boxes: &[cube],
        meshes: &[],
        paved_ground: true,
        screens: &[],
        overlay: &overlay,
        shadow_focus: Some(cube.center),
        effects: Default::default(),
    };
    renderer.request_screenshot();
    renderer.render(&scene).unwrap();
    let shot = renderer.take_screenshot().unwrap().expect("no screenshot");
    // A few more frames: both frame slots' constants and the timestamps.
    for _ in 0..3 {
        renderer.render(&scene).unwrap();
    }
    if let Some(t) = renderer.gpu_times() {
        assert!(t.frame_ms > 0.0 && t.shadow_ms >= 0.0 && t.shadow_ms <= t.frame_ms, "{t:?}");
        assert_eq!(t.shadow_ms > 0.0, shadows, "{t:?}");
        assert!(t.frame_p50_ms > 0.0 && t.frame_p50_ms <= t.frame_p99_ms && t.frame_p99_ms <= t.frame_max_ms, "{t:?}");
        // The first frame was the screenshot's (its slot was read by the
        // next frame, which reused it): counted apart.
        assert_eq!(t.screenshot_frames, 1, "{t:?}");
        assert!(t.screenshot_frame_ms > 0.0, "{t:?}");
    }
    // The cube and the ground in each view; the cube once per cascade (it
    // is big enough for the circuit's 0.39 m texels too).
    let d = renderer.draw_stats();
    assert_eq!(d.frames, 4);
    assert_eq!(d.shadow_draws, if shadows { 3.0 } else { 0.0 }, "{d:?}");
    assert_eq!(d.shadow_triangles, d.shadow_draws * 12.0, "{d:?}");
    assert!(d.draws >= d.shadow_draws + 2.0, "{d:?}");
    Some(shot)
}

#[test]
fn a_cube_casts_an_attached_shadow_and_does_not_shadow_its_lit_top() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let mut window = match Window::new("apex-render shadow test", W, H) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let Some(on) = render(&mut window, true) else { return };
    let off = render(&mut window, false).unwrap();

    // Ground 5 cm off the cube's -x face, level with its middle: inside
    // its shadow, right by the base.
    let (sx, sy) = pixel(0.6 - 0.2 - 0.05, 0.8, GROUND);
    // Open ground well away from the cube.
    let (lx, ly) = pixel(-0.8, 1.5, GROUND);
    // The cube's top face (faces the sun: N.L = 0.83).
    let (tx, ty) = pixel(0.6, 0.8, GROUND + 0.4);

    let (shadow_on, lit_on) = (luma(&on, sx, sy), luma(&on, lx, ly));
    let (shadow_off, lit_off) = (luma(&off, sx, sy), luma(&off, lx, ly));
    // Lit ground is the same either way; the ground by the cube is dark
    // only with shadows (only the 30 % ambient is left: ~0.34 linear, ~0.6
    // in sRGB).
    assert!((lit_on - lit_off).abs() <= 2.0, "open ground {lit_on} vs {lit_off}");
    assert!((shadow_off - lit_off).abs() <= 3.0, "without shadows the ground by the cube is lit: {shadow_off} vs {lit_off}");
    assert!(shadow_on < 0.75 * lit_on, "no shadow by the cube: {shadow_on} vs open ground {lit_on}");
    eprintln!("shadow {shadow_on}/{shadow_off}, open {lit_on}/{lit_off} (on/off)");
    // No acne: the sunlit top looks the same with and without shadows.
    let (top_on, top_off) = (luma(&on, tx, ty), luma(&off, tx, ty));
    assert!((top_on - top_off).abs() <= 2.0, "lit top {top_on} with shadows vs {top_off} without");
    assert!(top_on > lit_on, "the cube's top is the lighter grey: {top_on} vs {lit_on}");

    // The low preset's map: twice the texel, the same shadow by the base.
    let low = render_with(&mut window, RenderOptions { shadow_map_size: 1024, anisotropy: 1, ..options() }).unwrap();
    let shadow_low = luma(&low, sx, sy);
    // The open ground the same but for its asphalt grain filtered at 1x
    // anisotropy instead of 16x (2.0 apart with RGBA8 albedo, 2.3 with
    // BC3).
    let lit_low = luma(&low, lx, ly);
    assert!((lit_low - lit_on).abs() <= 3.0, "open ground {lit_low} at 1x anisotropy vs {lit_on}");
    assert!((shadow_low - shadow_on).abs() <= 4.0, "1024 texels: {shadow_low} vs {shadow_on} at 2048");
}

/// A shadow-only static mesh (APE-144: how the ground's coarse caster is
/// drawn): a slab 15 m up the sun from the ground under the eye shades it,
/// found in the track's cascade (the car's receivers look there for
/// casters past its reach), and it is drawn only into the outer cascades,
/// never into the view.
#[test]
fn a_shadow_only_mesh_casts_but_is_never_drawn_in_the_view() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let mut window = match Window::new("apex-render shadow-only test", W, H) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let origin = Vec3::new(2500.0, -1800.0, 0.0);
    let ground = origin + Vec3::new(0.0, 0.0, GROUND);
    let slab = mesh::cuboid(Vec3::new(6.0, 6.0, 0.5));
    let caster = StaticMesh {
        origin: ground + shadow::sun_direction() * 15.0,
        vertices: slab.vertices,
        indices: slab.indices,
        shadow_only: true,
        ..StaticMesh::default()
    };
    let mut shoot = |with: bool| {
        let mut renderer = match Renderer::new(window.hwnd(), W, H, &options()) {
            Ok(r) => r,
            Err(e) => {
                eprintln!("skipped: no Direct3D 12 device ({e})");
                return None;
            }
        };
        window.pump();
        if with {
            renderer.add_static_mesh(&caster).unwrap();
        }
        let overlay = Overlay::new();
        let scene = Scene {
            camera: Camera {
                position: origin + Vec3::new(0.0, 0.0, GROUND + EYE),
                orientation: Quat::from_axis_angle(Vec3::Y, FRAC_PI_2),
                vertical_fov: FOV,
            },
            boxes: &[],
            meshes: &[],
            paved_ground: true,
            screens: &[],
            overlay: &overlay,
            shadow_focus: Some(ground),
            effects: Default::default(),
        };
        renderer.request_screenshot();
        renderer.render(&scene).unwrap();
        let shot = renderer.take_screenshot().unwrap().expect("no screenshot");
        Some((shot, renderer.draw_stats()))
    };
    let Some((without, d0)) = shoot(false) else { return };
    let (with, d1) = shoot(true).unwrap();
    let (x, y) = pixel(0.0, 0.0, GROUND);
    let (lit, shaded) = (luma(&without, x, y), luma(&with, x, y));
    assert!(shaded < 0.75 * lit, "no shadow from the shadow-only slab: {shaded} vs {lit}");
    // Once into each of the track's and the circuit's cascades, never
    // into the car's nor the view.
    assert_eq!(d1.shadow_draws, d0.shadow_draws + 2.0, "{d0:?} {d1:?}");
    assert_eq!(d1.cascade_draws, [d0.cascade_draws[0], d0.cascade_draws[1] + 1.0, d0.cascade_draws[2] + 1.0], "{d0:?} {d1:?}");
    assert_eq!(d1.draws - d1.shadow_draws, d0.draws - d0.shadow_draws, "{d0:?} {d1:?}");
    eprintln!("ground under the eye {shaded} with the slab, {lit} without");
}
