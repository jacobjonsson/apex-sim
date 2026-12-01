#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::{BoxInstance, Camera, Overlay, RenderOptions, Renderer, Scene, Screenshot, StaticMesh, mesh, shadow};
use std::f64::consts::FRAC_PI_2;

const W: u32 = 320;
const H: u32 = 200;
const EYE: f64 = 2.5;
const GROUND: f64 = -0.05;
const FOV: f64 = 1.0;

fn luma(shot: &Screenshot, x: u32, y: u32) -> f64 {
    let i = ((y * shot.width + x) * 4) as usize;
    (0..3).map(|k| f64::from(shot.rgba[i + k])).sum::<f64>() / 3.0
}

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
    let origin = Vec3::new(2500.0, -1800.0, 0.0);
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
        skins: &[],
        paved_ground: true,
        screens: &[],
        overlay: &overlay,
        shadow_focus: Some(cube.center),
        effects: Default::default(),
    };
    renderer.request_screenshot();
    renderer.render(&scene).unwrap();
    let shot = renderer.take_screenshot().unwrap().expect("no screenshot");
    for _ in 0..3 {
        renderer.render(&scene).unwrap();
    }
    if let Some(t) = renderer.gpu_times() {
        assert!(t.frame_ms > 0.0 && t.shadow_ms >= 0.0 && t.shadow_ms <= t.frame_ms, "{t:?}");
        assert_eq!(t.shadow_ms > 0.0, shadows, "{t:?}");
        assert!(t.frame_p50_ms > 0.0 && t.frame_p50_ms <= t.frame_p99_ms && t.frame_p99_ms <= t.frame_max_ms, "{t:?}");
        assert_eq!(t.screenshot_frames, 1, "{t:?}");
        assert!(t.screenshot_frame_ms > 0.0, "{t:?}");
    }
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

    let (sx, sy) = pixel(0.6 - 0.2 - 0.05, 0.8, GROUND);
    let (lx, ly) = pixel(-0.8, 1.5, GROUND);
    let (tx, ty) = pixel(0.6, 0.8, GROUND + 0.4);

    let (shadow_on, lit_on) = (luma(&on, sx, sy), luma(&on, lx, ly));
    let (shadow_off, lit_off) = (luma(&off, sx, sy), luma(&off, lx, ly));
    assert!((lit_on - lit_off).abs() <= 2.0, "open ground {lit_on} vs {lit_off}");
    assert!((shadow_off - lit_off).abs() <= 3.0, "without shadows the ground by the cube is lit: {shadow_off} vs {lit_off}");
    assert!(shadow_on < 0.75 * lit_on, "no shadow by the cube: {shadow_on} vs open ground {lit_on}");
    eprintln!("shadow {shadow_on}/{shadow_off}, open {lit_on}/{lit_off} (on/off)");
    let (top_on, top_off) = (luma(&on, tx, ty), luma(&off, tx, ty));
    assert!((top_on - top_off).abs() <= 2.0, "lit top {top_on} with shadows vs {top_off} without");
    assert!(top_on > lit_on, "the cube's top is the lighter grey: {top_on} vs {lit_on}");

    let low = render_with(&mut window, RenderOptions { shadow_map_size: 1024, anisotropy: 1, ..options() }).unwrap();
    let shadow_low = luma(&low, sx, sy);
    let lit_low = luma(&low, lx, ly);
    assert!((lit_low - lit_on).abs() <= 3.0, "open ground {lit_low} at 1x anisotropy vs {lit_on}");
    assert!((shadow_low - shadow_on).abs() <= 4.0, "1024 texels: {shadow_low} vs {shadow_on} at 2048");
}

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
            skins: &[],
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
    assert_eq!(d1.shadow_draws, d0.shadow_draws + 2.0, "{d0:?} {d1:?}");
    assert_eq!(d1.cascade_draws, [d0.cascade_draws[0], d0.cascade_draws[1] + 1.0, d0.cascade_draws[2] + 1.0], "{d0:?} {d1:?}");
    assert_eq!(d1.draws - d1.shadow_draws, d0.draws - d0.shadow_draws, "{d0:?} {d1:?}");
    eprintln!("ground under the eye {shaded} with the slab, {lit} without");
}
