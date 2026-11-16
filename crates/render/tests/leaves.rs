//! GPU test: leaf cards (`Detail::Leaves`, APE-101) stand up facing the
//! eye and are cut to leaves, so the sky shows between them, more towards
//! the card's edge, and not at all past it; with no leaves on them they let
//! the sky through everywhere.
//!
//! Needs a Direct3D 12 device and a desktop to open a (small, brief) window
//! on; without either it prints why and passes.
#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::{Camera, Material, MeshVertex, Overlay, RenderOptions, Renderer, Scene, Screenshot, StaticMesh};

const W: u32 = 320;
const H: u32 = 200;

fn pixel(shot: &Screenshot, x: u32, y: u32) -> [u8; 3] {
    let i = ((y * shot.width + x) * 4) as usize;
    [shot.rgba[i], shot.rgba[i + 1], shot.rgba[i + 2]]
}

/// Whether a pixel is the sky (bluer than it is green) rather than leaves.
fn sky(p: [u8; 3]) -> bool {
    p[2] > p[1]
}

/// Share of the pixels within `r0 .. r1` (in the card's half heights on
/// screen) of the middle that show the sky.
fn sky_share(shot: &Screenshot, half: f64, r0: f64, r1: f64) -> f64 {
    let (mut n, mut open) = (0, 0);
    for y in 0..H {
        for x in 0..W {
            let r = (f64::from(x) - f64::from(W) / 2.0).abs().max((f64::from(y) - f64::from(H) / 2.0).abs()) / half;
            if r >= r0 && r < r1 {
                n += 1;
                open += usize::from(sky(pixel(shot, x, y)));
            }
        }
    }
    open as f64 / n.max(1) as f64
}

#[test]
fn the_sky_shows_between_the_leaves() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let mut window = match Window::new("apex-render leaves test", W, H) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let options = RenderOptions { msaa_samples: 4, auto_exposure: false, ambient_occlusion: false, ..RenderOptions::default() };
    let mut renderer = match Renderer::new(window.hwnd(), W, H, &options) {
        Ok(r) => r,
        Err(e) => return eprintln!("skipped: no Direct3D 12 device ({e})"),
    };
    window.pump();
    // Looking 30 deg up at the sky, far from the origin as on a track; one
    // card 2 m square, 4 m ahead, its corners given unturned.
    let eye = Vec3::new(1800.0, -2400.0, 1.5);
    let pitch = 0.5f64;
    let dir = Vec3::new(pitch.cos(), 0.0, pitch.sin());
    let camera = Camera { position: eye, orientation: Quat::from_axis_angle(Vec3::Y, -pitch), vertical_fov: 1.0 };
    let card = |density: f32, at: Vec3| StaticMesh {
        origin: at,
        vertices: [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]]
            .map(|uv| MeshVertex { position: [0.0; 3], normal: [0.0, 0.0, 1.0], color: [0.06, 0.12, 0.03], uv })
            .to_vec(),
        indices: vec![0, 1, 2, 0, 2, 3],
        material: Material::leaves(density, false, 0.2),
        draw_range: [0.0, f64::INFINITY],
        cast_shadows: true,
        shadow_only: false,
    };
    renderer.add_static_mesh(&card(1.0, eye + dir * 4.0)).unwrap();
    // A bare card off to the side, out of view: harmless.
    renderer.add_static_mesh(&card(0.0, eye + Vec3::new(0.0, 40.0, 0.0))).unwrap();
    let overlay = Overlay::new();
    let scene = Scene {
        camera,
        boxes: &[],
        meshes: &[],
        paved_ground: true,
        screens: &[],
        overlay: &overlay,
        shadow_focus: None,
        effects: Default::default(),
    };
    renderer.request_screenshot();
    renderer.render(&scene).unwrap();
    let shot = renderer.take_screenshot().unwrap().expect("no screenshot");
    // The card's half height on screen: 1 m at 4 m, the view 1 rad tall.
    let half = 0.25 / 0.5f64.tan() * f64::from(H) / 2.0;
    let middle = sky_share(&shot, half, 0.0, 0.4);
    let rim = sky_share(&shot, half, 0.75, 1.0);
    let past = sky_share(&shot, half, 1.15, 1.6);
    eprintln!("sky: {:.0} % in the middle, {:.0} % at the rim, {:.0} % past the card; middle pixel {:?}", 100.0 * middle, 100.0 * rim, 100.0 * past, pixel(&shot, W / 2, H / 2));
    // Mostly leaves in the middle, but with gaps.
    assert!(middle > 0.03 && middle < 0.5, "middle: {middle:.2} sky");
    // Broken up towards the edge: far more sky, still some leaves.
    assert!(rim > middle + 0.2 && rim < 0.97, "rim: {rim:.2} sky");
    assert!(past > 0.99, "past the card: {past:.2} sky");
    // Leaves are green, lit.
    let leafy = (0..H).flat_map(|y| (0..W).map(move |x| (x, y))).map(|(x, y)| pixel(&shot, x, y)).find(|p| !sky(*p));
    assert!(leafy.is_some_and(|p| p[1] > p[0] && p[1] > 20), "{leafy:?}");
}
