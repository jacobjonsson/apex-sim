//! GPU test (APE-193): the grade after the tone curve. The same view
//! (grass under the sky, a dark box against it) ungraded and graded: with
//! contrast the dark box goes darker and the bright sky brighter, the
//! grass's hue holds; with no saturation the picture is grey; ungraded is
//! the renderer's default.
//!
//! Needs a Direct3D 12 device and a desktop to open a (small, brief) window
//! on; without either it prints why and passes.
#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::{BoxInstance, Camera, Grade, Overlay, RenderOptions, Renderer, Scene, Screenshot};

const W: u32 = 320;
const H: u32 = 200;

fn pixel(shot: &Screenshot, x: u32, y: u32) -> [i32; 3] {
    let i = ((y * shot.width + x) * 4) as usize;
    [shot.rgba[i], shot.rgba[i + 1], shot.rgba[i + 2]].map(i32::from)
}

fn shoot(renderer: &mut Renderer) -> Screenshot {
    let overlay = Overlay::new();
    let boxes = [BoxInstance { center: Vec3::new(6.0, 0.0, 1.2), orientation: Quat::IDENTITY, size: Vec3::new(1.0, 1.0, 1.0), color: [0.03, 0.03, 0.03] }];
    let scene = Scene {
        camera: Camera { position: Vec3::new(0.0, 0.0, 1.2), orientation: Quat::from_axis_angle(Vec3::Y, 0.05), vertical_fov: 0.8 },
        boxes: &boxes,
        meshes: &[],
        paved_ground: false,
        screens: &[],
        overlay: &overlay,
        shadow_focus: None,
        effects: Default::default(),
    };
    renderer.request_screenshot();
    renderer.render(&scene).unwrap();
    renderer.take_screenshot().unwrap().expect("no screenshot")
}

#[test]
fn the_grade_bends_contrast_and_saturation_and_holds_hues() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let mut window = match Window::new("apex-render grade test", W, H) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let options = RenderOptions { msaa_samples: 1, auto_exposure: false, ambient_occlusion: false, ..RenderOptions::default() };
    let mut renderer = match Renderer::new(window.hwnd(), W, H, &options) {
        Ok(r) => r,
        Err(e) => return eprintln!("skipped: no Direct3D 12 device ({e})"),
    };
    window.pump();
    assert_eq!(renderer.grade(), Grade::NONE, "ungraded by default");
    let plain = shoot(&mut renderer);
    renderer.set_grade(Grade { contrast: 1.0, saturation: 1.0 });
    let graded = shoot(&mut renderer);
    renderer.set_grade(Grade { contrast: 0.0, saturation: 0.0 });
    let grey = shoot(&mut renderer);

    // The dark box in the middle, the sky above it, the grass below.
    let (boxed, sky, grass) = ((W / 2, H / 2), (W / 2, 10), (W / 2, H - 10));
    let sum = |p: [i32; 3]| p[0] + p[1] + p[2];
    let (b0, b1) = (pixel(&plain, boxed.0, boxed.1), pixel(&graded, boxed.0, boxed.1));
    let (s0, s1) = (pixel(&plain, sky.0, sky.1), pixel(&graded, sky.0, sky.1));
    let (g0, g1) = (pixel(&plain, grass.0, grass.1), pixel(&graded, grass.0, grass.1));
    eprintln!("box {b0:?} -> {b1:?}, sky {s0:?} -> {s1:?}, grass {g0:?} -> {g1:?}");
    assert!(sum(b1) < sum(b0), "the dark box should go darker: {b0:?} -> {b1:?}");
    assert!(sum(s1) > sum(s0), "the bright sky should go brighter: {s0:?} -> {s1:?}");
    // Every channel moved alike: the differences between them hold.
    for (a, b) in [(g0, g1), (s0, s1)] {
        let (d0, d1) = (a[1] - a[0], b[1] - b[0]);
        assert!((d0 - d1).abs() <= 3, "hue moved: {a:?} -> {b:?}");
    }
    // No saturation: grey.
    let q = pixel(&grey, grass.0, grass.1);
    assert!((q[0] - q[1]).abs() <= 2 && (q[1] - q[2]).abs() <= 2, "not grey: {q:?}");
}
