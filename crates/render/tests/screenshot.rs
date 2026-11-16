//! GPU test: a screenshot requested before a resize still arrives.
//!
//! Needs a Direct3D 12 device and a desktop to open a (small, brief) window
//! on; without either it prints why and passes, since a CPU-only machine
//! cannot say anything about the renderer.
#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::{Camera, Overlay, RenderOptions, Renderer, Scene, Screenshot};

fn scene(overlay: &Overlay) -> Scene<'_> {
    Scene {
        camera: Camera { position: Vec3::new(0.0, 0.0, 1.5), orientation: Quat::IDENTITY, vertical_fov: 1.0 },
        boxes: &[],
        meshes: &[],
        paved_ground: true,
        screens: &[],
        overlay,
        shadow_focus: None,
        effects: Default::default(),
    }
}

/// Render frames until the requested screenshot arrives (at most `frames`).
fn collect(window: &mut Window, renderer: &mut Renderer, overlay: &Overlay, frames: usize) -> Option<Screenshot> {
    for _ in 0..frames {
        if let Some(shot) = renderer.take_screenshot().unwrap() {
            return Some(shot);
        }
        window.pump();
        renderer.render(&scene(overlay)).unwrap();
    }
    renderer.take_screenshot().unwrap()
}

/// `Renderer::resize` used to drop the pending readback: the shot
/// requested before it never arrived, and `drive preview --shots` waited
/// for it forever, skipping every later shot. Now the frame rendered before
/// the resize comes back at the old size, and the next shot at the new one.
#[test]
fn screenshot_survives_a_resize() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let mut window = match Window::new("apex-render screenshot test", 320, 200) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let mut renderer = match Renderer::new(window.hwnd(), 320, 200, &RenderOptions { msaa_samples: 4, auto_exposure: false, ..RenderOptions::default() }) {
        Ok(r) => r,
        Err(e) => return eprintln!("skipped: no Direct3D 12 device ({e})"),
    };
    let overlay = Overlay::new();
    window.pump();

    // Request, render, then resize before collecting it.
    renderer.request_screenshot();
    renderer.render(&scene(&overlay)).unwrap();
    renderer.resize(400, 240).unwrap();
    assert_eq!(renderer.size(), (400, 240));
    let shot = collect(&mut window, &mut renderer, &overlay, 5).expect("the shot taken before the resize was lost");
    assert_eq!((shot.width, shot.height), (320, 200));
    assert_eq!(shot.rgba.len(), 320 * 200 * 4);
    // Not an empty buffer: the top row is the sky clear colour (sRGB of
    // linear 0.35/0.55/0.85, so blue brightest and nowhere near black).
    let top = &shot.rgba[..4];
    assert!(top[2] > top[1] && top[1] > top[0] && top[0] > 100, "top-left pixel {top:?}");

    // A resize with nothing pending changes nothing, and the next shot has
    // the new size.
    renderer.request_screenshot();
    let shot = collect(&mut window, &mut renderer, &overlay, 5).expect("the shot after the resize did not arrive");
    assert_eq!((shot.width, shot.height), (400, 240));
    // A resize between the request and the render: the request is kept
    // and the frame comes back at the size it was drawn at.
    renderer.request_screenshot();
    renderer.resize(360, 220).unwrap();
    let shot = collect(&mut window, &mut renderer, &overlay, 5).expect("a request made before a resize was lost");
    assert_eq!((shot.width, shot.height), (360, 220));
}

/// A screenshot frame is copied, not shown (APE-95). `drive preview
/// --shots` draws each shot from its own camera (around the car, above it,
/// the rim posed at 180 deg); presented, that one frame flashed on screen
/// and the car seemed to jump for a split second. Now the swapchain never
/// sees it, and the frames around it carry on without a stall.
#[test]
fn screenshot_frame_is_not_presented() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let mut window = match Window::new("apex-render hidden screenshot test", 320, 200) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let mut renderer = match Renderer::new(window.hwnd(), 320, 200, &RenderOptions::default()) {
        Ok(r) => r,
        Err(e) => return eprintln!("skipped: no Direct3D 12 device ({e})"),
    };
    let overlay = Overlay::new();
    let mut frame = |renderer: &mut Renderer| {
        window.pump();
        renderer.render(&scene(&overlay)).unwrap();
    };
    for _ in 0..3 {
        frame(&mut renderer);
    }
    let (presents, shown) = (renderer.last_present_id(), renderer.frames());

    renderer.request_screenshot();
    frame(&mut renderer);
    assert_eq!(renderer.last_present_id(), presents, "the screenshot frame went to the screen");
    assert_eq!(renderer.frames(), shown);
    let shot = renderer.take_screenshot().unwrap().expect("the screenshot frame was not captured");
    assert_eq!((shot.width, shot.height), (320, 200));

    // The next frames are shown again, and the hidden one left no wait on
    // the latency waitable behind it (that would stall up to its 1 s
    // timeout per frame).
    let t = std::time::Instant::now();
    for _ in 0..3 {
        frame(&mut renderer);
    }
    assert_eq!(renderer.last_present_id(), presents.map(|p| p + 3));
    assert_eq!(renderer.frames(), shown + 3);
    assert!(t.elapsed().as_secs_f64() < 0.5, "frames after the screenshot stalled: {:?}", t.elapsed());
}
