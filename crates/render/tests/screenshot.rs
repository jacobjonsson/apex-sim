#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::{Camera, Overlay, RenderOptions, Renderer, Scene, Screenshot};

fn scene(overlay: &Overlay) -> Scene<'_> {
    Scene {
        camera: Camera { position: Vec3::new(0.0, 0.0, 1.5), orientation: Quat::IDENTITY, vertical_fov: 1.0 },
        boxes: &[],
        meshes: &[],
        skins: &[],
        paved_ground: true,
        screens: &[],
        overlay,
        shadow_focus: None,
        effects: Default::default(),
    }
}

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

    renderer.request_screenshot();
    renderer.render(&scene(&overlay)).unwrap();
    renderer.resize(400, 240).unwrap();
    assert_eq!(renderer.size(), (400, 240));
    let shot = collect(&mut window, &mut renderer, &overlay, 5).expect("the shot taken before the resize was lost");
    assert_eq!((shot.width, shot.height), (320, 200));
    assert_eq!(shot.rgba.len(), 320 * 200 * 4);
    let top = &shot.rgba[..4];
    assert!(top[2] > top[1] && top[1] > top[0] && top[0] > 100, "top-left pixel {top:?}");

    renderer.request_screenshot();
    let shot = collect(&mut window, &mut renderer, &overlay, 5).expect("the shot after the resize did not arrive");
    assert_eq!((shot.width, shot.height), (400, 240));
    renderer.request_screenshot();
    renderer.resize(360, 220).unwrap();
    let shot = collect(&mut window, &mut renderer, &overlay, 5).expect("a request made before a resize was lost");
    assert_eq!((shot.width, shot.height), (360, 220));
}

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

    let t = std::time::Instant::now();
    for _ in 0..3 {
        frame(&mut renderer);
    }
    assert_eq!(renderer.last_present_id(), presents.map(|p| p + 3));
    assert_eq!(renderer.frames(), shown + 3);
    assert!(t.elapsed().as_secs_f64() < 0.5, "frames after the screenshot stalled: {:?}", t.elapsed());
}
