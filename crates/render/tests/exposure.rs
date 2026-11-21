//! GPU test: auto exposure. The renderer measures the scene's luminance on
//! the GPU, reads it back and adapts: an evening scene (the sun 6 deg up)
//! settles on more exposure than the same view at midday, by about the
//! share of the difference in light `exposure.rs` makes up; and with auto
//! exposure off the exposure stays the fixed one.
//!
//! Needs a Direct3D 12 device and a desktop to open a (small, brief) window
//! on; without either it prints why and passes.
#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::exposure::{BASE_EXPOSURE, COMPENSATION};
use apex_render::sky::SkySettings;
use apex_render::{Camera, Overlay, RenderOptions, Renderer, Scene};

const W: u32 = 320;
const H: u32 = 200;
/// The time the auto exposure adapts by per frame [s]: a fixed one
/// (`Renderer::set_fixed_frame_time`), so settling takes as many frames
/// as at 30 fps whatever the GPU's pace, not 7.5 s of the clock.
const FRAME: f64 = 1.0 / 30.0;

/// Render the view over the grass towards the horizon for `seconds` of
/// frames and return the exposure and the scene key reached.
fn settle(renderer: &mut Renderer, window: &mut Window, seconds: f64) -> (f64, f64) {
    let overlay = Overlay::new();
    let camera = Camera {
        position: Vec3::new(300.0, 200.0, 1.5),
        orientation: Quat::from_axis_angle(Vec3::Y, 0.15),
        vertical_fov: 0.9,
    };
    let scene = Scene { camera, boxes: &[], meshes: &[], paved_ground: false, screens: &[], overlay: &overlay, shadow_focus: None, effects: Default::default() };
    for _ in 0..(seconds / FRAME).round() as usize {
        window.pump();
        renderer.render(&scene).unwrap();
    }
    let a = renderer.auto_exposure().expect("auto exposure on");
    (a.exposure(), a.key().expect("measured"))
}

#[test]
fn an_evening_scene_settles_on_more_exposure_than_midday() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let mut window = match Window::new("apex-render exposure test", W, H) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let options = RenderOptions { msaa_samples: 4, shadows: false, ambient_occlusion: false, auto_exposure: true, ..RenderOptions::default() };
    let mut renderer = match Renderer::new(window.hwnd(), W, H, &options) {
        Ok(r) => r,
        Err(e) => return eprintln!("skipped: no Direct3D 12 device ({e})"),
    };
    renderer.set_fixed_frame_time(Some(FRAME));
    renderer.set_sky(&SkySettings { cloud_cover: 0.0, ..SkySettings::default() }).unwrap();
    let (midday, midday_key) = settle(&mut renderer, &mut window, 1.5);
    renderer.set_sky(&SkySettings { cloud_cover: 0.0, sun_elevation: 6f64.to_radians(), ..SkySettings::default() }).unwrap();
    let (evening, evening_key) = settle(&mut renderer, &mut window, 6.0);
    eprintln!("midday: exposure {midday:.2}, key {midday_key:.2}; evening: exposure {evening:.2}, key {evening_key:.2}");
    let darker = midday_key - evening_key;
    let opened = (evening / midday).log2();
    assert!(darker > 1.5, "the evening is darker: {darker} stops");
    // Settled (6 s is four of the time constants opening up): the share
    // of the difference made up, within a tenth of a stop.
    assert!((opened - COMPENSATION * darker).abs() < 0.1, "opened {opened} stops for {darker} stops darker");

    // Off: the fixed exposure, whatever the scene.
    drop(renderer);
    let options = RenderOptions { auto_exposure: false, ..options };
    let mut renderer = Renderer::new(window.hwnd(), W, H, &options).unwrap();
    assert!(renderer.auto_exposure().is_none());
    renderer.set_sky(&SkySettings { sun_elevation: 6f64.to_radians(), ..SkySettings::default() }).unwrap();
    let overlay = Overlay::new();
    let scene = Scene {
        camera: Camera { position: Vec3::new(0.0, 0.0, 1.5), orientation: Quat::IDENTITY, vertical_fov: 0.9 },
        boxes: &[],
        meshes: &[],
        paved_ground: false,
        screens: &[],
        overlay: &overlay,
        shadow_focus: None,
        effects: Default::default(),
    };
    for _ in 0..10 {
        renderer.render(&scene).unwrap();
    }
    assert_eq!(renderer.exposure(), BASE_EXPOSURE);
}
