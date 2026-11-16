//! GPU smoke test: screen-space reflections on wet ground (APE-110). A red
//! lamp stands on an asphalt square far from the origin; seen low along the
//! square, its reflection shows in the wet surface below it, and not in the
//! dry one, nor with the reflections off (the prefiltered sky alone cannot
//! show it).
//!
//! Needs a Direct3D 12 device and a desktop to open a (small, brief) window
//! on; without either it prints why and passes.
#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::mesh::cuboid;
use apex_render::{
    Camera, Detail, Effects, Material, MeshInstance, MeshVertex, Overlay, RenderOptions, Renderer, Scene, Screenshot, StaticMesh, Weather,
};

const W: u32 = 320;
const H: u32 = 200;
const FOV: f64 = 1.0;
/// The camera's height over the square and how far it looks down [rad].
const EYE: f64 = 1.2;
const PITCH: f64 = 0.1;

fn origin() -> Vec3 {
    Vec3::new(2500.0, -1800.0, 30.0)
}

/// An 80 m asphalt square at z = 0 round the origin, with track coordinates.
fn square() -> StaticMesh {
    let c = [(-40.0f32, -40.0f32), (40.0, -40.0), (40.0, 40.0), (-40.0, 40.0)];
    StaticMesh {
        origin: origin(),
        vertices: c
            .iter()
            .map(|&(x, y)| MeshVertex { position: [x, y, 0.0], normal: [0.0, 0.0, 1.0], color: [0.045, 0.045, 0.05], uv: [y, x + 100.0] })
            .collect(),
        indices: vec![0, 1, 2, 0, 2, 3],
        material: Material::glossy([1.0; 3], 0.8).with_detail(Detail::Asphalt),
        ..StaticMesh::default()
    }
}

fn camera() -> Camera {
    Camera { position: origin() + Vec3::new(-20.0, 0.0, EYE), orientation: Quat::from_axis_angle(Vec3::Y, PITCH), vertical_fov: FOV }
}

/// The pixel a point (relative to the origin) shows at from `camera()`.
fn pixel(p: Vec3) -> (f64, f64) {
    let rel = p - Vec3::new(-20.0, 0.0, EYE);
    let (s, c) = PITCH.sin_cos();
    let depth = rel.x * c - rel.z * s;
    let up = rel.x * s + rel.z * c;
    let f = 1.0 / (0.5 * FOV).tan();
    let aspect = f64::from(W) / f64::from(H);
    (0.5 * f64::from(W) * (1.0 - f * rel.y / (depth * aspect)), 0.5 * f64::from(H) * (1.0 - f * up / depth))
}

/// Mean red over green and blue of the pixels `(x0..x1, y0..y1)`.
fn redness(shot: &Screenshot, x0: u32, x1: u32, y0: u32, y1: u32) -> f64 {
    let mut sum = 0.0;
    for y in y0..y1 {
        for x in x0..x1 {
            let i = ((y * shot.width + x) * 4) as usize;
            let [r, g, b] = [0, 1, 2].map(|k| f64::from(shot.rgba[i + k]));
            sum += r - 0.5 * (g + b);
        }
    }
    sum / f64::from((x1 - x0) * (y1 - y0))
}

fn renderer(window: &mut Window, reflections: bool) -> Option<Renderer> {
    let options =
        RenderOptions { msaa_samples: 4, shadows: false, ambient_occlusion: false, auto_exposure: false, reflections, ..RenderOptions::default() };
    match Renderer::new(window.hwnd(), W, H, &options) {
        Ok(r) => {
            window.pump();
            Some(r)
        }
        Err(e) => {
            eprintln!("skipped: no Direct3D 12 device ({e})");
            None
        }
    }
}

fn shoot(r: &mut Renderer, wetness: f32) -> Screenshot {
    shoot_after(r, wetness, 0, 0.0)
}

/// The shot after `frames` frames, the camera coming towards `camera()`
/// by `step` [m] a frame: the reflections blend each frame with the last
/// (APE-140).
fn shoot_after(r: &mut Renderer, wetness: f32, frames: usize, step: f64) -> Screenshot {
    // A 1.5 m red lamp standing on the square 12 m ahead of the camera.
    let lamp = r.add_mesh(&cuboid(Vec3::new(1.5, 1.5, 1.5))).unwrap();
    let meshes = [MeshInstance::new(lamp, origin() + Vec3::new(-8.0, 0.0, 0.75), Quat::IDENTITY, Material::emissive([3.0, 0.05, 0.05]))];
    let overlay = Overlay::new();
    let effects = Effects { weather: Weather { wetness, rain: 0.0 }, time: 12.3, ..Effects::default() };
    let scene = Scene { camera: camera(), boxes: &[], meshes: &meshes, paved_ground: true, screens: &[], overlay: &overlay, shadow_focus: None, effects };
    for k in 0..frames {
        let back = Vec3::new(step * (frames - k) as f64, 0.0, 0.0);
        r.render(&Scene { camera: Camera { position: camera().position - back, ..camera() }, ..scene }).unwrap();
    }
    r.request_screenshot();
    r.render(&scene).unwrap();
    r.take_screenshot().unwrap().expect("no screenshot")
}

#[test]
fn a_lamp_stands_reflected_in_wet_ground_and_not_in_dry() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let mut window = match Window::new("apex-render reflections test", W, H) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let Some(mut r) = renderer(&mut window, true) else { return };
    r.add_static_mesh(&square()).unwrap();
    // Where the lamp and its mirror image (as deep below the surface as the
    // lamp stands above it) show: the image's rows, inside its width.
    let (cx, top) = pixel(Vec3::new(-8.0, 0.0, 1.5));
    let (_, base) = pixel(Vec3::new(-8.0, 0.0, 0.0));
    let (_, below) = pixel(Vec3::new(-8.0, 0.0, -1.5));
    let (right, _) = pixel(Vec3::new(-8.0, -0.5, 0.0));
    let half = (right - cx).round() as u32;
    let (cx, top, base, below) = (cx.round() as u32, top.round() as u32, base.round() as u32, below.round() as u32);
    println!("lamp rows {top}..{base}, its image {base}..{below}, columns {}..{}", cx - half, cx + half);
    let image = |shot: &Screenshot| redness(shot, cx - half, cx + half, base + 3, below - 2);
    let beside = |shot: &Screenshot| redness(shot, cx + 3 * half, cx + 5 * half, base + 3, below - 2);

    let wet = shoot(&mut r, 1.0);
    let dry = shoot(&mut r, 0.0);
    assert!(redness(&wet, cx - half, cx + half, top + 2, base - 2) > 100.0, "the lamp itself is red");
    let (w, d) = (image(&wet), image(&dry));
    println!("redness below the lamp: wet {w:.1} (beside it {:.1}), dry {d:.1}", beside(&wet));
    assert!(d < 5.0, "dry: no image of the lamp, {d:.1}");
    assert!(w > d + 15.0, "wet: the lamp's image, {w:.1} vs dry {d:.1}");
    assert!(beside(&wet) < 0.5 * w, "the image is under the lamp, not beside it");
    // Blended over frames, it stays (the last frames' reflections are of
    // the same surface, and kept to this frame's range).
    let settled = shoot_after(&mut r, 1.0, 6, 0.0);
    let s = image(&settled);
    println!("redness below the lamp after 6 frames: {s:.1}");
    assert!((s - w).abs() < 0.25 * w, "settled {s:.1} vs first frame {w:.1}");
    // And driving towards it, the surface found where it was each frame.
    let driven = image(&shoot_after(&mut r, 1.0, 12, 0.15));
    println!("redness below the lamp, driving up to it: {driven:.1}");
    assert!((driven - w).abs() < 0.25 * w, "driven {driven:.1} vs first frame {w:.1}");

    // Without the reflections the wet surface shows the sky alone.
    drop(r);
    let mut window = Window::new("apex-render reflections test", W, H).unwrap();
    let Some(mut r) = renderer(&mut window, false) else { return };
    r.add_static_mesh(&square()).unwrap();
    let sky_only = image(&shoot(&mut r, 1.0));
    println!("redness below the lamp, reflections off: {sky_only:.1}");
    assert!(sky_only < d + 5.0 && w > sky_only + 15.0, "off {sky_only:.1} vs on {w:.1}");
}
