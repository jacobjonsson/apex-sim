//! GPU test: one renderer showing one track after another (the front end
//! scrolling its track list): `clear_track` drops the last track's static
//! meshes, maps and decals, `remove_meshes` a car's meshes, and switching
//! many times holds no more than switching once.
//!
//! Needs a Direct3D 12 device and a desktop to open a (small, brief) window
//! on; without either it prints why and passes.
#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::mesh::{cuboid, sphere};
use apex_render::{Camera, Decal, GroundMap, Material, Overlay, RenderOptions, Renderer, Scene, Screenshot, StaticMesh, TrackMap};

fn pixel(shot: &Screenshot, x: u32, y: u32) -> [u8; 3] {
    let i = ((y * shot.width + x) * 4) as usize;
    [shot.rgba[i], shot.rgba[i + 1], shot.rgba[i + 2]]
}

/// A "track": a red block straight ahead, and `n` scenery spheres
/// behind it, all in one batch.
fn track(n: usize) -> Vec<StaticMesh> {
    let block = cuboid(Vec3::new(1.0, 2.0, 2.0));
    let mut out = vec![StaticMesh {
        origin: Vec3::new(6.0, 0.0, 1.0),
        vertices: block.vertices,
        indices: block.indices,
        material: Material::emissive([1.0, 0.0, 0.0]),
        ..StaticMesh::default()
    }];
    for i in 0..n {
        let ball = sphere(0.5, 24);
        out.push(StaticMesh { origin: Vec3::new(40.0, i as f64 - 0.5 * n as f64, 3.0), vertices: ball.vertices, indices: ball.indices, ..StaticMesh::default() });
    }
    out
}

#[test]
fn switching_tracks_leaves_nothing_behind() {
    let mut window = match Window::new("apex-render replace test", 320, 200) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let mut renderer = match Renderer::new(window.hwnd(), 320, 200, &RenderOptions { msaa_samples: 1, auto_exposure: false, ..RenderOptions::default() }) {
        Ok(r) => r,
        Err(e) => return eprintln!("skipped: no Direct3D 12 device ({e})"),
    };
    window.pump();
    let overlay = Overlay::new();
    let frame = |renderer: &mut Renderer| -> Screenshot {
        let scene = Scene {
            camera: Camera { position: Vec3::new(0.0, 0.0, 1.0), orientation: Quat::IDENTITY, vertical_fov: 1.0 },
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
        loop {
            if let Some(shot) = renderer.take_screenshot().unwrap() {
                return shot;
            }
            renderer.render(&scene).unwrap();
        }
    };
    let empty = renderer.resources();
    assert_eq!((empty.static_meshes, empty.meshes, empty.decals), (0, 0, 0));
    let red = |p: [u8; 3]| p[0] > 240 && p[1] < 40 && p[2] < 40;
    assert!(!red(pixel(&frame(&mut renderer), 160, 100)), "nothing ahead yet");

    let decal = Decal { corners: [Vec3::new(3.0, -0.2, 0.0), Vec3::new(3.0, 0.2, 0.0), Vec3::new(4.0, 0.2, 0.0), Vec3::new(4.0, -0.2, 0.0)], opacity: [1.0; 2], distance: [0.0, 1.0] };
    let rubber = TrackMap { length: 1000.0, half_width: 8.0, columns: 512, rows: 16, rubber: vec![80; 512 * 16] };
    let ground = GroundMap { origin: [-500.0, -500.0], cell: 2.0, columns: 500, rows: 500, texels: vec![[128, 128, 128, 255]; 500 * 500] };
    let car = sphere(0.3, 16);
    let mut car_ids = Vec::new();
    let mut held = Vec::new();
    let mut memory = Vec::new();
    for lap in 0..12 {
        renderer.clear_track().unwrap();
        let cleared = renderer.resources();
        assert_eq!((cleared.static_meshes, cleared.static_buffers, cleared.static_bytes, cleared.decals), (0, 0, 0, 0), "lap {lap}");
        assert_eq!(cleared.map_texels, 2, "the 1-texel stand-ins");
        renderer.add_static_meshes(&track(300)).unwrap();
        renderer.set_track_map(&rubber).unwrap();
        renderer.set_ground_map(&ground).unwrap();
        renderer.add_decals(&[decal]);
        // A new car (20 meshes) every other track, in the old one's place.
        if lap % 2 == 0 {
            renderer.remove_meshes(&car_ids).unwrap();
            car_ids = (0..20).map(|_| renderer.add_mesh(&car).unwrap()).collect();
        }
        let shot = frame(&mut renderer);
        let ahead = pixel(&shot, 160, 100);
        assert!(red(ahead), "lap {lap}: the block ahead {ahead:?}");
        held.push(renderer.resources());
        memory.extend(renderer.video_memory());
    }
    let r = held[0];
    eprintln!("held per track: {r:?}; video memory {:?} MB", memory.iter().map(|m| m / (1 << 20)).collect::<Vec<_>>());
    assert_eq!((r.static_meshes, r.static_buffers, r.decals, r.meshes), (301, 1, 1, 20));
    assert_eq!(r.map_texels, 512 * 16 + 500 * 500);
    for h in &held[1..] {
        assert_eq!(*h, r, "the same held after every switch");
    }
    // The driver's count of the process's video memory: flat after the
    // first switches (allowing for its allocator's slack).
    if let (Some(first), Some(last)) = (memory.get(2), memory.last()) {
        assert!(*last <= first + (16 << 20), "video memory grew from {} to {} MB", first >> 20, last >> 20);
    }

    // Cleared: the block ahead is gone.
    renderer.clear_track().unwrap();
    let ahead = pixel(&frame(&mut renderer), 160, 100);
    assert!(!red(ahead), "the block is still drawn: {ahead:?}");
}
