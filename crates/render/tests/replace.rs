#![cfg(windows)]

use std::sync::{Mutex, MutexGuard};

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::mesh::{cuboid, sphere};
use apex_render::{Camera, Decal, GroundMap, Material, MeshVertex, Overlay, RenderOptions, Renderer, STAGING_BYTES, Scene, Screenshot, StaticMesh, TrackMap};

static ONE_AT_A_TIME: Mutex<()> = Mutex::new(());

fn one_at_a_time() -> MutexGuard<'static, ()> {
    ONE_AT_A_TIME.lock().unwrap_or_else(|e| e.into_inner())
}

fn pixel(shot: &Screenshot, x: u32, y: u32) -> [u8; 3] {
    let i = ((y * shot.width + x) * 4) as usize;
    [shot.rgba[i], shot.rgba[i + 1], shot.rgba[i + 2]]
}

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

fn setup(title: &str) -> Result<(Window, Renderer), String> {
    let mut window = Window::new(title, 320, 200).map_err(|e| format!("no window ({e})"))?;
    let renderer = Renderer::new(window.hwnd(), 320, 200, &RenderOptions { msaa_samples: 1, auto_exposure: false, ..RenderOptions::default() })
        .map_err(|e| format!("no Direct3D 12 device ({e})"))?;
    window.pump();
    Ok((window, renderer))
}

fn frame(renderer: &mut Renderer) -> Screenshot {
    let overlay = Overlay::new();
    let scene = Scene {
        camera: Camera { position: Vec3::new(0.0, 0.0, 1.0), orientation: Quat::IDENTITY, vertical_fov: 1.0 },
        boxes: &[],
        meshes: &[],
        skins: &[],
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
}

fn red(p: [u8; 3]) -> bool {
    p[0] > 240 && p[1] < 40 && p[2] < 40
}

#[test]
fn switching_tracks_leaves_nothing_behind() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let _alone = one_at_a_time();
    let (_window, mut renderer) = match setup("apex-render replace test") {
        Ok(r) => r,
        Err(e) => return eprintln!("skipped: {e}"),
    };
    let empty = renderer.resources();
    assert_eq!((empty.static_meshes, empty.meshes, empty.decals), (0, 0, 0));
    assert!(!red(pixel(&frame(&mut renderer), 160, 100)), "nothing ahead yet");

    let decal = Decal { corners: [Vec3::new(3.0, -0.2, 0.0), Vec3::new(3.0, 0.2, 0.0), Vec3::new(4.0, 0.2, 0.0), Vec3::new(4.0, -0.2, 0.0)], opacity: [1.0; 2], distance: [0.0, 1.0] };
    let rubber = TrackMap { length: 1000.0, half_width: 8.0, columns: 512, rows: 16, rubber: vec![80; 512 * 16] };
    let ground = GroundMap { origin: [-500.0, -500.0], cell: 2.0, columns: 500, rows: 500, texels: vec![[128, 128, 128, 255]; 500 * 500], cover: Vec::new(), cover_tones: apex_render::DEFAULT_COVER_TONES };
    let car = sphere(0.3, 16);
    let mut car_ids = Vec::new();
    let mut held = Vec::new();
    let mut memory = Vec::new();
    for lap in 0..12 {
        renderer.clear_track().unwrap();
        let cleared = renderer.resources();
        assert_eq!((cleared.static_meshes, cleared.static_buffers, cleared.static_bytes, cleared.decals), (0, 0, 0, 0), "lap {lap}");
        assert_eq!(cleared.map_texels, 3, "the 1-texel stand-ins (the ground map's two halves: its shape and its cover, APE-359)");
        if lap % 2 == 1 {
            let packer = renderer.packer();
            let packed = std::thread::spawn(move || packer.pack_statics(&track(300))).join().unwrap().unwrap();
            assert_eq!(packed.len(), 301);
            renderer.add_packed_statics(packed);
        } else {
            renderer.add_static_meshes(&track(300)).unwrap();
        }
        renderer.set_track_map(&rubber).unwrap();
        renderer.set_ground_map(&ground).unwrap();
        renderer.add_decals(&[decal]);
        if lap % 2 == 0 {
            renderer.remove_meshes(&car_ids).unwrap();
            car_ids = if lap % 4 == 0 { renderer.add_meshes(&[&car; 20]).unwrap() } else { (0..20).map(|_| renderer.add_mesh(&car).unwrap()).collect() };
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
    assert_eq!(r.map_texels, 512 * 16 + 2 * 500 * 500);
    for h in &held[1..] {
        assert_eq!(*h, r, "the same held after every switch");
    }
    if let (Some(first), Some(last)) = (memory.get(2), memory.last()) {
        assert!(*last <= first + (16 << 20), "video memory grew from {} to {} MB", first >> 20, last >> 20);
    }

    renderer.clear_track().unwrap();
    let ahead = pixel(&frame(&mut renderer), 160, 100);
    assert!(!red(ahead), "the block is still drawn: {ahead:?}");
}

#[test]
fn a_batch_larger_than_the_staging_buffer_arrives_whole() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let _alone = one_at_a_time();
    let (_window, mut renderer) = match setup("apex-render staging test") {
        Ok(r) => r,
        Err(e) => return eprintln!("skipped: {e}"),
    };
    let indices = (STAGING_BYTES as usize - 512) / 4;
    assert_eq!(indices % 3, 0);
    let vertex = MeshVertex { position: [0.0; 3], normal: [0.0, 0.0, 1.0], color: [1.0; 3], uv: [0.0; 2] };
    let filler = StaticMesh { vertices: vec![vertex], indices: vec![0; indices], draw_range: [0.0, 0.0], ..StaticMesh::default() };
    let mut batch = vec![filler];
    batch.extend(track(0));
    batch.push(batch[0].clone());
    let packed = renderer.packer().pack_statics(&batch).unwrap();
    assert!(packed.bytes() > 2 * STAGING_BYTES, "{} bytes", packed.bytes());
    renderer.add_packed_statics(packed);
    let shot = frame(&mut renderer);
    for (x, y) in [(160, 100), (135, 80), (185, 80), (135, 120), (185, 120)] {
        let p = pixel(&shot, x, y);
        assert!(red(p), "({x}, {y}): {p:?}");
    }
}
