//! GPU test: a steady frame allocates nothing on the heap (APE-326,
//! docs/ARCHITECTURE.md rule 4). A scene with every kind of static mesh
//! (opaque, crowns, hazes, leaf cards, fences, shadow casters only),
//! uploaded meshes (opaque and spoke blur), a box, triple screens, both
//! mirrors, particles, rain on a wet track (the reflections), skid marks
//! and an overlay, drawn with shadows, AO and the auto exposure; after a
//! few frames to settle, the frames after count no allocation on this
//! thread.
//!
//! Needs a Direct3D 12 device and a desktop to open a (small, brief) window
//! on; without either it prints why and passes.
#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::alloc_count::{self, CountingAlloc};
use apex_platform::window::Window;
use apex_render::{
    BoxInstance, Camera, Decal, Detail, Effects, Material, Mesh, MeshInstance, MeshVertex, Mirror, Overlay, Particle, ParticleKind,
    RenderOptions, Renderer, Scene, StaticMesh, TripleScreen, Weather,
};

#[global_allocator]
static ALLOC: CountingAlloc = CountingAlloc;

const W: u32 = 960;
const H: u32 = 180;

/// A square `side` [m] across facing up at `at` (track coordinates in
/// its uv), of `material`.
fn square(at: Vec3, side: f32, material: Material) -> StaticMesh {
    let h = 0.5 * side;
    let c = [(-h, -h), (h, -h), (h, h), (-h, h)];
    StaticMesh {
        origin: at,
        vertices: c.iter().map(|&(x, y)| MeshVertex { position: [x, y, 0.0], normal: [0.0, 0.0, 1.0], color: [0.3; 3], uv: [y, x + 100.0] }).collect(),
        indices: vec![0, 1, 2, 0, 2, 3],
        material,
        draw_range: [0.0, f64::INFINITY],
        cast_shadows: true,
        shadow_only: false,
    }
}

/// A unit cube's faces, for the uploaded meshes.
fn cube() -> Mesh {
    let mut m = Mesh::new();
    for (n, u, v) in [(Vec3::X, Vec3::Y, Vec3::Z), (-Vec3::X, Vec3::Z, Vec3::Y), (Vec3::Y, Vec3::Z, Vec3::X), (-Vec3::Y, Vec3::X, Vec3::Z), (Vec3::Z, Vec3::X, Vec3::Y), (-Vec3::Z, Vec3::Y, Vec3::X)] {
        let base = m.vertices.len() as u32;
        for (a, b) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            let p = (n + u * a + v * b) * 0.5;
            let f = |v: Vec3| [v.x as f32, v.y as f32, v.z as f32];
            m.vertices.push(MeshVertex { position: f(p), normal: f(n), color: [0.5; 3], uv: [a as f32, b as f32] });
        }
        m.indices.extend([0, 1, 2, 0, 2, 3].map(|k| base + k));
    }
    m
}

#[test]
fn a_steady_frame_allocates_nothing() {
    let _gpu = apex_platform::gpu_lock::for_test();
    assert!(alloc_count::installed());
    let mut window = match Window::new("apex-render frame allocations test", W, H) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let options = RenderOptions { msaa_samples: 4, shadows: true, ambient_occlusion: true, reflections: true, auto_exposure: true, ..RenderOptions::default() };
    let mut r = match Renderer::new(window.hwnd(), W, H, &options) {
        Ok(r) => r,
        Err(e) => return eprintln!("skipped: no Direct3D 12 device ({e})"),
    };
    window.pump();
    // Far from the origin, as on a track, looking along +x.
    let eye = Vec3::new(1800.0, -2400.0, 1.2);
    let ahead = |x: f64, y: f64, z: f64| eye + Vec3::new(x, y, z);
    let statics = [
        square(ahead(0.0, 0.0, -1.2), 60.0, Material::glossy([1.0; 3], 0.8).with_detail(Detail::Asphalt)),
        square(ahead(20.0, 0.0, -1.1), 4.0, Material::matte([0.4, 0.3, 0.2])),
        square(ahead(12.0, -3.0, 1.0), 3.0, Material::matte([0.1, 0.3, 0.1]).with_detail(Detail::Foliage)),
        StaticMesh { material: Material { detail_params: [1.0, 0.0, 0.0], ..Material::matte([0.1, 0.3, 0.1]).with_detail(Detail::Foliage) }, ..square(ahead(14.0, 3.0, 1.0), 3.0, Material::default()) },
        StaticMesh { material: Material { detail_params: [2.0, 0.0, 0.0], ..Material::matte([0.1, 0.3, 0.1]).with_detail(Detail::Foliage) }, ..square(ahead(30.0, 4.0, 2.0), 3.0, Material::default()) },
        StaticMesh { material: Material { detail_params: [2.0, 0.0, 0.0], ..Material::matte([0.1, 0.3, 0.1]).with_detail(Detail::Foliage) }, ..square(ahead(25.0, -4.0, 2.0), 3.0, Material::default()) },
        square(ahead(10.0, 2.0, 1.5), 1.0, Material::leaves(1.0, false, 0.2)),
        square(ahead(11.0, -2.0, 1.5), 1.0, Material::leaves(1.0, false, 0.2)),
        square(ahead(8.0, 0.0, 0.5), 2.0, Material::matte([0.5; 3]).with_detail(Detail::Fence)),
        StaticMesh { shadow_only: true, ..square(ahead(15.0, 0.0, 3.0), 5.0, Material::default()) },
    ];
    r.add_static_meshes(&statics).unwrap();
    let cube = r.add_mesh(&cube()).unwrap();
    let meshes = [
        MeshInstance::new(cube, ahead(5.0, 0.0, -0.7), Quat::IDENTITY, Material::glossy([0.8, 0.1, 0.1], 0.3)),
        MeshInstance::new(cube, ahead(5.0, 1.5, -0.7), Quat::IDENTITY, Material::glossy([0.8; 3], 0.5).spokes(0.3, 5, 0.2)),
    ];
    let boxes = [BoxInstance { center: ahead(6.0, -1.5, -0.7), size: Vec3::new(1.0, 1.0, 1.0), orientation: Quat::IDENTITY, color: [0.2, 0.2, 0.8] }];
    let triple = TripleScreen { screen_width: 0.598, bezel: 0.018, distance: 0.65, side_angle: 60f64.to_radians(), eye_height: 0.0 };
    let screens = triple.screens(f64::from(W) / 3.0 / f64::from(H));
    // Both mirrors behind the eye, facing it.
    let mirrors = [-0.4, 0.4].map(|y| Mirror { center: ahead(-0.5, y, 0.0), right: Vec3::Y, up: Vec3::Z, half_width: 0.1, half_height: 0.05 });
    let particles: Vec<Particle> = (0..40)
        .map(|k| Particle {
            position: ahead(4.0 + 0.1 * f64::from(k), 0.05 * f64::from(k) - 1.0, 0.0),
            radius: 0.4,
            opacity: 0.5,
            kind: ParticleKind::Smoke,
            seed: 0.01 * k as f32,
            velocity: Vec3::ZERO,
            glow: [0.0; 3],
        })
        .collect();
    let mut overlay = Overlay::new();
    overlay.rect(10.0, 10.0, 100.0, 20.0, [0.0, 0.0, 0.0, 0.5]);
    overlay.round_rect(10.0, 40.0, 100.0, 20.0, 5.0, [0.1, 0.1, 0.1, 0.5]);
    overlay.text(20.0, 12.0, 14.0, "1:23.456", [1.0; 4]);
    let camera = Camera { position: eye, orientation: Quat::IDENTITY, vertical_fov: 1.0 };
    let frame = |r: &mut Renderer, k: u32| {
        let scene = Scene {
            // The camera creeping forward, the time going on.
            camera: Camera { position: eye + Vec3::new(0.01 * f64::from(k), 0.0, 0.0), ..camera },
            boxes: &boxes,
            meshes: &meshes,
            paved_ground: false,
            screens: &screens,
            overlay: &overlay,
            shadow_focus: Some(ahead(5.0, 0.0, -0.7)),
            effects: Effects {
                weather: Weather { wetness: 0.8, rain: 0.5 },
                time: 0.02 * f64::from(k),
                camera_velocity: Vec3::new(1.0, 0.0, 0.0),
                visor: true,
                particles: &particles,
                mirrors: &mirrors,
            },
        };
        let decal = Decal {
            corners: [ahead(2.0, 0.0, -1.19), ahead(2.0, 0.2, -1.19), ahead(2.5, 0.2, -1.19), ahead(2.5, 0.0, -1.19)].map(|c| c + Vec3::new(0.5 * f64::from(k), 0.0, 0.0)),
            opacity: [0.5, 0.5],
            distance: [0.0, 0.5],
        };
        r.add_decals(&[decal]);
        r.render(&scene).unwrap();
    };
    // Settling: the lists grow to their size, the GPU's timings and the
    // exposure's grid start coming back.
    for k in 0..20 {
        window.pump();
        frame(&mut r, k);
    }
    let before = alloc_count::this_thread();
    for k in 20..40 {
        frame(&mut r, k);
    }
    let made = alloc_count::this_thread() - before;
    assert_eq!(made.count, 0, "{} allocations ({} bytes) in 20 steady frames", made.count, made.bytes);
}
