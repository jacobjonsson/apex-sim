#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::{
    BoxInstance, Camera, Detail, Effects, Material, Mesh, MeshInstance, MeshVertex, Mirror, Overlay, Particle, ParticleKind, RenderOptions,
    Renderer, Scene, Screenshot, StaticMesh, Weather,
};
use std::f64::consts::{FRAC_PI_2, TAU};

const W: u32 = 320;
const H: u32 = 200;
const FOV: f64 = 1.0;

fn origin() -> Vec3 {
    Vec3::new(2500.0, -1800.0, 30.0)
}

fn down(height: f64) -> Camera {
    Camera { position: origin() + Vec3::new(0.0, 0.0, height), orientation: Quat::from_axis_angle(Vec3::Y, FRAC_PI_2), vertical_fov: FOV }
}

fn pixel(x: f64, y: f64, depth: f64) -> (u32, u32) {
    let f = 1.0 / (0.5 * FOV).tan();
    let aspect = f64::from(W) / f64::from(H);
    let px = 0.5 * f64::from(W) * (1.0 - f * y / (depth * aspect));
    let py = 0.5 * f64::from(H) * (1.0 - f * x / depth);
    (px.round() as u32, py.round() as u32)
}

fn luma(shot: &Screenshot, x: u32, y: u32) -> f64 {
    let i = ((y * shot.width + x) * 4) as usize;
    (0..3).map(|k| f64::from(shot.rgba[i + k])).sum::<f64>() / 3.0
}

fn rgb(shot: &Screenshot, x: u32, y: u32) -> [u8; 3] {
    let i = ((y * shot.width + x) * 4) as usize;
    [shot.rgba[i], shot.rgba[i + 1], shot.rgba[i + 2]]
}

fn mean(shot: &Screenshot, x0: u32, x1: u32, y0: u32, y1: u32) -> f64 {
    let mut sum = 0.0;
    for y in y0..y1 {
        for x in x0..x1 {
            sum += luma(shot, x, y);
        }
    }
    sum / f64::from((x1 - x0) * (y1 - y0))
}

fn differing(a: &Screenshot, b: &Screenshot, by: u8) -> usize {
    a.rgba.as_chunks::<4>().0.iter().zip(b.rgba.as_chunks::<4>().0).filter(|(p, q)| (0..3).any(|k| p[k].abs_diff(q[k]) > by)).count()
}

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

fn shoot(renderer: &mut Renderer, camera: Camera, boxes: &[BoxInstance], meshes: &[MeshInstance], effects: Effects) -> Screenshot {
    let overlay = Overlay::new();
    let scene = Scene { camera, boxes, meshes, skins: &[], paved_ground: true, screens: &[], overlay: &overlay, shadow_focus: None, effects };
    renderer.request_screenshot();
    renderer.render(&scene).unwrap();
    renderer.take_screenshot().unwrap().expect("no screenshot")
}

fn renderer(window: &mut Window) -> Option<Renderer> {
    let options = RenderOptions { msaa_samples: 4, shadows: false, ambient_occlusion: false, auto_exposure: false, ..RenderOptions::default() };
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

fn ring(r0: f64, r1: f64) -> Mesh {
    let mut m = Mesh::new();
    let n = 96u32;
    for k in 0..n {
        let a = TAU * f64::from(k) / f64::from(n);
        for r in [r0, r1] {
            let (x, y) = (r * a.sin(), r * a.cos());
            m.vertices.push(MeshVertex { position: [x as f32, y as f32, 0.0], normal: [0.0, 0.0, 1.0], color: [1.0; 3], uv: [x as f32, y as f32] });
        }
        let (i, j) = (2 * k, 2 * ((k + 1) % n));
        m.indices.extend([i, j + 1, i + 1, i, j, j + 1]);
    }
    m
}

#[test]
fn wet_track_particles_mirrors_spokes_rain_and_visor() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let mut window = match Window::new("apex-render effects test", W, H) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let Some(mut r) = renderer(&mut window) else { return };
    r.add_static_mesh(&square()).unwrap();
    let wet = |w: f32, rain: f32| Effects { weather: Weather { wetness: w, rain }, time: 12.3, ..Effects::default() };

    let (dry, soaked) = (shoot(&mut r, down(5.0), &[], &[], wet(0.0, 0.0)), shoot(&mut r, down(5.0), &[], &[], wet(1.0, 0.0)));
    let (d, w) = (mean(&dry, 100, 220, 40, 160), mean(&soaked, 100, 220, 40, 160));
    println!("from above: dry {d:.1}, wet {w:.1}");
    assert!(w < 0.9 * d, "wet {w:.1} vs dry {d:.1}");
    let low = Camera {
        position: origin() + Vec3::new(-20.0, 0.0, 1.0),
        orientation: Quat::from_axis_angle(Vec3::Y, 0.06),
        vertical_fov: FOV,
    };
    let (dry_low, wet_low) = (shoot(&mut r, low, &[], &[], wet(0.0, 0.0)), shoot(&mut r, low, &[], &[], wet(1.0, 0.0)));
    let (d, w) = (mean(&dry_low, 40, 280, 110, 150), mean(&wet_low, 40, 280, 110, 150));
    println!("grazing: dry {d:.1}, wet {w:.1}");
    assert!(w > d + 5.0, "wet {w:.1} vs dry {d:.1}");

    let smoke = [Particle { position: origin() + Vec3::new(0.0, 0.0, 2.0), radius: 1.2, opacity: 1.0, kind: ParticleKind::Smoke, seed: 0.3, velocity: Vec3::ZERO, glow: [0.0; 3] }];
    let puffed = shoot(&mut r, down(5.0), &[], &[], Effects { particles: &smoke, ..wet(0.0, 0.0) });
    let (cx, cy) = pixel(0.0, 0.0, 3.0);
    let (before, after) = (mean(&dry, cx - 6, cx + 6, cy - 6, cy + 6), mean(&puffed, cx - 6, cx + 6, cy - 6, cy + 6));
    println!("smoke: {before:.1} -> {after:.1}");
    assert!(after > before + 30.0, "smoke {before:.1} -> {after:.1}");
    let (fx, fy) = pixel(0.0, 3.5, 5.0);
    assert!((luma(&dry, fx, fy) - luma(&puffed, fx, fy)).abs() <= 2.0, "away from the puff");

    let eye = origin() + Vec3::new(0.0, 0.0, 1.5);
    let forward = Camera { position: eye, orientation: Quat::IDENTITY, vertical_fov: FOV };
    let mirror = Mirror { center: eye + Vec3::new(2.0, 0.0, 0.0), right: -Vec3::Y, up: Vec3::Z, half_width: 0.5, half_height: 0.3 };
    let mut glass = Mesh::new();
    for (u, v) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)] {
        let p = mirror.right * ((2.0 * u - 1.0) * mirror.half_width) + mirror.up * ((2.0 * v - 1.0) * mirror.half_height);
        glass.vertices.push(MeshVertex { position: [p.x as f32, p.y as f32, p.z as f32], normal: [-1.0, 0.0, 0.0], color: [1.0; 3], uv: [u as f32, v as f32] });
    }
    glass.indices.extend([0, 1, 2, 0, 2, 3]);
    let glass = r.add_mesh(&glass).unwrap();
    let glass = [MeshInstance::new(glass, mirror.center, Quat::IDENTITY, Material::mirror(0))];
    let behind = |y: f64, color: [f32; 3]| BoxInstance { center: eye + Vec3::new(-3.0, y, 0.0), orientation: Quat::IDENTITY, size: Vec3::new(1.0, 1.0, 1.0), color };
    let boxes = [behind(0.8, [0.8, 0.02, 0.02]), behind(-0.8, [0.02, 0.8, 0.02])];
    let mirrors = [mirror];
    let shot = shoot(&mut r, forward, &boxes, &glass, Effects { mirrors: &mirrors, ..Effects::default() });
    let (left, right) = (rgb(&shot, 160 - 25, 100), rgb(&shot, 160 + 25, 100));
    println!("mirror: left {left:?}, right {right:?}");
    assert!(left[0] > left[1] + 40 && left[0] > left[2] + 40, "red on the left: {left:?}");
    assert!(right[1] > right[0] + 40 && right[1] > right[2] + 40, "green on the right: {right:?}");
    let unlit = shoot(&mut r, forward, &boxes, &glass, Effects::default());
    assert!(luma(&unlit, 160 - 25, 100) < 10.0);

    let disc = r.add_mesh(&ring(1.0, 2.5)).unwrap();
    let spokes = |swept: f32| [MeshInstance::new(disc, origin() + Vec3::new(0.0, 0.0, 0.5), Quat::IDENTITY, Material::glossy([0.8; 3], 0.5).spokes(swept, 5, 0.2))];
    let at = |shot: &Screenshot, k: f64| {
        let a = TAU * k / 5.0;
        let (x, y) = pixel(1.8 * a.cos(), 1.8 * a.sin(), 4.5);
        luma(shot, x, y)
    };
    let still = shoot(&mut r, down(5.0), &[], &spokes(0.0), Effects::default());
    let on: Vec<f64> = (0..5).map(|k| at(&still, f64::from(k) + 1.25)).collect();
    let off: Vec<f64> = (0..5).map(|k| at(&still, f64::from(k) + 1.75)).collect();
    println!("spokes still: on {on:.0?}, off {off:.0?}");
    assert!(on.iter().zip(&off).all(|(a, b)| a > &(b + 40.0)));
    let blurred = shoot(&mut r, down(5.0), &[], &spokes((TAU / 5.0) as f32), Effects::default());
    let avg = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
    let on_b: Vec<f64> = (0..5).map(|k| at(&blurred, f64::from(k) + 1.25)).collect();
    let off_b: Vec<f64> = (0..5).map(|k| at(&blurred, f64::from(k) + 1.75)).collect();
    println!("spokes blurred: on {on_b:.0?}, off {off_b:.0?}");
    assert!((avg(&on_b) - avg(&off_b)).abs() < 6.0, "spokes still show: {:.0} vs {:.0}", avg(&on_b), avg(&off_b));
    assert!(avg(&off_b) > avg(&off) + 10.0 && avg(&on_b) < avg(&on) - 40.0);

    let looking = Camera { position: origin() + Vec3::new(-10.0, 0.0, 1.2), orientation: Quat::from_axis_angle(Vec3::Y, 0.15), vertical_fov: FOV };
    let still_air = shoot(&mut r, looking, &[], &[], wet(1.0, 0.0));
    let raining = shoot(&mut r, looking, &[], &[], wet(1.0, 1.0));
    let streaks = differing(&still_air, &raining, 2);
    println!("rain: {streaks} pixels differ");
    assert!(streaks > 150, "{streaks}");
    let visor = shoot(&mut r, looking, &[], &[], Effects { visor: true, ..wet(1.0, 1.0) });
    let drops = differing(&raining, &visor, 4);
    println!("visor: {drops} pixels differ");
    assert!(drops > 200, "{drops}");
    let dry_visor = shoot(&mut r, looking, &[], &[], Effects { visor: true, ..wet(1.0, 0.0) });
    assert_eq!(differing(&still_air, &dry_visor, 0), 0);
}
