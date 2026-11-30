#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::mesh::cuboid;
use apex_render::{Camera, Material, MeshInstance, Overlay, RenderOptions, Renderer, Scene, Screenshot};

const W: u32 = 320;
const H: u32 = 200;
const FOV: f64 = 1.0;

fn around(shot: &Screenshot, x: u32, y: u32) -> [u8; 3] {
    let mut sum = [0u32; 3];
    for dy in 0..3 {
        for dx in 0..3 {
            let i = (((y + dy - 1) * shot.width + x + dx - 1) * 4) as usize;
            for (s, &c) in sum.iter_mut().zip(&shot.rgba[i..i + 3]) {
                *s += u32::from(c);
            }
        }
    }
    sum.map(|s| ((s + 4) / 9) as u8)
}

#[test]
fn lamps_keep_their_colour_through_the_tone_curve() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let mut window = match Window::new("apex-render lamp test", W, H) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let options = RenderOptions { msaa_samples: 4, auto_exposure: false, ..RenderOptions::default() };
    let mut renderer = match Renderer::new(window.hwnd(), W, H, &options) {
        Ok(r) => r,
        Err(e) => return eprintln!("skipped: no Direct3D 12 device ({e})"),
    };
    window.pump();
    let cube = renderer.add_mesh(&cuboid(Vec3::new(0.8, 0.8, 0.8))).unwrap();

    let (green, yellow, red) = ([0.06, 1.0, 0.12], [1.0, 0.7, 0.0], [1.0, 0.06, 0.03]);
    let lamps: [(&str, [f32; 3], f64, f64); 5] = [
        ("green", green, 1.5, 0.0),
        ("yellow", yellow, 0.0, 0.0),
        ("red", red, -1.5, 0.0),
        ("pure green", [0.0, 1.0, 0.0], 0.9, 1.2),
        ("4x green", [0.0, 4.0, 0.0], -0.9, 1.2),
    ];
    let origin = Vec3::new(2500.0, -1800.0, 30.0);
    let meshes: Vec<MeshInstance> =
        lamps.iter().map(|&(_, c, y, z)| MeshInstance::new(cube, origin + Vec3::new(5.0, y, z), Quat::IDENTITY, Material::emissive(c))).collect();
    let overlay = Overlay::new();
    let scene = Scene {
        camera: Camera { position: origin, orientation: Quat::IDENTITY, vertical_fov: FOV },
        boxes: &[],
        meshes: &meshes,
        skins: &[],
        paved_ground: true,
        screens: &[],
        overlay: &overlay,
        shadow_focus: None,
        effects: Default::default(),
    };
    renderer.request_screenshot();
    renderer.render(&scene).unwrap();
    let shot = renderer.take_screenshot().unwrap().expect("no screenshot");

    let px = f64::from(H) / 2.0 / (4.6 * (FOV / 2.0).tan());
    let seen: Vec<[u8; 3]> = lamps
        .iter()
        .map(|&(_, _, y, z)| around(&shot, (f64::from(W) / 2.0 - y * px).round() as u32, (f64::from(H) / 2.0 - z * px).round() as u32))
        .collect();
    for (&(name, ..), s) in lamps.iter().zip(&seen) {
        eprintln!("{name}: sRGB {s:?}");
    }
    let [g, y, r, pure, bright] = [seen[0], seen[1], seen[2], seen[3], seen[4]];
    assert!(g[1] > 220 && (50..85).contains(&g[0]) && (75..110).contains(&g[2]), "green lamp: {g:?}");
    assert!(pure[1] > 220 && pure[0] < 25 && pure[2] < 35, "pure green lamp pale: {pure:?}");
    assert!(bright[1] > pure[1] && bright[0] < 25 && bright[2] < 35, "bright green lamp pale: {bright:?}");
    assert!(y[0] > 225 && (185..215).contains(&y[1]) && y[2] < 35, "yellow lamp: {y:?}");
    assert!(r[0] > 240 && r[1] < 85 && r[2] < 65, "red lamp: {r:?}");
}
