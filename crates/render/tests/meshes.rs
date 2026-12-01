#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::mesh::cuboid;
use apex_render::{BoxInstance, Camera, Material, Mesh, MeshInstance, Overlay, RenderOptions, Renderer, Scene, Screenshot};

fn pixel(shot: &Screenshot, x: u32, y: u32) -> [u8; 3] {
    let i = ((y * shot.width + x) * 4) as usize;
    [shot.rgba[i], shot.rgba[i + 1], shot.rgba[i + 2]]
}

#[test]
fn one_mesh_draws_many_times_with_its_own_pose_and_material() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let mut window = match Window::new("apex-render mesh test", 320, 200) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let mut renderer = match Renderer::new(window.hwnd(), 320, 200, &RenderOptions { msaa_samples: 4, auto_exposure: false, ..RenderOptions::default() }) {
        Ok(r) => r,
        Err(e) => return eprintln!("skipped: no Direct3D 12 device ({e})"),
    };
    window.pump();
    let cube = renderer.add_mesh(&cuboid(Vec3::new(1.0, 1.0, 1.0))).unwrap();
    let empty = renderer.add_mesh(&Mesh::new()).unwrap();
    assert_ne!(cube, empty);
    let mut broken = cuboid(Vec3::new(1.0, 1.0, 1.0));
    broken.indices.push(999);
    assert!(renderer.add_mesh(&broken).is_err());

    let origin = Vec3::new(2500.0, -1800.0, 30.0);
    let red = Material::emissive([1.0, 0.0, 0.0]);
    let green = Material::emissive([0.0, 1.0, 0.0]);
    let spin = Quat::from_axis_angle(Vec3::Z, 0.6);
    let meshes = [
        MeshInstance::new(cube, origin + Vec3::new(5.0, 1.5, 0.0), spin, red),
        MeshInstance::new(cube, origin + Vec3::new(5.0, -1.5, 0.0), Quat::IDENTITY, green),
        MeshInstance::new(empty, origin + Vec3::new(5.0, 0.0, 0.0), Quat::IDENTITY, red),
    ];
    let boxes = [
        BoxInstance {
            center: origin + Vec3::new(5.0, 0.0, 0.0),
            orientation: Quat::IDENTITY,
            size: Vec3::new(0.6, 0.6, 0.6),
            color: [0.0, 0.0, 1.0],
        },
        BoxInstance {
            center: origin + Vec3::new(7.0, 2.2, 1.2),
            orientation: Quat::IDENTITY,
            size: Vec3::new(4.0, 1.0, 1.0),
            color: [0.5, 0.5, 0.5],
        },
    ];
    let overlay = Overlay::new();
    let scene = Scene {
        camera: Camera { position: origin, orientation: Quat::IDENTITY, vertical_fov: 1.0 },
        boxes: &boxes,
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
    let off = (1.5 / (5.0 * 0.5f64.tan() * 1.6) * 160.0) as u32;
    let (left, right, middle) = (pixel(&shot, 160 - off, 100), pixel(&shot, 160 + off, 100), pixel(&shot, 160, 100));
    let (shaded, sky) = (pixel(&shot, 115, 69), pixel(&shot, 160, 5));
    eprintln!("red {left:?}, green {right:?}, box {middle:?}, shaded {shaded:?}, sky {sky:?}");
    assert!(left[0] > 240 && left[1] < 40 && left[2] < 40, "left instance not red: {left:?}");
    assert!(right[1] > 200 && right[0] < 40 && right[2] < 40, "right instance not green: {right:?}");
    assert!(middle[2] > 100 && middle[0] < 40 && middle[1] < 40, "box not blue: {middle:?}");
    assert!(shaded.iter().all(|&c| (40..140).contains(&c)) && shaded[2] > shaded[0], "shaded face {shaded:?}");
    assert!(sky[2] > sky[1] && sky[1] > sky[0] && sky[0] > 100, "sky {sky:?}");
}
