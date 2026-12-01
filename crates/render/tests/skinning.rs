#![cfg(windows)]

use apex_core::math::{Quat, Transform, Vec3};
use apex_platform::window::Window;
use apex_render::skin::{Influence, SkinBlend, SkinPose, SkinnedMesh, skin_vertices};
use apex_render::{Camera, Material, Mesh, MeshInstance, MeshVertex, Overlay, RenderOptions, Renderer, Scene, Screenshot};

const W: u32 = 320;
const H: u32 = 200;

fn bar(blend: SkinBlend) -> SkinnedMesh {
    let mut mesh = Mesh::new();
    let rings = 40;
    for k in 0..=rings {
        let x = 2.0 * f64::from(k) / f64::from(rings);
        for a in 0..12 {
            let t = f64::from(a) * std::f64::consts::TAU / 12.0;
            let (s, c) = t.sin_cos();
            mesh.vertices.push(MeshVertex {
                position: [x as f32, (0.15 * c) as f32, (0.15 * s) as f32],
                normal: [0.0, c as f32, s as f32],
                color: [1.0; 3],
                uv: [x as f32, a as f32],
            });
        }
    }
    for k in 0..rings as u32 {
        for a in 0..12u32 {
            let (i0, i1) = (k * 12 + a, k * 12 + (a + 1) % 12);
            mesh.indices.extend([i0, i1 + 12, i1, i0, i0 + 12, i1 + 12]);
        }
    }
    let influences = mesh
        .vertices
        .iter()
        .map(|v| {
            let t = ((v.position[0] - 0.8) / 0.4).clamp(0.0, 1.0);
            Influence { joints: [0, 1, 0, 0], weights: [1.0 - t, t, 0.0, 0.0] }
        })
        .collect();
    SkinnedMesh { mesh, influences, joint_count: 2, blend, bounds: (Vec3::new(1.0, 0.0, 0.0), 2.2) }
}

fn bent_and_twisted() -> [Transform; 2] {
    let pivot = Vec3::new(1.0, 0.0, 0.0);
    let rotation = Quat::from_axis_angle(Vec3::Z, 1.1) * Quat::from_axis_angle(Vec3::X, 2.5);
    [Transform::IDENTITY, Transform { translation: pivot - rotation.rotate(pivot), rotation }]
}

fn renderer(window: &Window) -> Option<Renderer> {
    match Renderer::new(window.hwnd(), W, H, &RenderOptions { msaa_samples: 1, auto_exposure: false, ..RenderOptions::default() }) {
        Ok(r) => Some(r),
        Err(e) => {
            eprintln!("skipped: no Direct3D 12 device ({e})");
            None
        }
    }
}

fn scene<'a>(meshes: &'a [MeshInstance], skins: &'a [SkinPose<'a>], overlay: &'a Overlay, camera: Camera) -> Scene<'a> {
    Scene { camera, boxes: &[], meshes, skins, paved_ground: false, screens: &[], overlay, shadow_focus: None, effects: Default::default() }
}

fn close(a: &[MeshVertex], b: &[MeshVertex]) -> f32 {
    a.iter()
        .zip(b)
        .flat_map(|(a, b)| a.position.iter().zip(b.position).chain(a.normal.iter().zip(b.normal)).map(|(x, y)| (x - y).abs()))
        .fold(0.0, f32::max)
}

#[test]
fn the_gpu_skins_as_the_cpu_reference_does_and_holds_its_pose() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let mut window = match Window::new("apex-render skinning test", W, H) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let Some(mut r) = renderer(&window) else { return };
    window.pump();
    let overlay = Overlay::new();
    let camera = Camera { position: Vec3::new(1.0, 0.0, 6.0), orientation: Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2), vertical_fov: 1.0 };
    for blend in [SkinBlend::Linear, SkinBlend::DualQuaternion] {
        let skinned = bar(blend);
        let id = r.add_skinned_mesh(&skinned).unwrap();
        let meshes = [MeshInstance::new(id, Vec3::ZERO, Quat::IDENTITY, Material::emissive([1.0, 0.2, 0.2]))];
        r.render(&scene(&meshes, &[], &overlay, camera)).unwrap();
        let rest = r.read_skinned_vertices(id).unwrap().expect("a skinned mesh");
        assert!(close(&rest, &skinned.mesh.vertices) < 1e-6, "{blend:?}: the first frame skins the rest pose");

        let pose = bent_and_twisted();
        r.render(&scene(&meshes, &[SkinPose { meshes: &[id], joints: &pose }], &overlay, camera)).unwrap();
        let gpu = r.read_skinned_vertices(id).unwrap().unwrap();
        let mut cpu = Vec::new();
        skin_vertices(&skinned, &pose, &mut cpu);
        let err = close(&gpu, &cpu);
        assert!(err < 2e-5, "{blend:?}: the GPU and CPU skins differ by {err}");
        assert!(close(&gpu, &skinned.mesh.vertices) > 0.5, "{blend:?}: the pose moved the bar");

        r.render(&scene(&meshes, &[], &overlay, camera)).unwrap();
        assert!(close(&r.read_skinned_vertices(id).unwrap().unwrap(), &gpu) < 1e-7, "{blend:?}: a frame without a pose keeps the last");
        let short = [Transform::IDENTITY];
        r.render(&scene(&meshes, &[SkinPose { meshes: &[id], joints: &short }], &overlay, camera)).unwrap();
        assert!(close(&r.read_skinned_vertices(id).unwrap().unwrap(), &gpu) < 1e-7, "{blend:?}: too few joints is ignored");
        r.remove_meshes(&[id]).unwrap();
        assert_eq!(r.read_skinned_vertices(id).unwrap(), None);
        r.render(&scene(&[], &[SkinPose { meshes: &[id], joints: &pose }], &overlay, camera)).unwrap();
    }
    assert_eq!(r.skinned_meshes(), 0);
    let mut bad = bar(SkinBlend::Linear);
    bad.influences[5] = Influence::one(9);
    assert!(r.add_skinned_mesh(&bad).is_err());
}

fn pixel(shot: &Screenshot, x: u32, y: u32) -> [u8; 3] {
    let i = ((y * shot.width + x) * 4) as usize;
    [shot.rgba[i], shot.rgba[i + 1], shot.rgba[i + 2]]
}

#[test]
fn every_pass_draws_the_skinned_pose() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let mut window = match Window::new("apex-render skinned picture test", W, H) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let Some(mut r) = renderer(&window) else { return };
    window.pump();
    let id = r.add_skinned_mesh(&bar(SkinBlend::DualQuaternion)).unwrap();
    let overlay = Overlay::new();
    let origin = Vec3::new(3000.0, -2000.0, 20.0);
    let camera = Camera { position: origin + Vec3::new(1.0, 0.0, 5.0), orientation: Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2), vertical_fov: 1.0 };
    let meshes = [MeshInstance::new(id, origin, Quat::IDENTITY, Material::emissive([1.0, 0.1, 0.1]))];
    let up = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
    let pivot = Vec3::new(1.0, 0.0, 0.0);
    let pose = [Transform::IDENTITY, Transform { translation: pivot - up.rotate(pivot), rotation: up }];
    let red = |c: [u8; 3]| c[0] > 200 && c[1] < 140 && c[2] < 140;
    let shots: Vec<Screenshot> = [&[][..], &[SkinPose { meshes: &[id], joints: &pose }][..]]
        .iter()
        .map(|skins| {
            r.request_screenshot();
            r.render(&scene(&meshes, skins, &overlay, camera)).unwrap();
            r.take_screenshot().unwrap().expect("a screenshot")
        })
        .collect();
    let (straight, bent) = (&shots[0], &shots[1]);
    if let Some(dir) = std::env::var_os("APEX_SKIN_SHOTS") {
        for (name, shot) in [("straight", straight), ("bent", bent)] {
            std::fs::write(std::path::Path::new(&dir).join(format!("{name}.png")), apex_render::encode_png(shot.width, shot.height, &shot.rgba)).unwrap();
        }
    }
    let (cx, cy) = (W / 2, H / 2);
    let (lower, tip_straight, tip_bent) = ((cx, cy + 18), (cx, cy - 25), (cx - 30, cy));
    eprintln!("straight tip {:?} bent tip {:?}", pixel(straight, tip_straight.0, tip_straight.1), pixel(bent, tip_bent.0, tip_bent.1));
    assert!(red(pixel(straight, lower.0, lower.1)) && red(pixel(bent, lower.0, lower.1)), "the bar's unmoved half drawn in both");
    assert!(red(pixel(straight, tip_straight.0, tip_straight.1)) && !red(pixel(straight, tip_bent.0, tip_bent.1)), "the straight bar runs one way");
    assert!(red(pixel(bent, tip_bent.0, tip_bent.1)) && !red(pixel(bent, tip_straight.0, tip_straight.1)), "the bent bar's end turned a quarter");
}
