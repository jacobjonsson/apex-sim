#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::mesh_textures::encode_normal;
use apex_render::{Alpha, Camera, Material, Mesh, MeshInstance, MeshTextures, MeshVertex, Overlay, RenderOptions, Renderer, Scene, Screenshot, TextureLayers};

const W: u32 = 320;
const H: u32 = 200;

fn pixel(shot: &Screenshot, x: u32, y: u32) -> [u8; 3] {
    let i = ((y * shot.width + x) * 4) as usize;
    [shot.rgba[i], shot.rgba[i + 1], shot.rgba[i + 2]]
}

fn quad() -> Mesh {
    let mut m = Mesh::new();
    for (y, z, u, v) in [(0.5, 0.5, 0.0, 0.0), (-0.5, 0.5, 1.0, 0.0), (-0.5, -0.5, 1.0, 1.0), (0.5, -0.5, 0.0, 1.0)] {
        m.vertices.push(MeshVertex { position: [0.0, y, z], normal: [-1.0, 0.0, 0.0], color: [1.0; 3], uv: [u, v] });
    }
    m.indices.extend([0, 3, 2, 0, 2, 1]);
    m
}

fn renderer(name: &str) -> Option<(Window, Renderer)> {
    let mut window = match Window::new(name, W, H) {
        Ok(w) => w,
        Err(e) => {
            eprintln!("skipped: no window ({e})");
            return None;
        }
    };
    let renderer = match Renderer::new(window.hwnd(), W, H, &RenderOptions { msaa_samples: 4, auto_exposure: false, ambient_occlusion: false, ..RenderOptions::default() }) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("skipped: no Direct3D 12 device ({e})");
            return None;
        }
    };
    window.pump();
    Some((window, renderer))
}

fn shoot(renderer: &mut Renderer, meshes: &[MeshInstance]) -> Screenshot {
    let overlay = Overlay::new();
    let scene = Scene {
        camera: Camera { position: Vec3::new(0.0, 0.0, 1.5), orientation: Quat::IDENTITY, vertical_fov: 0.6 },
        boxes: &[],
        meshes,
        skins: &[],
        paved_ground: true,
        screens: &[],
        overlay: &overlay,
        shadow_focus: None,
        effects: Default::default(),
    };
    renderer.request_screenshot();
    renderer.render(&scene).unwrap();
    renderer.take_screenshot().unwrap().expect("no screenshot")
}

#[test]
fn a_textured_quad_shows_its_image() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let Some((_window, mut renderer)) = renderer("apex-render texture test") else { return };
    let size = 16;
    let image = (0..size * size).map(|k| if k % size < size / 2 { [230, 20, 20, 255] } else { [20, 230, 20, 255] }).collect();
    renderer.set_mesh_textures(&MeshTextures { size, color: vec![image], ..Default::default() }).unwrap();
    let id = renderer.add_mesh(&quad()).unwrap();
    let material = Material::glossy([1.0; 3], 0.8).textured(TextureLayers { color: Some(0), ..Default::default() });
    let shot = shoot(&mut renderer, &[MeshInstance::new(id, Vec3::new(4.0, 0.0, 1.5), Quat::IDENTITY, material)]);
    let (left, right) = (pixel(&shot, W / 2 - 30, H / 2), pixel(&shot, W / 2 + 30, H / 2));
    eprintln!("left {left:?}, right {right:?}");
    assert!(left[0] > 2 * left[1] && left[0] > 2 * left[2], "left half not red: {left:?}");
    assert!(right[1] > 2 * right[0] && right[1] > 2 * right[2], "right half not green: {right:?}");
}

#[test]
fn a_normal_image_tilts_the_surface_up_the_image() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let Some((_window, mut renderer)) = renderer("apex-render normal map test") else { return };
    let size = 16;
    let up = encode_normal([0.0, 0.7, 0.714]);
    let down = encode_normal([0.0, -0.7, 0.714]);
    renderer.set_mesh_textures(&MeshTextures { size, normal: vec![vec![up; size * size], vec![down; size * size]], ..Default::default() }).unwrap();
    let id = renderer.add_mesh(&quad()).unwrap();
    let grey = Material::glossy([0.5; 3], 0.9);
    let tilted = |layer| grey.textured(TextureLayers { normal: Some(layer), ..Default::default() });
    let meshes = [
        MeshInstance::new(id, Vec3::new(4.0, 0.7, 1.5), Quat::IDENTITY, tilted(0)),
        MeshInstance::new(id, Vec3::new(4.0, -0.7, 1.5), Quat::IDENTITY, tilted(1)),
    ];
    let shot = shoot(&mut renderer, &meshes);
    let off = (0.7 / (4.0 * 0.3f64.tan() * 1.6) * f64::from(W / 2)) as u32;
    let (upward, downward) = (pixel(&shot, W / 2 - off, H / 2), pixel(&shot, W / 2 + off, H / 2));
    let sum = |p: [u8; 3]| p.iter().map(|&c| u32::from(c)).sum::<u32>();
    eprintln!("tilted up {upward:?}, tilted down {downward:?}");
    assert!(sum(upward) > sum(downward) + 60, "tilted up should be lit more: {upward:?} vs {downward:?}");
}

fn halves(size: usize, left: [u8; 4], right: [u8; 4]) -> Vec<[u8; 4]> {
    (0..size * size).map(|k| if k % size < size / 2 { left } else { right }).collect()
}

fn quad_facing_away() -> Mesh {
    let mut m = quad();
    for v in &mut m.vertices {
        v.normal = [1.0, 0.0, 0.0];
    }
    for t in m.indices.chunks_mut(3) {
        t.swap(1, 2);
    }
    m
}

#[test]
fn alpha_masks_cut_out_blends_show_through_and_glow_images_glow() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let Some((_window, mut renderer)) = renderer("apex-render alpha test") else { return };
    let size = 16;
    let red_then_hole = halves(size, [230, 20, 20, 255], [230, 20, 20, 0]);
    let green_half_clear = halves(size, [20, 230, 20, 128], [20, 230, 20, 128]);
    let glow_left = halves(size, [255, 255, 255, 255], [0, 0, 0, 255]);
    renderer.set_mesh_textures(&MeshTextures { size, color: vec![red_then_hole, green_half_clear, glow_left], ..Default::default() }).unwrap();
    let id = renderer.add_mesh(&quad()).unwrap();
    let back = renderer.add_mesh(&quad_facing_away()).unwrap();
    let blue = Material::glossy([0.05, 0.05, 0.9], 0.9);
    let wall = MeshInstance::new(id, Vec3::new(6.0, 0.0, 1.5), Quat::IDENTITY, blue);
    let wide = |m: MeshInstance| MeshInstance { scale: Vec3::new(1.0, 4.0, 4.0), ..m };
    let base = Material::glossy([1.0; 3], 0.8);
    let shot = |r: &mut Renderer, front: Material| shoot(r, &[wide(wall), MeshInstance::new(id, Vec3::new(4.0, 0.0, 1.5), Quat::IDENTITY, front)]);

    let mask = base.textured(TextureLayers { color: Some(0), ..Default::default() }).with_alpha(Alpha::CutBelow(0.5));
    let s = shot(&mut renderer, mask);
    let (kept, cut) = (pixel(&s, W / 2 - 30, H / 2), pixel(&s, W / 2 + 30, H / 2));
    eprintln!("mask: kept {kept:?}, cut {cut:?}");
    assert!(kept[0] > 2 * kept[2], "the opaque half stays red: {kept:?}");
    assert!(cut[2] > 2 * cut[0], "the clear half shows the blue wall: {cut:?}");

    let opaque = base.textured(TextureLayers { color: Some(1), ..Default::default() });
    let solid = pixel(&shot(&mut renderer, opaque), W / 2, H / 2);
    let blend = opaque.with_alpha(Alpha::Blend(1.0));
    let mixed = pixel(&shot(&mut renderer, blend), W / 2, H / 2);
    eprintln!("blend: opaque {solid:?}, blended {mixed:?}");
    assert!(solid[2] * 3 < solid[1], "opaque green hides the wall: {solid:?}");
    assert!(mixed[1] > mixed[0] && mixed[2] > solid[2] + 20, "blended green lets the wall through: {mixed:?}");

    let dark = Material { emissive: [3.0; 3], ..Material::glossy([0.02; 3], 0.9) }.textured(TextureLayers { glow: Some(2), ..Default::default() });
    let g = shot(&mut renderer, dark);
    let (lit, unlit) = (pixel(&g, W / 2 - 30, H / 2), pixel(&g, W / 2 + 30, H / 2));
    eprintln!("glow: lit {lit:?}, unlit {unlit:?}");
    let sum = |p: [u8; 3]| p.iter().map(|&c| u32::from(c)).sum::<u32>();
    assert!(sum(lit) > sum(unlit) + 200, "only the image's white half glows: {lit:?} vs {unlit:?}");

    let one_sided = MeshInstance::new(back, Vec3::new(4.0, 0.0, 1.5), Quat::IDENTITY, base.with_alpha(Alpha::CutBelow(0.5)));
    let behind = pixel(&shoot(&mut renderer, &[wide(wall), one_sided]), W / 2, H / 2);
    let two_sided = MeshInstance { material: base.with_alpha(Alpha::CutBelow(0.5)).two_sided(), ..one_sided };
    let shown = pixel(&shoot(&mut renderer, &[wide(wall), two_sided]), W / 2, H / 2);
    eprintln!("back face: one-sided {behind:?}, two-sided {shown:?}");
    assert!(behind[2] > 2 * behind[0], "a one-sided back face is not drawn: {behind:?}");
    assert!(shown[0] > 2 * shown[2] / 3 && shown[0] > 40, "a two-sided back face is drawn, lit from the front: {shown:?}");
}
