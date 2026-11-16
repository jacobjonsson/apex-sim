//! GPU test (APE-183): textured materials show their images, and a normal
//! image's +y tilts the surface up the image, as glTF and Blender have it.
//!
//! Needs a Direct3D 12 device and a desktop to open a (small, brief) window
//! on; without either it prints why and passes.
#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::mesh_textures::encode_normal;
use apex_render::{Camera, Material, Mesh, MeshInstance, MeshTextures, MeshVertex, Overlay, RenderOptions, Renderer, Scene, Screenshot, TextureLayers};

const W: u32 = 320;
const H: u32 = 200;

fn pixel(shot: &Screenshot, x: u32, y: u32) -> [u8; 3] {
    let i = ((y * shot.width + x) * 4) as usize;
    [shot.rgba[i], shot.rgba[i + 1], shot.rgba[i + 2]]
}

/// A 1 m square facing -x (the camera), its image upright as the camera
/// sees it: u to the right (-y), v down (-z).
fn quad() -> Mesh {
    let mut m = Mesh::new();
    for (y, z, u, v) in [(0.5, 0.5, 0.0, 0.0), (-0.5, 0.5, 1.0, 0.0), (-0.5, -0.5, 1.0, 1.0), (0.5, -0.5, 0.0, 1.0)] {
        m.vertices.push(MeshVertex { position: [0.0, y, z], normal: [-1.0, 0.0, 0.0], color: [1.0; 3], uv: [u, v] });
    }
    // Counter-clockwise seen from -x.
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
    // Left half red, right half green; nothing else set.
    let image = (0..size * size).map(|k| if k % size < size / 2 { [230, 20, 20, 255] } else { [20, 230, 20, 255] }).collect();
    renderer.set_mesh_textures(&MeshTextures { size, color: vec![image], ..Default::default() }).unwrap();
    let id = renderer.add_mesh(&quad()).unwrap();
    let material = Material::glossy([1.0; 3], 0.8).textured(TextureLayers { color: Some(0), ..Default::default() });
    let shot = shoot(&mut renderer, &[MeshInstance::new(id, Vec3::new(4.0, 0.0, 1.5), Quat::IDENTITY, material)]);
    // The quad covers about 1 / (4 tan 0.3 x 1.6) of the half width each
    // side of the centre: about 64 px.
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
    // Layer 0 tilted up the image (+y), layer 1 down it: the first faces
    // the sky and the high sun, the second the ground.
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
