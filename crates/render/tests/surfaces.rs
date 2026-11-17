//! GPU smoke test: surface detail. A level square seen from straight above,
//! far from the origin (as on a track):
//! - with asphalt detail it shows the aggregate (texels vary) about the same
//!   mean as the plain surface;
//! - a track map's rubber darkens it where the map says, by the vertices'
//!   track coordinates;
//! - a decal (a skid mark) darkens the patch it covers, and clearing the
//!   decals restores it exactly;
//! - terrain detail is lit by the ground map's normal: tilted towards the
//!   sun it is brighter than tilted away.
//!
//! Needs a Direct3D 12 device and a desktop to open a (small, brief) window
//! on; without either it prints why and passes.
#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::{
    Camera, Decal, Detail, GroundMap, Material, MeshVertex, Overlay, RenderOptions, Renderer, Scene, Screenshot, StaticMesh, TrackMap,
};
use std::f64::consts::FRAC_PI_2;

const W: u32 = 320;
const H: u32 = 200;
const EYE: f64 = 5.0;
const FOV: f64 = 1.0;
/// Track coordinates on the square: offset = world y, distance = x + 100.
const S0: f64 = 100.0;

fn origin() -> Vec3 {
    Vec3::new(2500.0, -1800.0, 30.0)
}

/// Pixel showing the point (x, y) of the square (looking down: the image's
/// up is world +x, its left world +y).
fn pixel(x: f64, y: f64) -> (u32, u32) {
    let f = 1.0 / (0.5 * FOV).tan();
    let aspect = f64::from(W) / f64::from(H);
    let px = 0.5 * f64::from(W) * (1.0 - f * y / (EYE * aspect));
    let py = 0.5 * f64::from(H) * (1.0 - f * x / EYE);
    (px.round() as u32, py.round() as u32)
}

/// Mean luma and its standard deviation over a 16 x 16 patch round the
/// pixel showing (x, y).
fn patch(shot: &Screenshot, x: f64, y: f64) -> (f64, f64) {
    let (cx, cy) = pixel(x, y);
    let mut v = Vec::new();
    for py in cy - 8..cy + 8 {
        for px in cx - 8..cx + 8 {
            let i = ((py * shot.width + px) * 4) as usize;
            v.push((0..3).map(|k| f64::from(shot.rgba[i + k])).sum::<f64>() / 3.0);
        }
    }
    let mean = v.iter().sum::<f64>() / v.len() as f64;
    let var = v.iter().map(|l| (l - mean).powi(2)).sum::<f64>() / v.len() as f64;
    (mean, var.sqrt())
}

/// A 40 m square at z = 0, asphalt-coloured, with track coordinates.
fn square(material: Material) -> StaticMesh {
    let c = [(-20.0f32, -20.0f32), (20.0, -20.0), (20.0, 20.0), (-20.0, 20.0)];
    StaticMesh {
        origin: origin(),
        vertices: c
            .iter()
            .map(|&(x, y)| MeshVertex { position: [x, y, 0.0], normal: [0.0, 0.0, 1.0], color: [0.045, 0.045, 0.05], uv: [y, x + S0 as f32] })
            .collect(),
        indices: vec![0, 1, 2, 0, 2, 3],
        material,
        ..StaticMesh::default()
    }
}

fn shoot(renderer: &mut Renderer) -> Screenshot {
    let overlay = Overlay::new();
    // Looking straight down from EYE above the square's centre.
    let orientation = Quat::from_axis_angle(Vec3::Y, FRAC_PI_2);
    let scene = Scene {
        camera: Camera { position: origin() + Vec3::new(0.0, 0.0, EYE), orientation, vertical_fov: FOV },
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

#[test]
fn surface_detail_rubber_decals_and_ground_map() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let mut window = match Window::new("apex-render surface test", W, H) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    // Plain and with asphalt detail.
    let Some(mut plain) = renderer(&mut window) else { return };
    plain.add_static_mesh(&square(Material::glossy([1.0; 3], 0.8))).unwrap();
    let (plain_mean, plain_sd) = patch(&shoot(&mut plain), 0.0, 2.5);
    drop(plain);
    let Some(mut r) = renderer(&mut window) else { return };
    r.add_static_mesh(&square(Material::glossy([1.0; 3], 0.8).with_detail(Detail::Asphalt))).unwrap();
    let shot = shoot(&mut r);
    let (mean, sd) = patch(&shot, 0.0, 2.5);
    eprintln!("plain {plain_mean:.1} +- {plain_sd:.1}, asphalt {mean:.1} +- {sd:.1}");
    assert!(plain_sd < 1.0, "the plain surface is even");
    assert!(sd > 2.0 && sd > 4.0 * plain_sd, "asphalt shows its aggregate (at 2.7 cm a pixel, through its mips)");
    assert!((mean / plain_mean - 1.0).abs() < 0.35, "about the same tone");

    // Rubber laid along offsets -1 .. 1 m.
    let (columns, rows, half_width) = (2000, 200, 10.0);
    let mut rubber = vec![0u8; columns * rows];
    for row in 0..rows {
        let offset = -half_width + (row as f64 + 0.5) * 2.0 * half_width / rows as f64;
        if offset.abs() < 1.0 {
            rubber[row * columns..(row + 1) * columns].fill(255);
        }
    }
    r.set_track_map(&TrackMap { length: 1000.0, half_width, columns, rows, rubber }).unwrap();
    let shot = shoot(&mut r);
    let (on, _) = patch(&shot, 1.0, 0.0);
    let (off, _) = patch(&shot, 1.0, 2.5);
    eprintln!("rubbered {on:.1}, clean {off:.1}");
    // Albedo x 0.62 at full rubber is ~0.8 in sRGB, less the extra sheen.
    assert!(on < 0.95 * off, "rubber darkens the line");
    // A bad map is refused.
    assert!(r.set_track_map(&TrackMap { length: 1000.0, half_width, columns: 3, rows: 3, rubber: vec![0; 4] }).is_err());

    // A skid mark across (x, y) = (-1.5 .. -0.5, -2.5 .. -1.5).
    let before = shoot(&mut r);
    let z = 0.004;
    let o = origin();
    r.add_decals(&[Decal {
        corners: [
            o + Vec3::new(-1.5, -1.5, z),
            o + Vec3::new(-1.5, -2.5, z),
            o + Vec3::new(-0.5, -2.5, z),
            o + Vec3::new(-0.5, -1.5, z),
        ],
        opacity: [1.0, 1.0],
        distance: [0.0, 1.0],
    }]);
    assert_eq!(r.decal_count(), 1);
    let marked = shoot(&mut r);
    let (clean, _) = patch(&before, -1.0, -2.0);
    let (mark, _) = patch(&marked, -1.0, -2.0);
    let (beside, _) = patch(&marked, 1.5, -2.0);
    eprintln!("skid mark {mark:.1} on {clean:.1}");
    // Streaks and soft edges: ~0.6 opacity over the patch.
    assert!(mark < 0.9 * clean, "the mark darkens the surface");
    assert!((beside - patch(&before, 1.5, -2.0).0).abs() < 0.5, "and nothing else");
    r.clear_decals();
    assert_eq!(r.decal_count(), 0);
    assert_eq!(shoot(&mut r).rgba, before.rgba, "clearing restores the surface");
    drop(r);

    // Terrain lit by the ground map's normal, tilted 30 deg towards the
    // sun's azimuth and then away from it.
    let Some(mut r) = renderer(&mut window) else { return };
    let mut grass = square(Material::glossy([1.0; 3], 0.95).with_detail(Detail::Terrain));
    for v in &mut grass.vertices {
        v.color = [0.035, 0.09, 0.02];
    }
    r.add_static_mesh(&grass).unwrap();
    let sun = apex_render::shadow::sun_direction();
    let azimuth = Vec3::new(sun.x, sun.y, 0.0).try_normalize().unwrap();
    let mut lit = |toward: f64| {
        let n = (azimuth * (toward * 0.5) + Vec3::Z * 0.866).try_normalize().unwrap();
        let t = [(0.5 + 0.5 * n.x) * 255.0, (0.5 + 0.5 * n.y) * 255.0].map(|v| v.round() as u8);
        let map = GroundMap {
            origin: [o.x - 40.0, o.y - 40.0],
            cell: 20.0,
            columns: 4,
            rows: 4,
            texels: vec![[t[0], t[1], 128, 255]; 16],
            cover: Vec::new(),
        };
        r.set_ground_map(&map).unwrap();
        patch(&shoot(&mut r), 0.0, 0.0).0
    };
    let (towards, away) = (lit(1.0), lit(-1.0));
    eprintln!("ground tilted to the sun {towards:.1}, away {away:.1}");
    assert!(towards > 1.15 * away, "the ground map's normal lights the terrain");
}

/// Photo-scanned sets (`texture::ScannedSet`): handing the renderer the
/// procedural textures again changes nothing, to the bit; a stand-in set
/// for the asphalt (through PNG files, as a downloaded set would come)
/// replaces its look and keeps its tone.
#[test]
fn scanned_sets_replace_a_layer() {
    let _gpu = apex_platform::gpu_lock::for_test();
    use apex_render::texture::{Layer, NormalY, ScannedSet, SurfaceTextures, scanned_size, stand_in};
    let mut window = match Window::new("apex-render scanned set test", W, H) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let Some(mut r) = renderer(&mut window) else { return };
    r.add_static_mesh(&square(Material::glossy([1.0; 3], 0.8).with_detail(Detail::Asphalt))).unwrap();
    let procedural = shoot(&mut r);
    r.set_surface_textures(SurfaceTextures::shared()).unwrap();
    assert_eq!(shoot(&mut r).rgba, procedural.rgba, "the procedural textures again: the same image");

    let size = 256;
    let s = stand_in(Layer::Asphalt, 2.0, size, NormalY::OpenGl);
    let png = |rgba: &[u8]| apex_render::decode_png(&apex_render::encode_png(size as u32, size as u32, rgba)).unwrap();
    let set = ScannedSet {
        layer: Layer::Asphalt,
        tile: 2.0,
        albedo: png(&s.albedo),
        normal: Some(png(&s.normal)),
        normal_y: NormalY::OpenGl,
        roughness: Some(png(&s.roughness)),
        ao: Some(png(&s.ao)),
        height: Some(png(&s.height)),
        flatten: 0.5,
    };
    let sets = [set];
    let textures = SurfaceTextures::with_sets(scanned_size(&sets), &sets).unwrap();
    assert_eq!(textures.albedo.size, 512);
    r.set_surface_textures(&textures).unwrap();
    let scanned = shoot(&mut r);
    assert_ne!(scanned.rgba, procedural.rgba, "the set shows");
    let ((before, _), (after, sd)) = (patch(&procedural, 0.0, 2.5), patch(&scanned, 0.0, 2.5));
    eprintln!("procedural {before:.1}, scanned stand-in {after:.1} +- {sd:.1}");
    assert!(sd > 2.0, "its grain shows");
    assert!((after / before - 1.0).abs() < 0.2, "about the same tone: the vertex colour sets it");
}
