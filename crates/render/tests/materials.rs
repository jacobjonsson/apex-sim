//! GPU test: the car's woven and clear materials (APE-92). Carbon fibre
//! shows its weave up close and fades to the weave's average where the tows
//! are too small to see (no shimmer); a gauge's cover glass lets what is
//! behind it through, reflecting a little of the sky over it.
//!
//! Needs a Direct3D 12 device and a desktop to open a (small, brief) window
//! on; without either it prints why and passes.
#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::mesh::cuboid;
use apex_render::{Camera, GrainAxis, Material, Mesh, MeshInstance, Overlay, RenderOptions, Renderer, Scene, Screenshot};

const W: u32 = 320;
const H: u32 = 200;

/// Mean and standard deviation of the luminance (sRGB values, Rec. 709
/// weights) of the pixels in the box of half size `r` round the centre.
fn stats(shot: &Screenshot, r: u32) -> (f64, f64) {
    let (cx, cy) = (shot.width / 2, shot.height / 2);
    let mut v = Vec::new();
    for y in cy - r..cy + r {
        for x in cx - r..cx + r {
            let i = ((y * shot.width + x) * 4) as usize;
            let c = &shot.rgba[i..i + 3];
            v.push(0.2126 * f64::from(c[0]) + 0.7152 * f64::from(c[1]) + 0.0722 * f64::from(c[2]));
        }
    }
    let mean = v.iter().sum::<f64>() / v.len() as f64;
    let var = v.iter().map(|x| (x - mean) * (x - mean)).sum::<f64>() / v.len() as f64;
    (mean, var.sqrt())
}

/// A square plate `size` across facing -x (towards a camera looking +x),
/// uv its y and z [m].
fn plate(size: f64) -> Mesh {
    let mut m = cuboid(Vec3::new(0.004, size, size));
    for v in &mut m.vertices {
        v.uv = [v.position[1], v.position[2]];
    }
    m
}

#[test]
fn carbon_shows_its_weave_and_glass_shows_through() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let mut window = match Window::new("apex-render material test", W, H) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let options = RenderOptions { msaa_samples: 4, auto_exposure: false, ambient_occlusion: false, ..RenderOptions::default() };
    let mut renderer = match Renderer::new(window.hwnd(), W, H, &options) {
        Ok(r) => r,
        Err(e) => return eprintln!("skipped: no Direct3D 12 device ({e})"),
    };
    window.pump();
    let small = renderer.add_mesh(&plate(0.4)).unwrap();
    let large = renderer.add_mesh(&plate(20.0)).unwrap();
    let origin = Vec3::new(2500.0, -1800.0, 30.0);
    let overlay = Overlay::new();
    // Looking along +x, a little down so the sky lights the plates' faces
    // (turned up by 20 deg towards the eye).
    let tilt = Quat::from_axis_angle(Vec3::Y, 0.35);
    let mut shoot = |meshes: &[MeshInstance], fov: f64| {
        let scene = Scene {
            camera: Camera { position: origin, orientation: Quat::IDENTITY, vertical_fov: fov },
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
    };
    let carbon = Material::carbon([0.045, 0.045, 0.05], 0.4);
    let plain = Material::paint([0.045, 0.045, 0.05], 0.4);
    let at = |id, d: f64, m| MeshInstance::new(id, origin + Vec3::new(d, 0.0, 0.0), tilt, m);

    // Up close (0.6 m, tows ~10 px): the weave shows as a pattern the plain
    // lacquer does not have.
    let (fov_near, near) = (0.35, 0.6);
    let (_, sd_plain) = stats(&shoot(&[at(small, near, plain)], fov_near), 40);
    let (mean_near, sd_near) = stats(&shoot(&[at(small, near, carbon)], fov_near), 40);
    eprintln!("near: carbon mean {mean_near:.1} sd {sd_near:.1}, plain sd {sd_plain:.1}");
    assert!(sd_near > 3.0 * sd_plain.max(0.5), "no weave: sd {sd_near:.2} vs plain {sd_plain:.2}");

    // Far off (60 m on a wide lens, tows a tenth of a pixel): faded to the
    // average, smooth like the plain lacquer and about as bright.
    let (fov_far, far) = (0.6, 60.0);
    let (mean_plain, sd_plain_far) = stats(&shoot(&[at(large, far, plain)], fov_far), 40);
    let (mean_far, sd_far) = stats(&shoot(&[at(large, far, carbon)], fov_far), 40);
    eprintln!("far: carbon mean {mean_far:.1} sd {sd_far:.1}, plain mean {mean_plain:.1} sd {sd_plain_far:.1}");
    assert!(sd_far < sd_plain_far + 2.0, "the weave shimmers far off: sd {sd_far:.2}");
    assert!((mean_far - mean_plain).abs() < 0.25 * mean_plain + 3.0, "far: {mean_far:.1} vs {mean_plain:.1}");

    // Glass in front of a lit panel: the panel shows through, dimmed by
    // the few per cent the glass reflects (of the sky, far fainter here
    // than the panel) and no more.
    let panel = Material::emissive([0.2, 0.6, 0.1]);
    let behind = at(small, 1.0, panel);
    let bare = shoot(&[behind], fov_near);
    let glazed = shoot(&[behind, at(small, 0.8, Material::glass(0.03))], fov_near);
    let ((a, _), (b, _)) = (stats(&bare, 20), stats(&glazed, 20));
    eprintln!("panel {a:.1}, behind glass {b:.1}");
    assert!(a > 60.0, "panel lit: {a:.1}");
    assert!(b > 0.95 * a && b < a + 25.0, "glass: {a:.1} -> {b:.1}");
}

/// Luminance (sRGB values, Rec. 709 weights) of pixel (x, y).
fn lum(shot: &Screenshot, x: u32, y: u32) -> f64 {
    let i = ((y * shot.width + x) * 4) as usize;
    let c = &shot.rgba[i..i + 3];
    0.2126 * f64::from(c[0]) + 0.7152 * f64::from(c[1]) + 0.0722 * f64::from(c[2])
}

/// The sun's highlight round the middle of the view: its width and
/// height [px] where it is over half way from the plate's darkest to its
/// brightest, through its brightest pixel.
fn highlight(shot: &Screenshot) -> (u32, u32) {
    let (cx, cy, r) = (shot.width / 2, shot.height / 2, 70);
    let mut peak = (0.0, cx, cy);
    let mut low = f64::MAX;
    for y in cy - r..cy + r {
        for x in cx - r..cx + r {
            let l = lum(shot, x, y);
            low = low.min(l);
            if l > peak.0 {
                peak = (l, x, y);
            }
        }
    }
    let (top, px, py) = peak;
    let half = 0.5 * (top + low);
    let run = |dx: i32, dy: i32| {
        let (mut x, mut y, mut n) = (px as i32, py as i32, 0);
        while x > 0 && y > 0 && (x as u32) < shot.width - 1 && (y as u32) < shot.height - 1 && lum(shot, x as u32, y as u32) > half {
            x += dx;
            y += dy;
            n += 1;
        }
        n
    };
    (run(1, 0) + run(-1, 0), run(0, 1) + run(0, -1))
}

/// Brushed metal draws the sun's highlight out across its grain, which
/// runs along the mesh's z; turned metal's grain runs round the mesh's z
/// (here along the plate's y, the axis 0.6 m behind it), so its highlight
/// is drawn out the other way. Plain metal of the same roughness lies
/// between. (APE-118) Turned round the mesh's y instead (a wheel's axis),
/// the grain runs up the plate, so its highlight is drawn out as
/// brushed metal's is; brushed along y, as turned metal's. (APE-126)
#[test]
fn brushed_metal_draws_the_highlight_out_across_its_grain() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let mut window = match Window::new("apex-render brushed metal test", W, H) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let options = RenderOptions { msaa_samples: 4, auto_exposure: false, ambient_occlusion: false, ..RenderOptions::default() };
    let mut renderer = match Renderer::new(window.hwnd(), W, H, &options) {
        Ok(r) => r,
        Err(e) => return eprintln!("skipped: no Direct3D 12 device ({e})"),
    };
    window.pump();
    renderer.set_sky(&apex_render::sky::SkySettings { cloud_cover: 0.0, ..Default::default() }).unwrap();
    // A plate 3 m square in its y and z, its face 0.6 m along its x.
    let plate = renderer.add_mesh(&cuboid(Vec3::new(0.004, 3.0, 3.0)).transformed(Quat::IDENTITY, Vec3::new(0.6, 0.0, 0.0))).unwrap();
    let origin = Vec3::new(-1200.0, 900.0, 25.0);
    // Looking away from the sun, level; the plate 2 m ahead, turned to
    // mirror the sun at the middle of the view: its x on the half vector,
    // its y level (across the image), its z up the image.
    let sun = renderer.sun();
    let ahead = Vec3::new(-sun.x, -sun.y, 0.0).try_normalize().unwrap();
    let look = Quat::from_axis_angle(Vec3::Z, ahead.y.atan2(ahead.x));
    let x = (sun - ahead).try_normalize().unwrap();
    let y = Vec3::Z.cross(x).try_normalize().unwrap();
    let z = x.cross(y);
    let turn = Quat::from_mat3(&apex_core::math::Mat3::from_rows(x, y, z).transpose());
    let centre = origin + ahead * 2.0;
    let overlay = Overlay::new();
    let mut shoot = |material: Material| {
        let meshes = [MeshInstance::new(plate, centre - turn.rotate(Vec3::new(0.6, 0.0, 0.0)), turn, material)];
        let scene = Scene {
            camera: Camera { position: origin, orientation: look, vertical_fov: 1.0 },
            boxes: &[],
            meshes: &meshes,
            paved_ground: true,
            screens: &[],
            overlay: &overlay,
            shadow_focus: None,
            effects: Default::default(),
        };
        renderer.request_screenshot();
        renderer.render(&scene).unwrap();
        highlight(&renderer.take_screenshot().unwrap().expect("no screenshot"))
    };
    let (colour, roughness) = ([0.8, 0.8, 0.82], 0.3);
    let plain = shoot(Material::metal(colour, roughness));
    let brushed = shoot(Material::brushed(colour, roughness));
    let turned = shoot(Material::turned(colour, roughness));
    let turned_y = shoot(Material::turned(colour, roughness).grain_about(GrainAxis::Y));
    let brushed_y = shoot(Material::brushed(colour, roughness).grain_about(GrainAxis::Y));
    eprintln!("highlight (width, height) px: plain {plain:?}, brushed {brushed:?}, turned {turned:?}, about y: turned {turned_y:?}, brushed {brushed_y:?}");
    let aspect = |(w, h): (u32, u32)| f64::from(w.max(1)) / f64::from(h.max(1));
    assert!(plain.0 > 4 && plain.1 > 4, "no highlight: {plain:?}");
    assert!(aspect(brushed) > 1.5 * aspect(plain), "brushed: {brushed:?} vs plain {plain:?}");
    assert!(aspect(turned) < aspect(plain) / 1.5, "turned: {turned:?} vs plain {plain:?}");
    assert!(aspect(turned_y) > 1.5 * aspect(plain), "turned about y: {turned_y:?} vs plain {plain:?}");
    assert!(aspect(brushed_y) < aspect(plain) / 1.5, "brushed along y: {brushed_y:?} vs plain {plain:?}");
}
