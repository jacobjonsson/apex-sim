//! GPU test: the sky and the haze the shaders draw are the CPU's model's
//! (`sky.rs`, `atmosphere.rs`): the clear sky looking away from the sun and
//! up towards it, a cloud and a gap in the clouds, and a box 6 km away seen
//! through the haze next to the same box close by. A wrong table lookup
//! (azimuth, elevation or distance mapping) or a formula that differs
//! between the two shows here; a CPU test cannot know what the GPU does.
//!
//! Needs a Direct3D 12 device and a desktop to open a (small, brief) window
//! on; without either it prints why and passes.
#![cfg(windows)]

use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::sky::{Rgb, SkySettings};
use apex_render::{BoxInstance, Camera, Overlay, RenderOptions, Renderer, Scene, Screenshot};

const W: u32 = 320;
const H: u32 = 200;
const FOV: f64 = 0.6;
/// The fixed exposure (auto exposure off): `exposure::BASE_EXPOSURE`.
const EXPOSURE: f64 = apex_render::exposure::BASE_EXPOSURE;

/// ACES (Hill's fit), as the composite pass applies it.
fn tonemap(c: Rgb) -> Rgb {
    const TO: [[f64; 3]; 3] = [[0.59719, 0.35458, 0.04823], [0.07600, 0.90834, 0.01566], [0.02840, 0.13383, 0.83777]];
    const FROM: [[f64; 3]; 3] = [[1.60475, -0.53108, -0.07367], [-0.10208, 1.10813, -0.00605], [-0.00327, -0.07276, 1.07602]];
    let mul = |m: &[[f64; 3]; 3], v: Rgb| [0, 1, 2].map(|i| (0..3).map(|j| m[i][j] * v[j]).sum::<f64>());
    let c = mul(&TO, c);
    let r = c.map(|x| (x * (x + 0.0245786) - 0.000090537) / (x * (0.983729 * x + 0.4329510) + 0.238081));
    mul(&FROM, r).map(|x| x.clamp(0.0, 1.0))
}

/// The 8-bit sRGB value the composite pass writes for scene radiance `c`.
fn display(c: Rgb) -> Rgb {
    tonemap(c.map(|x| x * EXPOSURE)).map(|x| 255.0 * if x <= 0.0031308 { 12.92 * x } else { 1.055 * x.powf(1.0 / 2.4) - 0.055 })
}

/// Scene radiance from a displayed pixel: `display` inverted by Newton's
/// method (the tone curve mixes the channels).
fn radiance(pixel: Rgb) -> Rgb {
    let mut c = [0.2; 3];
    for _ in 0..40 {
        let f = display(c);
        let r = [0, 1, 2].map(|k| pixel[k] - f[k]);
        let mut j = [[0.0; 3]; 3];
        for k in 0..3 {
            let mut d = c;
            d[k] += 1e-5;
            let g = display(d);
            for i in 0..3 {
                j[i][k] = (g[i] - f[i]) / 1e-5;
            }
        }
        let det = |m: &[[f64; 3]; 3]| {
            m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
        };
        let d0 = det(&j);
        // Cramer's rule.
        let step: Rgb = std::array::from_fn(|k| {
            let mut m = j;
            for i in 0..3 {
                m[i][k] = r[i];
            }
            det(&m) / d0
        });
        c = [0, 1, 2].map(|k| (c[k] + step[k]).max(1e-6));
    }
    c
}

fn pixel(shot: &Screenshot, x: u32, y: u32) -> Rgb {
    let i = ((y * shot.width + x) * 4) as usize;
    [0, 1, 2].map(|k| f64::from(shot.rgba[i + k]))
}

/// Mean of the 3x3 pixels round (x, y) (the dither is +-half a step).
fn around(shot: &Screenshot, x: u32, y: u32) -> Rgb {
    let mut c = [0.0; 3];
    for dy in 0..3 {
        for dx in 0..3 {
            let p = pixel(shot, x + dx - 1, y + dy - 1);
            for k in 0..3 {
                c[k] += p[k] / 9.0;
            }
        }
    }
    c
}

/// Looking along `dir` from `eye`.
fn camera(eye: Vec3, dir: Vec3) -> Camera {
    let yaw = dir.y.atan2(dir.x);
    let pitch = dir.z.clamp(-1.0, 1.0).asin();
    Camera {
        position: eye,
        orientation: Quat::from_axis_angle(Vec3::Z, yaw) * Quat::from_axis_angle(Vec3::Y, -pitch),
        vertical_fov: FOV,
    }
}

fn shoot(renderer: &mut Renderer, window: &mut Window, camera: Camera, boxes: &[BoxInstance]) -> Screenshot {
    window.pump();
    let overlay = Overlay::new();
    let scene =
        Scene { camera, boxes, meshes: &[], paved_ground: false, screens: &[], overlay: &overlay, shadow_focus: Some(camera.position), effects: Default::default() };
    renderer.request_screenshot();
    renderer.render(&scene).unwrap();
    renderer.take_screenshot().unwrap().expect("no screenshot")
}

/// The direction through pixel (x, y)'s centre of `camera`'s view.
fn ray(camera: &Camera, x: u32, y: u32) -> Vec3 {
    let f = 1.0 / (0.5 * camera.vertical_fov).tan();
    let aspect = f64::from(W) / f64::from(H);
    let sx = (2.0 * (f64::from(x) + 0.5) / f64::from(W) - 1.0) * aspect / f;
    let sy = (1.0 - 2.0 * (f64::from(y) + 0.5) / f64::from(H)) / f;
    camera.orientation.rotate(Vec3::new(1.0, -sx, sy)).try_normalize().unwrap()
}

fn assert_close(what: &str, got: Rgb, want: Rgb, tolerance: f64) {
    eprintln!("{what}: GPU {got:.1?}, CPU {want:.1?}");
    for k in 0..3 {
        assert!((got[k] - want[k]).abs() <= tolerance, "{what}: GPU {got:.1?} vs CPU {want:.1?} (channel {k}, +-{tolerance})");
    }
}

#[test]
fn the_shaders_draw_the_cpus_sky_clouds_and_haze() {
    let _gpu = apex_platform::gpu_lock::for_test();
    let mut window = match Window::new("apex-render sky test", W, H) {
        Ok(w) => w,
        Err(e) => return eprintln!("skipped: no window ({e})"),
    };
    let options = RenderOptions { msaa_samples: 4, shadows: false, ambient_occlusion: false, auto_exposure: false, ..RenderOptions::default() };
    let mut renderer = match Renderer::new(window.hwnd(), W, H, &options) {
        Ok(r) => r,
        Err(e) => return eprintln!("skipped: no Direct3D 12 device ({e})"),
    };
    let eye = Vec3::new(1234.0, -567.0, 2.0);
    let (cx, cy) = (W / 2, H / 2);

    // The clear sky: away from the sun and low, then up near the sun.
    renderer.set_sky(&SkySettings { cloud_cover: 0.0, ..SkySettings::default() }).unwrap();
    let sun = renderer.sun();
    for (name, dir) in [
        ("clear sky away from the sun", Vec3::new(-sun.x + 0.3, -sun.y, 0.25)),
        ("clear sky by the sun", Vec3::new(sun.x - 0.25, sun.y + 0.2, sun.z - 0.25)),
    ] {
        let cam = camera(eye, dir.try_normalize().unwrap());
        let shot = shoot(&mut renderer, &mut window, cam, &[]);
        let want = display(renderer.sky().view.radiance(ray(&cam, cx, cy)));
        assert_close(name, around(&shot, cx, cy), want, 3.0);
    }

    // The dither is the same strength whatever the value (APE-108). A
    // narrow view of nearly flat sky: where a 16 x 16 block's mean sits on
    // a whole 8-bit step, a good share of its pixels must still be off it.
    // Uniform noise of +-half a step left such blocks clean while the rest
    // were noisy: bands, seen as rings round the sun.
    let cam = Camera { vertical_fov: 0.15, ..camera(eye, Vec3::new(-sun.x, -sun.y, 2.0).try_normalize().unwrap()) };
    let shot = shoot(&mut renderer, &mut window, cam, &[]);
    let mut on_a_step = Vec::new();
    for by in 0..H / 16 {
        for bx in 0..W / 16 {
            let values: Vec<f64> = (0..256).map(|i| pixel(&shot, bx * 16 + i % 16, by * 16 + i / 16)[1]).collect();
            let mean = values.iter().sum::<f64>() / 256.0;
            if (mean - mean.round()).abs() < 0.08 {
                on_a_step.push(values.iter().filter(|&&v| v != mean.round()).count() as f64 / 256.0);
            }
        }
    }
    eprintln!("dither: {} blocks on a whole step, least dithered share {:.3} (triangular: about 0.25; uniform half-step: down to 0)", on_a_step.len(), on_a_step.iter().copied().fold(1.0, f64::min));
    assert!(on_a_step.len() >= 3, "the view should have blocks sitting on a step");
    for share in on_a_step {
        assert!(share > 0.19, "a block on a whole step has only {share:.3} of its pixels dithered");
    }

    // The haze: a grey box 6 km away beside the same box (scaled to look
    // the same size) 30 m away, both standing on the ground with a face
    // square to the eye. The far one is the near one's surface dimmed by
    // the air and brightened by the haze's own light, as the CPU's tables
    // have it. Across the sun's bearing, a little away from it: the faces
    // towards the eye catch some sun.
    let ahead = Vec3::new(-sun.y - 0.5 * sun.x, sun.x - 0.5 * sun.y, 0.0).try_normalize().unwrap();
    let left = Vec3::Z.cross(ahead);
    let place = |distance: f64, offset: f64| {
        let size = 0.06 * distance;
        let centre = eye + ahead * distance + left * (offset * distance);
        BoxInstance {
            center: Vec3::new(centre.x, centre.y, -0.05 + 0.5 * size),
            orientation: Quat::from_axis_angle(Vec3::Z, ahead.y.atan2(ahead.x)),
            size: Vec3::new(size, size, size),
            color: [0.4; 3],
        }
    };
    let cam = camera(eye, ahead);
    let (near, far) = (place(30.0, 0.08), place(6_000.0, -0.08));
    let shot = shoot(&mut renderer, &mut window, cam, &[near, far]);
    // The middle of the face towards the eye, from the eye, and where it
    // is on screen.
    let face = |b: &BoxInstance| b.center - ahead * (0.5 * b.size.x) - eye;
    let f = 1.0 / (0.5 * FOV).tan();
    let on_screen = |to: Vec3| {
        let (x, y, z) = (to.dot(ahead), to.dot(left), to.z);
        let aspect = f64::from(W) / f64::from(H);
        ((0.5 * f64::from(W) * (1.0 - f * y / (x * aspect))) as u32, (0.5 * f64::from(H) * (1.0 - f * z / x)) as u32)
    };
    let seen = |b: &BoxInstance| {
        let (x, y) = on_screen(face(b));
        radiance(around(&shot, x, y))
    };
    let (near_seen, far_seen) = (seen(&near), seen(&far));
    let sky = renderer.sky();
    let haze = |b: &BoxInstance| {
        let to = face(b);
        let d = to.length();
        (sky.atmosphere.transmittance_over(d, to.z), sky.aerial.inscatter(to * (1.0 / d), d))
    };
    let ((t_near, s_near), (t_far, s_far)) = (haze(&near), haze(&far));
    let surface: Rgb = [0, 1, 2].map(|k| (near_seen[k] - s_near[k]) / t_near[k]);
    let want: Rgb = [0, 1, 2].map(|k| surface[k] * t_far[k] + s_far[k]);
    eprintln!("box surface {surface:.3?}; 6 km: transmittance {t_far:.3?}, haze {s_far:.3?}");
    assert_close("box 6 km away", display(far_seen), display(want), 4.0);
    // And the haze is plain to see: the far box is lighter and bluer.
    assert!(far_seen[2] / far_seen[0] > 1.1 * near_seen[2] / near_seen[0], "{far_seen:?} vs {near_seen:?}");

    // The clouds (default cover): a thick one and a gap, found on the CPU
    // from this eye, looking 40-80 deg up.
    renderer.set_sky(&SkySettings::default()).unwrap();
    let sky = renderer.sky().clone();
    let (mut cloud, mut gap) = (None, None);
    for i in 0..4000 {
        let a = f64::from(i) * 0.0731;
        let r = 0.2 + 1.0 * f64::from(i) / 4000.0;
        let d = Vec3::new(r * a.cos(), r * a.sin(), 1.0).try_normalize().unwrap();
        // Thick and uniform all round (the GPU filters the map over a pixel).
        let all = |pred: &dyn Fn(f64) -> bool| {
            [(0.0, 0.0), (0.01, 0.0), (-0.01, 0.0), (0.0, 0.01), (0.0, -0.01)].iter().all(|&(dx, dy)| {
                let e = Vec3::new(d.x + dx, d.y + dy, d.z).try_normalize().unwrap();
                pred(sky.clouds.shade(&sky.atmosphere, [0.0; 3], [eye.x, eye.y], e).1)
            })
        };
        if cloud.is_none() && all(&|through| through < 0.02) {
            cloud = Some(d);
        }
        if gap.is_none() && all(&|through| through > 0.999) {
            gap = Some(d);
        }
    }
    for (name, dir, tolerance) in [("a cloud", cloud.expect("a cloud overhead"), 6.0), ("a gap in the clouds", gap.expect("a gap"), 3.0)] {
        let cam = camera(eye, dir);
        let shot = shoot(&mut renderer, &mut window, cam, &[]);
        let d = ray(&cam, cx, cy);
        let clear = sky.view.radiance(d);
        let want = display(sky.clouds.shade(&sky.atmosphere, clear, [eye.x, eye.y], d).0);
        assert_close(name, around(&shot, cx, cy), want, tolerance);
    }
}
