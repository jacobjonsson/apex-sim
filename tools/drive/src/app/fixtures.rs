use apex_core::fmath::PortableMath;
use crate::fixtures::{Action, Batch, Camera, Scene};
use crate::quality::Quality;
use crate::scene::Snapshot;
use apex_core::math::{Quat, Vec3};
use apex_core::surface::Surface;
use apex_track::Track;
use apex_vehicle::{CarOutput, Controls};
use serde_json::{Value, json};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::thread;
use std::time::Duration;
use super::AnyResult;
use super::config::render_only_config;
use super::display::{DisplayArgs, Shot, ShotView};
use super::render_loop::{RenderReport, render_loop};
use super::shared::{PHYSICS_HZ, REPEATABLE_FPS, Shared, handoffs, repeatable_steps};
use super::venue::{TireStart, Venue};

pub(crate) const MANIFEST: &str = "manifest.json";
const SPARE_FRAMES: f64 = 4.0;

pub(crate) fn command(action: &Action) -> AnyResult<()> {
    match action {
        Action::List(file) => {
            print!("{}", crate::fixtures::list_text(&crate::fixtures::load(file)?));
            Ok(())
        }
        Action::Run(batch) => run(batch),
    }
}

fn run(batch: &Batch) -> AnyResult<()> {
    let passes: &[(&str, PathBuf)] = &[("first", batch.out.clone()), ("second", batch.out.join("twice"))];
    let passes = if batch.twice { passes } else { &passes[..1] };
    let mut manifests = Vec::new();
    for (pass, dir) in passes {
        let mut scenes = Vec::new();
        let mut adapter = Value::Null;
        for scene in &batch.scenes {
            let shot_dir = dir.join(&scene.name);
            std::fs::create_dir_all(&shot_dir)?;
            println!("fixtures: {} ({pass} pass) -> {}", scene.name, shot_dir.display());
            let report = shoot(scene, &shot_dir)?;
            if adapter.is_null() {
                adapter = adapter_json(&report);
            }
            scenes.push(scene_json(scene, &shot_dir, &report)?);
        }
        let manifest = json!({
            "tool": "drive fixtures",
            "issue": "APE-339",
            "physics_hz": PHYSICS_HZ,
            "frames_per_simulated_second": REPEATABLE_FPS,
            "adapter": adapter,
            "scenes": scenes,
        });
        std::fs::write(dir.join(MANIFEST), serde_json::to_string_pretty(&manifest)?)?;
        println!("fixtures: {}", dir.join(MANIFEST).display());
        manifests.push(manifest);
    }
    if let [first, second] = manifests.as_slice() {
        let same = repeat_report(first, second, &batch.out, &batch.out.join("twice"))?;
        if !same {
            println!("fixtures: the two passes differ (see the lines above); GPU nondeterminism, or something that is not fixed yet");
        }
    }
    Ok(())
}

fn repeat_report(a: &Value, b: &Value, dir_a: &Path, dir_b: &Path) -> AnyResult<bool> {
    let mut all_same = true;
    let empty = Vec::new();
    for scene in a["scenes"].as_array().unwrap_or(&empty) {
        let name = scene["name"].as_str().unwrap_or_default();
        let other = b["scenes"].as_array().and_then(|s| s.iter().find(|x| x["name"] == name));
        for file in scene["files"].as_array().unwrap_or(&empty) {
            let path = file["file"].as_str().unwrap_or_default();
            let twin = other.and_then(|o| o["files"].as_array()?.iter().find(|f| f["file"] == path).cloned());
            let same = twin.as_ref().is_some_and(|t| t["sha256"] == file["sha256"]);
            let line = if same {
                "identical bit for bit".to_string()
            } else {
                let (pa, pb) = (dir_a.join(name).join(path), dir_b.join(name).join(path));
                match (std::fs::read(&pa), std::fs::read(&pb)) {
                    (Ok(x), Ok(y)) => {
                        let (mean, max, changed) = difference(&x, &y)?;
                        format!("differ: mean {mean:.3}, max {max} (of 255), {:.3} % of pixels", 100.0 * changed)
                    }
                    _ => "missing in one pass".to_string(),
                }
            };
            all_same &= same;
            println!("fixtures: {name}/{path} twice: {line}");
        }
    }
    Ok(all_same)
}

fn difference(a: &[u8], b: &[u8]) -> AnyResult<(f64, u16, f64)> {
    let (a, b) = (apex_render::decode_png(a)?, apex_render::decode_png(b)?);
    if (a.width, a.height, a.channels) != (b.width, b.height, b.channels) {
        return Err("the two shots differ in size".into());
    }
    let (mut sum, mut max, mut changed) = (0u64, 0u16, 0usize);
    for (pa, pb) in a.samples.chunks(a.channels).zip(b.samples.chunks(b.channels)) {
        let d = pa.iter().zip(pb).take(3).map(|(x, y)| x.abs_diff(*y)).max().unwrap_or(0);
        sum += u64::from(d);
        max = max.max(d);
        changed += usize::from(d > 0);
    }
    let n = (a.width * a.height).max(1) as f64;
    Ok((sum as f64 / n, max, changed as f64 / n))
}

fn adapter_json(r: &RenderReport) -> Value {
    match &r.adapter_info {
        Some(a) => json!({ "name": a.name, "vendor_id": format!("0x{:04x}", a.vendor_id), "device_id": format!("0x{:04x}", a.device_id), "driver": a.driver }),
        None => json!({ "name": r.adapter }),
    }
}

fn scene_json(scene: &Scene, dir: &Path, r: &RenderReport) -> AnyResult<Value> {
    let mut files = Vec::new();
    for d in scene.diagnostics()? {
        let name = format!("{}.png", d.name());
        let bytes = std::fs::read(dir.join(&name))?;
        files.push(json!({ "buffer": d.name(), "what": d.what(), "file": name, "sha256": apex_evidence::sha256::of_bytes(&bytes), "bytes": bytes.len() }));
    }
    let unavailable: Vec<Value> = apex_render::Diagnostic::UNAVAILABLE.iter().map(|(b, why)| json!({ "buffer": b, "why": why })).collect();
    Ok(json!({
        "name": scene.name,
        "about": scene.about,
        "track": scene.track,
        "car": scene.car,
        "at": { "s": scene.at.s, "offset": scene.at.offset, "steer_deg": scene.at.steer_deg },
        "camera": format!("{:?}", scene.camera),
        "clock": { "date": scene.clock.date, "time": scene.clock.time },
        "weather": { "clouds": scene.weather.clouds, "visibility_km": scene.weather.visibility_km, "rain": scene.weather.rain, "wetness": scene.weather.wetness },
        "settings": { "quality": r.quality, "textures": scene.settings.textures, "auto_exposure": scene.settings.auto_exposure, "msaa": r.msaa },
        "size": [r.size.0, r.size.1],
        "settle_s": scene.settle,
        "sun_elevation_deg": r.sun_elevation_deg,
        "frames": r.frames,
        "files": files,
        "unavailable": unavailable,
    }))
}

fn display_args(scene: &Scene, dir: &Path) -> AnyResult<DisplayArgs> {
    let w = &scene.weather;
    Ok(DisplayArgs {
        sound: crate::sound::SoundArgs { enabled: false, ..Default::default() },
        volume_set: true,
        quality: Some(Quality::parse(&scene.settings.quality)?),
        no_hud: true,
        no_auto_exposure: !scene.settings.auto_exposure,
        date: Some(scene.clock.date.clone()),
        time: Some(scene.clock.time.clone()),
        clouds: Some(w.clouds),
        visibility: Some(w.visibility_km),
        rain: Some(w.rain),
        size: Some((scene.size[0], scene.size[1])),
        shots: Some(dir.to_path_buf()),
        textures: Some(scene.settings.textures.clone()),
        repeatable: true,
        ..DisplayArgs::default()
    })
}

pub(crate) fn place(track: &Track, s: f64, offset: f64) -> (Vec3, f64) {
    let st = &track.stations()[track.station_index(s)];
    let p = st.centre + st.left * offset;
    let z = track.height(Vec3::new(p.x, p.y, p.z + 2.0));
    (Vec3::new(p.x, p.y, z), st.tangent.y.patan2(st.tangent.x))
}

pub(crate) fn track_camera(track: &Track, camera: &Camera) -> Option<apex_render::Camera> {
    let Camera::Track { s, offset, height, look_s, look_offset, look_height, fov_deg } = *camera else { return None };
    let (eye, _) = place(track, s, offset);
    let (look, _) = place(track, look_s, look_offset);
    let (eye, look) = (eye + Vec3::Z * height, look + Vec3::Z * look_height);
    let d = look - eye;
    let heading = d.y.patan2(d.x);
    let pitch = -d.z.patan2(d.x.phypot(d.y));
    let orientation = Quat::from_axis_angle(Vec3::Z, heading) * Quat::from_axis_angle(Vec3::Y, pitch);
    Some(apex_render::Camera { position: eye, orientation, vertical_fov: fov_deg.to_radians() })
}

fn view(scene: &Scene, track: &Track) -> ShotView {
    match scene.camera {
        Camera::Orbit { bearing_deg, distance, height, target } => {
            ShotView::Orbit { bearing: bearing_deg.to_radians(), distance, height, target: Vec3::new(target[0], target[1], target[2]) }
        }
        Camera::Cockpit => ShotView::Cockpit,
        Camera::Track { .. } => ShotView::Fixed(track_camera(track, &scene.camera).expect("a track camera")),
    }
}

fn shoot(scene: &Scene, dir: &Path) -> AnyResult<RenderReport> {
    let _gpu = apex_platform::gpu_lock::acquire("drive fixtures")?;
    let wet = (scene.weather.wetness > 0.0).then_some(scene.weather.wetness);
    let venue = Venue::open(Path::new("data"), &scene.car, Some(Some(&scene.track)), TireStart::default(), false, wet)?.refuel()?;
    let track = venue.track.clone().ok_or("a fixture needs a track")?;
    let display = display_args(scene, dir)?;
    let (spot, yaw) = place(&track, scene.at.s, scene.at.offset);
    let steer = scene.at.steer_deg.to_radians();
    let diagnostics = scene.diagnostics()?;
    let seconds = scene.settle + (diagnostics.len() as f64 + SPARE_FRAMES) / f64::from(REPEATABLE_FPS);
    let shared = Arc::new(Shared::default());
    let (mut to_render, from_physics) = handoffs();
    let physics = {
        let (venue, shared) = (venue.clone(), Arc::clone(&shared));
        thread::Builder::new().name("physics".into()).spawn(move || -> AnyResult<()> {
            let mut car = venue.new_car();
            car.place(spot.x, spot.y, yaw);
            let c = Controls { steering_wheel_angle: steer, throttle: 0.0, brake: 1.0, clutch: None };
            let mut out = CarOutput::default();
            let mut snap = Snapshot::of(&car, &out, &c, 0.0, &Snapshot::default());
            to_render.snapshot.publish(&snap);
            while !shared.rendering.load(Ordering::SeqCst) && !shared.stop.load(Ordering::SeqCst) {
                thread::sleep(Duration::from_millis(1));
            }
            let (dt, total) = (1.0 / f64::from(PHYSICS_HZ), repeatable_steps(seconds));
            let mut steps = 0u64;
            while !shared.stop.load(Ordering::SeqCst) && steps < total {
                let Some(wanted) = shared.wanted_steps(steps) else { break };
                while steps < wanted.min(total) {
                    out = car.step(&c, dt);
                    steps += 1;
                }
                snap = Snapshot::of(&car, &out, &c, steps as f64 * dt, &snap);
                to_render.snapshot.publish(&snap);
                shared.steps_done(steps);
            }
            Ok(())
        })?
    };
    let shot_view = view(scene, &track);
    let shots: Vec<Shot> = diagnostics
        .iter()
        .map(|&d| Shot { at: scene.settle, until: scene.settle, min_steer: 0.0, path: dir.join(format!("{}.png", d.name())), view: shot_view, wheel_left: false, diagnostic: d })
        .collect();
    let report = render_loop(&render_only_config(None), &venue, &shared, from_physics, &physics, &display, &shots, Some(seconds));
    shared.stop.store(true, Ordering::SeqCst);
    physics.join().map_err(|_| "the fixture's physics thread panicked")??;
    report
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_track_camera_stands_where_it_is_told_and_looks_at_its_target() {
        let track = Track::load(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data").as_path(), "tracks/zandvoort.toml").unwrap();
        let camera = Camera::Track { s: 300.0, offset: 20.0, height: 5.0, look_s: 258.0, look_offset: 0.0, look_height: 0.0, fov_deg: 50.0 };
        let c = track_camera(&track, &camera).unwrap();
        let (eye, _) = place(&track, 300.0, 20.0);
        let (look, _) = place(&track, 258.0, 0.0);
        assert!((c.position - (eye + Vec3::Z * 5.0)).length() < 1e-9);
        let forward = c.orientation.rotate(Vec3::X);
        let wanted = (look - c.position).try_normalize().unwrap();
        assert!(forward.dot(wanted) > 0.99999, "{forward:?} vs {wanted:?}");
        assert!((c.vertical_fov - 50f64.to_radians()).abs() < 1e-12);
        let at = track.locate(eye, None);
        assert!((at.s - 300.0).abs() < 1.0 && (at.offset - 20.0).abs() < 0.5, "{at:?}");
        assert!(track_camera(&track, &Camera::Cockpit).is_none());
    }
}
