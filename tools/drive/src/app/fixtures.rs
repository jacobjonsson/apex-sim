use apex_core::fmath::PortableMath;
use crate::fixtures::{Action, Batch, Camera, Roll, Scene, Sequence};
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
use super::display::{DisplayArgs, Hold, Shot, ShotView};
use super::render_loop::{RenderReport, render_loop};
use super::shared::{PHYSICS_HZ, REPEATABLE_FPS, REPEATABLE_FRAME_STEPS, Shared, handoffs, repeatable_steps};
use super::venue::{TireStart, Venue};

pub(crate) const MANIFEST: &str = "manifest.json";
const SPARE_FRAMES: f64 = 4.0;
const WARMUP_FRAMES: u64 = 8;
const ROLL_THROTTLE_PER_M_S: f64 = 0.5;
const ROLL_BRAKE_PER_M_S: f64 = 0.2;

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
    for scene in &batch.scenes {
        if let Some(q) = &scene.sequence {
            render_frames_apart(q).map_err(|e| format!("fixture {:?}: {e}", scene.name))?;
        }
    }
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
            let started = std::time::Instant::now();
            let (report, plan) = shoot(scene, &shot_dir, batch.model.as_deref())?;
            println!("fixtures: {} shot in {:.1} s ({} stills, {} sequence frames)", scene.name, started.elapsed().as_secs_f64(), plan.shots.len() - plan.frames.len(), plan.frames.len());
            if adapter.is_null() {
                adapter = adapter_json(&report);
            }
            scenes.push(scene_json(scene, &shot_dir, &report, &plan)?);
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

fn scene_json(scene: &Scene, dir: &Path, r: &RenderReport, plan: &Plan) -> AnyResult<Value> {
    let mut files = Vec::new();
    for d in scene.diagnostics()? {
        let name = format!("{}.png", d.name());
        let bytes = std::fs::read(dir.join(&name))?;
        files.push(json!({ "buffer": d.name(), "what": d.what(), "file": name, "sha256": apex_evidence::sha256::of_bytes(&bytes), "bytes": bytes.len() }));
    }
    for (k, f) in plan.frames.iter().enumerate() {
        let buffer = Sequence::frame_name(k);
        let name = format!("{buffer}.png");
        let bytes = std::fs::read(dir.join(&name))?;
        let what = format!("sequence frame {} of {}, the beauty picture at {:.3} s", k + 1, plan.frames.len(), f.t);
        files.push(json!({ "buffer": buffer, "what": what, "file": name, "sha256": apex_evidence::sha256::of_bytes(&bytes), "bytes": bytes.len(), "sequence_frame": k, "t_s": f.t, "render_frame": f.frame }));
    }
    let sequence = scene.sequence.map(|q| {
        let roll = q.roll.map(|r| json!({ "speed_m_s": r.speed, "steer_deg": r.steer_deg, "run_up_s": r.run_up, "from_step": plan.roll.map(|(step, _)| step) }));
        json!({ "frames": q.frames, "dt_s": q.dt, "speed_m_s": q.speed, "turn_deg_s": q.turn_deg_s, "roll": roll, "render_frames_apart": plan.every, "warmup_frames": WARMUP_FRAMES, "first_t_s": plan.frames.first().map(|f| f.t) })
    });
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
        "sequence": sequence,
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

fn place_between(track: &Track, s: f64, offset: f64) -> Vec3 {
    let stations = track.stations();
    let n = stations.len();
    let x = s.rem_euclid(track.length()) / track.length() * n as f64;
    let (i, f) = (x.floor() as usize % n, x - x.floor());
    let at = |k: usize| stations[k].centre + stations[k].left * offset;
    let p = at(i) * (1.0 - f) + at((i + 1) % n) * f;
    Vec3::new(p.x, p.y, track.height(Vec3::new(p.x, p.y, p.z + 2.0)))
}

pub(crate) fn track_camera(track: &Track, camera: &Camera) -> Option<apex_render::Camera> {
    let Camera::Track { s, offset, look_s, look_offset, .. } = *camera else { return None };
    aim(camera, place(track, s, offset).0, place(track, look_s, look_offset).0)
}

fn gliding_track_camera(track: &Track, camera: &Camera) -> Option<apex_render::Camera> {
    let Camera::Track { s, offset, look_s, look_offset, .. } = *camera else { return None };
    aim(camera, place_between(track, s, offset), place_between(track, look_s, look_offset))
}

fn aim(camera: &Camera, eye: Vec3, look: Vec3) -> Option<apex_render::Camera> {
    let Camera::Track { height, look_height, fov_deg, .. } = *camera else { return None };
    let (eye, look) = (eye + Vec3::Z * height, look + Vec3::Z * look_height);
    let d = look - eye;
    let heading = d.y.patan2(d.x);
    let pitch = -d.z.patan2(d.x.phypot(d.y));
    let orientation = Quat::from_axis_angle(Vec3::Z, heading) * Quat::from_axis_angle(Vec3::Y, pitch);
    Some(apex_render::Camera { position: eye, orientation, vertical_fov: fov_deg.to_radians() })
}

fn view(camera: &Camera, track: &Track) -> ShotView {
    match *camera {
        Camera::Orbit { bearing_deg, distance, height, target } => {
            ShotView::Orbit { bearing: bearing_deg.to_radians(), distance, height, target: Vec3::new(target[0], target[1], target[2]) }
        }
        Camera::Cockpit => ShotView::Cockpit,
        Camera::Track { .. } => ShotView::Fixed(track_camera(track, camera).expect("a track camera")),
    }
}

fn gliding_view(camera: &Camera, track: &Track) -> ShotView {
    match gliding_track_camera(track, camera) {
        Some(c) => ShotView::Fixed(c),
        None => view(camera, track),
    }
}

fn moved(camera: Camera, q: &Sequence, t: f64) -> Camera {
    match camera {
        Camera::Track { s, offset, height, look_s, look_offset, look_height, fov_deg } => {
            Camera::Track { s: s + q.speed * t, offset, height, look_s: look_s + q.speed * t, look_offset, look_height, fov_deg }
        }
        Camera::Orbit { bearing_deg, distance, height, target } => Camera::Orbit { bearing_deg: bearing_deg + q.turn_deg_s * t, distance, height, target },
        Camera::Cockpit => Camera::Cockpit,
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct FrameAt {
    pub(crate) frame: u64,
    pub(crate) t: f64,
}

pub(crate) struct Plan {
    pub(crate) shots: Vec<Shot>,
    pub(crate) hold: Hold,
    pub(crate) seconds: f64,
    pub(crate) frames: Vec<FrameAt>,
    pub(crate) every: u64,
    pub(crate) roll: Option<(u64, Roll)>,
}

fn controls(parked: &Controls, roll: Option<(u64, Roll)>, step: u64, forward: f64) -> Controls {
    match roll {
        Some((from, r)) if step >= from => {
            let short = r.speed - forward;
            Controls { steering_wheel_angle: r.steer_deg.to_radians(), throttle: (ROLL_THROTTLE_PER_M_S * short).clamp(0.0, 1.0), brake: (-ROLL_BRAKE_PER_M_S * short).clamp(0.0, 1.0), clutch: None }
        }
        _ => *parked,
    }
}

fn frame_time() -> f64 {
    1.0 / f64::from(REPEATABLE_FPS)
}

pub(crate) fn render_frames_apart(q: &Sequence) -> Result<u64, String> {
    let every = (q.dt * f64::from(REPEATABLE_FPS)).round();
    if every < 1.0 || (every * frame_time() - q.dt).abs() > 1e-9 {
        return Err(format!("a sequence's dt {} s is not a whole number of the repeatable clock's {:.0} ms frames", q.dt, 1e3 * frame_time()));
    }
    Ok(every as u64)
}

pub(crate) fn plan(scene: &Scene, track: &Track, dir: &Path) -> AnyResult<Plan> {
    let diagnostics = scene.diagnostics()?;
    let still_view = view(&scene.camera, track);
    let mut shots: Vec<Shot> = diagnostics
        .iter()
        .map(|&d| Shot { at: scene.settle, until: scene.settle, min_steer: 0.0, path: dir.join(format!("{}.png", d.name())), view: still_view, wheel_left: false, diagnostic: d })
        .collect();
    let mut seconds = scene.settle + (diagnostics.len() as f64 + SPARE_FRAMES) / f64::from(REPEATABLE_FPS);
    let Some(q) = &scene.sequence else { return Ok(Plan { shots, hold: Hold::default(), seconds, frames: Vec::new(), every: 0, roll: None }) };
    let ft = frame_time();
    let every = render_frames_apart(q)?;
    let after_stills = (scene.settle / ft).ceil() as u64 + diagnostics.len() as u64 + 1;
    let run_up = q.roll.map_or(0, |r| (r.run_up / ft).round() as u64);
    let roll = q.roll.map(|r| (after_stills * REPEATABLE_FRAME_STEPS, r));
    let first = after_stills + run_up + WARMUP_FRAMES;
    let from = first - WARMUP_FRAMES;
    let last = first + (q.frames as u64 - 1) * every;
    let views: Vec<ShotView> = (from..=last).map(|f| gliding_view(&moved(scene.camera, q, (f as f64 - first as f64) * ft), track)).collect();
    let mut frames = Vec::with_capacity(q.frames);
    for k in 0..q.frames {
        let f = first + k as u64 * every;
        let at = (f as f64 - 0.5) * ft;
        let path = dir.join(format!("{}.png", Sequence::frame_name(k)));
        shots.push(Shot { at, until: at, min_steer: 0.0, path, view: views[(f - from) as usize], wheel_left: false, diagnostic: apex_render::Diagnostic::Beauty });
        frames.push(FrameAt { frame: f, t: f as f64 * ft });
    }
    seconds = seconds.max((last as f64 + SPARE_FRAMES) * ft);
    Ok(Plan { shots, hold: Hold { from_frame: from, views }, seconds, frames, every, roll })
}

fn shoot(scene: &Scene, dir: &Path, model: Option<&str>) -> AnyResult<(RenderReport, Plan)> {
    let _gpu = apex_platform::gpu_lock::acquire("drive fixtures")?;
    let wet = (scene.weather.wetness > 0.0).then_some(scene.weather.wetness);
    let venue = Venue::open(Path::new("data"), &scene.car, Some(Some(&scene.track)), TireStart::default(), false, wet)?.refuel()?;
    let track = venue.track.clone().ok_or("a fixture needs a track")?;
    let mut plan = plan(scene, &track, dir)?;
    let display = DisplayArgs { hold: std::mem::take(&mut plan.hold), model: model.map(str::to_string), ..display_args(scene, dir)? };
    let (spot, yaw) = place(&track, scene.at.s, scene.at.offset);
    let steer = scene.at.steer_deg.to_radians();
    let (seconds, roll) = (plan.seconds, plan.roll);
    let worn = scene.wear;
    let shared = Arc::new(Shared::default());
    let (mut to_render, from_physics) = handoffs();
    let physics = {
        let (venue, shared) = (venue.clone(), Arc::clone(&shared));
        thread::Builder::new().name("physics".into()).spawn(move || -> AnyResult<()> {
            let mut car = venue.new_car();
            car.place(spot.x, spot.y, yaw);
            let parked = Controls { steering_wheel_angle: steer, throttle: 0.0, brake: 1.0, clutch: None };
            let mut c = parked;
            let mut out = CarOutput::default();
            let mut wear = worn.map_or(crate::wear::Wear::default(), crate::wear::Wear::worn);
            let mut snap = Snapshot { wear, ..Snapshot::of(&car, &out, &c, 0.0, &Snapshot::default()) };
            to_render.snapshot.publish(&snap);
            while !shared.rendering.load(Ordering::SeqCst) && !shared.stop.load(Ordering::SeqCst) {
                thread::sleep(Duration::from_millis(1));
            }
            let (dt, total) = (1.0 / f64::from(PHYSICS_HZ), repeatable_steps(seconds));
            let mut steps = 0u64;
            while !shared.stop.load(Ordering::SeqCst) && steps < total {
                let Some(wanted) = shared.wanted_steps(steps) else { break };
                while steps < wanted.min(total) {
                    if let Some((from, r)) = roll
                        && from == steps
                    {
                        car.set_speed(r.speed);
                    }
                    c = controls(&parked, roll, steps, car.body_velocity().x);
                    out = car.step(&c, dt);
                    wear = wear.grown(&crate::wear::Exposure::of(&car, &out, dt));
                    steps += 1;
                }
                snap = Snapshot { wear, ..Snapshot::of(&car, &out, &c, steps as f64 * dt, &snap) };
                to_render.snapshot.publish(&snap);
                shared.steps_done(steps);
            }
            Ok(())
        })?
    };
    let report = render_loop(&render_only_config(None), &venue, &shared, from_physics, &physics, &display, &plan.shots, Some(seconds));
    shared.stop.store(true, Ordering::SeqCst);
    physics.join().map_err(|_| "the fixture's physics thread panicked")??;
    Ok((report?, plan))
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

    fn eye(v: ShotView) -> Vec3 {
        match v {
            ShotView::Fixed(c) => c.position,
            _ => panic!("a track camera's view"),
        }
    }

    #[test]
    fn a_sequence_is_shot_after_the_stills_on_frames_its_moving_camera_holds() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let track = Track::load(root.join("data").as_path(), "tracks/zandvoort.toml").unwrap();
        let scenes = crate::fixtures::load(&root.join(crate::fixtures::DEFAULT_FILE)).unwrap();
        let scene = scenes.iter().find(|s| s.sequence.is_some_and(|q| q.speed != 0.0)).unwrap();
        let q = scene.sequence.unwrap();
        let p = plan(scene, &track, Path::new("x")).unwrap();
        let stills = scene.diagnostics().unwrap().len();
        assert_eq!((p.shots.len(), p.frames.len()), (stills + q.frames, q.frames));
        assert_eq!(p.every, (q.dt * f64::from(REPEATABLE_FPS)).round() as u64);
        let ft = frame_time();
        assert!(p.hold.from_frame as f64 * ft > scene.settle + stills as f64 * ft, "the moving camera starts after the stills");
        assert!(p.seconds * f64::from(REPEATABLE_FPS) >= p.frames.last().unwrap().frame as f64 + 1.0, "the run outlasts the last frame");
        for (k, (shot, f)) in p.shots[stills..].iter().zip(&p.frames).enumerate() {
            assert!(shot.at < f.frame as f64 * ft && shot.at > (f.frame - 1) as f64 * ft, "frame {k} is taken on its own render frame");
            assert_eq!(eye(shot.view), eye(p.hold.view(f.frame).unwrap()), "the shot sees what the held camera sees");
            assert!(shot.path.ends_with(format!("frame_{k:02}.png")));
        }
        let travelled = (eye(p.shots.last().unwrap().view) - eye(p.shots[stills].view)).length();
        let wanted = q.speed * (q.frames - 1) as f64 * q.dt;
        assert!((travelled - wanted).abs() < 0.05 * wanted, "{travelled} m against {wanted} m");
        for w in p.hold.views.windows(2) {
            let step = (eye(w[1]) - eye(w[0])).length();
            assert!((step - q.speed * ft).abs() < 0.1 * q.speed * ft, "the camera glides, {step} m a frame");
        }
        assert!(p.hold.view(p.hold.from_frame - 1).is_none() && p.hold.view(p.frames.last().unwrap().frame + 1).is_none());
        assert!(render_frames_apart(&Sequence { dt: 0.03, ..q }).is_err(), "30 ms is not a whole number of 4 ms frames");
        assert!(p.roll.is_none(), "the car stays parked unless the sequence rolls it");
        let rolling = scenes.iter().find(|s| s.sequence.is_some_and(|q| q.roll.is_some())).unwrap();
        let r = rolling.sequence.and_then(|q| q.roll).unwrap();
        let p = plan(rolling, &track, Path::new("x")).unwrap();
        let (from, _) = p.roll.unwrap();
        let stills = rolling.diagnostics().unwrap().len();
        assert!(p.shots[..stills].iter().all(|s| s.at < from as f64 / f64::from(PHYSICS_HZ)), "the stills are of the car parked");
        let run_up = (p.hold.from_frame * REPEATABLE_FRAME_STEPS - from) as f64 / f64::from(PHYSICS_HZ);
        assert!((run_up - r.run_up).abs() < 1e-9, "{run_up} s of run-up");
        let parked = Controls { steering_wheel_angle: 0.1, throttle: 0.0, brake: 1.0, clutch: None };
        assert_eq!(controls(&parked, p.roll, from - 1, 0.0), parked);
        let slow = controls(&parked, p.roll, from, r.speed - 1.0);
        assert!(slow.throttle > 0.0 && slow.brake == 0.0 && slow.steering_wheel_angle == r.steer_deg.to_radians());
        let fast = controls(&parked, p.roll, from + 10, r.speed + 1.0);
        assert!(fast.throttle == 0.0 && fast.brake > 0.0);
        let still = scenes.iter().find(|s| s.sequence.is_none()).unwrap();
        let p = plan(still, &track, Path::new("x")).unwrap();
        assert!(p.frames.is_empty() && p.hold.views.is_empty());
        assert_eq!(p.seconds, still.settle + (still.diagnostics().unwrap().len() as f64 + SPARE_FRAMES) / f64::from(REPEATABLE_FPS), "the stills keep their clock");
    }
}
