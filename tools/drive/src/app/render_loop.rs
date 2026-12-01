use apex_core::fmath::PortableMath;
use apex_core::math::Vec3;
use apex_core::latency::{self, Histogram, Measured, PresentLog, RefreshEstimate};
use apex_core::{profile, profile_frame, profile_scope};
use apex_platform::console;
use crate::hud;
use crate::car_model::{CarMeshes, CarModel};
use crate::cockpit::CockpitMeshes;
use crate::head::Head;
use crate::effects::WheelEffects;
use crate::scene::{self, CarShape, Snapshot};
use crate::scenery::{SceneryMeshes, Season, StartLights};
use crate::surface;
use crate::sound;
use crate::test_scene;
use apex_platform::window::{Window, keys};
use apex_render::{DrawStats, Effects, GpuTimes, Overlay, RenderOptions, Renderer, SCENE_GROUPS, Scene, SceneProfile, Weather, encode_png};
use apex_render::PresentTiming;
use apex_render::sun::DateTime;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::thread;
use std::time::Instant;
use super::config::{ControlsConfig, DEFAULT_YEAR, Place};
use super::display::{DisplayArgs, SPARKS_BEHIND, SPARKS_SHOT, Shot, ShotView, frame_screens};
use super::AnyResult;
use super::shared::{REPEATABLE_FPS, RenderIn, Shared, lockstep_steps, repeatable_steps};
use super::step_meter::{FrameAllocations, FrameMeter};
use super::venue::Venue;
use super::video::Recorder;

fn print_scene_profile(p: &SceneProfile, size: (u32, u32)) {
    let screen = f64::from(size.0) * f64::from(size.1) * 1e-6;
    let total: f64 = p.group_ms.iter().sum();
    let counted = p.group_pixels_m.iter().any(|&m| m > 0.0);
    println!("gpu scene by group ({} frames, {:.3} ms in all{}):", p.frames, total, if counted { "; pixels shaded per frame, per screen pixel" } else { "" });
    for (k, name) in SCENE_GROUPS.iter().enumerate() {
        let (ms, mpx) = (p.group_ms[k], p.group_pixels_m[k]);
        print!("  {name:<9} {ms:.3} ms {:>4.1} %", 100.0 * ms / total.max(1e-9));
        if counted {
            print!("  {mpx:6.2} M px  {:.2} x screen", mpx / screen);
        }
        println!();
    }
}

#[derive(Debug)]
pub(crate) struct RenderReport {
    pub(crate) fps: f64,
    pub(crate) photon: PhotonMeter,
    pub(crate) gpu: Option<GpuTimes>,
    pub(crate) scene_profile: Option<SceneProfile>,
    pub(crate) draws: DrawStats,
    pub(crate) cpu_ms: (f64, f64),
    pub(crate) cpu_split: CpuSplit,
    pub(crate) other_processes_cpu: Option<f64>,
    pub(crate) size: (u32, u32),
    pub(crate) sun_elevation_deg: f64,
    pub(crate) stretches: Vec<Stretch>,
    pub(crate) frames: u64,
    pub(crate) quality: &'static str,
    pub(crate) adapter: Option<String>,
    pub(crate) adapter_info: Option<apex_render::AdapterInfo>,
    pub(crate) msaa: u32,
    pub(crate) audio: Option<apex_platform::audio::AudioStats>,
    pub(crate) timing: super::summary::RunTiming,
    pub(crate) allocations: Option<FrameAllocations>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct CpuSplit {
    pub(crate) gpu_wait_p99: f64,
    pub(crate) present_p99: f64,
    pub(crate) work_p50: f64,
    pub(crate) work_p99: f64,
    pub(crate) on_cpu_p99: f64,
    pub(crate) off_cpu_p99: f64,
    pub(crate) probe_ms: Option<f64>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct FrameSplit {
    gpu_wait: f32,
    present: f32,
    work: f32,
    on_cpu: f32,
    off_cpu: f32,
}

impl FrameSplit {
    fn of(wall: f32, waits: apex_render::FrameWaits, on_cpu: Option<f32>) -> Self {
        let ms = |d: std::time::Duration| (d.as_secs_f64() * 1e3) as f32;
        let (gpu_wait, present) = (ms(waits.gpu_fence), ms(waits.present));
        let work = (wall - gpu_wait - present).max(0.0);
        let on_cpu = on_cpu.unwrap_or(work);
        Self { gpu_wait, present, work, on_cpu, off_cpu: (work - on_cpu).max(0.0) }
    }
}

impl CpuSplit {
    fn of(frames: &mut [FrameSplit], probe_ms: Option<f64>) -> Self {
        let mut at = |field: fn(&FrameSplit) -> f32, q: f64| {
            frames.sort_by(|a, b| field(a).total_cmp(&field(b)));
            frames.get(((frames.len().max(1) - 1) as f64 * q).round() as usize).map_or(0.0, |f| f64::from(field(f)))
        };
        Self {
            gpu_wait_p99: at(|f| f.gpu_wait, 0.99),
            present_p99: at(|f| f.present, 0.99),
            work_p50: at(|f| f.work, 0.5),
            work_p99: at(|f| f.work, 0.99),
            on_cpu_p99: at(|f| f.on_cpu, 0.99),
            off_cpu_p99: at(|f| f.off_cpu, 0.99),
            probe_ms,
        }
    }
}

const PROBE_STEPS: u64 = 400_000;
const PROBE_TRIES: usize = 9;

pub(crate) fn cpu_probe_ms() -> f64 {
    (0..PROBE_TRIES)
        .map(|_| {
            let t = Instant::now();
            let mut x = std::hint::black_box(0x9E37_79B9_7F4A_7C15u64);
            for k in 0..PROBE_STEPS {
                x = (x ^ (x >> 29)).wrapping_mul(0xBF58_476D_1CE4_E5B9).wrapping_add(k);
            }
            std::hint::black_box(x);
            t.elapsed().as_secs_f64() * 1e3
        })
        .fold(f64::INFINITY, f64::min)
}

pub(crate) const STRETCH: f64 = 2.0;

#[derive(Debug, Clone, Copy)]
pub(crate) struct Stretch {
    pub(crate) t: [f64; 2],
    pub(crate) s: [f64; 2],
    pub(crate) frames: u64,
    pub(crate) frame_ms: f64,
    pub(crate) shadow_ms: f64,
    pub(crate) cascade_ms: [f64; 3],
    pub(crate) scene_ms: f64,
}

impl Stretch {
    fn between(t: [f64; 2], s: [f64; 2], a: &GpuTimes, b: &GpuTimes) -> Option<Self> {
        let frames = b.frames.checked_sub(a.frames).filter(|&n| n > 0)?;
        let n = frames as f64;
        let mean = |f: fn(&GpuTimes) -> f64| (f(b) * b.frames as f64 - f(a) * a.frames as f64) / n;
        let cascade = |k: usize| (b.cascade_ms[k] * b.frames as f64 - a.cascade_ms[k] * a.frames as f64) / n;
        Some(Self {
            t,
            s,
            frames,
            frame_ms: mean(|g| g.frame_ms),
            shadow_ms: mean(|g| g.shadow_ms),
            cascade_ms: [cascade(0), cascade(1), cascade(2)],
            scene_ms: mean(|g| g.scene_ms),
        })
    }
}

#[derive(Debug, Default)]
pub(crate) struct PhotonMeter {
    log: PresentLog,
    refresh: RefreshEstimate,
    input_to_present: Histogram,
    present_to_vblank: Histogram,
    input_to_vblank: Histogram,
    frames: u64,
}

impl PhotonMeter {
    fn presented(&mut self, present_id: Option<u32>, input_stamp: u64, timing: Option<PresentTiming>) {
        let presented = latency::now();
        self.frames += 1;
        self.input_to_present.record_between(input_stamp, presented);
        if let Some(id) = present_id {
            self.log.presented(id, input_stamp, presented);
        }
        if let Some(t) = timing {
            let ago = u64::try_from(t.displayed_ago.as_nanos()).unwrap_or(u64::MAX);
            let vblank = latency::now().saturating_sub(ago).max(1);
            self.refresh.update(t.sync_refresh_count, vblank);
            if let Some(d) = self.log.displayed(t.present_count, vblank) {
                if let Some(x) = d.present_to_vblank {
                    self.present_to_vblank.record(x);
                }
                if let Some(x) = d.input_to_vblank {
                    self.input_to_vblank.record(x);
                }
            }
        }
    }

    pub(crate) fn measured(&self) -> Vec<Measured> {
        let mut rows = vec![Measured::targeted(latency::INPUT_TO_PRESENT, self.input_to_present.summary())];
        if let Some(refresh) = self.refresh.period() {
            rows.push(Measured::targeted(latency::input_to_vblank(refresh), self.input_to_vblank.summary()));
            rows.push(Measured::untargeted("present -> vblank", self.present_to_vblank.summary()));
        }
        rows
    }

    pub(crate) fn print(&self) {
        println!("latency, input to photon ({} frames):", self.frames);
        println!("  {}", latency::INPUT_TO_PRESENT.report(&self.input_to_present.summary()));
        match self.refresh.period() {
            Some(refresh) => {
                let vblank = self.input_to_vblank.summary();
                println!("  {}", latency::input_to_vblank(refresh).report(&vblank));
                println!(
                    "       {:<22} {}   [refresh {:.2} ms, {:.0} Hz; {} of {} frames matched]",
                    "present -> vblank",
                    self.present_to_vblank.summary(),
                    refresh.as_secs_f64() * 1e3,
                    1.0 / refresh.as_secs_f64(),
                    vblank.count,
                    self.frames
                );
            }
            None => println!("  n/a  input -> vblank: no DXGI frame statistics (try fullscreen, F11)"),
        }
        println!("       (photon = vblank + scanout to the row + the monitor's processing: measure on the rig)");
    }
}


#[allow(clippy::too_many_arguments)]
pub(crate) fn render_loop(
    cfg: &ControlsConfig,
    venue: &Venue,
    shared: &Shared,
    from_physics: RenderIn,
    physics_thread: &thread::JoinHandle<impl Send>,
    args: &DisplayArgs,
    shots: &[Shot],
    preview_seconds: Option<f64>,
) -> AnyResult<RenderReport> {
    let display = args.apply(cfg.display.clone());
    let mut recorder = Recorder::new(&args.record)?;
    let triple = if display.triple_screen.enabled { Some(display.triple_screen.geometry()?) } else { None };
    let (ww, wh) = args.size.unwrap_or((1600, 900));
    let mut window = Window::new("apex-sim", ww, wh)?;
    window.set_fullscreen_spans_all_monitors(triple.is_some() && display.triple_screen.span_all_monitors);
    let (w, h) = window.client_size();
    let options = RenderOptions { count_scene_pixels: args.count_pixels, ..display.render_options() };
    let preset = display.preset();
    let startup = Instant::now();
    let textures = (args.textures.as_deref() != Some("none")).then(|| {
        let root = args.textures.clone();
        thread::spawn(move || crate::textures::surface_textures(root.as_deref().map(Path::new)))
    });
    let place = Place::of(Path::new("data"), venue.track_id.as_deref())?;
    let (sky, from) = display.sky.settings(&place)?;
    let mut renderer = Renderer::with_sky(window.hwnd(), w, h, &options, &sky)?;
    let renderer_new = startup.elapsed().as_secs_f64();
    println!("startup: Renderer::new: {}", renderer.startup_steps());
    let (mut track_upload, mut scenery_build, mut scenery_upload) = (0.0, 0.0, 0.0);
    let wetness = venue.track.as_ref().map_or(venue.wet.unwrap_or(0.0), |t| t.conditions().wetness);
    let weather = Weather { wetness: wetness as f32, rain: display.sky.rain as f32 };
    println!(
        "sky: sun {:.1} deg up at bearing {:.0} deg ({from}), {:.0} % cloud, {:.0} km visibility{}; track {}, rain {:.2}",
        sky.sun_elevation.to_degrees(),
        (sky.sun_bearing.to_degrees() - place.true_north_deg).rem_euclid(360.0),
        100.0 * sky.cloud_cover,
        sky.visibility / 1000.0,
        if sky.sun_elevation < 0.0 { "; the sun is down (night is not modelled: the sky goes dark)" } else { "" },
        if wetness > 0.0 { format!("wetness {wetness:.2}") } else { "dry".into() },
        display.sky.rain
    );
    let sound_args = if args.volume_set { args.sound } else { sound::SoundArgs { volume: cfg.audio.volume as f32, ..args.sound } };
    let RenderIn { snapshot: mut snapshots, sound: sound_frames } = from_physics;
    let audio = sound::start_output(sound_frames, sound_args, &venue.def.params.sound);
    println!(
        "display: {} quality: MSAA {}x, shadows {}, AO {}, wet reflections {}, {}x anisotropic, scenery detail {:.2}, car detail {:.2}; HUD {}, auto exposure {}, {}",
        display.quality.name(),
        renderer.msaa_samples(),
        if renderer.shadows() { format!("on ({} texels)", renderer.shadow_map_size()) } else { "off".into() },
        if renderer.ambient_occlusion() { "on" } else { "off" },
        if renderer.reflections() { "on" } else { "off" },
        options.anisotropy,
        options.detail_distance,
        preset.car_detail,
        if display.hud { "on" } else { "off" },
        if renderer.auto_exposure().is_some() { "on" } else { "off" },
        match &triple {
            Some(t) => format!(
                "triple screen ({:.0} deg wide; centre screen {:.0} deg tall at 16:9, {:.0} deg up to {:.0} deg down)",
                t.horizontal_fov(16.0 / 9.0).to_degrees(),
                2.0 * (0.5 * t.screen_width / (16.0 / 9.0) / t.distance).patan().to_degrees(),
                ((0.5 * t.screen_width / (16.0 / 9.0) - t.eye_height) / t.distance).patan().to_degrees(),
                ((0.5 * t.screen_width / (16.0 / 9.0) + t.eye_height) / t.distance).patan().to_degrees()
            ),
            None => format!("single screen, {:.0} deg vertical FOV", cfg.vertical_fov_deg),
        }
    );
    let mut skid_marks = None;
    let mut track_maps = None;
    let boxes = match &venue.track {
        Some(track) => {
            let meshes = scene::track_meshes(track);
            let uploading = Instant::now();
            renderer.add_static_meshes(&meshes)?;
            track_upload = uploading.elapsed().as_secs_f64();
            let (shared_track, def, packer) = (Arc::clone(track), venue.def.clone(), renderer.packer());
            let cover = match &venue.track_file {
                Some(f) => apex_track::Scenery::load_ground(Path::new("data"), f, &apex_track::Scenery::load_file(Path::new("data"), f)?)?,
                None => None,
            };
            let (tx, rx) = std::sync::mpsc::channel();
            thread::Builder::new().name("track maps".into()).spawn(move || {
                let built = Instant::now();
                let (ground, rubber) = surface::track_maps(&shared_track, &def, cover.as_ref());
                let packed = ground.as_ref().map(|m| packer.pack_ground_map(m)).transpose().and_then(|g| Ok((g, packer.pack_track_map(&rubber)?)));
                let _ = tx.send((packed, built.elapsed()));
            })?;
            track_maps = Some(rx);
            let (front, rear) = (venue.def.front_tire.structure.tread_width, venue.def.rear_tire.structure.tread_width);
            skid_marks = Some(surface::SkidMarks::new([front, front, rear, rear]));
            Vec::new()
        }
        None => scene::proving_ground(),
    };
    let scenery = match &venue.track {
        Some(track) => {
            let built = Instant::now();
            let file = match &venue.track_file {
                Some(f) => apex_track::Scenery::load_file(Path::new("data"), f)?,
                None => apex_track::scenery::SceneryFile::default(),
            };
            let season = DateTime::parse(&display.sky.date, &display.sky.time, DEFAULT_YEAR)
                .map_or_else(|_| Season::default(), |t| Season::new(t.month, t.day, place.location[0]));
            let mut placed = apex_track::Scenery::build(track, &file);
            if let Some(f) = &venue.track_file {
                placed = placed.with_far(Path::new("data"), f, &file)?;
            }
            let meshes = SceneryMeshes::build(track, placed, season);
            scenery_build = built.elapsed().as_secs_f64();
            let uploading = Instant::now();
            renderer.add_static_meshes(&meshes.statics)?;
            renderer.set_ground_level(meshes.horizon.plane_level());
            scenery_upload = uploading.elapsed().as_secs_f64();
            let sc = &meshes.scenery;
            println!(
                "scenery: {} trees ({}), {} buildings, {} grandstands, {} barriers ({:.1} km), {} marshal posts, {} braking boards{}{}: {} static meshes, {:.2} M triangles over all levels of detail, built in {:.0} ms",
                sc.trees.len(),
                if sc.measured_trees { "LiDAR" } else { "placed" },
                sc.buildings.len(),
                sc.grandstands.len(),
                sc.barriers.len(),
                sc.barriers.iter().map(|b| b.points.windows(2).map(|w| (w[1] - w[0]).length()).sum::<f64>()).sum::<f64>() / 1e3,
                sc.marshal_posts.len(),
                sc.brake_boards.len(),
                if sc.pits.is_some() { ", pits" } else { "" },
                if sc.gantry.is_some() { ", start gantry" } else { "" },
                meshes.statics.len(),
                meshes.triangles as f64 / 1e6,
                built.elapsed().as_secs_f64() * 1e3
            );
            let far = &meshes.horizon;
            let hedges = format!("{} hedgerows, {} trees", far.hedgerows.len(), far.hedgerows.iter().map(|g| g.trees.len()).sum::<usize>() + far.trees.len());
            let land = match &far.measured {
                Some(m) => {
                    let e = m.extent();
                    let treed = m.land.canopy.iter().filter(|&&c| c > 0.0).count() as f64 / m.land.canopy.len() as f64;
                    let roads: f64 = m.land.roads.iter().map(|r| r.line.windows(2).map(|s| (s[1][0] - s[0][0]).phypot(s[1][1] - s[0][1])).sum::<f64>()).sum();
                    format!(
                        "measured, {:.1} x {:.1} km at {} m ({:.0} % under trees), {hedges}, {} buildings, {:.0} km of major roads, the plane beyond at {:.0} m",
                        (e[2] - e[0]) / 1e3,
                        (e[3] - e[1]) / 1e3,
                        m.land.cell,
                        100.0 * treed,
                        m.land.buildings.len(),
                        roads / 1e3,
                        m.level
                    )
                }
                None => {
                    let woods = far.fields.iter().filter(|f| f.land == apex_track::horizon::Land::Wood).count();
                    format!("{} fields ({woods} woods), {hedges} out to {:.0} km", far.fields.len(), apex_track::horizon::RADIUS / 1e3)
                }
            };
            println!("far land: {land}; the season: day {:.0}, leaves {:.0} %", season.day, 100.0 * season.leaf());
            let lamp = renderer.add_mesh(&SceneryMeshes::lamp_mesh())?;
            Some((meshes, lamp))
        }
        None => None,
    };
    let scenery_cameras = match (&scenery, &venue.track) {
        (Some((m, _)), Some(track)) => m.cameras(track, cfg.vertical_fov_deg.to_radians()),
        _ => Vec::new(),
    };
    let mut new_marks = Vec::with_capacity(4);
    let test_scene = if args.test_scene {
        Some(test_scene::TestScene::new(&mut renderer, test_scene::anchor(venue.track.as_deref()))?)
    } else {
        None
    };
    let car_started = Instant::now();
    let mut model = CarModel::new(&venue.def)?;
    match args.model.as_deref() {
        Some("none") => model.visual = None,
        Some(file) => model.visual = Some(PathBuf::from(file)),
        None => {}
    }
    let mut wheel_effects = WheelEffects::new([model.radius[0], model.radius[0], model.radius[1], model.radius[1]], display.quality, cfg.vertical_fov_deg.to_radians());
    let mut car = CarMeshes::new(&mut renderer, model, 1)?;
    let body = car.body();
    let shape = CarShape::new(&venue.def, car.eye(), car.mirror_face(), car.steering_wheel());
    car.set_rain_light(wetness > 0.0 || display.sky.rain > 0.0);
    let cockpit = CockpitMeshes::new(&mut renderer, &body, venue.def.params.engine.rev_limit_rpm, venue.def.params.mass.cg_height, venue.def.params.gearbox.ratios.len(), venue.def.params.gearbox.shift, Some(car.cockpit_layers()))?;
    let car_done = car_started.elapsed().as_secs_f64();
    let textures_started = Instant::now();
    if let Some(job) = textures
        && let Some(t) = job.join().map_err(|_| "loading the texture sets panicked")?
    {
        renderer.set_surface_textures(t)?;
    }
    println!(
        "startup: Renderer::new {:.0} ms, track surfaces uploaded in {:.0} ms, scenery built in {:.0} ms and uploaded in {:.0} ms, car and cockpit {:.0} ms, texture sets waited for {:.0} ms; {:.0} ms in all",
        renderer_new * 1e3,
        track_upload * 1e3,
        scenery_build * 1e3,
        scenery_upload * 1e3,
        car_done * 1e3,
        textures_started.elapsed().as_secs_f64() * 1e3,
        startup.elapsed().as_secs_f64() * 1e3
    );
    let mut meshes = Vec::new();
    let mut cpu_ms: Vec<f32> = Vec::with_capacity(MAX_CPU_FRAMES);
    let mut split_ms: Vec<FrameSplit> = Vec::with_capacity(MAX_CPU_FRAMES);
    let cycle_rate = apex_platform::cpu_load::thread_cycles_per_second();
    let probe_before = cpu_probe_ms();
    let mut shot_cpu_ms: Vec<f32> = Vec::new();
    let fov = cfg.vertical_fov_deg.to_radians();
    let (mut chase, mut tv) = match args.camera.as_deref() {
        Some("chase") => (true, false),
        Some("tv") => (true, true),
        _ => (false, false),
    };
    let mut tv_cameras = venue.track.as_ref().map(|t| crate::tv::TvCameras::new(t));
    let mut chase_from = preview_seconds.map(|s| 0.5 * s).filter(|_| recorder.is_none());
    let mut head = Head::new(display.head_movement);
    let start = Instant::now();
    let cpu_clock = apex_platform::cpu_load::CpuClock::now();
    shared.rendering.store(true, Ordering::SeqCst);
    let mut overlay = Overlay::new();
    let mut hud_text = String::with_capacity(64);
    let mut taken = vec![false; shots.len()];
    let mut pending_shot: Option<&Shot> = None;
    let mut photon = PhotonMeter::default();
    let mut stretches = Vec::new();
    let mut stretch_from: Option<(f64, f64, GpuTimes)> = None;
    let mut lap_hint = None;
    let mut shutter = 1.0 / 240.0;
    let mut last_frame: Option<Instant> = None;
    let lockstep = preview_seconds.filter(|_| args.repeatable).map(repeatable_steps);
    let fps = recorder.as_ref().map_or(REPEATABLE_FPS, Recorder::fps);
    let frame_time = 1.0 / f64::from(fps);
    let mut frame = 0u64;
    if lockstep.is_some() {
        shutter = frame_time;
        renderer.set_fixed_frame_time(Some(frame_time));
        println!(
            "repeatable: physics in lockstep with the frames, {:.0} frames per simulated second; shots on simulated time",
            1.0 / frame_time
        );
    }

    profile::thread_name("render");
    let mut frame_meter = FrameMeter::on_this_thread();
    'frames: loop {
        profile_frame!();
        profile_scope!("render frame");
        frame_meter.begin();
        let maps_waiting = track_maps.is_some();
        if !window.pump() || console::stop_requested() {
            break;
        }
        let wanted = lockstep.map(|total| lockstep_steps(frame, fps).min(total));
        let elapsed = if lockstep.is_some() { frame as f64 * frame_time } else { start.elapsed().as_secs_f64() };
        let finished = physics_thread.is_finished()
            || lockstep.is_some_and(|total| lockstep_steps(frame, fps) >= total)
            || recorder.as_ref().is_some_and(|r| r.past(elapsed));
        let held = args.hold.view(frame);
        frame += 1;
        if let Some(w) = wanted {
            shared.want_steps(w);
        }
        if finished && pending_shot.is_none() && taken.iter().all(|&t| t) {
            break;
        }
        for key in window.take_keys() {
            match key {
                keys::ESCAPE => break 'frames,
                keys::F11 => window.toggle_fullscreen()?,
                keys::C => {
                    (chase, tv) = match (chase, tv) {
                        (false, _) => (true, false),
                        (true, false) if tv_cameras.is_some() => (true, true),
                        _ => (false, false),
                    };
                }
                keys::P => {
                    let paused = !shared.paused.fetch_xor(true, Ordering::SeqCst);
                    println!("{}", if paused { "-- paused --" } else { "-- going on --" });
                }
                keys::F5 => shared.restart.store(true, Ordering::SeqCst),
                keys::R => shared.reset.store(true, Ordering::SeqCst),
                keys::S => shared.start.store(true, Ordering::SeqCst),
                keys::UP => {
                    shared.shift_up.fetch_add(1, Ordering::SeqCst);
                }
                keys::DOWN => {
                    shared.shift_down.fetch_add(1, Ordering::SeqCst);
                }
                _ => {}
            }
        }
        if chase_from.is_some_and(|t| elapsed >= t) {
            chase_from = None;
            chase = !chase;
        }
        if let Some((w, h)) = window.take_resize()
            && recorder.is_none()
        {
            renderer.resize(w, h)?;
        }
        {
            profile_scope!("wait for swapchain");
            renderer.wait_for_frame();
        }
        if lockstep.is_some() {
            shared.wait_for_steps(|| physics_thread.is_finished())?;
        }
        let cpu_start = Instant::now();
        let cycles_start = apex_platform::cpu_load::ThreadCycles::now();
        let maps = match &track_maps {
            Some(rx) if lockstep.is_some() => rx.recv().ok(),
            Some(rx) => rx.try_recv().ok(),
            None => None,
        };
        if let Some((packed, took)) = maps {
            let (ground, rubber) = packed?;
            if let Some(map) = ground {
                renderer.set_packed_ground_map(map);
            }
            renderer.set_packed_track_map(rubber);
            track_maps = None;
            println!("track surface: ground and rubber maps built in {:.0} ms", took.as_secs_f64() * 1e3);
        }
        let snap = Snapshot { number: 1, ..*snapshots.read() };
        if let (Some(marks), Some(track)) = (&mut skid_marks, &venue.track) {
            new_marks.clear();
            marks.update(track, &snap.wheels, &mut new_marks);
            renderer.add_decals(&new_marks);
        }
        let now = Instant::now();
        if let Some(t) = last_frame.replace(now)
            && lockstep.is_none()
        {
            shutter += 0.1 * ((now - t).as_secs_f64().clamp(1.0 / 480.0, 1.0 / 30.0) - shutter);
        }
        let head_pose = head.update(&snap);
        let mut camera = match (&mut tv_cameras, tv) {
            (Some(cams), true) => cams.camera(venue.track.as_deref().expect("TV cameras on a track"), snap.position),
            _ if chase => shape.chase_camera(&snap, fov),
            _ => shape.cockpit_camera(&snap, fov, head_pose),
        };
        meshes.clear();
        if let Some(t) = &test_scene {
            meshes.extend(t.instances(if lockstep.is_some() { elapsed } else { start.elapsed().as_secs_f64() }));
        }
        if let Some((sc, lamp)) = &scenery {
            let lights = if preview_seconds.is_some() { StartLights::sequence(elapsed - 1.0) } else { StartLights::default() };
            sc.light_instances(*lamp, lights, &mut meshes);
        }
        let car_from = meshes.len();
        car.instances(&snap, shutter, &mut meshes);
        let mirrors = car.mirrors(&snap);
        cockpit.instances(&snap, car.cockpit(), &mut meshes);
        let (w, h) = renderer.size();
        overlay.clear();
        if display.hud {
            let (x0, hw) = if triple.is_some() { (w as f32 / 3.0, w as f32 / 3.0) } else { (0.0, w as f32) };
            hud::build(&mut overlay, &mut hud_text, &snap.hud, x0, hw, h as f32);
        }
        for (i, s) in shots.iter().enumerate() {
            if let ShotView::Scenery(name) = s.view
                && !scenery_cameras.iter().any(|c| c.0 == name)
            {
                taken[i] = true;
            }
        }
        if pending_shot.is_none()
            && let Some(i) = (0..shots.len()).find(|&i| {
                let s = &shots[i];
                let ready = match s.view {
                    ShotView::Sparks { .. } => wheel_effects.sparks_behind(&snap, SPARKS_BEHIND) >= SPARKS_SHOT,
                    _ => s.steered(&snap),
                };
                !taken[i] && (finished || (elapsed >= s.at && (ready || elapsed >= s.until)))
            })
        {
            renderer.request_screenshot();
            pending_shot = Some(&shots[i]);
            taken[i] = true;
        }
        let capture = pending_shot.is_none() && recorder.as_ref().is_some_and(|r| r.wants(elapsed));
        if capture {
            renderer.request_capture();
        }
        let view = pending_shot.map(|s| s.view).or(held);
        let screens = frame_screens(triple, view, f64::from(w) / 3.0 / f64::from(h));
        if let Some(c) = view.and_then(|v| v.camera(&shape, &snap, fov, renderer.sun(), head_pose)) {
            camera = c;
        }
        if let Some(&Shot { view: ShotView::Scenery(name), .. }) = pending_shot
            && let Some((_, c)) = scenery_cameras.iter().find(|c| c.0 == name)
        {
            camera = *c;
        }
        if let Some(angle) = pending_shot.and_then(|s| s.view.posed()) {
            meshes.truncate(car_from);
            let posed = Snapshot { steering_wheel_angle: angle, ..snap };
            car.instances(&posed, shutter, &mut meshes);
            cockpit.instances(&posed, car.cockpit(), &mut meshes);
        }
        wheel_effects.update(venue.track.as_deref(), wetness, &snap, &camera);

        let visor = view.map_or(!chase, |v| v.visor() || (matches!(v, ShotView::Live) && !chase));
        let moving = view.is_none_or(|v| v.moves_with_the_car());
        profile_scope!("render submit");
        renderer.set_diagnostic(pending_shot.map_or(apex_render::Diagnostic::Beauty, |s| s.diagnostic));
        let driver_snap = match pending_shot.and_then(|s| s.view.posed()) {
            Some(angle) => Snapshot { steering_wheel_angle: angle, ..snap },
            None => snap,
        };
        let driver = car.pose_driver(&driver_snap);
        renderer.render(&Scene {
            camera,
            boxes: &boxes,
            meshes: &meshes,
            skins: driver.as_slice(),
            paved_ground: venue.track.is_none(),
            screens: screens.as_ref().map_or(&[], |s| s.as_slice()),
            overlay: &overlay,
            shadow_focus: Some(snap.position),
            effects: Effects {
                weather,
                time: snap.time,
                camera_velocity: if moving { snap.velocity } else { Vec3::ZERO },
                visor,
                particles: wheel_effects.particles(),
                mirrors: &mirrors,
            },
        })?;
        let cpu = (cpu_start.elapsed().as_secs_f64() * 1e3) as f32;
        let on_cpu = cycles_start.zip(apex_platform::cpu_load::ThreadCycles::now()).zip(cycle_rate).map(|((a, b), r)| (b.since(&a) as f64 / r * 1e3) as f32);
        let shot_frame = capture || pending_shot.is_some();
        match pending_shot {
            _ if capture => shot_cpu_ms.push(cpu),
            None if cpu_ms.len() < MAX_CPU_FRAMES => {
                cpu_ms.push(cpu);
                split_ms.push(FrameSplit::of(cpu, renderer.last_waits(), on_cpu));
            }
            Some(_) => shot_cpu_ms.push(cpu),
            None => {}
        }
        if pending_shot.is_none() {
            photon.presented(renderer.last_present_id(), snap.input_stamp, renderer.present_timing());
        }
        if args.lap
            && let Some(g) = renderer.gpu_means()
        {
            let s = venue.track.as_ref().map_or(0.0, |t| {
                let at = t.locate(snap.position, lap_hint);
                lap_hint = Some(at.index);
                at.s
            });
            match &stretch_from {
                Some((t0, ..)) if elapsed - t0 < STRETCH => {}
                Some((t0, s0, g0)) => {
                    stretches.extend(Stretch::between([*t0, elapsed], [*s0, s], g0, &g));
                    stretch_from = Some((elapsed, s, g));
                }
                None => stretch_from = Some((elapsed, s, g)),
            }
        }
        if capture && let Some(r) = &mut recorder {
            let img = renderer.take_screenshot()?.ok_or("recording: a frame was not captured")?;
            r.push(elapsed, img)?;
        }
        if let Some(shot) = pending_shot.take() {
            match renderer.take_screenshot()? {
                Some(img) => {
                    fs::write(&shot.path, encode_png(img.width, img.height, &img.rgba))?;
                    let (x, y) = (snap.orientation.rotate(Vec3::X), snap.orientation.rotate(Vec3::Y));
                    let w = &snap.wheels;
                    println!(
                        "screenshot: {} ({}x{}): steering wheel {:+.0} deg, {:.0} rpm, steer {:+.1}/{:+.1} deg, nose down {:+.2} deg, rolled right {:+.2} deg, travel FL {:+.0} FR {:+.0} RL {:+.0} RR {:+.0} mm",
                        shot.path.display(),
                        img.width,
                        img.height,
                        snap.steering_wheel_angle.to_degrees(),
                        snap.rpm,
                        w[0].steer.to_degrees(),
                        w[1].steer.to_degrees(),
                        -x.z.pasin().to_degrees(),
                        y.z.pasin().to_degrees(),
                        w[0].travel * 1e3,
                        w[1].travel * 1e3,
                        w[2].travel * 1e3,
                        w[3].travel * 1e3,
                    );
                }
                None => {
                    renderer.request_screenshot();
                    pending_shot = Some(shot);
                }
            }
        }
        frame_meter.end(elapsed < 1.0 || (maps_waiting && track_maps.is_none()), shot_frame);
    }
    if let Some(r) = recorder {
        r.finish()?;
    }
    sound::print_stats(audio.as_ref());
    let gpu = renderer.gpu_times();
    if let Some(g) = gpu {
        println!(
            "gpu: {:.3} ms per frame: shadows {:.3}, mirrors {:.3}, scene {:.3}, effects {:.3}, depth {:.3}, AO {:.3}, SSR {:.3}, post {:.3} ms (mean of {} frames shown, timestamps); frame p50 {:.3}, p99 {:.3}, max {:.3} ms",
            g.frame_ms, g.shadow_ms, g.mirror_ms, g.scene_ms, g.effects_ms, g.depth_ms, g.ao_ms, g.ssr_ms, g.post_ms, g.frames, g.frame_p50_ms, g.frame_p99_ms, g.frame_max_ms
        );
        if g.screenshot_frames > 0 {
            println!(
                "gpu: {} screenshot frames left out: {:.3} ms mean, {:.3} max (with the copy to the CPU)",
                g.screenshot_frames, g.screenshot_frame_ms, g.screenshot_frame_max_ms
            );
        }
    }
    if let Some(p) = renderer.scene_profile() {
        print_scene_profile(&p, renderer.size());
    }
    let draws = renderer.draw_stats();
    println!(
        "draws: {:.0} per frame ({:.0} into the shadow map), {:.2} M triangles ({:.2} M shadow); {:.1} kB per frame into upload buffers",
        draws.draws,
        draws.shadow_draws,
        draws.triangles / 1e6,
        draws.shadow_triangles / 1e6,
        draws.upload_bytes / 1024.0
    );
    if draws.shadow_draws > 0.0 {
        let ms = gpu.map_or([0.0; 3], |g| g.cascade_ms);
        let line: Vec<String> = (0..3)
            .map(|k| format!("{:.3} ms, {:.0} draws, {:.2} M tris", ms[k], draws.cascade_draws[k], draws.cascade_triangles[k] / 1e6))
            .collect();
        println!("shadow cascades (car, track, circuit): {}", line.join("; "));
    }
    let other_processes_cpu = cpu_clock.zip(apex_platform::cpu_load::CpuClock::now()).and_then(|(from, to)| to.other_processes_share_since(&from));
    cpu_ms.sort_by(f32::total_cmp);
    let pct = |q: f64| cpu_ms.get(((cpu_ms.len().max(1) - 1) as f64 * q).round() as usize).map_or(0.0, |&v| f64::from(v));
    let cpu = (pct(0.5), pct(0.99));
    let probe_ms = Some(probe_before.max(cpu_probe_ms())).filter(|p| p.is_finite());
    let cpu_split = CpuSplit::of(&mut split_ms, probe_ms);
    println!("cpu: render thread p50 {:.3} ms, p99 {:.3} ms per frame (scene, instances, recording, submit)", cpu.0, cpu.1);
    println!(
        "cpu: of which waiting on the GPU's frame fence p99 {:.3} ms, in Present p99 {:.3} ms; the thread's own work p50 {:.3} ms, p99 {:.3} ms: on the CPU p99 {:.3} ms, off it (preempted) p99 {:.3} ms; CPU probe {:.3} ms",
        cpu_split.gpu_wait_p99,
        cpu_split.present_p99,
        cpu_split.work_p50,
        cpu_split.work_p99,
        cpu_split.on_cpu_p99,
        cpu_split.off_cpu_p99,
        probe_ms.unwrap_or(f64::NAN)
    );
    if let Some(share) = other_processes_cpu {
        println!("cpu: other processes used {:.1} % of the machine during the run", share * 100.0);
    }
    if !shot_cpu_ms.is_empty() {
        println!(
            "cpu: {} screenshot frames left out: {:.3} ms mean, {:.3} max",
            shot_cpu_ms.len(),
            shot_cpu_ms.iter().map(|&v| f64::from(v)).sum::<f64>() / shot_cpu_ms.len() as f64,
            shot_cpu_ms.iter().fold(0.0f32, |a, &b| a.max(b))
        );
    }
    frame_meter.print();

    if wheel_effects.peak() > 0 {
        println!("particles: at most {} alive at once (budget {:.0})", wheel_effects.peak(), crate::effects::BUDGET);
        if wheel_effects.peak_sparks() > 0 {
            println!("sparks (APE-236): at most {} in the air at once", wheel_effects.peak_sparks());
        }
    }
    match renderer.auto_exposure() {
        Some(a) => match (a.mean_key(), a.range()) {
            (Some(key), Some((lo, hi))) => println!(
                "exposure: {:.2} at the end ({:+.1} stops from midday), {:.2} .. {:.2} over the run; scene key {:.2} mean (log2 luminance; midday {:.2})",
                a.exposure(),
                (a.exposure() / apex_render::exposure::BASE_EXPOSURE).plog2(),
                lo,
                hi,
                key,
                apex_render::exposure::REFERENCE_KEY
            ),
            _ => println!("exposure: auto, not measured yet ({:.2})", a.exposure()),
        },
        None => println!("exposure: fixed {:.2}", renderer.exposure()),
    }
    if renderer.decal_count() > 0 {
        println!("skid marks: {} pieces", renderer.decal_count());
    }
    Ok(RenderReport {
        fps: renderer.frames() as f64 / start.elapsed().as_secs_f64(),
        photon,
        gpu,
        scene_profile: renderer.scene_profile(),
        draws,
        cpu_ms: cpu,
        cpu_split,
        other_processes_cpu,
        size: renderer.size(),
        sun_elevation_deg: sky.sun_elevation.to_degrees(),
        stretches,
        frames: renderer.frames(),
        quality: display.quality.name(),
        adapter: renderer.adapter_name(),
        adapter_info: renderer.adapter_info(),
        msaa: renderer.msaa_samples(),
        audio: audio.as_ref().map(|a| a.stats()),
        timing: super::summary::RunTiming::default(),
        allocations: frame_meter.allocations(),
    })
}

const MAX_CPU_FRAMES: usize = 1 << 20;

#[cfg(test)]
mod photon_tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn photon_meter_matches_frames_without_statistics() {
        let mut m = PhotonMeter::default();
        let input = latency::now();
        m.presented(Some(1), input, None);
        assert_eq!(m.frames, 1);
        assert_eq!(m.input_to_present.count(), 1);
        assert_eq!(m.input_to_vblank.count(), 0);
        let t = PresentTiming { present_count: 1, sync_refresh_count: 10, displayed_ago: Duration::ZERO };
        m.presented(Some(2), latency::now(), Some(t));
        assert_eq!(m.input_to_vblank.count(), 1);
        assert!(m.input_to_vblank.summary().p50 >= m.present_to_vblank.summary().p50);
    }
}
