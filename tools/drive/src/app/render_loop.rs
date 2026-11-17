//! The render thread's loop (window, renderer, keys, shots) and its
//! frame and latency reports.

use apex_core::math::Vec3;
use apex_core::latency::{self, Histogram, Measured, PresentLog, RefreshEstimate};
use apex_core::{profile, profile_frame, profile_scope};
use apex_platform::console;
use crate::hud::{self, HudData};
use crate::car_model::{CarMeshes, CarModel, Lod};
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
use std::path::Path;
use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::thread;
use std::time::Instant;
use super::config::{ControlsConfig, DEFAULT_YEAR, Place};
use super::display::{DisplayArgs, SPARKS_BEHIND, SPARKS_SHOT, Shot, ShotView, frame_screens};
use super::AnyResult;
use super::shared::{REPEATABLE_FPS, Shared, lockstep_steps, repeatable_steps};
use super::venue::Venue;
use super::video::Recorder;

/// The scene pass per draw group: each group's GPU time per frame over
/// all views, and with `--count-pixels` the pixels it shades.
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

/// What the render loop measured.
#[derive(Debug)]
pub(crate) struct RenderReport {
    pub(crate) fps: f64,
    pub(crate) photon: PhotonMeter,
    /// GPU time per frame and per pass (None without timestamps).
    pub(crate) gpu: Option<GpuTimes>,
    /// The scene pass per draw group (None without timestamps).
    pub(crate) scene_profile: Option<SceneProfile>,
    pub(crate) draws: DrawStats,
    /// The render thread's time per frame, from the swapchain's go to
    /// the frame submitted [ms]: median, 99th percentile.
    pub(crate) cpu_ms: (f64, f64),
    /// Cars on the track, the driven one's included, and the others
    /// drawn per frame at each level of detail (mean): full, mid, far.
    pub(crate) field: usize,
    pub(crate) field_lods: [f64; 3],
    /// The window's size [px].
    pub(crate) size: (u32, u32),
    /// The sun's elevation [deg].
    pub(crate) sun_elevation_deg: f64,
    /// The run in stretches of [`STRETCH`] (`bench --lap`; else none).
    pub(crate) stretches: Vec<Stretch>,
    /// For `--summary`: frames presented, the quality preset, the GPU's
    /// name, the audio thread's counters (None without sound) and what
    /// the preview timed off this thread (filled in by the preview).
    pub(crate) frames: u64,
    pub(crate) quality: &'static str,
    pub(crate) adapter: Option<String>,
    pub(crate) audio: Option<apex_platform::audio::AudioStats>,
    pub(crate) timing: super::summary::RunTiming,
}

/// `bench --lap` times its runs in stretches this long [s].
pub(crate) const STRETCH: f64 = 2.0;

/// A stretch of a run (`bench --lap`, APE-144): when, where on the
/// lap, and the GPU's mean time per frame over its frames shown.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Stretch {
    /// Seconds into the run at its start and end.
    pub(crate) t: [f64; 2],
    /// Distance along the lap at its start and end [m].
    pub(crate) s: [f64; 2],
    pub(crate) frames: u64,
    pub(crate) frame_ms: f64,
    pub(crate) shadow_ms: f64,
    pub(crate) cascade_ms: [f64; 3],
    pub(crate) scene_ms: f64,
}

impl Stretch {
    /// From the renderer's running means at its start (`a`) and end
    /// (`b`); None if no frame came back in between.
    fn between(t: [f64; 2], s: [f64; 2], a: &GpuTimes, b: &GpuTimes) -> Option<Self> {
        let frames = b.frames.checked_sub(a.frames).filter(|&n| n > 0)?;
        let n = frames as f64;
        // Means times frames are sums (the shadow pass's and its
        // cascades' are over the frames that drew them: all of them,
        // with shadows on).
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

/// Input to photon, measured on the render thread: each frame carries
/// the input stamp of the physics snapshot it drew; DXGI's frame
/// statistics say at which vblank each presented frame was shown.
/// What happens after the vblank (scanout down to a given row, the
/// monitor's own processing, pixel response) needs a camera or photodiode.
#[derive(Debug, Default)]
pub(crate) struct PhotonMeter {
    log: PresentLog,
    refresh: RefreshEstimate,
    input_to_present: Histogram,
    present_to_vblank: Histogram,
    input_to_vblank: Histogram,
    /// Frames presented.
    frames: u64,
}

impl PhotonMeter {
    /// Frame presented (`render` returned) drawing state with `input_stamp`.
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

    /// The summary file's rows (input -> vblank only once the refresh
    /// period is known: its target depends on it).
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

/// The numbers of the cars in the field as last published.
fn field_numbers(shared: &Shared) -> Vec<u32> {
    shared.field.lock().map(|f| f.iter().map(|s| s.number).collect()).unwrap_or_default()
}

/// The car to follow after `now` (by number), next up or down the
/// numbers of `own` and `others`, round the ends.
pub(crate) fn next_followed(own: u32, others: Vec<u32>, now: u32, up: bool) -> u32 {
    let mut all = others;
    all.push(own);
    all.sort_unstable();
    all.dedup();
    let now = if now == 0 { own } else { now };
    let i = all.iter().position(|&n| n == now).unwrap_or(0);
    let n = all.len();
    all[if up { (i + 1) % n } else { (i + n - 1) % n }]
}

/// The HUD for a followed car: what its snapshot tells (no lap
/// times or pedals: those are the recorded car's).
fn followed_hud(s: &Snapshot) -> HudData {
    HudData {
        speed_kmh: s.orientation.inverse_rotate(s.velocity).x * 3.6,
        gear: s.gear,
        rpm: s.rpm,
        rev_limit: s.rev_limit,
        steering_deg: s.steering_wheel_angle.to_degrees(),
        ..HudData::default()
    }
}

/// Main thread: window, renderer, keys. Returns the average frame rate.
/// `shots`: PNG screenshots to take. `preview_seconds`: the preview's
/// run, which shows the start sequence a second in and turns to the
/// chase camera halfway, both on this loop's clock: the one the shots
/// are timed on. The physics clock starts about a second earlier (the
/// scenery and track maps build in between), so a switch timed there
/// beat the cockpit shot due just before it (APE-112).
pub(crate) fn render_loop(
    cfg: &ControlsConfig,
    venue: &Venue,
    shared: &Shared,
    physics_thread: &thread::JoinHandle<impl Send>,
    args: &DisplayArgs,
    shots: &[Shot],
    preview_seconds: Option<f64>,
) -> AnyResult<RenderReport> {
    let display = args.apply(cfg.display.clone());
    // `preview --video`/`--frames` (APE-352): ffmpeg found and the
    // folders made before the run, not after it.
    let mut recorder = Recorder::new(&args.record)?;
    let triple = if display.triple_screen.enabled { Some(display.triple_screen.geometry()?) } else { None };
    let (ww, wh) = args.size.unwrap_or((1600, 900));
    let mut window = Window::new("apex-sim", ww, wh)?;
    window.set_fullscreen_spans_all_monitors(triple.is_some() && display.triple_screen.span_all_monitors);
    let (w, h) = window.client_size();
    let options = RenderOptions { count_scene_pixels: args.count_pixels, ..display.render_options() };
    let preset = display.preset();
    // Startup times [s]: the renderer, the track's surfaces uploaded,
    // the scenery built and uploaded, the car and cockpit, the wait for
    // the texture sets.
    let startup = Instant::now();
    // The photo-scanned texture sets (when there are any) are decoded
    // and mipped on a thread while the renderer starts and the scenery
    // is built: about 1.5 s for the four sets, which held up startup
    // (APE-93).
    let textures = (args.textures.as_deref() != Some("none")).then(|| {
        let root = args.textures.clone();
        thread::spawn(move || crate::textures::surface_textures(root.as_deref().map(Path::new)))
    });
    // The track's sky is worked out and uploaded while the renderer
    // starts.
    let place = Place::of(Path::new("data"), venue.track_id.as_deref())?;
    let (sky, from) = display.sky.settings(&place)?;
    let mut renderer = Renderer::with_sky(window.hwnd(), w, h, &options, &sky)?;
    let renderer_new = startup.elapsed().as_secs_f64();
    println!("startup: Renderer::new: {}", renderer.startup_steps());
    let (mut track_upload, mut scenery_build, mut scenery_upload) = (0.0, 0.0, 0.0);
    // The weather: the track's water (the physics' wetness; the proving
    // ground's from --wet) and the rain.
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
    // Sound lives as long as the window; dropping it stops the stream.
    // The config's volume unless --volume set one.
    let sound_args = if args.volume_set { args.sound } else { sound::SoundArgs { volume: cfg.audio.volume as f32, ..args.sound } };
    let audio = sound::start_output(Arc::clone(&shared.sound), Arc::clone(&shared.field_sound), sound_args);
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
                2.0 * (0.5 * t.screen_width / (16.0 / 9.0) / t.distance).atan().to_degrees(),
                ((0.5 * t.screen_width / (16.0 / 9.0) - t.eye_height) / t.distance).atan().to_degrees(),
                ((0.5 * t.screen_width / (16.0 / 9.0) + t.eye_height) / t.distance).atan().to_degrees()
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
            // The ground and rubber maps take a while on a long track
            // (the racing line): built alongside and uploaded there,
            // laid when ready.
            let (shared_track, def, packer) = (Arc::clone(track), venue.def.clone(), renderer.packer());
            // The ground's cover the scenery file names (APE-359).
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
    // The scenery round the track: placed and measured (see
    // `apex_track::scenery`), baked into static meshes.
    let scenery = match &venue.track {
        Some(track) => {
            let built = Instant::now();
            let file = match &venue.track_file {
                Some(f) => apex_track::Scenery::load_file(Path::new("data"), f)?,
                None => apex_track::scenery::SceneryFile::default(),
            };
            // The trees as they are on the sky's date (midsummer if
            // it does not parse; the sky has said why already).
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
                    let roads: f64 = m.land.roads.iter().map(|r| r.line.windows(2).map(|s| (s[1][0] - s[0][0]).hypot(s[1][1] - s[0][1])).sum::<f64>()).sum();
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
    let mut new_marks = Vec::new();
    let test_scene = if args.test_scene {
        Some(test_scene::TestScene::new(&mut renderer, test_scene::anchor(venue.track.as_deref()))?)
    } else {
        None
    };
    let car_started = Instant::now();
    let model = CarModel::new(&venue.def);
    let mut wheel_effects = WheelEffects::new([model.radius[0], model.radius[0], model.radius[1], model.radius[1]], display.quality);
    // Every car's race number in the field (APE-25).
    let mut car = CarMeshes::new(&mut renderer, model, venue.field as u32)?;
    // Seen from the eye the car is drawn with (a model's own, APE-192).
    let shape = CarShape::new(&venue.def).with_view(car.eye(), car.mirror_face());
    // Rain lights on in the wet.
    car.set_rain_light(wetness > 0.0 || display.sky.rain > 0.0);
    let cockpit = CockpitMeshes::new(&mut renderer, venue.def.params.engine.rev_limit_rpm, venue.def.params.mass.cg_height, venue.def.params.gearbox.ratios.len(), Some(car.cockpit_layers()))?;
    let car_done = car_started.elapsed().as_secs_f64();
    // The texture sets, decoded meanwhile: the time still waited for them.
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
    // The other cars on the track (`--field`, APE-24), as physics
    // publishes them.
    let field_cars = venue.field;
    if let (None, Some(n)) = (&venue.track, args.field)
        && n > 1
    {
        println!("field: only on a track; the proving ground has the one car");
    }
    if field_cars > 1 {
        println!("field: {field_cars} cars from a staggered grid, this car in slot {} (simulated, robots driving)", venue.grid_slot.map_or(1, |k| k + 1));
    }
    let mut ghosts: Vec<Snapshot> = Vec::with_capacity(field_cars);
    let mut lod_counts = [0u64; 3];
    let mut cpu_ms: Vec<f32> = Vec::new();
    let mut shot_cpu_ms: Vec<f32> = Vec::new();
    let fov = cfg.vertical_fov_deg.to_radians();
    // The TV cameras (APE-42): an outside view, so `chase` stays set.
    let (mut chase, mut tv) = match args.camera.as_deref() {
        Some("chase") => (true, false),
        Some("tv") => (true, true),
        _ => (false, false),
    };
    let mut tv_cameras = venue.track.as_ref().map(|t| crate::tv::TvCameras::new(t));
    // Not while recording: the camera stays as `--camera` puts it.
    let mut chase_from = preview_seconds.map(|s| 0.5 * s).filter(|_| recorder.is_none());
    let mut head = Head::new(display.head_movement);
    let start = Instant::now();
    shared.rendering.store(true, Ordering::SeqCst);
    let mut overlay = Overlay::new();
    let mut taken = vec![false; shots.len()];
    let mut pending_shot: Option<&Shot> = None;
    let mut photon = PhotonMeter::default();
    // `bench --lap`: the run in stretches, and where the current one
    // began (seconds in, lap distance, the GPU's running means).
    let mut stretches = Vec::new();
    let mut stretch_from: Option<(f64, f64, GpuTimes)> = None;
    let mut lap_hint = None;
    // How long a frame is seen [s], for the spokes' blur: the time
    // between frames, smoothed.
    let mut shutter = 1.0 / 240.0;
    let mut last_frame: Option<Instant> = None;
    // `preview --repeatable` (APE-148): the run's physics steps, frame
    // k showing the car after k * REPEATABLE_FRAME_STEPS of them and
    // this loop's clock simulated time, so the shots (timed on it) and
    // everything that moves with time (the spokes' blur, the spray,
    // rain, the exposure adapting) come out the same every run. A
    // recording's frames are the video's, 1/60 s apart (`--fps`).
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
    'frames: loop {
        profile_frame!();
        profile_scope!("render frame");
        if !window.pump() || console::stop_requested() {
            break;
        }
        // When the run is over, any shot still waiting (its corner never
        // came, or its time had not come when physics stopped) is taken
        // before leaving. In lockstep, the run is over once a frame has
        // asked for its last step.
        let wanted = lockstep.map(|total| lockstep_steps(frame, fps).min(total));
        let elapsed = if lockstep.is_some() { frame as f64 * frame_time } else { start.elapsed().as_secs_f64() };
        let finished = physics_thread.is_finished()
            || lockstep.is_some_and(|total| lockstep_steps(frame, fps) >= total)
            || recorder.as_ref().is_some_and(|r| r.past(elapsed));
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
                // Cockpit, chase, TV (on a track), cockpit.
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
                keys::LEFT | keys::RIGHT if shared.can_follow.load(Ordering::SeqCst) => {
                    let follow = next_followed(venue.number(), field_numbers(shared), shared.follow.load(Ordering::SeqCst), key == keys::RIGHT);
                    shared.follow.store(follow, Ordering::SeqCst);
                    println!("following #{follow}");
                }
                _ => {}
            }
        }
        // The preview's second half from the chase camera.
        if chase_from.is_some_and(|t| elapsed >= t) {
            chase_from = None;
            chase = !chase;
        }
        // A recording keeps its frame size.
        if let Some((w, h)) = window.take_resize()
            && recorder.is_none()
        {
            renderer.resize(w, h)?;
        }
        // Wait for the swapchain first, then take the newest physics
        // state: taken before the wait, it was up to a refresh old by
        // the time the frame was drawn (input -> present 5.0 ms at
        // 240 Hz in `drive preview`, now 1.3 ms).
        {
            profile_scope!("wait for swapchain");
            renderer.wait_for_frame();
        }
        if lockstep.is_some() {
            shared.wait_for_steps(|| physics_thread.is_finished())?;
        }
        let cpu_start = Instant::now();
        // In lockstep the first frame waits for the maps: laid a few
        // frames in, by when they were ready, they lit those frames
        // differently from run to run (the exposure carried it on).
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
        let mut snap = Snapshot { number: venue.number(), ..*shared.snapshot.lock().map_err(|_| "snapshot lock poisoned")? };
        // The other cars; following one of them (a replay), it is the
        // car in view and the recorded car one of the others.
        if field_cars > 1 {
            if let Ok(f) = shared.field.lock() {
                ghosts.clear();
                ghosts.extend_from_slice(&f);
            }
            let follow = shared.follow.load(Ordering::SeqCst);
            if let Some(k) = ghosts.iter().position(|g| g.number == follow && follow != snap.number) {
                let own = snap;
                snap = ghosts[k];
                snap.hud = followed_hud(&snap);
                ghosts[k] = own;
            }
        }
        if let (Some(marks), Some(track)) = (&mut skid_marks, &venue.track) {
            new_marks.clear();
            marks.update(track, &snap.wheels, &mut new_marks);
            renderer.add_decals(&new_marks);
        }
        // In lockstep a frame is seen for its fixed step.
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
            // A race's own lights; else the preview runs the start
            // sequence once, a second in.
            let lights = match snap.hud.race {
                Some(r) => r.lights,
                None if preview_seconds.is_some() => StartLights::sequence(elapsed - 1.0),
                None => StartLights::default(),
            };
            sc.light_instances(*lamp, lights, &mut meshes);
        }
        let car_from = meshes.len();
        car.instances(&snap, shutter, &mut meshes);
        let mirrors = car.mirrors(&snap);
        if car.draws_cockpit() {
            cockpit.instances(&snap, &mut meshes);
        }
        let (w, h) = renderer.size();
        overlay.clear();
        if display.hud {
            let (x0, hw) = if triple.is_some() { (w as f32 / 3.0, w as f32 / 3.0) } else { (0.0, w as f32) };
            hud::build(&mut overlay, &snap.hud, x0, hw, h as f32);
        }
        // A scenery view this track does not have is skipped.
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
        // A video frame: the live view, copied out and shown.
        let capture = pending_shot.is_none() && recorder.as_ref().is_some_and(|r| r.wants(elapsed));
        if capture {
            renderer.request_capture();
        }
        // Triple screens: each third of the window is one monitor (not
        // for a shot from its own camera, see `frame_screens`).
        let screens = frame_screens(triple, pending_shot.map(|s| s.view), f64::from(w) / 3.0 / f64::from(h));
        // A shot from a fixed camera: this one frame is drawn from it.
        if let Some(c) = pending_shot.and_then(|s| s.view.camera(&shape, &snap, fov, renderer.sun(), head_pose)) {
            camera = c;
        }
        if let Some(&Shot { view: ShotView::Scenery(name), .. }) = pending_shot
            && let Some((_, c)) = scenery_cameras.iter().find(|c| c.0 == name)
        {
            camera = *c;
        }
        // A posed cockpit shot: this one frame's steering wheel (and the
        // driver's hands on it) is set to the shot's angle (the rest of
        // the car as it is).
        if let Some(angle) = pending_shot.and_then(|s| s.view.posed()) {
            meshes.truncate(car_from);
            let posed = Snapshot { steering_wheel_angle: angle, ..snap };
            car.instances(&posed, shutter, &mut meshes);
            if car.draws_cockpit() {
                cockpit.instances(&posed, &mut meshes);
            }
        }
        // The other cars, each at the level of detail its distance from
        // this frame's camera calls for (the view's pixels per radian:
        // the centre screen's on triple screens).
        if field_cars > 1 {
            let pixels_per_radian = match &screens {
                Some(s) => 0.5 * f64::from(h) * s[1].eye_distance() / s[1].half_height,
                None => 0.5 * f64::from(h) / (0.5 * camera.vertical_fov).tan(),
            };
            for g in &ghosts {
                let lod = Lod::pick((g.position - camera.position).length(), pixels_per_radian, preset.car_detail);
                lod_counts[lod as usize] += 1;
                car.instances_at(g, shutter, lod, false, &mut meshes);
            }
        }
        // What every car's wheels throw, the budget split by distance
        // from this frame's camera.
        wheel_effects.update(venue.track.as_deref(), wetness, std::iter::once(&snap).chain(&ghosts), camera.position, camera.orientation.rotate(Vec3::X));

        // The view: through the visor in the cockpit, riding with the car
        // unless a fixed camera took over.
        let view = pending_shot.map(|s| s.view);
        let visor = view.map_or(!chase, |v| v.visor() || (matches!(v, ShotView::Live) && !chase));
        let moving = view.is_none_or(|v| v.moves_with_the_car());
        profile_scope!("render submit");
        renderer.render(&Scene {
            camera,
            boxes: &boxes,
            meshes: &meshes,
            paved_ground: venue.track.is_none(),
            screens: screens.as_ref().map_or(&[], |s| s.as_slice()),
            overlay: &overlay,
            // The finest shadow cascade follows the car.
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
        // A screenshot frame (its own camera, the copy to the CPU) is
        // counted apart, as the GPU's times are (APE-137).
        let cpu = (cpu_start.elapsed().as_secs_f64() * 1e3) as f32;
        match pending_shot {
            _ if capture => shot_cpu_ms.push(cpu),
            None if cpu_ms.len() < 1 << 20 => cpu_ms.push(cpu),
            Some(_) => shot_cpu_ms.push(cpu),
            None => {}
        }
        // A screenshot frame is copied, not shown (APE-95): no photon.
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
                    // What the car was doing, to judge the picture by.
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
                        -x.z.asin().to_degrees(),
                        y.z.asin().to_degrees(),
                        w[0].travel * 1e3,
                        w[1].travel * 1e3,
                        w[2].travel * 1e3,
                        w[3].travel * 1e3,
                    );
                }
                // Nothing was captured (take_screenshot waits for a
                // capture in flight): ask again rather than wait for a
                // frame that will never come and skip the later shots.
                None => {
                    renderer.request_screenshot();
                    pending_shot = Some(shot);
                }
            }
        }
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
        // Drawn from their own camera, copied out and never shown: not
        // in the above (APE-132).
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
        "draws: {:.0} per frame ({:.0} into the shadow map), {:.2} M triangles ({:.2} M shadow)",
        draws.draws,
        draws.shadow_draws,
        draws.triangles / 1e6,
        draws.shadow_triangles / 1e6
    );
    if draws.shadow_draws > 0.0 {
        let ms = gpu.map_or([0.0; 3], |g| g.cascade_ms);
        let line: Vec<String> = (0..3)
            .map(|k| format!("{:.3} ms, {:.0} draws, {:.2} M tris", ms[k], draws.cascade_draws[k], draws.cascade_triangles[k] / 1e6))
            .collect();
        println!("shadow cascades (car, track, circuit): {}", line.join("; "));
    }
    cpu_ms.sort_by(f32::total_cmp);
    let pct = |q: f64| cpu_ms.get(((cpu_ms.len().max(1) - 1) as f64 * q).round() as usize).map_or(0.0, |&v| f64::from(v));
    let cpu = (pct(0.5), pct(0.99));
    println!("cpu: render thread p50 {:.3} ms, p99 {:.3} ms per frame (scene, instances, recording, submit)", cpu.0, cpu.1);
    if !shot_cpu_ms.is_empty() {
        println!(
            "cpu: {} screenshot frames left out: {:.3} ms mean, {:.3} max",
            shot_cpu_ms.len(),
            shot_cpu_ms.iter().map(|&v| f64::from(v)).sum::<f64>() / shot_cpu_ms.len() as f64,
            shot_cpu_ms.iter().fold(0.0f32, |a, &b| a.max(b))
        );
    }

    let frames_drawn = (cpu_ms.len() + shot_cpu_ms.len()).max(1) as f64;
    let field_lods = lod_counts.map(|c| c as f64 / frames_drawn);
    if field_cars > 1 {
        println!(
            "field: {} other cars per frame: {:.1} in full, {:.1} mid, {:.1} far (mean)",
            field_cars - 1,
            field_lods[0],
            field_lods[1],
            field_lods[2]
        );
    }
    if wheel_effects.peak() > 0 {
        println!("particles: at most {} alive at once ({} cars; budget {:.0}: the player's {:.0}, the others' {:.0})", wheel_effects.peak(), field_cars, wheel_effects.budget().total(), wheel_effects.budget().own, wheel_effects.budget().others);
        if wheel_effects.peak_sparks() > 0 {
            println!("sparks (APE-236): at most {} in the air at once", wheel_effects.peak_sparks());
        }
    }
    match renderer.auto_exposure() {
        Some(a) => match (a.mean_key(), a.range()) {
            (Some(key), Some((lo, hi))) => println!(
                "exposure: {:.2} at the end ({:+.1} stops from midday), {:.2} .. {:.2} over the run; scene key {:.2} mean (log2 luminance; midday {:.2})",
                a.exposure(),
                (a.exposure() / apex_render::exposure::BASE_EXPOSURE).log2(),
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
        field: field_cars,
        field_lods,
        size: renderer.size(),
        sun_elevation_deg: sky.sun_elevation.to_degrees(),
        stretches,
        frames: renderer.frames(),
        quality: display.quality.name(),
        adapter: renderer.adapter_name(),
        audio: audio.as_ref().map(|a| a.stats()),
        timing: super::summary::RunTiming::default(),
    })
}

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
        // DXGI reports frame 1 shown just now.
        let t = PresentTiming { present_count: 1, sync_refresh_count: 10, displayed_ago: Duration::ZERO };
        m.presented(Some(2), latency::now(), Some(t));
        assert_eq!(m.input_to_vblank.count(), 1);
        assert!(m.input_to_vblank.summary().p50 >= m.present_to_vblank.summary().p50);
    }
}
