//! The front end in a window: the menus (`menu`) drawn over the chosen
//! track, with the car parked on the grid and a camera drifting round it.
//!
//! Touches no input device unless it is handed a wheel to read buttons
//! from (`FrontEnd::wheel`), and never force feedback: `drive menu-preview`
//! runs it with the keyboard only, and with `--shots` walks through every
//! screen on its own and photographs each.
//!
//! The backdrop is the scene the driving mode draws (track, scenery, the
//! car), built afresh (a new renderer) when the track or car changes and
//! the track screen is left; while it builds, the last frame stays up.

use crate::car_model::{CarMeshes, CarModel};
use crate::menu::draw::{self, Extras, Region};
use crate::menu::input::{self, Input, MenuButtons, WheelNav};
use crate::menu::{Menu, Outcome, Screen, Selection};
use crate::scene::{self, CarShape, Snapshot};
use crate::scenery::{SceneryMeshes, StartLights};
use crate::surface;
use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::sky::SkySettings;
use apex_render::{Camera, Effects, MeshId, Overlay, RenderOptions, Renderer, Scene, TripleScreen, Weather, encode_png};
use apex_track::Track;
use apex_vehicle::{Car, CarDefinition, Controls};
use std::error::Error;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::mpsc::Receiver;
use std::time::Instant;

type AnyResult<T> = Result<T, Box<dyn Error + Send + Sync>>;

/// Reads the wheel: its button mask and hat, or None if it stopped
/// answering.
pub type WheelPoll = Box<dyn FnMut() -> Option<(u128, Option<u32>)>>;

/// How to run the front end.
pub struct FrontEnd {
    /// data/.
    pub data: PathBuf,
    pub size: (u32, u32),
    /// Triple screens: the scene across three, the menus on the centre one.
    pub triple: Option<TripleScreen>,
    pub span_all_monitors: bool,
    pub options: RenderOptions,
    pub vertical_fov_deg: f64,
    /// The track to start on (None: the library's first).
    pub track_id: Option<String>,
    /// The config the settings are read from and written back to (a
    /// missing file: the changes last until the menu closes).
    pub config: PathBuf,
    /// Walk through every screen by itself, photographing each into this
    /// directory (file names start with `shot_prefix`), then close.
    pub shots: Option<PathBuf>,
    pub shot_prefix: String,
    /// The wheel's buttons and hat, if the menu may read them.
    pub wheel: Option<(WheelPoll, MenuButtons)>,
}

impl std::fmt::Debug for FrontEnd {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("FrontEnd").field("size", &self.size).field("triple", &self.triple).field("shots", &self.shots).finish_non_exhaustive()
    }
}

/// The scripted walk's steps.
#[derive(Debug, Clone, Copy)]
enum Step {
    Press(Input),
    /// Wait this long [s].
    Wait(f64),
    /// Wait for the backdrop to be built and its exposure to settle.
    Settle,
    /// Photograph the frame as `<prefix><name>.png`.
    Shot(&'static str),
}

/// Every screen, and the moves between them: the main menu, the track
/// screen on three tracks and with laps set, the main menu on the new
/// track, the car, the settings before and after a change (saved on the
/// way out), then Drive.
fn walk() -> Vec<Step> {
    use Input::*;
    use Step::*;
    let mut s = vec![Settle, Shot("01_main"), Press(Down), Wait(0.6), Shot("02_main_track_item"), Press(Select), Wait(0.8), Shot("03_track")];
    s.extend([Press(Down), Press(Down), Wait(0.3), Shot("04_track_brands_hatch_gp")]);
    s.extend([Press(Down), Press(Down), Press(Down), Press(Down)]);
    s.extend([Press(Right), Press(Right), Press(Right), Press(Right), Press(Right), Wait(0.3), Shot("05_track_laps")]);
    s.extend([Press(Up), Wait(0.3), Shot("06_track_snetterton"), Press(Back), Wait(0.3), Settle, Shot("07_main_new_track")]);
    s.extend([Press(Down), Press(Select), Wait(2.5), Shot("08_car"), Press(Back), Press(Down), Wait(1.5), Shot("09_main_settings_item")]);
    s.extend([Press(Select), Wait(1.0), Shot("10_settings")]);
    s.extend([Press(Down), Press(Down), Press(Down), Press(Down), Press(Right), Press(Right), Wait(0.3), Shot("11_settings_ffb_gain")]);
    s.extend([Press(Back), Wait(0.5), Shot("12_main_saved"), Press(Up), Press(Up), Press(Up), Wait(1.0), Shot("13_main_drive"), Press(Select)]);
    s
}

/// The scene behind the menus.
struct Backdrop {
    renderer: Renderer,
    /// (track index, car index) it shows.
    key: (usize, usize),
    track: Arc<Track>,
    scenery: SceneryMeshes,
    lamp: MeshId,
    car: CarMeshes,
    snap: Snapshot,
    shape: CarShape,
    overview: Option<Camera>,
    maps: Option<Receiver<(Option<apex_render::GroundMap>, apex_render::TrackMap)>>,
    built: Instant,
}

impl Backdrop {
    fn build(window: &Window, fe: &FrontEnd, track_id: &str, car_file: &str, key: (usize, usize)) -> AnyResult<Self> {
        let started = Instant::now();
        let (w, h) = window.client_size();
        let mut renderer = Renderer::new(window.hwnd(), w, h, &fe.options)?;
        let (_, track) = Track::open(&fe.data, Some(track_id))?;
        let track = Arc::new(track);
        let def = CarDefinition::load(&fe.data, car_file)?;
        for mesh in scene::track_meshes(&track) {
            renderer.add_static_mesh(&mesh)?;
        }
        let (maps_track, maps_def) = (Arc::clone(&track), def.clone());
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::Builder::new().name("track maps".into()).spawn(move || {
            let _ = tx.send(surface::track_maps(&maps_track, &maps_def));
        })?;
        let lib = apex_track::TrackLibrary::load(&fe.data)?;
        let file = &lib.get(track_id).ok_or_else(|| format!("no track {track_id} in the library"))?.file;
        let scenery = SceneryMeshes::build(&track, apex_track::Scenery::build(&track, &apex_track::Scenery::load_file(&fe.data, file)?));
        renderer.add_static_meshes(&scenery.statics)?;
        let lamp = renderer.add_mesh(&SceneryMeshes::lamp_mesh())?;
        // The car on the grid, settled on its springs, brakes on.
        let mut car = Car::new(def.clone());
        car.set_surface(track.clone());
        let (x, y, yaw) = track.start_position();
        car.place(x, y, yaw);
        let held = Controls { brake: 1.0, ..Controls::default() };
        let mut out = car.step(&held, 1e-3);
        for _ in 0..1500 {
            out = car.step(&held, 1e-3);
        }
        let snap = Snapshot::of(&car, &out, &held, 0.0, &Snapshot::default());
        let model = CarModel::new(&def);
        let car_meshes = CarMeshes::new(&mut renderer, model)?;
        // A late-afternoon sun from over the camera's shoulder: the car's
        // near side lit, its shadow beside it.
        renderer.set_sky(&SkySettings { sun_elevation: 21f64.to_radians(), sun_bearing: std::f64::consts::FRAC_PI_2 - (yaw + 0.25), cloud_cover: 0.3, visibility: 35_000.0 })?;
        let fov = fe.vertical_fov_deg.to_radians();
        let overview = scenery.cameras(&track, fov).into_iter().find(|c| c.0 == "preview_scenery_overview.png").map(|c| c.1);
        println!("menu: backdrop {track_id} with {car_file} built in {:.0} ms", started.elapsed().as_secs_f64() * 1e3);
        Ok(Self { renderer, key, track, scenery, lamp, car: car_meshes, snap, shape: CarShape::new(&def), overview, maps: Some(rx), built: Instant::now() })
    }

    /// Ready to be photographed: the surface maps laid and the exposure
    /// given time to settle.
    fn settled(&self) -> bool {
        self.maps.is_none() && self.built.elapsed().as_secs_f64() > 3.0
    }

    /// Where each screen looks from at `t` [s]: round the car, framed to
    /// the side the menus leave clear (`aspect`: the menus' screen's).
    fn camera(&self, screen: Screen, t: f64, fov: f64, aspect: f64) -> Camera {
        let s = &self.snap;
        // (bearing, its sway, distance, height, where on the screen the car
        // goes: x and y as shares of the width and height).
        let (bearing, sway, distance, height, fx, fy) = match screen {
            Screen::Main => (0.85, 0.30, 6.4, 0.85, 0.66, 0.50),
            Screen::Car => (0.70, 0.30, 6.2, 0.55, 0.69, 0.30),
            Screen::Settings => (1.6, 0.25, 6.5, 1.1, 0.75, 0.45),
            Screen::Track => match self.overview {
                Some(mut c) => {
                    c.orientation = Quat::from_axis_angle(Vec3::Z, 0.06 * (0.05 * t).sin()) * c.orientation;
                    c.vertical_fov = fov;
                    return c;
                }
                None => (0.4, 0.2, 40.0, 25.0, 0.6, 0.5),
            },
        };
        let b = bearing + sway * (0.04 * t).sin();
        let mut c = self.shape.orbit_camera(s, fov, b, distance, height, Vec3::new(0.1, 0.0, -0.1));
        let half = (0.5 * fov).tan();
        let yaw = ((2.0 * fx - 1.0) * half * aspect).atan();
        let pitch = ((1.0 - 2.0 * fy) * half).atan();
        c.orientation = Quat::from_axis_angle(Vec3::Z, yaw) * c.orientation * Quat::from_axis_angle(Vec3::Y, pitch);
        c.vertical_fov = fov;
        c
    }
}

/// Run the front end until Drive (the selection), Quit or the window
/// closes (None).
pub fn run(mut fe: FrontEnd) -> AnyResult<Option<Selection>> {
    let tracks = crate::menu::TrackInfo::library(&fe.data)?;
    let cars = crate::menu::CarInfo::all(&fe.data)?;
    let config_text = std::fs::read_to_string(&fe.config).ok();
    let mut menu = Menu::new(tracks, cars, config_text.as_deref(), fe.track_id.as_deref())?;
    // The default car first.
    if let Some(i) = menu.cars.iter().position(|c| c.file == DEFAULT_CAR) {
        menu.car = i;
        menu.car_row = i;
    }
    let mut window = Window::new("apex-sim", fe.size.0, fe.size.1)?;
    window.set_fullscreen_spans_all_monitors(fe.triple.is_some() && fe.span_all_monitors);
    // On triple screens the view is the rig's: the centre screen's height
    // at its distance (the framing below works on it).
    let fov = match fe.triple {
        Some(t) => {
            let (w, h) = window.client_size();
            2.0 * (0.5 * t.screen_width / (f64::from(w) / 3.0 / f64::from(h)) / t.distance).atan()
        }
        None => fe.vertical_fov_deg.to_radians(),
    };
    let mut backdrop: Option<Backdrop> = None;
    let (mut wheel, mut nav) = match fe.wheel.take() {
        Some((poll, buttons)) => (Some(poll), Some(WheelNav::new(buttons))),
        None => (None, None),
    };
    let script = fe.shots.as_ref().map(|_| walk());
    let mut step = 0;
    let mut step_from = Instant::now();
    if let Some(dir) = &fe.shots {
        std::fs::create_dir_all(dir)?;
    }
    let mut overlay = Overlay::new();
    let mut meshes = Vec::new();
    let mut toast: Option<(String, Instant)> = None;
    let mut loading_shown = false;
    let mut camera: Option<Camera> = None;
    let start = Instant::now();
    let mut last = Instant::now();
    let mut pending_shot: Option<PathBuf> = None;
    loop {
        if !window.pump() {
            return Ok(None);
        }
        let now = Instant::now();
        let dt = (now - last).as_secs_f64().min(0.1);
        last = now;
        let t = start.elapsed().as_secs_f64();

        // Inputs: keys, the wheel, or the script.
        let mut inputs = Vec::new();
        for key in window.take_keys() {
            if key == apex_platform::window::keys::F11 {
                window.toggle_fullscreen()?;
            } else if let Some(i) = input::from_key(key) {
                inputs.push(i);
            }
        }
        if let (Some(poll), Some(nav)) = (wheel.as_mut(), nav.as_mut())
            && let Some((mask, pov)) = poll()
        {
            inputs.extend(nav.update(mask, pov, t));
        }
        if let Some(steps) = &script
            && pending_shot.is_none()
            && let Some(&s) = steps.get(step)
        {
            let waited = step_from.elapsed().as_secs_f64();
            let advance = match s {
                Step::Press(i) => {
                    inputs.push(i);
                    true
                }
                Step::Wait(secs) => waited >= secs,
                Step::Settle => backdrop.as_ref().is_some_and(|b| b.settled() && b.key == (menu.track, menu.car)),
                Step::Shot(name) => {
                    let dir = fe.shots.as_ref().expect("a script has a directory");
                    pending_shot = Some(dir.join(format!("{}{name}.png", fe.shot_prefix)));
                    true
                }
            };
            if advance {
                step += 1;
                step_from = Instant::now();
            }
        }
        for i in inputs {
            match menu.input(i) {
                Outcome::Stay => {}
                Outcome::Quit => return Ok(None),
                Outcome::Drive(sel) => {
                    println!("menu: drive {} with {}, {}", sel.track_id, sel.car_file, sel.laps.map_or("practice".into(), |n| format!("{n} laps")));
                    return Ok(Some(sel));
                }
                Outcome::SaveSettings => {
                    let message = save_settings(&mut menu, &fe.config);
                    println!("menu: {message}");
                    toast = Some((message, Instant::now()));
                }
            }
        }
        if script.as_ref().is_some_and(|s| step >= s.len()) {
            return Ok(Some(menu.selection()));
        }

        // The backdrop follows the chosen track and car once the track
        // screen is left; a frame saying so first, as building takes a
        // moment.
        let want = (menu.track, menu.car);
        if menu.screen != Screen::Track && backdrop.as_ref().is_none_or(|b| b.key != want) {
            if loading_shown || backdrop.is_none() {
                drop(backdrop.take());
                let (id, car) = (menu.tracks[want.0].id.clone(), menu.cars[want.1].file.clone());
                backdrop = Some(Backdrop::build(&window, &fe, &id, &car, want)?);
                camera = None;
                loading_shown = false;
            } else {
                loading_shown = true;
            }
        }
        let Some(b) = backdrop.as_mut() else { continue };
        if let Some((w, h)) = window.take_resize() {
            b.renderer.resize(w, h)?;
        }
        b.renderer.wait_for_frame();
        if let Some(Ok((ground, rubber))) = b.maps.as_ref().map(|rx| rx.try_recv()) {
            if let Some(map) = &ground {
                b.renderer.set_ground_map(map)?;
            }
            b.renderer.set_track_map(&rubber)?;
            b.maps = None;
        }
        let (w, h) = b.renderer.size();
        let screens = fe.triple.map(|tr| tr.screens(f64::from(w) / 3.0 / f64::from(h)));
        let (x0, rw) = if fe.triple.is_some() { (w as f32 / 3.0, w as f32 / 3.0) } else { (0.0, w as f32) };
        // The camera eases to each screen's view.
        let target = b.camera(menu.screen, t, fov, f64::from(rw) / f64::from(h));
        let c = match camera {
            Some(c) => {
                let a = 1.0 - (-2.5 * dt).exp();
                Camera { position: c.position + (target.position - c.position) * a, orientation: c.orientation.slerp(target.orientation, a), vertical_fov: target.vertical_fov }
            }
            None => target,
        };
        camera = Some(c);
        meshes.clear();
        b.scenery.light_instances(b.lamp, StartLights::default(), &mut meshes);
        b.car.instances(&b.snap, 1.0 / 240.0, &mut meshes);
        let mirrors = b.car.mirrors(&b.snap);
        overlay.clear();
        let extras = Extras {
            toast: toast.as_ref().and_then(|(m, at)| {
                let age = at.elapsed().as_secs_f32();
                (age < 3.5).then(|| (m.clone(), (3.5 - age).min(0.4) / 0.4))
            }),
            loading: loading_shown.then(|| "LOADING TRACK".to_string()),
        };
        draw::build(&mut overlay, &menu, Region { window_width: w as f32, x0, width: rw, height: h as f32 }, &extras);
        if pending_shot.is_some() {
            b.renderer.request_screenshot();
        }
        b.renderer.render(&Scene {
            camera: c,
            boxes: &[],
            meshes: &meshes,
            paved_ground: false,
            screens: screens.as_ref().map_or(&[], |s| s.as_slice()),
            overlay: &overlay,
            shadow_focus: Some(b.snap.position),
            effects: Effects {
                weather: Weather { wetness: b.track.conditions().wetness as f32, rain: 0.0 },
                time: t,
                camera_velocity: Vec3::ZERO,
                visor: false,
                particles: &[],
                mirrors: &mirrors,
            },
        })?;
        if let Some(path) = pending_shot.take() {
            match b.renderer.take_screenshot()? {
                Some(img) => {
                    std::fs::write(&path, encode_png(img.width, img.height, &img.rgba))?;
                    println!("screenshot: {} ({}x{}, {} overlay primitives)", path.display(), img.width, img.height, overlay.primitives());
                }
                None => pending_shot = Some(path),
            }
        }
    }
}

/// The car the menu starts on.
pub const DEFAULT_CAR: &str = "cars/ff1600_placeholder.toml";

/// Write the changed settings into the config, keeping the rest of it;
/// what happened, for the toast. Without a config (`drive calibrate` makes
/// it) they last for the session.
fn save_settings(menu: &mut Menu, config: &Path) -> String {
    let Ok(text) = std::fs::read_to_string(config) else {
        menu.settings_written();
        return "Settings kept for this session: no config yet".into();
    };
    match menu.settings.write_into(&menu.saved, &text).and_then(|out| {
        // Next to it, then over it: never half a config.
        let tmp = config.with_extension("toml.tmp");
        std::fs::write(&tmp, out).map_err(|e| e.to_string())?;
        std::fs::rename(&tmp, config).map_err(|e| e.to_string())
    }) {
        Ok(()) => {
            menu.settings_written();
            format!("Settings saved to {}", config.display().to_string().replace('\\', "/"))
        }
        Err(e) => format!("Settings not saved: {e}"),
    }
}
