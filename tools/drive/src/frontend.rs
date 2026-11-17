//! The front end in a window: the menus (`menu`) drawn over the chosen
//! track, with the car parked on the grid and a camera drifting round it.
//!
//! Touches no input device unless it is handed some to read
//! (`FrontEnd::devices`: the wheel's buttons and hat drive the menus, and
//! the controls screen calibrates from all of them, APE-200), and never
//! force feedback: `drive menu-preview` runs it with the keyboard only, and
//! with `--shots` walks through every screen on its own and photographs
//! each, calibrating stand-in devices it moves itself (`StandIns`).
//!
//! The backdrop is the scene the driving mode draws (track, scenery, the
//! car), following the highlighted track and car live, on every screen:
//! once a choice has stayed put for a moment (`SETTLE_CHOICE`), a worker
//! thread builds the new track's meshes, scenery, surface maps and sky
//! and the car's meshes (`Build`), and packs the meshes into GPU memory
//! through the renderer's copy queue (`MeshPacker`), while the old
//! backdrop keeps moving behind the menus; then the render thread drops
//! the old track from the one renderer the front end keeps
//! (`Renderer::clear_track`), adds the packed meshes and points the maps
//! and the sky at their textures (uploaded on the worker too: no upload
//! and no wait on the render thread, APE-137).
//!
//! The ground is shaded with the photo-scanned texture sets when they are
//! there, as driving does (`textures.rs`, `--textures DIR|none`): decoded
//! on a thread while the renderer starts and the first backdrop is built,
//! and set before the first frame; without them, the procedural textures
//! (APE-150).

use crate::car_model::{CarMeshes, CarModel, PreparedCar};
use crate::menu::calibrate::{self, DeviceSample};
use crate::menu::draw::{self, Extras, Region};
use crate::menu::input::{self, Input, WheelNav};
use crate::menu::{Menu, Outcome, Screen, Selection};
use crate::scene::{self, CarShape, Snapshot};
use crate::scenery::{SceneryMeshes, Season, StartLights};
use crate::surface;
use apex_core::math::{Quat, Vec3};
use apex_platform::window::Window;
use apex_render::sky::SkySettings;
use apex_render::{
    Camera, Effects, MeshPacker, Overlay, PackedGroundMap, PackedStatics, PackedTrackMap, PreparedSky, RenderOptions, Renderer, Scene, TripleScreen, Weather,
    encode_png,
};
use apex_track::Track;
use apex_vehicle::{Car, CarDefinition, Controls};
use std::error::Error;
use std::cell::RefCell;
use std::path::{Path, PathBuf};
use std::rc::Rc;
use std::sync::Arc;
use std::sync::mpsc::{Receiver, TryRecvError};
use std::time::{Duration, Instant};

type AnyResult<T> = Result<T, Box<dyn Error + Send + Sync>>;

/// The input devices the front end reads (shared, never force feedback).
pub trait Devices {
    /// A poll of each device that answers.
    fn poll(&mut self) -> Vec<DeviceSample>;
    /// Open any device plugged in since.
    fn rescan(&mut self) {}
}

/// Devices that are not there: a wheel, pedals and a shifter the
/// scripted walk (`--shots`) moves itself, to photograph a calibration.
#[derive(Clone)]
pub struct StandIns(Rc<RefCell<Vec<DeviceSample>>>);

impl StandIns {
    pub fn new() -> Self {
        let mut pedals = DeviceSample::new("Stand-in pedals");
        pedals.axes[2] = -1.0;
        pedals.axes[5] = -1.0;
        Self(Rc::new(RefCell::new(vec![DeviceSample::new("SIMAGIC stand-in wheel"), pedals, DeviceSample::new("Stand-in shifter")])))
    }
}

impl Devices for StandIns {
    fn poll(&mut self) -> Vec<DeviceSample> {
        self.0.borrow().clone()
    }
}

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
    /// The input devices, if the menu may read them: the wheel's buttons
    /// and hat drive it, and the controls screen calibrates them.
    pub devices: Option<Box<dyn Devices>>,
    /// Checks a config's text against the schema driving reads it with,
    /// before a calibration is written.
    pub check_config: fn(&str) -> Result<(), String>,
    /// Long lists made from the library (`test_library`), for
    /// `menu-preview` to page through and change car on.
    pub test_library: bool,
    /// Where the photo-scanned texture sets are (`textures.rs`; None:
    /// `data/raw/textures`); "none": the procedural textures.
    pub textures: Option<String>,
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
    /// Move a stand-in device's axis: (device, axis, value).
    Axis(usize, usize, f64),
    /// Hold a stand-in device's buttons: (device, mask).
    Buttons(usize, u128),
    /// Photograph the frame as `<prefix><name>.png`, `{track}` in the
    /// name standing for the chosen track's id.
    Shot(&'static str),
}

/// Every screen, and the moves between them: the main menu, the track
/// screen on three tracks and with the session set, the main menu on the new
/// track, the car, the settings before and after a change (saved on the
/// way out), then Drive. With the test library (`long`), the track list
/// paged through and to its end, and the car changed twice.
fn walk(long: bool) -> Vec<Step> {
    use Input::*;
    use Step::*;
    let mut s = vec![Settle, Shot("01_main"), Press(Down), Wait(0.6), Shot("02_main_track_item"), Press(Select), Wait(0.8), Shot("03_track")];
    s.extend([Press(Down), Press(Down), Settle, Shot("04_track_{track}")]);
    if long {
        s.extend([Press(PageDown), Press(PageDown), Settle, Shot("04b_track_paged_{track}")]);
    }
    // The session: 5 laps, 10 minutes of qualifying, 6 opponents at 95 %.
    s.extend([Press(End), Press(Down), Press(Right), Press(Right), Press(Right), Press(Right), Press(Right)]);
    s.extend([Press(Down), Press(Right), Press(Right), Press(Down), Press(Left), Press(Left), Press(Left), Press(Left), Press(Left)]);
    s.extend([Press(Down), Press(Left), Wait(0.3), Shot("05_track_session")]);
    s.extend([Press(Up), Press(Up), Press(Up), Press(Up), Settle, Shot("06_track_{track}"), Press(Back), Wait(1.0), Shot("07_main_new_track")]);
    s.extend([Press(Down), Press(Select), Wait(2.5), Shot("08_car")]);
    if long {
        s.extend([Press(Down), Settle, Shot("08b_car_second"), Press(End), Settle, Shot("08c_car_last")]);
    }
    s.extend([Press(Back), Press(Down), Wait(1.5), Shot("09_main_settings_item")]);
    s.extend([Press(Select), Wait(1.0), Shot("10_settings")]);
    s.extend([Press(Down), Press(Down), Press(Down), Press(Down), Press(Right), Press(Right), Wait(0.3), Shot("11_settings_ffb_gain")]);
    // Down to the driver aids (APE-264): the list scrolls.
    s.extend([Press(Down), Press(Down), Press(Down), Press(Down), Press(Down), Press(Down), Wait(0.3), Shot("11b_settings_aids")]);
    s.extend([Press(Back), Wait(0.5), Shot("12_main_saved")]);
    // The controls (APE-200), on the stand-ins: the wheel found by turning
    // it, the pedals (throttle on Z, brake on Rz to 65 %, no clutch), then
    // the wheel's buttons started and left.
    s.extend([Press(Down), Press(Select), Wait(1.0), Shot("13_controls")]);
    s.extend([Press(Select), Wait(0.3), Shot("14_calibrate_wheel"), Axis(0, 0, 0.25), Wait(0.3), Shot("15_calibrate_wheel_found"), Press(Select), Wait(0.3)]);
    s.extend([Press(Down), Press(Select), Wait(0.6), Press(Select), Axis(1, 2, 0.2), Wait(0.3), Shot("16_calibrate_throttle")]);
    s.extend([Axis(1, 2, 1.0), Wait(0.2), Axis(1, 2, -1.0), Press(Select), Axis(1, 5, 0.3), Wait(0.2), Axis(1, 5, -1.0), Press(Select), Press(Select)]);
    s.extend([Axis(1, 2, 0.0), Axis(1, 5, -0.5), Wait(0.3), Shot("17_calibrate_pedals_review"), Axis(1, 2, -1.0), Axis(1, 5, -1.0), Press(Select), Wait(0.5), Shot("18_controls_saved")]);
    s.extend([Press(Down), Press(Select), Buttons(0, 1 << 12), Wait(0.1), Buttons(0, 0), Wait(0.3), Shot("19_calibrate_buttons"), Press(Back), Press(Back)]);
    s.extend([Press(Up), Press(Up), Press(Up), Press(Up), Wait(1.0), Shot("20_main_drive"), Press(Select)]);
    s
}

/// How long a track or car must stay chosen before its backdrop is built:
/// scrolling through a list builds only where it stops.
const SETTLE_CHOICE: f64 = 0.3;

/// The CPU half of a backdrop, made on a worker thread: the track and all
/// that is drawn of it (when the track changes), the car settled on its
/// grid, and the meshes, the maps and the sky in GPU memory: the render
/// thread only adds them to the scene (`Backdrop::apply`).
struct Build {
    /// (track index, car index) it shows.
    key: (usize, usize),
    track: Option<TrackPart>,
    def: CarDefinition,
    /// The car's meshes, packed, when the car changes.
    car: Option<PreparedCar>,
    snap: Snapshot,
    took: Duration,
}

struct TrackPart {
    track: Arc<Track>,
    /// The track's surfaces and its scenery's, packed.
    statics: PackedStatics,
    /// The scenery (its statics moved into `statics`).
    scenery: SceneryMeshes,
    overview: Option<Camera>,
    /// The sky and the maps, uploaded.
    sky: PreparedSky,
    maps: (Option<PackedGroundMap>, PackedTrackMap),
}

/// What the worker needs to know.
struct Request {
    data: PathBuf,
    key: (usize, usize),
    track_id: String,
    car_file: String,
    /// The track being shown, when only the car changes.
    same_track: Option<Arc<Track>>,
    /// The car's model is wanted (the car changes).
    new_car: bool,
    fov: f64,
    /// Packs the meshes into GPU memory.
    packer: MeshPacker,
}

impl Build {
    fn make(r: Request) -> AnyResult<Self> {
        let started = Instant::now();
        let def = CarDefinition::load(&r.data, &r.car_file)?;
        let (track, part) = match r.same_track {
            Some(track) => (track, None),
            None => {
                let (_, track) = Track::open(&r.data, Some(&r.track_id))?;
                let track = Arc::new(track);
                let lib = apex_track::TrackLibrary::load(&r.data)?;
                let file = &lib.get(&r.track_id).ok_or_else(|| format!("no track {} in the library", r.track_id))?.file;
                let layout = apex_track::Scenery::load_file(&r.data, file)?;
                // The measured far land it names (APE-130), if any.
                let far = apex_track::Scenery::default().with_far(&r.data, file, &layout)?.far;
                // And the ground's cover (APE-359).
                let ground = apex_track::Scenery::load_ground(&r.data, file, &layout)?;
                // A late-afternoon sun from over the camera's shoulder:
                // the car's near side lit, its shadow beside it.
                let (_, _, yaw) = track.start_position();
                let settings = SkySettings { sun_elevation: 21f64.to_radians(), sun_bearing: std::f64::consts::FRAC_PI_2 - (yaw + 0.25), cloud_cover: 0.3, visibility: 35_000.0 };
                // The surface maps and the sky beside the meshes.
                let (maps, sky, statics, scenery) = std::thread::scope(|s| {
                    let maps = s.spawn(|| surface::track_maps(&track, &def, ground.as_ref()));
                    let sky = s.spawn(|| PreparedSky::new(&settings));
                    let mut statics = scene::track_meshes(&track);
                    // The sun is placed by hand, not by a date: the
                    // trees as at midsummer.
                    let mut placed = apex_track::Scenery::build(&track, &layout);
                    placed.far = far;
                    let mut scenery = SceneryMeshes::build(&track, placed, Season::default());
                    statics.append(&mut scenery.statics);
                    (maps.join(), sky.join(), statics, scenery)
                });
                let (maps, mut sky) = (maps.map_err(|_| "track maps failed")?, sky.map_err(|_| "sky failed")?);
                // Uploaded here, not on the render thread.
                sky.upload(&r.packer)?;
                let maps = (maps.0.as_ref().map(|m| r.packer.pack_ground_map(m)).transpose()?, r.packer.pack_track_map(&maps.1)?);
                let overview = scenery.cameras(&track, r.fov).into_iter().find(|c| c.0 == "preview_scenery_overview.png").map(|c| c.1);
                let statics = r.packer.pack_statics(&statics)?;
                let part = TrackPart { track: Arc::clone(&track), statics, scenery, overview, sky, maps };
                (track, Some(part))
            }
        };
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
        let car = if r.new_car { Some(CarMeshes::prepare(&r.packer, CarModel::new(&def), 1)?) } else { None };
        Ok(Self { key: r.key, track: part, def, car, snap, took: started.elapsed() })
    }

    /// Start making one on a worker thread.
    fn spawn(r: Request) -> AnyResult<Job> {
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::Builder::new().name("menu backdrop".into()).spawn(move || {
            let _ = tx.send(Build::make(r));
        })?;
        Ok(Job { rx })
    }
}

/// A backdrop being made.
struct Job {
    rx: Receiver<AnyResult<Build>>,
}

/// The scene behind the menus, in the one renderer the front end keeps.
struct Backdrop {
    /// (track index, car index) it shows.
    key: (usize, usize),
    track: Arc<Track>,
    scenery: SceneryMeshes,
    car: CarMeshes,
    snap: Snapshot,
    shape: CarShape,
    overview: Option<Camera>,
    built: Instant,
}

impl Backdrop {
    /// Show `b` in place of `old`: drop the old track's meshes and maps and
    /// add the new (or keep them, when only the car changed), and swap the
    /// car's meshes if it changed. The render thread's part: the meshes,
    /// the maps and the sky are in GPU memory already. Also returns how
    /// long each step took.
    fn apply(renderer: &mut Renderer, old: Option<Backdrop>, b: Build) -> AnyResult<(Self, String)> {
        let mut steps = Vec::new();
        let mut at = Instant::now();
        let mut step = |name: &'static str| {
            steps.push(format!("{name} {:.1}", at.elapsed().as_secs_f64() * 1e3));
            at = Instant::now();
        };
        let (track, scenery, overview, old_car) = match (b.track, old) {
            (Some(p), old) => {
                renderer.clear_track()?;
                renderer.set_ground_level(p.scenery.horizon.plane_level());
                step("clear");
                renderer.add_packed_statics(p.statics);
                step("meshes");
                renderer.set_prepared_sky(p.sky)?;
                step("sky");
                let (ground, track) = p.maps;
                if let Some(map) = ground {
                    renderer.set_packed_ground_map(map);
                }
                renderer.set_packed_track_map(track);

                step("maps");
                (p.track, p.scenery, p.overview, old.map(|o| (o.key.1, o.car)))
            }
            (None, Some(o)) => (o.track, o.scenery, o.overview, Some((o.key.1, o.car))),
            (None, None) => return Err("a car without a track to show it on".into()),
        };
        let car = match (old_car, b.car) {
            (Some((index, car)), None) if index == b.key.1 => car,
            (old_car, prepared) => {
                if let Some((_, car)) = old_car {
                    renderer.remove_meshes(&car.mesh_ids())?;
                }
                let prepared = match prepared {
                    Some(p) => p,
                    None => CarMeshes::prepare(&renderer.packer(), CarModel::new(&b.def), 1)?,
                };
                let car = CarMeshes::upload(renderer, prepared);
                step("car");
                car
            }
        };
        let shape = CarShape::new(&b.def).with_view(car.eye(), car.mirror_face());
        let backdrop = Self { key: b.key, track, scenery, car, snap: b.snap, shape, overview, built: Instant::now() };
        Ok((backdrop, steps.join(", ")))
    }

    /// Ready to be photographed: the exposure given time to settle.
    fn settled(&self) -> bool {
        self.built.elapsed().as_secs_f64() > 3.0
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
            Screen::Settings | Screen::Controls | Screen::Calibrate => (1.6, 0.25, 6.5, 1.1, 0.75, 0.45),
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
    let startup = Startup::new();
    // The photo-scanned texture sets (when there are any), decoded and
    // mipped on a thread while the window and the renderer start and the
    // first backdrop is built, as driving does (APE-93); loaded once per
    // process, so driving afterwards takes them as they are (APE-150).
    let mut textures = match fe.textures.as_deref() {
        Some("none") => None,
        root => {
            let root = root.map(PathBuf::from);
            Some(std::thread::Builder::new().name("texture sets".into()).spawn(move || crate::textures::surface_textures(root.as_deref()))?)
        }
    };
    let mut tracks = crate::menu::TrackInfo::library(&fe.data)?;
    let mut cars = crate::menu::CarInfo::all(&fe.data)?;
    if fe.test_library {
        test_library(&mut tracks, &mut cars);
    }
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
    // One renderer for the whole front end; the first backdrop is built
    // while it starts.
    let (w, h) = window.client_size();
    let mut renderer = Renderer::new(window.hwnd(), w, h, &fe.options)?;
    let mut startup = Some(startup.renderer_made());
    let lamp = renderer.add_mesh(&SceneryMeshes::lamp_mesh())?;
    let mut backdrop: Option<Backdrop> = None;
    let mut job: Option<Job> = None;
    // The first backdrop, built, while the texture sets are still being
    // decoded: it waits for them, so the ground never shows procedural
    // first and then changes.
    let mut waiting: Option<Build> = None;
    // The choice the backdrop is to follow, and since when.
    let mut chosen = (menu.track, menu.car);
    let mut chosen_at = Instant::now();
    let script = fe.shots.as_ref().map(|_| walk(fe.test_library));
    // The scripted walk calibrates stand-ins when it has no devices.
    let stand_ins = (script.is_some() && fe.devices.is_none()).then(StandIns::new);
    let mut devices: Option<Box<dyn Devices>> = fe.devices.take().or_else(|| stand_ins.clone().map(|s| Box::new(s) as Box<dyn Devices>));
    let mut nav = WheelNav::new(menu.controls.menu_buttons());
    let mut step = 0;
    let mut step_from = Instant::now();
    if let Some(dir) = &fe.shots {
        std::fs::create_dir_all(dir)?;
    }
    let mut overlay = Overlay::new();
    let mut meshes = Vec::new();
    let mut toast: Option<(String, Instant)> = None;
    let mut camera: Option<Camera> = None;
    let start = Instant::now();
    let mut last = Instant::now();
    let mut pending_shot: Option<PathBuf> = None;
    let mut hitch = Hitch::default();
    loop {
        if !window.pump() {
            return Ok(None);
        }
        let now = Instant::now();
        let frame = now - last;
        let dt = frame.as_secs_f64().min(0.1);
        last = now;
        hitch.frame(frame);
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
        // Every device, polled: the calibration under way sees them first.
        // The wheel's buttons and hat then drive the menus, unless a
        // calibration is waiting for a button (before or after this poll:
        // the press that answers it must not also choose on the screen it
        // leads to). The wheel is read every frame regardless, so a button
        // still held when the menu has it back is not a new press.
        if let Some(d) = devices.as_mut() {
            let taken = menu.wheel_buttons_taken();
            menu.poll(d.poll(), t);
            let taken = taken || menu.wheel_buttons_taken();
            let wheel = menu.controls.wheel.as_deref().and_then(|w| calibrate::find(&menu.devices, w));
            let (mask, pov) = wheel.map_or((0, None), |w| (w.buttons, w.pov));
            // A calibration may have changed the menu's buttons.
            nav.set_buttons(menu.controls.menu_buttons(), mask, pov, t);
            let pressed = nav.update(mask, pov, t);
            if !taken {
                inputs.extend(pressed);
            }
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
                Step::Axis(d, a, v) => {
                    if let Some(s) = &stand_ins {
                        s.0.borrow_mut()[d].axes[a] = v;
                    }
                    true
                }
                Step::Buttons(d, mask) => {
                    if let Some(s) = &stand_ins {
                        s.0.borrow_mut()[d].buttons = mask;
                    }
                    true
                }
                Step::Settle => backdrop.as_ref().is_some_and(|b| b.settled() && b.key == (menu.track, menu.car)),
                Step::Shot(name) => {
                    let dir = fe.shots.as_ref().expect("a script has a directory");
                    let name = name.replace("{track}", &menu.tracks[menu.track].id);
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
                    println!("menu: drive {} with {}, {}", sel.track_id, sel.car_file, sel.session());
                    return Ok(Some(sel));
                }
                Outcome::SaveSettings => {
                    let message = save_settings(&mut menu, &fe.config);
                    println!("menu: {message}");
                    toast = Some((message, Instant::now()));
                }
                Outcome::SaveCalibration => {
                    let message = save_calibration(&mut menu, &fe.config, fe.check_config);
                    println!("menu: {message}");
                    toast = Some((message, Instant::now()));
                }
                Outcome::ScanDevices => {
                    if let Some(d) = devices.as_mut() {
                        d.rescan();
                        menu.poll(d.poll(), t);
                    }
                }
                Outcome::Notice(message) => {
                    println!("menu: {message}");
                    toast = Some((message, Instant::now()));
                }
            }
        }
        if script.as_ref().is_some_and(|s| step >= s.len()) {
            return Ok(Some(menu.selection()));
        }

        // The backdrop follows the highlighted track and car: built on a
        // worker once the choice has stayed put a moment, one build at a
        // time, while the old one stays up.
        let want = (menu.track, menu.car);
        if want != chosen {
            chosen = want;
            chosen_at = Instant::now();
        }
        let shown = backdrop.as_ref().map(|b| b.key);
        if job.is_none() && waiting.is_none() && shown != Some(want) && (shown.is_none() || chosen_at.elapsed().as_secs_f64() >= SETTLE_CHOICE) {
            let b = backdrop.as_ref();
            job = Some(Build::spawn(Request {
                data: fe.data.clone(),
                key: want,
                track_id: menu.tracks[want.0].id.clone(),
                car_file: menu.cars[want.1].file.clone(),
                same_track: b.filter(|b| b.key.0 == want.0).map(|b| Arc::clone(&b.track)),
                new_car: b.is_none_or(|b| b.key.1 != want.1),
                fov: fe.vertical_fov_deg.to_radians(),
                packer: renderer.packer(),
            })?);
        }
        let mut finished = match job.as_ref().map(|j| j.rx.try_recv()) {
            Some(Ok(result)) => Some(result?),
            Some(Err(TryRecvError::Disconnected)) => return Err("the backdrop's worker stopped".into()),
            Some(Err(TryRecvError::Empty)) | None => None,
        };
        if finished.is_some() {
            job = None;
        }
        // The texture sets, once decoded, go in before the first backdrop
        // shows: no frame has been drawn yet, so none waits for the
        // upload, and track switches never touch them. The backdrop goes
        // in on the next pass round the loop, not in the one with the
        // upload.
        let mut textures_set = false;
        if textures.as_ref().is_some_and(|t| t.is_finished())
            && let Some(t) = textures.take()
        {
            textures_set = true;
            let set = Instant::now();
            let scanned = t.join().map_err(|_| "loading the texture sets panicked")?;
            if let Some(t) = scanned {
                renderer.set_surface_textures(t)?;
            }
            if let Some(s) = startup.as_mut() {
                s.textures_in(scanned.is_some(), set.elapsed());
            }
        }
        if textures.is_some() || textures_set {
            if let Some(b) = finished.take() {
                if let Some(s) = startup.as_mut() {
                    s.backdrop_built();
                }
                waiting = Some(b);
            }
        } else if finished.is_none() {
            finished = waiting.take();
        }
        if let Some(build) = finished {
            // Chosen since it started: dropped, the newer choice is next.
            if build.key == want {
                let switched = Instant::now();
                let (took, new_track) = (build.took, build.track.is_some());
                let new_car = backdrop.as_ref().is_none_or(|b| b.key.1 != build.key.1);
                let (shown, steps) = Backdrop::apply(&mut renderer, backdrop.take(), build)?;
                backdrop = Some(shown);
                if let Some(s) = startup.as_mut() {
                    s.backdrop_in(took);
                }
                hitch.switched(if new_track { "track" } else if new_car { "car" } else { "nothing" }, switched.elapsed());
                let held = renderer.resources();
                println!(
                    "menu: backdrop {} with {} built in {:.0} ms off the render thread, switched to in {:.1} ms ({steps} ms); {} static meshes ({:.0} MB), {} meshes, {} MB video memory",
                    menu.tracks[want.0].id,
                    menu.cars[want.1].file,
                    took.as_secs_f64() * 1e3,
                    switched.elapsed().as_secs_f64() * 1e3,
                    held.static_meshes,
                    held.static_bytes as f64 / f64::from(1 << 20),
                    held.meshes,
                    renderer.video_memory().map_or("?".into(), |m| (m >> 20).to_string())
                );
                if new_track {
                    camera = None;
                }
            }
        }
        let Some(b) = backdrop.as_mut() else { continue };
        if let Some((w, h)) = window.take_resize() {
            renderer.resize(w, h)?;
        }
        renderer.wait_for_frame();
        let (w, h) = renderer.size();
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
        b.scenery.light_instances(lamp, StartLights::default(), &mut meshes);
        b.car.instances(&b.snap, 1.0 / 240.0, &mut meshes);
        let mirrors = b.car.mirrors(&b.snap);
        overlay.clear();
        let extras = Extras {
            toast: toast.as_ref().and_then(|(m, at)| {
                let age = at.elapsed().as_secs_f32();
                (age < 3.5).then(|| (m.clone(), (3.5 - age).min(0.4) / 0.4))
            }),
            loading: match b.key {
                k if k == want => None,
                (track, _) if track != want.0 => Some("LOADING TRACK".to_string()),
                _ => Some("LOADING CAR".to_string()),
            },
        };
        draw::build(&mut overlay, &menu, Region { window_width: w as f32, x0, width: rw, height: h as f32 }, &extras);
        if pending_shot.is_some() {
            renderer.request_screenshot();
        }
        renderer.render(&Scene {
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
        if let Some(s) = startup.take() {
            s.first_frame();
        }
        if let Some(path) = pending_shot.take() {
            match renderer.take_screenshot()? {
                Some(img) => {
                    std::fs::write(&path, encode_png(img.width, img.height, &img.rgba))?;
                    println!("screenshot: {} ({}x{}, {} overlay primitives)", path.display(), img.width, img.height, overlay.primitives());
                }
                None => pending_shot = Some(path),
            }
        }
    }
}

/// The front end's startup, timed to its first frame [s from `run`]: the
/// window and renderer made, the texture sets in, the first backdrop in.
struct Startup {
    started: Instant,
    renderer: f64,
    /// When the first backdrop was built, if it then waited for the
    /// texture sets.
    built: Option<f64>,
    /// When the texture sets were in (false: none, the procedural
    /// textures), and how long setting them took.
    textures: Option<(bool, f64, f64)>,
    /// When the first backdrop was in, and how long its build took.
    backdrop: Option<(f64, f64)>,
}

impl Startup {
    fn new() -> Self {
        Self { started: Instant::now(), renderer: 0.0, built: None, textures: None, backdrop: None }
    }

    fn at(&self) -> f64 {
        self.started.elapsed().as_secs_f64()
    }

    fn renderer_made(mut self) -> Self {
        self.renderer = self.at();
        self
    }

    fn backdrop_built(&mut self) {
        self.built.get_or_insert(self.at());
    }

    fn textures_in(&mut self, scanned: bool, set: Duration) {
        self.textures = Some((scanned, self.at(), set.as_secs_f64()));
    }

    fn backdrop_in(&mut self, took: Duration) {
        self.backdrop.get_or_insert((self.at(), took.as_secs_f64()));
    }

    fn first_frame(&self) {
        let (at, took) = self.backdrop.unwrap_or_default();
        let waited = |t: f64| self.built.map_or(0.0, |b| (t - b).max(0.0)) * 1e3;
        let textures = match self.textures {
            Some((true, t, set)) => format!(", texture sets in at {:.0} ms (set in {:.0} ms; the backdrop waited {:.0} ms for them)", t * 1e3, set * 1e3, waited(t)),
            Some((false, t, _)) => format!(", no texture sets (procedural) by {:.0} ms (the backdrop waited {:.0} ms)", t * 1e3, waited(t)),
            None => String::new(),
        };
        println!(
            "menu: startup: window and renderer {:.0} ms{textures}, first backdrop in at {:.0} ms (built in {:.0} ms), first frame at {:.0} ms",
            self.renderer * 1e3,
            at * 1e3,
            took * 1e3,
            self.at() * 1e3
        );
    }
}

/// The render thread's hitch when the backdrop switches: the time the
/// switch itself takes (`Backdrop::apply`), and the longest frame from it
/// to a few frames on (uploads the GPU still works through show there),
/// against the median frame before it.
#[derive(Default)]
struct Hitch {
    /// The last frames' lengths [s].
    recent: std::collections::VecDeque<f64>,
    /// A switch being watched: what switched, how long it took, the
    /// median frame before it, the longest since, frames left to watch.
    watch: Option<(&'static str, Duration, f64, f64, u32)>,
}

impl Hitch {
    /// Frames watched after a switch.
    const FRAMES: u32 = 8;

    fn frame(&mut self, length: Duration) {
        let s = length.as_secs_f64();
        if let Some((what, apply, typical, worst, left)) = &mut self.watch {
            *worst = worst.max(s);
            *left -= 1;
            if *left == 0 {
                println!(
                    "menu: hitch on the {what} switch: {:.1} ms in the switch, longest frame {:.1} ms (median before {:.1} ms)",
                    apply.as_secs_f64() * 1e3,
                    *worst * 1e3,
                    *typical * 1e3
                );
                self.watch = None;
            }
            return;
        }
        if self.recent.len() == 60 {
            self.recent.pop_front();
        }
        self.recent.push_back(s);
    }

    fn switched(&mut self, what: &'static str, apply: Duration) {
        let mut sorted: Vec<f64> = self.recent.iter().copied().collect();
        sorted.sort_by(f64::total_cmp);
        let typical = sorted.get(sorted.len() / 2).copied().unwrap_or(0.0);
        self.watch = Some((what, apply, typical, 0.0, Self::FRAMES));
    }
}

/// Tracks and cars in a test library (`--test-library`).
const TEST_TRACKS: usize = 20;
const TEST_CARS: usize = 8;

/// The library made long: its tracks repeated to `TEST_TRACKS`, its cars
/// to `TEST_CARS`, each repeat numbered (#2, #3 ...). A repeat is
/// the same track or car (same id or file), so it builds as it would.
fn test_library(tracks: &mut Vec<crate::menu::TrackInfo>, cars: &mut Vec<crate::menu::CarInfo>) {
    let (t, c) = (tracks.len(), cars.len());
    for i in t..TEST_TRACKS {
        let mut copy = tracks[i % t].clone();
        copy.layout = format!("{} #{}", copy.layout, i / t + 1);
        tracks.push(copy);
    }
    for i in c..TEST_CARS {
        let mut copy = cars[i % c].clone();
        copy.name = format!("{} #{}", copy.name, i / c + 1);
        cars.push(copy);
    }
}

/// The car the menu starts on.
pub const DEFAULT_CAR: &str = "cars/ff1600_placeholder.toml";

/// Write the calibration under way into the config (a new one if there
/// is none), keeping the rest of it, once `check` (driving's schema)
/// passes it; what happened, for the toast. Unsaved, the calibration stays
/// on its review.
fn save_calibration(menu: &mut Menu, config: &Path, check: fn(&str) -> Result<(), String>) -> String {
    let Some(c) = &menu.calibration else {
        return "Nothing to save".into();
    };
    let label = c.kind.label();
    let old = std::fs::read_to_string(config).ok();
    let written = c.write_into(old.as_deref()).and_then(|text| {
        check(&text).map_err(|e| format!("the config would not load: {e}"))?;
        if let Some(dir) = config.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
        }
        // Next to it, then over it: never half a config.
        let tmp = config.with_extension("toml.tmp");
        std::fs::write(&tmp, &text).map_err(|e| e.to_string())?;
        std::fs::rename(&tmp, config).map_err(|e| e.to_string())?;
        Ok(text)
    });
    match written {
        Ok(text) => {
            menu.calibration_saved(&text);
            format!("{label} saved to {}", config.display().to_string().replace('\\', "/"))
        }
        Err(e) => format!("{label} not saved: {e}"),
    }
}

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
