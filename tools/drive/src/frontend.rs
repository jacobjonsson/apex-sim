use apex_core::fmath::PortableMath;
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

pub trait Devices {
    fn poll(&mut self) -> Vec<DeviceSample>;
    fn rescan(&mut self) {}
}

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

pub struct FrontEnd {
    pub data: PathBuf,
    pub size: (u32, u32),
    pub triple: Option<TripleScreen>,
    pub span_all_monitors: bool,
    pub options: RenderOptions,
    pub vertical_fov_deg: f64,
    pub track_id: Option<String>,
    pub config: PathBuf,
    pub shots: Option<PathBuf>,
    pub shot_prefix: String,
    pub devices: Option<Box<dyn Devices>>,
    pub check_config: fn(&str) -> Result<(), String>,
    pub test_library: bool,
    pub textures: Option<String>,
}

impl std::fmt::Debug for FrontEnd {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("FrontEnd").field("size", &self.size).field("triple", &self.triple).field("shots", &self.shots).finish_non_exhaustive()
    }
}

#[derive(Debug, Clone, Copy)]
enum Step {
    Press(Input),
    Wait(f64),
    Settle,
    Axis(usize, usize, f64),
    Buttons(usize, u128),
    Shot(&'static str),
}

fn walk(long: bool) -> Vec<Step> {
    use Input::*;
    use Step::*;
    let mut s = vec![Settle, Shot("01_main"), Press(Down), Wait(0.6), Shot("02_main_track_item"), Press(Select), Wait(0.8), Shot("03_track")];
    s.extend([Press(Down), Press(Down), Settle, Shot("04_track_{track}")]);
    if long {
        s.extend([Press(PageDown), Press(PageDown), Settle, Shot("04b_track_paged_{track}")]);
    }
    s.extend([Press(End), Press(Down), Press(Right), Press(Right)]);
    s.extend([Press(Down), Press(Right), Press(Down), Press(Right), Press(Right)]);
    s.extend([Wait(0.3), Shot("05_track_session")]);
    s.extend([Press(Up), Press(Up), Press(Up), Settle, Shot("06_track_{track}"), Press(Back), Wait(1.0), Shot("07_main_new_track")]);
    s.extend([Press(Down), Press(Select), Wait(2.5), Shot("08_car"), Press(Down), Settle, Shot("08b_car_second")]);
    if long {
        s.extend([Press(End), Settle, Shot("08c_car_last")]);
    }
    s.extend([Press(Back), Press(Down), Wait(1.5), Shot("09_main_settings_item")]);
    s.extend([Press(Select), Wait(1.0), Shot("10_settings")]);
    s.extend([Press(Down), Press(Down), Press(Down), Press(Down), Press(Right), Press(Right), Wait(0.3), Shot("11_settings_ffb_gain")]);
    s.extend([Press(Down), Press(Down), Press(Down), Press(Down), Press(Down), Press(Down), Wait(0.3), Shot("11b_settings_aids")]);
    s.extend([Press(Back), Wait(0.5), Shot("12_main_saved")]);
    s.extend([Press(Down), Press(Select), Wait(1.0), Shot("13_controls")]);
    s.extend([Press(Select), Wait(0.3), Shot("14_calibrate_wheel"), Axis(0, 0, 0.25), Wait(0.3), Shot("15_calibrate_wheel_found"), Press(Select), Wait(0.3)]);
    s.extend([Press(Down), Press(Select), Wait(0.6), Press(Select), Axis(1, 2, 0.2), Wait(0.3), Shot("16_calibrate_throttle")]);
    s.extend([Axis(1, 2, 1.0), Wait(0.2), Axis(1, 2, -1.0), Press(Select), Axis(1, 5, 0.3), Wait(0.2), Axis(1, 5, -1.0), Press(Select)]);
    s.extend([Axis(1, 2, 0.0), Axis(1, 5, -0.5), Wait(0.3), Shot("17_calibrate_pedals_review"), Axis(1, 2, -1.0), Axis(1, 5, -1.0), Press(Select), Wait(0.5), Shot("18_controls_saved")]);
    s.extend([Press(Down), Press(Select), Wait(0.3), Shot("18b_calibrate_clutch_choice"), Press(Back), Wait(0.3)]);
    s.extend([Press(Down), Press(Select), Buttons(0, 1 << 12), Wait(0.1), Buttons(0, 0), Wait(0.3), Shot("19_calibrate_buttons"), Press(Back), Press(Back)]);
    s.extend([Press(Up), Press(Up), Press(Up), Press(Up), Wait(1.0), Shot("20_main_drive"), Press(Select)]);
    s
}

const SETTLE_CHOICE: f64 = 0.3;

struct Build {
    key: (usize, usize),
    track: Option<TrackPart>,
    def: CarDefinition,
    car: Option<PreparedCar>,
    snap: Snapshot,
    took: Duration,
}

struct TrackPart {
    track: Arc<Track>,
    statics: PackedStatics,
    scenery: SceneryMeshes,
    overview: Option<Camera>,
    sky: PreparedSky,
    maps: (Option<PackedGroundMap>, PackedTrackMap),
}

struct Request {
    data: PathBuf,
    key: (usize, usize),
    track_id: String,
    car_file: String,
    same_track: Option<Arc<Track>>,
    new_car: bool,
    fov: f64,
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
                let far = apex_track::Scenery::default().with_far(&r.data, file, &layout)?.far;
                let ground = apex_track::Scenery::load_ground(&r.data, file, &layout)?;
                let (_, _, yaw) = track.start_position();
                let settings = SkySettings { sun_elevation: 21f64.to_radians(), sun_bearing: std::f64::consts::FRAC_PI_2 - (yaw + 0.25), cloud_cover: 0.3, visibility: 35_000.0 };
                let (maps, sky, statics, scenery) = std::thread::scope(|s| {
                    let maps = s.spawn(|| surface::track_maps(&track, &def, ground.as_ref()));
                    let sky = s.spawn(|| PreparedSky::new(&settings));
                    let mut statics = scene::track_meshes(&track);
                    let mut placed = apex_track::Scenery::build(&track, &layout);
                    placed.far = far;
                    let mut scenery = SceneryMeshes::build(&track, placed, Season::default());
                    statics.append(&mut scenery.statics);
                    (maps.join(), sky.join(), statics, scenery)
                });
                let (maps, mut sky) = (maps.map_err(|_| "track maps failed")?, sky.map_err(|_| "sky failed")?);
                sky.upload(&r.packer)?;
                let maps = (maps.0.as_ref().map(|m| r.packer.pack_ground_map(m)).transpose()?, r.packer.pack_track_map(&maps.1)?);
                let overview = scenery.cameras(&track, r.fov).into_iter().find(|c| c.0 == "preview_scenery_overview.png").map(|c| c.1);
                let statics = r.packer.pack_statics(&statics)?;
                let part = TrackPart { track: Arc::clone(&track), statics, scenery, overview, sky, maps };
                (track, Some(part))
            }
        };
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
        let car = if r.new_car { Some(CarMeshes::prepare(&r.packer, CarModel::new(&def)?, 1)?) } else { None };
        Ok(Self { key: r.key, track: part, def, car, snap, took: started.elapsed() })
    }

    fn spawn(r: Request) -> AnyResult<Job> {
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::Builder::new().name("menu backdrop".into()).spawn(move || {
            let _ = tx.send(Build::make(r));
        })?;
        Ok(Job { rx })
    }
}

struct Job {
    rx: Receiver<AnyResult<Build>>,
}

struct Backdrop {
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
                    None => CarMeshes::prepare(&renderer.packer(), CarModel::new(&b.def)?, 1)?,
                };
                let car = CarMeshes::upload(renderer, prepared);
                step("car");
                car
            }
        };
        let shape = CarShape::new(&b.def, car.eye(), car.mirror_face(), car.steering_wheel());
        let backdrop = Self { key: b.key, track, scenery, car, snap: b.snap, shape, overview, built: Instant::now() };
        Ok((backdrop, steps.join(", ")))
    }

    fn settled(&self) -> bool {
        self.built.elapsed().as_secs_f64() > 3.0
    }

    fn camera(&self, screen: Screen, t: f64, fov: f64, aspect: f64) -> Camera {
        let s = &self.snap;
        let (bearing, sway, distance, height, fx, fy) = match screen {
            Screen::Main => (0.85, 0.30, 6.4, 0.85, 0.66, 0.50),
            Screen::Car => (0.70, 0.30, 6.6, 0.55, 0.69, 0.25),
            Screen::Settings | Screen::Controls | Screen::Calibrate => (1.6, 0.25, 6.5, 1.1, 0.75, 0.45),
            Screen::Track => match self.overview {
                Some(mut c) => {
                    c.orientation = Quat::from_axis_angle(Vec3::Z, 0.06 * (0.05 * t).psin()) * c.orientation;
                    c.vertical_fov = fov;
                    return c;
                }
                None => (0.4, 0.2, 40.0, 25.0, 0.6, 0.5),
            },
        };
        let b = bearing + sway * (0.04 * t).psin();
        let mut c = self.shape.orbit_camera(s, fov, b, distance, height, Vec3::new(0.1, 0.0, -0.1));
        let half = (0.5 * fov).ptan();
        let yaw = ((2.0 * fx - 1.0) * half * aspect).patan();
        let pitch = ((1.0 - 2.0 * fy) * half).patan();
        c.orientation = Quat::from_axis_angle(Vec3::Z, yaw) * c.orientation * Quat::from_axis_angle(Vec3::Y, pitch);
        c.vertical_fov = fov;
        c
    }
}

pub fn run(mut fe: FrontEnd) -> AnyResult<Option<Selection>> {
    let startup = Startup::new();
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
    let mut window = Window::new("apex-sim", fe.size.0, fe.size.1)?;
    window.set_fullscreen_spans_all_monitors(fe.triple.is_some() && fe.span_all_monitors);
    let fov = match fe.triple {
        Some(t) => {
            let (w, h) = window.client_size();
            2.0 * (0.5 * t.screen_width / (f64::from(w) / 3.0 / f64::from(h)) / t.distance).patan()
        }
        None => fe.vertical_fov_deg.to_radians(),
    };
    let (w, h) = window.client_size();
    let mut renderer = Renderer::new(window.hwnd(), w, h, &fe.options)?;
    let mut startup = Some(startup.renderer_made());
    let lamp = renderer.add_mesh(&SceneryMeshes::lamp_mesh())?;
    let mut backdrop: Option<Backdrop> = None;
    let mut job: Option<Job> = None;
    let mut waiting: Option<Build> = None;
    let mut chosen = (menu.track, menu.car);
    let mut chosen_at = Instant::now();
    let script = fe.shots.as_ref().map(|_| walk(fe.test_library));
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

        let mut inputs = Vec::new();
        for key in window.take_keys() {
            if key == apex_platform::window::keys::F11 {
                window.toggle_fullscreen()?;
            } else if let Some(i) = input::from_key(key) {
                inputs.push(i);
            }
        }
        if let Some(d) = devices.as_mut() {
            let taken = menu.wheel_buttons_taken();
            menu.poll(d.poll(), t);
            let taken = taken || menu.wheel_buttons_taken();
            let wheel = menu.controls.wheel.as_deref().and_then(|w| calibrate::find(&menu.devices, w));
            let (mask, pov) = wheel.map_or((0, None), |w| (w.buttons, w.pov));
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
                    if let Some(message) = remember_car(&mut menu, &fe.config) {
                        println!("menu: {message}");
                    }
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
        if let Some(build) = finished && build.key == want {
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
        let Some(b) = backdrop.as_mut() else { continue };
        if let Some((w, h)) = window.take_resize() {
            renderer.resize(w, h)?;
        }
        renderer.wait_for_frame();
        let (w, h) = renderer.size();
        let screens = fe.triple.map(|tr| tr.screens(f64::from(w) / 3.0 / f64::from(h)));
        let (x0, rw) = if fe.triple.is_some() { (w as f32 / 3.0, w as f32 / 3.0) } else { (0.0, w as f32) };
        let target = b.camera(menu.screen, t, fov, f64::from(rw) / f64::from(h));
        let c = match camera {
            Some(c) => {
                let a = 1.0 - (-2.5 * dt).pexp();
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
        let driver = b.car.pose_driver(&b.snap);
        renderer.render(&Scene {
            camera: c,
            boxes: &[],
            meshes: &meshes,
            skins: driver.as_slice(),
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

struct Startup {
    started: Instant,
    renderer: f64,
    built: Option<f64>,
    textures: Option<(bool, f64, f64)>,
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

#[derive(Default)]
struct Hitch {
    recent: std::collections::VecDeque<f64>,
    watch: Option<(&'static str, Duration, f64, f64, u32)>,
}

impl Hitch {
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

const TEST_TRACKS: usize = 20;
const TEST_CARS: usize = 8;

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

fn remember_car(menu: &mut Menu, config: &Path) -> Option<String> {
    let file = menu.car_to_remember()?.to_string();
    let Ok(text) = std::fs::read_to_string(config) else {
        return Some(format!("{file} not remembered: no config yet"));
    };
    let written = crate::menu::settings::write_car(&text, &file).and_then(|out| {
        let tmp = config.with_extension("toml.tmp");
        std::fs::write(&tmp, out).map_err(|e| e.to_string())?;
        std::fs::rename(&tmp, config).map_err(|e| e.to_string())
    });
    Some(match written {
        Ok(()) => {
            menu.car_remembered();
            format!("{file} remembered in {}", config.display().to_string().replace('\\', "/"))
        }
        Err(e) => format!("{file} not remembered: {e}"),
    })
}

fn save_settings(menu: &mut Menu, config: &Path) -> String {
    let Ok(text) = std::fs::read_to_string(config) else {
        menu.settings_written();
        return "Settings kept for this session: no config yet".into();
    };
    match menu.settings.write_into(&menu.saved, &text).and_then(|out| {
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
