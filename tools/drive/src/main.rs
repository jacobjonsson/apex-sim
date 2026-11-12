//! Drivable build: the car on a track (or the flat proving ground), driven
//! with your wheel and pedals, felt through force feedback, seen through the
//! Direct3D 12 renderer.
//!
//!   drive calibrate            detect pedal axes, write config/controls.toml
//!   drive calibrate-buttons    detect shift paddles and reset button
//!   drive [options]            drive
//!   drive preview [SECONDS]    renderer check: no devices, a robot drives
//!   drive lap [LAPS]           headless: the robot drives laps, as fast as
//!                              the CPU allows, and reports times
//!
//! Options: --car FILE    relative to data/, default cars/ff1600_placeholder.toml
//!          --track FILE  relative to data/, default tracks/apex_park.toml
//!          --proving-ground   the flat proving ground instead of a track
//!          --gain F      override ffb_gain from the config
//!
//! Threads: render (main: window, D3D12, keys), physics (1 kHz: inputs, car,
//! telemetry), force feedback (~1 kHz, apex_platform::ffb). Physics hands the
//! renderer only the latest car pose. Keys: Up/Down arrows shift, R resets,
//! C toggles cockpit/chase camera, F11 fullscreen, Esc or Ctrl+C quits.
//! Wheel buttons for shifting and reset come from drive calibrate-buttons.
//! Each session is logged to out/drive/session.csv at 100 Hz.

#[cfg(not(windows))]
fn main() {
    eprintln!("drive needs Windows (DirectInput).");
}

#[cfg(windows)]
fn main() -> std::process::ExitCode {
    match app::run(std::env::args().skip(1).collect()) {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("drive: {e}");
            std::process::ExitCode::FAILURE
        }
    }
}

#[cfg_attr(not(windows), allow(dead_code))]
mod autopilot;
#[cfg(windows)]
mod scene;

#[cfg(windows)]
mod app {
    use apex_core::clock::FixedStep;
    use apex_core::telemetry::{Channel, Recorder};
    use apex_platform::console;
    use apex_platform::dinput::{Access, Device, DirectInput, InputState};
    use apex_platform::ffb::{DeviceSelector, FfbConfig, ForceFeedback, SoftLock};
    use crate::autopilot::Autopilot;
    use crate::scene::{self, CarShape, Snapshot};
    use apex_track::{LapTimer, Track};
    use apex_platform::timing::{PreciseSleeper, set_current_thread_time_critical};
    use apex_platform::window::{Window, keys};
    use apex_render::{Renderer, Scene};
    use apex_vehicle::car::{FL, FR, RL, RR};
    use apex_vehicle::{Car, CarDefinition, CarOutput, Controls, GRAVITY};
    use serde::{Deserialize, Serialize};
    use std::error::Error;
    use std::fs::{self, File};
    use std::io::{BufWriter, Write};
    use std::path::Path;
    use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
    use std::sync::{Arc, Mutex};
    use std::thread;
    use std::time::{Duration, Instant};

    type AnyResult<T> = Result<T, Box<dyn Error + Send + Sync>>;

    const CONFIG_PATH: &str = "config/controls.toml";
    const DEFAULT_CAR: &str = "cars/ff1600_placeholder.toml";
    const DEFAULT_TRACK: &str = "tracks/apex_park.toml";
    const PHYSICS_HZ: u32 = 1000;
    /// Soft lock reaches full opposing force this far past the car's lock.
    const SOFT_LOCK_RAMP: f64 = 10.0 * std::f64::consts::PI / 180.0;

    #[derive(Debug, Clone, Serialize, Deserialize)]
    #[serde(deny_unknown_fields)]
    struct PedalAxis {
        axis: usize,
        released: f64,
        pressed: f64,
    }

    impl PedalAxis {
        fn read(&self, s: &InputState) -> f64 {
            let span = self.pressed - self.released;
            if span.abs() < 1e-6 { 0.0 } else { ((s.axes[self.axis] - self.released) / span).clamp(0.0, 1.0) }
        }
    }

    #[derive(Debug, Clone, Serialize, Deserialize)]
    #[serde(deny_unknown_fields)]
    struct ControlsConfig {
        /// Substring of the wheelbase's product name.
        wheel_device: String,
        /// Substring of the pedal set's product name.
        pedal_device: String,
        /// Total rotation set in the wheelbase software (lock to lock) [deg].
        wheel_rotation_deg: f64,
        /// The base's peak torque [N m], used to convert to device units.
        base_max_torque_nm: f64,
        /// Car steering torque to rim torque (1.0 = true N m at the rim).
        ffb_gain: f64,
        /// Hard safety cap, fraction of the base's peak torque.
        ffb_max_output: f64,
        /// Column damping: device fraction per rad/s of steering-wheel speed.
        /// Stands in for steering column friction/damping until it is modelled.
        #[serde(default = "default_damping")]
        ffb_damping: f64,
        /// Vertical field of view of the 3D view [deg].
        #[serde(default = "default_fov")]
        vertical_fov_deg: f64,
        throttle: PedalAxis,
        brake: PedalAxis,
        clutch: Option<PedalAxis>,
        #[serde(default)]
        buttons: ButtonMap,
    }

    /// Wheel button indices (0-based) for in-car functions.
    #[derive(Debug, Clone, Default, Serialize, Deserialize)]
    #[serde(deny_unknown_fields)]
    struct ButtonMap {
        upshift: Option<u32>,
        downshift: Option<u32>,
        reset: Option<u32>,
    }

    impl ButtonMap {
        /// True if utton went from released to pressed.
        fn pressed(button: Option<u32>, now: u128, before: u128) -> bool {
            button.is_some_and(|b| b < 128 && (now & !before) >> b & 1 == 1)
        }
    }

    fn default_damping() -> f64 {
        0.015
    }

    fn default_fov() -> f64 {
        50.0
    }

    /// State shared between the physics and render threads.
    #[derive(Debug, Default)]
    struct Shared {
        snapshot: Mutex<Snapshot>,
        stop: AtomicBool,
        reset: AtomicBool,
        /// Keyboard shift requests, counted on the render thread.
        shift_up: AtomicU32,
        shift_down: AtomicU32,
        /// Switch cockpit/chase camera (set by the preview).
        toggle_camera: AtomicBool,
    }

    pub fn run(args: Vec<String>) -> AnyResult<()> {
        let (command, rest) = match args.first().map(String::as_str) {
            Some(c @ ("calibrate" | "calibrate-buttons" | "preview" | "lap")) => (Some(c), &args[1..]),
            _ => (None, &args[..]),
        };
        let mut positional = Vec::new();
        let mut car_file = DEFAULT_CAR.to_string();
        let mut track_file = Some(DEFAULT_TRACK.to_string());
        let mut gain = None;
        let mut it = rest.iter();
        while let Some(a) = it.next() {
            match a.as_str() {
                "--car" => car_file = it.next().ok_or("--car needs a file")?.clone(),
                "--track" => track_file = Some(it.next().ok_or("--track needs a file")?.clone()),
                "--proving-ground" => track_file = None,
                "--gain" => gain = Some(it.next().ok_or("--gain needs a value")?.parse::<f64>()?),
                other if !other.starts_with("--") => positional.push(other.to_string()),
                other => return Err(format!("unknown argument {other:?} (see source header for usage)").into()),
            }
        }
        let number = |default: f64| positional.first().map(|s| s.parse::<f64>()).transpose().map(|v| v.unwrap_or(default));
        let venue = || -> AnyResult<Venue> {
            let def = CarDefinition::load(Path::new("data"), &car_file)?;
            let track = track_file.as_deref().map(|f| Track::load(Path::new("data"), f)).transpose()?.map(Arc::new);
            Ok(Venue { def, track })
        };
        match command {
            Some("calibrate") => calibrate(rest),
            Some("calibrate-buttons") => calibrate_buttons(),
            Some("preview") => preview(&venue()?, number(10.0)?),
            Some("lap") => headless_laps(&venue()?, number(2.0)? as usize),
            _ => drive(&venue()?, &car_file, gain),
        }
    }

    /// The car and where it drives.
    #[derive(Debug, Clone)]
    struct Venue {
        def: CarDefinition,
        track: Option<Arc<Track>>,
    }

    impl Venue {
        /// A fresh car on the grid (or at the proving ground's origin).
        fn new_car(&self) -> Car {
            let mut car = Car::new(self.def.clone());
            if let Some(track) = &self.track {
                car.set_surface(track.clone());
                let (x, y, yaw) = track.start_position();
                car.place(x, y, yaw);
            }
            car
        }
    }

    // ---------------------------------------------------------------- calibrate

    fn wait_enter(prompt: &str) -> AnyResult<()> {
        print!("{prompt} ");
        std::io::stdout().flush()?;
        let mut s = String::new();
        std::io::stdin().read_line(&mut s)?;
        Ok(())
    }

    /// Average axis values over half a second.
    fn sample(dev: &mut Device) -> AnyResult<[f64; 8]> {
        let mut sum = [0.0; 8];
        const N: usize = 50;
        for _ in 0..N {
            let s = dev.poll()?;
            for (acc, v) in sum.iter_mut().zip(s.axes) {
                *acc += v;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        Ok(sum.map(|v| v / N as f64))
    }

    /// The axis (not in `exclude`) that moved most between `rest` and `now`.
    fn moved_axis(rest: &[f64; 8], now: &[f64; 8], exclude: &[usize]) -> Option<(usize, f64)> {
        (0..8)
            .filter(|i| !exclude.contains(i))
            .map(|i| (i, now[i] - rest[i]))
            .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
            .filter(|(_, d)| d.abs() > 0.3)
    }

    fn calibrate(args: &[String]) -> AnyResult<()> {
        let di = DirectInput::new()?;
        let devices = di.devices()?;
        let wanted = args.first().map(|s| s.to_lowercase()).unwrap_or_else(|| "pedal".into());
        let info = devices
            .iter()
            .find(|d| d.product_name.to_lowercase().contains(&wanted))
            .ok_or_else(|| {
                let names: Vec<_> = devices.iter().map(|d| d.product_name.clone()).collect();
                format!("no device matching {wanted:?}; found {names:?}. Pass part of the name: drive calibrate NAME")
            })?;
        let mut dev = di.open(info, Access::Shared)?;
        println!("Calibrating {}.\n", info.product_name);

        wait_enter("1/4  Take your feet off all pedals, then press Enter.")?;
        let rest = sample(&mut dev)?;

        let mut detect = |name: &str, exclude: &[usize], optional: bool| -> AnyResult<Option<PedalAxis>> {
            let hint = if name == "BRAKE" { " (as hard as you would at the limit)" } else { "" };
            let skip = if optional { ", or just press Enter to skip" } else { "" };
            wait_enter(&format!("     Press and hold the {name} fully{hint}, then press Enter{skip}."))?;
            let now = sample(&mut dev)?;
            match moved_axis(&rest, &now, exclude) {
                Some((axis, _)) => {
                    println!("     -> {name}: axis {axis}, released {:.3}, pressed {:.3}", rest[axis], now[axis]);
                    wait_enter("     Release it, then press Enter.")?;
                    Ok(Some(PedalAxis { axis, released: rest[axis], pressed: now[axis] }))
                }
                None if optional => {
                    println!("     -> no {name}");
                    Ok(None)
                }
                None => Err(format!("no axis moved for {name}; try again").into()),
            }
        };
        print!("2/4");
        let throttle = detect("THROTTLE", &[], false)?.expect("required");
        print!("3/4");
        let brake = detect("BRAKE", &[throttle.axis], false)?.expect("required");
        print!("4/4");
        let clutch = detect("CLUTCH", &[throttle.axis, brake.axis], true)?;

        // Keep wheel/FFB settings from an existing config if there is one.
        let previous: Option<ControlsConfig> =
            fs::read_to_string(CONFIG_PATH).ok().and_then(|s| toml::from_str(&s).ok());
        let cfg = ControlsConfig {
            pedal_device: info.product_name.clone(),
            throttle,
            brake,
            clutch,
            ..previous.unwrap_or(ControlsConfig {
                wheel_device: "SIMAGIC".into(),
                pedal_device: String::new(),
                wheel_rotation_deg: 900.0,
                base_max_torque_nm: 12.0,
                ffb_gain: 0.5,
                ffb_max_output: 0.8,
                ffb_damping: default_damping(),
                vertical_fov_deg: default_fov(),
                throttle: PedalAxis { axis: 0, released: 0.0, pressed: 0.0 },
                brake: PedalAxis { axis: 0, released: 0.0, pressed: 0.0 },
                clutch: None,
                buttons: ButtonMap::default(),
            })
        };
        save_config(&cfg)?;
        println!("\nSaved {CONFIG_PATH}. Check wheel_rotation_deg ({}) and base_max_torque_nm ({}) in it.", cfg.wheel_rotation_deg, cfg.base_max_torque_nm);
        Ok(())
    }

    /// Detect shift paddles and a reset button on the wheel: press each when
    /// asked (15 s each, or wait it out to skip).
    fn calibrate_buttons() -> AnyResult<()> {
        let text = fs::read_to_string(CONFIG_PATH)
            .map_err(|_| format!("no {CONFIG_PATH} yet: run `drive calibrate` first"))?;
        let mut cfg: ControlsConfig = toml::from_str(&text).map_err(|e| format!("{CONFIG_PATH}: {e}"))?;
        let di = DirectInput::new()?;
        let info = di
            .devices()?
            .into_iter()
            .find(|d| d.product_name.contains(&cfg.wheel_device))
            .ok_or_else(|| format!("wheel {:?} not found", cfg.wheel_device))?;
        let mut dev = di.open(&info, Access::Shared)?;
        println!("Calibrating buttons on {}.\n", info.product_name);
        wait_enter("Let go of all wheel buttons and paddles, then press Enter.")?;
        let rest = dev.poll()?.button_mask();

        let mut detect = |what: &str| -> AnyResult<Option<u32>> {
            println!("Press the {what} now (15 s; wait to skip).");
            let deadline = Instant::now() + Duration::from_secs(15);
            while Instant::now() < deadline {
                let new = dev.poll()?.button_mask() & !rest;
                if new != 0 {
                    let b = new.trailing_zeros();
                    println!("  -> {what}: button {b}");
                    // Wait for release so it isn't picked up by the next prompt.
                    while dev.poll()?.button_mask() & !rest != 0 {
                        thread::sleep(Duration::from_millis(10));
                    }
                    return Ok(Some(b));
                }
                thread::sleep(Duration::from_millis(10));
            }
            println!("  -> {what}: skipped");
            Ok(None)
        };
        cfg.buttons.upshift = detect("UPSHIFT paddle")?;
        cfg.buttons.downshift = detect("DOWNSHIFT paddle")?;
        cfg.buttons.reset = detect("button you want for RESET")?;
        save_config(&cfg)?;
        println!("\nSaved {CONFIG_PATH}.");
        Ok(())
    }

    fn save_config(cfg: &ControlsConfig) -> AnyResult<()> {
        fs::create_dir_all("config")?;
        let header = "# Written by `drive calibrate` / `drive calibrate-buttons`. Edit wheel_rotation_deg\n\
                      # to match the rotation set in SimPro Manager, and base_max_torque_nm to your\n\
                      # base's peak torque.\n\n";
        fs::write(CONFIG_PATH, format!("{header}{}", toml::to_string(cfg)?))?;
        Ok(())
    }

    // -------------------------------------------------------------------- drive

    fn telemetry_channels() -> Vec<Channel> {
        let mut ch = vec![
            Channel::new("time", "s"),
            Channel::new("speed", "km/h"),
            Channel::new("steering_wheel", "deg"),
            Channel::new("throttle", "-"),
            Channel::new("brake", "-"),
            Channel::new("lat_accel", "g"),
            Channel::new("long_accel", "g"),
            Channel::new("yaw_rate", "deg/s"),
            Channel::new("steering_torque", "N m"),
            Channel::new("ffb_output", "-"),
        ];
        for c in ["fl", "fr", "rl", "rr"] {
            ch.push(Channel::new(format!("fz_{c}"), "N"));
        }
        for c in ["fl", "fr", "rl", "rr"] {
            ch.push(Channel::new(format!("slip_angle_{c}"), "deg"));
        }
        for c in ["rl", "rr"] {
            ch.push(Channel::new(format!("slip_ratio_{c}"), "-"));
        }
        ch.push(Channel::new("rpm", "rpm"));
        ch.push(Channel::new("gear", "-"));
        ch.push(Channel::new("track_distance", "m"));
        ch.push(Channel::new("track_offset", "m"));
        ch
    }

    fn format_lap(t: f64) -> String {
        format!("{}:{:06.3}", (t / 60.0).floor(), t % 60.0)
    }

    /// The robot drives `laps` timed laps headless, as fast as the CPU
    /// allows: a check that the track and car work together.
    fn headless_laps(venue: &Venue, laps: usize) -> AnyResult<()> {
        let track = venue.track.as_ref().ok_or("drive lap needs a track")?;
        let mut car = venue.new_car();
        let mut pilot = Autopilot::new();
        let mut timer = LapTimer::new();
        let dt = 1.0 / f64::from(PHYSICS_HZ);
        let mut out = CarOutput::default();
        let mut worst_offset: f64 = 0.0;
        let mut hint = None;
        let wall = Instant::now();
        let mut t = 0.0;
        println!("robot driving {laps} timed laps of {} ({:.0} m)", track.name(), track.length());
        while timer.laps.len() < laps {
            let controls = pilot.controls(track, &mut car, &out, dt);
            out = car.step(&controls, dt);
            t += dt;
            let loc = track.locate(car.position, hint);
            hint = Some(loc.index);
            worst_offset = worst_offset.max(loc.offset.abs());
            if let Some(lap) = timer.update(track, car.position, t) {
                println!("  lap {}: {}", timer.laps.len(), format_lap(lap));
            }
            if t > 600.0 * laps as f64 {
                return Err("robot stopped making progress".into());
            }
        }
        println!(
            "{:.0} s simulated in {:.2} s ({:.0}x real time); furthest from the centreline {:.1} m",
            t,
            wall.elapsed().as_secs_f64(),
            t / wall.elapsed().as_secs_f64(),
            worst_offset
        );
        Ok(())
    }

    fn drive(venue: &Venue, car_file: &str, gain_override: Option<f64>) -> AnyResult<()> {
        let cfg_text = fs::read_to_string(CONFIG_PATH)
            .map_err(|_| format!("no {CONFIG_PATH} yet: run `drive calibrate` first"))?;
        let mut cfg: ControlsConfig = toml::from_str(&cfg_text).map_err(|e| format!("{CONFIG_PATH}: {e}"))?;
        if let Some(g) = gain_override {
            cfg.ffb_gain = g;
        }
        console::install_ctrl_c_handler()?;

        let shared = Arc::new(Shared::default());
        let physics_thread = {
            let (cfg, venue, car_file, shared) = (cfg.clone(), venue.clone(), car_file.to_string(), Arc::clone(&shared));
            thread::Builder::new().name("physics".into()).spawn(move || physics(cfg, &venue, &car_file, &shared))?
        };

        // Whatever happens on the render side, physics must be stopped and
        // joined: that is what zeroes the wheel's force on the way out.
        let render_result = render_loop(&cfg, venue, &shared, &physics_thread);
        shared.stop.store(true, Ordering::SeqCst);
        let physics_result = physics_thread.join().map_err(|_| "physics thread panicked")?;
        match render_result {
            Ok(fps) => println!("render: {fps:.0} fps average"),
            Err(e) => eprintln!("renderer: {e}"),
        }
        physics_result
    }

    /// Renderer check with no devices and no force feedback: a robot drives
    /// (round the track, or in circles on the proving ground) and the window
    /// closes after `seconds`. The second half is seen from the chase camera.
    fn preview(venue: &Venue, seconds: f64) -> AnyResult<()> {
        let cfg: Option<ControlsConfig> = fs::read_to_string(CONFIG_PATH).ok().and_then(|s| toml::from_str(&s).ok());
        let fov = cfg.map_or(default_fov(), |c| c.vertical_fov_deg);
        let shared = Arc::new(Shared::default());
        let physics_thread = {
            let (venue, shared) = (venue.clone(), Arc::clone(&shared));
            thread::Builder::new().name("physics".into()).spawn(move || -> AnyResult<()> {
                let mut car = venue.new_car();
                let mut pilot = Autopilot::new();
                let mut timer = LapTimer::new();
                let dt = 1.0 / f64::from(PHYSICS_HZ);
                let start = Instant::now();
                let mut steps = 0u64;
                let mut out = CarOutput::default();
                let mut toggled = false;
                while !shared.stop.load(Ordering::SeqCst) && start.elapsed().as_secs_f64() < seconds {
                    // Second half of the preview from the chase camera.
                    if !toggled && start.elapsed().as_secs_f64() > 0.5 * seconds {
                        toggled = true;
                        shared.toggle_camera.store(true, Ordering::SeqCst);
                    }
                    if shared.reset.swap(false, Ordering::SeqCst) {
                        car = venue.new_car();
                        pilot.reset();
                        timer.abort();
                    }
                    let target = (start.elapsed().as_secs_f64() / dt) as u64;
                    while steps < target {
                        let c = match &venue.track {
                            Some(track) => pilot.controls(track, &mut car, &out, dt),
                            None => {
                                let err = 15.0 - car.body_velocity().x;
                                Controls { steering_wheel_angle: 0.6, throttle: (0.5 * err).clamp(0.0, 1.0), brake: 0.0, clutch: None }
                            }
                        };
                        out = car.step(&c, dt);
                        steps += 1;
                        if let Some(track) = &venue.track
                            && let Some(lap) = timer.update(track, car.position, steps as f64 * dt)
                        {
                            println!("robot lap: {}", format_lap(lap));
                        }
                        if let Ok(mut s) = shared.snapshot.lock() {
                            *s = Snapshot::of(&car, &out);
                        }
                    }
                    thread::sleep(Duration::from_millis(1));
                }
                Ok(())
            })?
        };
        let cfg_for_render = ControlsConfig {
            wheel_device: String::new(),
            pedal_device: String::new(),
            wheel_rotation_deg: 900.0,
            base_max_torque_nm: 1.0,
            ffb_gain: 0.0,
            ffb_max_output: 0.0,
            ffb_damping: 0.0,
            vertical_fov_deg: fov,
            throttle: PedalAxis { axis: 0, released: 0.0, pressed: 1.0 },
            brake: PedalAxis { axis: 0, released: 0.0, pressed: 1.0 },
            clutch: None,
            buttons: ButtonMap::default(),
        };
        let render_result = render_loop(&cfg_for_render, venue, &shared, &physics_thread);
        shared.stop.store(true, Ordering::SeqCst);
        physics_thread.join().map_err(|_| "physics thread panicked")??;
        let fps = render_result?;
        println!("preview ok: {fps:.0} fps average");
        Ok(())
    }

    /// Main thread: window, renderer, keys. Returns the average frame rate.
    fn render_loop(
        cfg: &ControlsConfig,
        venue: &Venue,
        shared: &Shared,
        physics_thread: &thread::JoinHandle<AnyResult<()>>,
    ) -> AnyResult<f64> {
        let mut window = Window::new("apex-sim", 1600, 900)?;
        let (w, h) = window.client_size();
        let mut renderer = Renderer::new(window.hwnd(), w, h)?;
        let scenery = match &venue.track {
            Some(track) => {
                renderer.add_static_mesh(&scene::track_mesh(track))?;
                scene::track_scenery(track)
            }
            None => scene::proving_ground(),
        };
        let shape = CarShape::new(&venue.def);
        let fov = cfg.vertical_fov_deg.to_radians();
        let mut chase = false;
        let start = Instant::now();

        'frames: loop {
            if !window.pump() || console::stop_requested() || physics_thread.is_finished() {
                break;
            }
            for key in window.take_keys() {
                match key {
                    keys::ESCAPE => break 'frames,
                    keys::F11 => window.toggle_fullscreen()?,
                    keys::C => chase = !chase,
                    keys::R => shared.reset.store(true, Ordering::SeqCst),
                    keys::UP => {
                        shared.shift_up.fetch_add(1, Ordering::SeqCst);
                    }
                    keys::DOWN => {
                        shared.shift_down.fetch_add(1, Ordering::SeqCst);
                    }
                    _ => {}
                }
            }
            if shared.toggle_camera.swap(false, Ordering::SeqCst) {
                chase = !chase;
            }
            if let Some((w, h)) = window.take_resize() {
                renderer.resize(w, h)?;
            }
            let snap = *shared.snapshot.lock().map_err(|_| "snapshot lock poisoned")?;
            let mut boxes = scenery.clone();
            boxes.extend(shape.boxes(&snap));
            boxes.extend(shape.dash(&snap));
            let camera = if chase { shape.chase_camera(&snap, fov) } else { shape.cockpit_camera(&snap, fov) };
            renderer.render(&Scene { camera, boxes: &boxes, paved_ground: venue.track.is_none() })?;
        }
        Ok(renderer.frames() as f64 / start.elapsed().as_secs_f64())
    }

    /// Physics thread: inputs, car, force feedback, telemetry, at 1 kHz.
    fn physics(cfg: ControlsConfig, venue: &Venue, car_file: &str, shared: &Shared) -> AnyResult<()> {
        let def = &venue.def;
        let di = DirectInput::new()?;
        let pedal_info = di
            .devices()?
            .into_iter()
            .find(|d| d.product_name.contains(&cfg.pedal_device))
            .ok_or_else(|| format!("pedals {:?} not found", cfg.pedal_device))?;
        let mut pedals = di.open(&pedal_info, Access::Shared)?;
        let steering = &def.params.steering;
        let half_rotation = (cfg.wheel_rotation_deg / 2.0).to_radians();
        let car_lock = steering.max_wheel_angle_deg.to_radians() * steering.ratio;
        let ffb = ForceFeedback::start(FfbConfig {
            device: DeviceSelector::ProductNameContains(cfg.wheel_device.clone()),
            max_output: cfg.ffb_max_output,
            // The end stop is rendered on the FFB thread: lowest delay = stable wall.
            soft_lock: Some(SoftLock::new(car_lock, half_rotation, SOFT_LOCK_RAMP)),
            ..Default::default()
        })?;
        println!("car:    {car_file}");
        match &venue.track {
            Some(t) => println!("track:  {} ({:.0} m)", t.name(), t.length()),
            None => println!("track:  proving ground"),
        }
        println!("wheel:  {} ({} deg rotation, car lock +-{:.0} deg)", ffb.device_name(), cfg.wheel_rotation_deg, car_lock.to_degrees());
        println!("pedals: {}", pedal_info.product_name);
        println!(
            "ffb:    gain {}, damping {} on a {} N m base, capped at {:.0}%",
            cfg.ffb_gain,
            cfg.ffb_damping,
            cfg.base_max_torque_nm,
            cfg.ffb_max_output * 100.0
        );
        println!("\nHOLD THE WHEEL. Throttle to go.");
        let b = &cfg.buttons;
        let name = |x: Option<u32>| x.map_or("not set".to_string(), |i| format!("button {i}"));
        println!("Shift: Up/Down arrows, upshift {}, downshift {}. Reset: R, {}.", name(b.upshift), name(b.downshift), name(b.reset));
        if b.upshift.is_none() {
            println!("(Run `drive calibrate-buttons` to use your paddles.)");
        }
        println!("C: cockpit/chase camera. F11: fullscreen. Esc quits.\n");

        if let Err(e) = set_current_thread_time_critical() {
            eprintln!("warning: could not raise thread priority: {e}");
        }
        let sleeper = PreciseSleeper::new()?;
        let mut clock = FixedStep::from_rate_hz(PHYSICS_HZ, 20);
        let dt = clock.dt();
        let mut car = venue.new_car();
        let mut timer = LapTimer::new();
        let mut track_hint = None;
        let mut rec = Recorder::with_capacity(telemetry_channels(), 100 * 60 * 10);

        let start = Instant::now();
        let mut last = start;
        let mut next_print = 0.5;
        let mut prev_buttons = 0u128;
        let mut out = CarOutput::default();
        let mut controls = Controls::default();
        let mut ffb_out = 0.0;
        let mut dropped = Duration::ZERO;
        let mut resets = 0;
        let mut steps: u64 = 0;
        let mut prev_sw = 0.0;
        let mut sw_vel = 0.0;

        let result: AnyResult<()> = loop {
            if console::stop_requested() || shared.stop.load(Ordering::SeqCst) {
                break Ok(());
            }
            if !ffb.is_running() {
                break Err("force-feedback thread stopped".into());
            }
            let now = Instant::now();
            let frame_dt = (now - last).as_secs_f64();
            let plan = clock.advance(now - last);
            last = now;
            dropped += plan.dropped;

            // Inputs, once per frame (both are at most ~1 ms old).
            let p = match pedals.poll() {
                Ok(p) => p,
                Err(e) => break Err(format!("pedals: {e}").into()),
            };
            controls.throttle = cfg.throttle.read(&p);
            controls.brake = cfg.brake.read(&p);
            controls.clutch = cfg.clutch.as_ref().map(|c| c.read(&p));
            // Device +X is clockwise (right); ISO steering angle is positive left.
            controls.steering_wheel_angle = -ffb.wheel_position() * half_rotation;
            if frame_dt > 0.0 {
                // Low-passed steering-wheel speed (~10 ms) for column damping.
                let raw = (controls.steering_wheel_angle - prev_sw) / frame_dt;
                sw_vel += (raw - sw_vel) * (1.0 - (-frame_dt / 0.010).exp());
            }
            prev_sw = controls.steering_wheel_angle;

            let buttons = ffb.wheel_buttons();
            let b = &cfg.buttons;
            if ButtonMap::pressed(b.reset, buttons, prev_buttons) || shared.reset.swap(false, Ordering::SeqCst) {
                car = venue.new_car();
                timer.abort();
                resets += 1;
                println!("-- reset --");
            }
            if ButtonMap::pressed(b.upshift, buttons, prev_buttons) || shared.shift_up.swap(0, Ordering::SeqCst) > 0 {
                car.shift_up();
            }
            if ButtonMap::pressed(b.downshift, buttons, prev_buttons) || shared.shift_down.swap(0, Ordering::SeqCst) > 0 {
                car.shift_down();
            }
            prev_buttons = buttons;

            for _ in 0..plan.steps {
                out = car.step(&controls, dt);
                // Car torque (ISO, + = turns wheel left) to device (+ = right).
                let mut device = -out.steering_torque * cfg.ffb_gain / cfg.base_max_torque_nm;
                device += cfg.ffb_damping * sw_vel; // opposes wheel motion
                ffb_out = device;
                ffb.set_torque(device);

                steps += 1;
                let sim_time = steps as f64 * dt;
                if let Some(track) = &venue.track
                    && let Some(lap) = timer.update(track, car.position, sim_time)
                {
                    let best = timer.best().is_some_and(|b| b >= lap);
                    println!("LAP {}: {}{}", timer.laps.len(), format_lap(lap), if best { "  (best)" } else { "" });
                }
                if steps.is_multiple_of(10) {
                    let v = car.body_velocity();
                    let mut row = vec![
                        (now - start).as_secs_f64(),
                        v.x * 3.6,
                        controls.steering_wheel_angle.to_degrees(),
                        controls.throttle,
                        controls.brake,
                        out.acceleration.y / GRAVITY,
                        out.acceleration.x / GRAVITY,
                        car.angular_velocity.z.to_degrees(),
                        out.steering_torque,
                        ffb_out,
                    ];
                    row.extend([FL, FR, RL, RR].map(|i| out.corners[i].fz));
                    row.extend([FL, FR, RL, RR].map(|i| out.corners[i].wheel.slip_angle.to_degrees()));
                    row.extend([RL, RR].map(|i| out.corners[i].wheel.slip_ratio));
                    row.extend([out.drivetrain.rpm, out.drivetrain.gear as f64]);
                    let (s, offset) = match &venue.track {
                        Some(track) => {
                            let loc = track.locate(car.position, track_hint);
                            track_hint = Some(loc.index);
                            (loc.s, loc.offset)
                        }
                        None => (0.0, 0.0),
                    };
                    row.extend([s, offset]);
                    rec.record(&row);
                }
            }

            if let Ok(mut s) = shared.snapshot.lock() {
                *s = Snapshot::of(&car, &out);
            }

            let t = (now - start).as_secs_f64();
            if t >= next_print {
                next_print += 0.5;
                let clip = if ffb_out.abs() > cfg.ffb_max_output { "CLIP" } else { "" };
                let lap = timer.current(steps as f64 * dt).map_or("  -:--.---".to_string(), format_lap);
                println!(
                    "{lap} {:4.0}km/h G{} {:4.0}rpm T{:3.0} B{:3.0} | steer{:5.0} | lat{:5.2}g lon{:5.2}g | rack{:5.1}Nm {:3.0}%{clip}",
                    car.body_velocity().x * 3.6,
                    out.drivetrain.gear,
                    out.drivetrain.rpm,
                    controls.throttle * 100.0,
                    controls.brake * 100.0,
                    controls.steering_wheel_angle.to_degrees(),
                    out.acceleration.y / GRAVITY,
                    out.acceleration.x / GRAVITY,
                    out.steering_torque,
                    ffb_out.abs() * 100.0
                );
            }
            sleeper.sleep_until(now + Duration::from_micros(500));
        };

        let stats = ffb.stats();
        let ffb_result = ffb.stop();
        fs::create_dir_all("out/drive")?;
        let path = "out/drive/session.csv";
        rec.write_csv(BufWriter::new(File::create(path)?))?;
        println!(
            "\nsession: {:.0} s, {resets} resets, {:.0} ms of physics dropped (hitches)",
            (Instant::now() - start).as_secs_f64(),
            dropped.as_secs_f64() * 1e3
        );
        if let Some(best) = timer.best() {
            println!("laps: {}, best {}", timer.laps.len(), format_lap(best));
        }
        println!(
            "ffb: {} writes, max write {:.2} ms, {} late, {} stale, {} errors",
            stats.writes,
            stats.write_time_max.as_secs_f64() * 1e3,
            stats.late_ticks,
            stats.stale_ticks,
            stats.errors
        );
        println!("telemetry: {path}");
        ffb_result?;
        result
    }
}
