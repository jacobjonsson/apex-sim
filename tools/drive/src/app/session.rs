//! `drive` (and `drive menu`'s session): the live driving loop with the
//! wheel, pedals and force feedback, and the dash.

use apex_core::clock::FixedStep;
use apex_core::latency::{self, Measured};
use apex_core::telemetry::Recorder;
use apex_core::{profile, profile_frame, profile_plot, profile_scope};
use apex_platform::console;
use apex_platform::dinput::{Access, DirectInput};
use apex_platform::ffb::{ColumnFeel, DeviceSelector, FfbConfig, ForceFeedback, SoftLock};
use crate::autopilot::Autopilot;
use crate::dash;
use crate::pads;
use crate::hud::{self, ClipMeter};
use crate::laps::{self, wheel_contacts};
use crate::replay::{CarInputs, TapeWriter, Taped};
use crate::field::{self, Field, Stepper};
use crate::scene::Snapshot;
use crate::sound::{self, SoundTap};
use apex_track::LapTimer;
use apex_platform::timing::{PreciseSleeper, set_current_thread_time_critical};
use apex_vehicle::car::{FL, FR, RL, RR};
use apex_vehicle::steering::ColumnParams;
use apex_tire::thermal::ZERO_CELSIUS;
use apex_vehicle::{Car, CarOutput, Controls, GRAVITY};
use std::fs::{self, File};
use std::io::BufWriter;
use std::path::Path;
use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};
use super::config::{ButtonMap, CONFIG_PATH, ControlsConfig, ShifterInput, ShifterMap, gear_label};
use super::display::DisplayArgs;
use super::AnyResult;
use super::racing::{QUALIFYING_GRACE, finish_session, format_lap, print_contact, publish_field, race_step, recover, suggested_level, touch_after, touch_before};
use super::render_loop::render_loop;
use super::shared::{PHYSICS_HZ, PHYSICS_LOOP_SLEEP, Shared, hud_data, steering_lock_deg};
use super::telemetry::{FFB_LANE, ffb_measured, print_ffb_latency, print_ffb_stats, print_stream_stats, start_stream, telemetry_channels, telemetry_row, write_latency_summary};
use super::venue::{Ended, Venue, save_replay, surface_text};

/// Soft lock reaches full opposing force this far past the car's lock.
const SOFT_LOCK_RAMP: f64 = 10.0 * std::f64::consts::PI / 180.0;

/// Longest a starter press cranks [s].
const STARTER_MAX_CRANK: f64 = 3.0;

/// Push-button starter: a press cranks until the engine runs (past half
/// idle) or for `STARTER_MAX_CRANK`; holding the button keeps cranking.
#[derive(Debug, Clone, Copy)]
pub(crate) struct StarterButton {
    crank_until: f64,
}

impl Default for StarterButton {
    fn default() -> Self {
        Self { crank_until: f64::NEG_INFINITY }
    }
}

impl StarterButton {
    /// Whether the starter is engaged at `time` [s].
    pub(crate) fn update(&mut self, car: &Car, pressed: bool, held: bool, time: f64) -> bool {
        if pressed {
            self.crank_until = time + STARTER_MAX_CRANK;
        }
        let d = car.drivetrain();
        let running = !d.stalled() && d.rpm() >= 0.5 * d.params().engine.idle_rpm;
        if running {
            self.crank_until = f64::NEG_INFINITY;
        }
        !running && (held || time < self.crank_until)
    }
}

pub(crate) fn drive(
    venue: &Venue,
    car_file: &str,
    gain_override: Option<f64>,
    no_dash: bool,
    display: &DisplayArgs,
    stream_port: Option<u16>,
    record: &Path,
) -> AnyResult<Ended> {
    let cfg_text = fs::read_to_string(CONFIG_PATH)
        .map_err(|_| format!("no {CONFIG_PATH} yet: run `drive calibrate` first"))?;
    let mut cfg: ControlsConfig = toml::from_str(&cfg_text).map_err(|e| format!("{CONFIG_PATH}: {e}"))?;
    if let Some(g) = gain_override {
        cfg.ffb_gain = g;
    }
    if no_dash {
        cfg.dash.enabled = false;
    }
    console::install_ctrl_c_handler()?;
    // The driver's brake pedal as the config reads it (APE-238).
    // And the aids it switches on (APE-264).
    let venue = &Venue { brake_pedal: cfg.brake_pedal(), aids: cfg.driver_aids(), ..venue.clone() };

    let shared = Arc::new(Shared::default());
    let physics_thread = {
        let (cfg, venue, car_file, shared, record) = (cfg.clone(), venue.clone(), car_file.to_string(), Arc::clone(&shared), record.to_path_buf());
        thread::Builder::new()
            .name("physics".into())
            .spawn(move || physics(cfg, &venue, &car_file, &shared, stream_port, &record))?
    };

    // Whatever happens on the render side, physics must be stopped and
    // joined: that is what zeroes the wheel's force on the way out.
    let render_result = render_loop(&cfg, venue, &shared, &physics_thread, display, &[], None);
    shared.stop.store(true, Ordering::SeqCst);
    let physics_result = physics_thread.join().map_err(|_| "physics thread panicked")?;
    let photon = match render_result {
        Ok(report) => {
            println!("render: {:.0} fps average", report.fps);
            report.photon.print();
            report.photon.measured()
        }
        Err(e) => {
            eprintln!("renderer: {e}");
            Vec::new()
        }
    };
    let mut rows = physics_result?;
    rows.extend(photon);
    write_latency_summary(Path::new(SESSION_LATENCY_PATH), &rows)?;
    Ok(Ended { race: shared.session.lock().ok().and_then(|mut s| s.take()), restart: shared.restart.load(Ordering::SeqCst) })
}

/// The session's latency summary, next to session.csv.
const SESSION_LATENCY_PATH: &str = "out/drive/session_latency.csv";
/// The car's column friction and damping (N m and rad/s at the car's
/// steering wheel, ISO) in the FFB thread's device units (output
/// fraction, axis units, + = right), through the same gain as the rack.
pub(crate) fn column_feel(column: &ColumnParams, gain: f64, base_max_torque: f64, half_rotation: f64) -> ColumnFeel {
    ColumnFeel {
        friction: column.friction * gain / base_max_torque,
        damping: column.damping * half_rotation * gain / base_max_torque,
        friction_speed: column.friction_speed / half_rotation,
    }
}

/// Physics steps between dash updates (100 Hz).
const DASH_EVERY: u64 = 10;

/// The dash's session page: car, track, rev limit.
fn dash_session(venue: &Venue, car_file: &str) -> dash::Session {
    let stem = |f: &str| Path::new(f).file_stem().map_or_else(|| f.to_string(), |s| s.to_string_lossy().into_owned());
    let track = match (&venue.track_id, &venue.track) {
        (Some(id), _) => id.clone(),
        (None, Some(t)) => venue.track_file.as_deref().map_or_else(|| t.name().to_string(), stem),
        (None, None) => "proving_ground".into(),
    };
    dash::Session {
        car: stem(car_file),
        track,
        rev_limit_rpm: venue.def.params.engine.rev_limit_rpm,
        track_length: venue.track.as_ref().map_or(0.0, |t| t.length()),
        max_fuel_l: venue.def.params.fuel.map_or(0.0, |t| t.capacity_l),
    }
}

/// The dash's view of the car and the lap.
fn dash_frame(car: &Car, out: &CarOutput, controls: &Controls, timer: &LapTimer, time: f64, distance: f64) -> dash::Frame {
    let corners = [FL, FR, RL, RR];
    let sectors = timer.in_progress().map(|l| l.sector_times()).unwrap_or_default();
    let done = sectors.iter().take_while(|s| s.is_some()).count();
    let last_sector = match done {
        0 => timer.laps.last().map(|l| l.sectors[apex_track::SECTORS - 1]),
        k => sectors[k - 1],
    };
    dash::Frame {
        speed_kmh: car.body_velocity().x.abs() * 3.6,
        rpm: out.drivetrain.mean_rpm, // as the ECU counts it (APE-245)
        gear: out.drivetrain.gear,
        throttle: controls.throttle,
        brake: controls.brake,
        wheel_load: out.corners.map(|c| c.fz),
        suspension_travel: out.corners.map(|c| c.travel),
        tyre_core_c: corners.map(|i| car.wheel(i).thermal().carcass - ZERO_CELSIUS),
        tyre_surface_c: corners.map(|i| car.wheel(i).thermal().surface - ZERO_CELSIUS),
        tyre_pressure_pa: corners.map(|i| car.wheel(i).pressure()),
        brake_disc_c: corners.map(|i| car.brake_temperatures().map_or(0.0, |b| b[i].disc - ZERO_CELSIUS)),
        fuel_l: car.fuel().zip(car.definition().params.fuel).map_or(0.0, |(kg, t)| kg / t.density_kg_per_l),
        brake_pressure: {
            // What reaches the pads against what the pedal asks for.
            let b = &car.definition().params.brakes;
            let temps = car.brake_temperatures();
            let vapour = |i: usize| temps.map_or(0.0, |t| t[i].vapour + t[i + 1].vapour);
            let axle = |front: bool| b.hydraulics(front, controls.brake.clamp(0.0, 1.0), vapour(if front { FL } else { RL }), car.brake_pedal()).0;
            let (f, r) = (axle(true), axle(false));
            [f, f, r, r]
        },
        pad_life_mm: car.pad_thickness().map_or([0.0; 4], |p| p.map(|m| m * 1e3)),
        laps: dash::LapFrame {
            completed: timer.laps.len(),
            current: timer.current(time),
            last: timer.laps.last().map(|l| l.time),
            best: timer.best(),
            sector: done,
            last_sector,
            distance,
        },
    }
}

/// Physics thread: inputs, car, force feedback, telemetry, at 1 kHz.
fn physics(cfg: ControlsConfig, venue: &Venue, car_file: &str, shared: &Arc<Shared>, stream_port: Option<u16>, record: &Path) -> AnyResult<Vec<Measured>> {
    profile::thread_name("physics");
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
    let car_lock = steering.lock();
    // The stream starts first: the FFB thread pushes its final output
    // (after the soft lock and column feel) into the stream's FFB lane.
    let mut streamer = start_stream(stream_port, true);
    let ffb = ForceFeedback::start(FfbConfig {
        device: DeviceSelector::ProductNameContains(cfg.wheel_device.clone()),
        max_output: cfg.ffb_max_output,
        // The end stop and the column's losses are rendered on the FFB
        // thread: they need the freshest wheel speed. The rack force
        // (tires through the kingpins) comes from physics.
        soft_lock: Some(SoftLock::new(car_lock, half_rotation, SOFT_LOCK_RAMP)),
        column: Some(column_feel(&steering.felt_column(), cfg.ffb_gain, cfg.base_max_torque_nm, half_rotation)),
        output_tap: streamer.as_mut().and_then(|s| s.take_producer(FFB_LANE)),
        ..Default::default()
    })?;
    println!("car:    {car_file}");
    match &venue.track {
        Some(t) => println!("track:  {} ({:.0} m), {}", t.name(), t.length(), surface_text(t)),
        None => println!("track:  proving ground"),
    }
    println!("fuel:   {}", venue.fuel_text());
    println!("brakes: {}", venue.brakes_text());
    println!("wheel:  {} ({} deg rotation, car lock +-{:.0} deg)", ffb.device_name(), cfg.wheel_rotation_deg, car_lock.to_degrees());
    println!("pedals: {}", pedal_info.product_name);
    match &cfg.clutch {
        Some(c) => println!("clutch: pedal (axis {})", c.axis),
        None => println!("clutch: automatic (no clutch axis in {CONFIG_PATH}; `drive calibrate` detects one)"),
    }
    // The H-pattern shifter is optional: if it is configured but not
    // connected, sequential shifting (paddles, arrows) stays available.
    let mut shifter: Option<(&ShifterMap, ShifterInput)> = match &cfg.shifter {
        None => None,
        Some(map) if pedal_info.product_name.contains(&map.device) => Some((map, ShifterInput::Pedals)),
        Some(map) if ffb.device_name().contains(&map.device) => Some((map, ShifterInput::Wheel)),
        Some(map) => match di.devices()?.into_iter().find(|d| d.product_name.contains(&map.device)) {
            Some(info) => match di.open(&info, Access::Shared) {
                Ok(dev) => Some((map, ShifterInput::Device(dev))),
                Err(e) => {
                    println!("shifter: {:?} would not open ({e}); sequential shifting", map.device);
                    None
                }
            },
            None => {
                println!("shifter: {:?} not connected; sequential shifting", map.device);
                None
            }
        },
    };
    if let Some((map, _)) = &shifter {
        let r = if map.reverse.is_some() { " + R" } else { "" };
        println!("shifter: H-pattern on {:?} ({} gears{r}); paddles and arrows ignored", map.device, map.gears.len());
    }
    println!(
        "ffb:    gain {} on a {} N m base, scaled to {:.0}% (and capped there); column friction {} N m, damping {} N m s/rad (car)",
        cfg.ffb_gain,
        cfg.base_max_torque_nm,
        cfg.ffb_max_output * 100.0,
        steering.felt_column().friction,
        steering.felt_column().damping,
    );
    if cfg.ffb_damping.is_some() {
        println!("        (ffb_damping in {CONFIG_PATH} is ignored now: the car's [steering.column] replaces it)");
    }
    let mut dash_out = if cfg.dash.enabled {
        match dash::Publisher::start(&dash_session(venue, car_file)) {
            Ok((p, note)) => {
                println!("dash:   telemetry for SimPro Manager / SimHub (as Assetto Corsa){note}");
                Some(p)
            }
            Err(e) => {
                println!("dash:   off ({e})");
                None
            }
        }
    } else {
        println!("dash:   off");
        None
    };
    let mut distance = 0.0;
    println!("\nHOLD THE WHEEL. Throttle to go.");
    let b = &cfg.buttons;
    let name = |x: Option<u32>| x.map_or("not set".to_string(), |i| format!("button {i}"));
    println!("Shift: Up/Down arrows, upshift {}, downshift {}. Reset: R, {}.", name(b.upshift), name(b.downshift), name(b.reset));
    println!(
        "Starter: S, {}. Auto-start {}.",
        name(b.starter),
        if venue.auto_start { "on (a stall restarts once the clutch is pressed or in neutral)" } else { "off (--no-auto-start)" }
    );
    if b.upshift.is_none() {
        println!("(Run `drive calibrate-buttons` to use your paddles.)");
    }
    println!("C: cockpit/chase/TV camera. P: pause. F5: restart. F11: fullscreen. Esc quits.\n");

    if let Err(e) = set_current_thread_time_critical() {
        eprintln!("warning: could not raise thread priority: {e}");
    }
    let sleeper = PreciseSleeper::new()?;
    let mut clock = FixedStep::from_rate_hz(PHYSICS_HZ, 20);
    let dt = clock.dt();
    let mut car = venue.new_car();
    let mut sound_tap = SoundTap::new(&car);
    // Robots on the grid ahead (`--field`, APE-24): stepped after the
    // player's car each step, once its force has gone to the wheel.
    let mut field = if venue.field > 1 { venue.new_field(&venue.robots.pilot(venue)) } else { Field::default().racing(venue.race, venue.number()) };
    let mut contact = venue.track.as_ref().map(|t| field::touching(&car, &mut field, &venue.def, t, venue.walls()));
    let mut field_shots = Vec::with_capacity(field.len());
    let mut field_sounds = Vec::with_capacity(field.len());
    if venue.pit_box().is_some() {
        println!("practice: you start in the pit lane; the lap timing starts at the start/finish line");
    }
    if !field.is_empty() {
        let at = if venue.pit_box().is_some() { "on the grid" } else { "on the grid ahead of you" };
        println!("field:  {} robots {at} (they follow and keep clear, but do not overtake yet)", field.len());
    }
    let mut field = {
        let shared = Arc::clone(shared);
        Stepper::new(field, venue.track.as_ref(), clock.dt(), false, move |first, s, a| publish_field(&shared, first, s, a))?
    };
    // Every input that reaches the car, for `drive replay`.
    let mut tape = TapeWriter::new(&venue.replay_header("driver"));
    let mut timer = LapTimer::new();
    let mut race_view = None;
    let mut track_hint = None;
    let mut rec = Recorder::with_capacity(telemetry_channels(), 100 * 60 * 10);
    let mut row = Vec::with_capacity(telemetry_channels().len());

    let start = Instant::now();
    let mut last = start;
    let mut next_print = 0.5;
    let mut prev_buttons = 0u128;
    let mut starter = StarterButton::default();
    let mut out = CarOutput::default();
    let mut controls = Controls::default();
    let mut ffb_out = 0.0;
    let mut clip = ClipMeter::new();
    let mut ffb_meter = None;
    let lock_deg = steering_lock_deg(def);
    let mut dropped = Duration::ZERO;
    let mut resets = 0;
    let mut steps: u64 = 0;

    let result: AnyResult<()> = loop {
        profile_frame!("physics");
        profile_scope!("physics tick");
        if console::stop_requested() || shared.stop.load(Ordering::SeqCst) {
            break Ok(());
        }
        // F5: this session again (`sessions` runs it anew).
        if shared.restart.load(Ordering::SeqCst) {
            println!("-- restart --");
            break Ok(());
        }
        // Qualifying ends by itself once every car is in (the race
        // stays: its results are on the screen until you leave).
        if let Some(r) = contact.as_ref().and_then(|c| c.race.as_ref())
            && r.is_qualifying()
            && r.done(QUALIFYING_GRACE)
        {
            println!("qualifying is over");
            break Ok(());
        }
        if !ffb.is_running() {
            break Err("force-feedback thread stopped".into());
        }
        let now = Instant::now();
        let plan = clock.advance(now - last);
        last = now;
        dropped += plan.dropped;

        // Inputs, once per frame (both are at most ~1 ms old).
        let polled = {
            profile_scope!("pedal poll");
            pedals.poll()
        };
        let p = match polled {
            Ok(p) => p,
            Err(e) => break Err(format!("pedals: {e}").into()),
        };
        let pedal_stamp = latency::now();
        controls.throttle = cfg.throttle.read(&p);
        controls.brake = cfg.brake.read(&p);
        controls.clutch = cfg.clutch.as_ref().map(|c| c.read(&p));
        // Device +X is clockwise (right); ISO steering angle is positive left.
        let (wheel, wheel_stamp) = ffb.wheel_position_stamped();
        controls.steering_wheel_angle = -wheel * half_rotation;
        // Latency is measured from the older of the two inputs.
        let input_stamp = latency::oldest(wheel_stamp, pedal_stamp);

        let buttons = ffb.wheel_buttons();
        let b = &cfg.buttons;
        if ButtonMap::pressed(b.pause, buttons, prev_buttons) {
            let paused = !shared.paused.fetch_xor(true, Ordering::SeqCst);
            println!("{}", if paused { "-- paused --" } else { "-- going on --" });
        }
        if ButtonMap::pressed(b.reset, buttons, prev_buttons) || shared.reset.swap(false, Ordering::SeqCst) {
            recover(venue, &mut car, &mut tape, &contact);
            timer.abort();
            resets += 1;
        }
        // Commands go to the car through the tape, so the replay has them.
        let mut inputs = Taped { car: &mut car, tape: &mut tape };
        if ButtonMap::pressed(b.upshift, buttons, prev_buttons) || shared.shift_up.swap(0, Ordering::SeqCst) > 0 {
            inputs.shift_up();
        }
        if ButtonMap::pressed(b.downshift, buttons, prev_buttons) || shared.shift_down.swap(0, Ordering::SeqCst) > 0 {
            inputs.shift_down();
        }
        let start_pressed = ButtonMap::pressed(b.starter, buttons, prev_buttons) || shared.start.swap(false, Ordering::SeqCst);
        let cranking = starter.update(inputs.car(), start_pressed, ButtonMap::held(b.starter, buttons), steps as f64 * dt);
        inputs.set_starter(cranking);
        prev_buttons = buttons;
        let mut shifter_lost = false;
        if let Some((map, input)) = &mut shifter {
            let mask = match input {
                ShifterInput::Pedals => Ok(p.button_mask()),
                ShifterInput::Wheel => Ok(buttons),
                ShifterInput::Device(dev) => dev.poll().map(|s| s.button_mask()).map_err(|e| e.to_string()),
            };
            match mask {
                Ok(m) => inputs.set_lever(Some(map.lever(m))),
                Err(e) => {
                    println!("shifter stopped answering ({e}): sequential shifting from here");
                    inputs.set_lever(None);
                    shifter_lost = true;
                }
            }
        }
        if shifter_lost {
            shifter = None;
        }

        // Paused (APE-42): no steps (the time is let go, not caught up
        // after), no force on the wheel, the engine quiet; the field
        // waits on the step count.
        let paused = shared.paused.load(Ordering::SeqCst);
        if paused {
            ffb_out = 0.0;
            ffb.set_torque_stamped(0.0, input_stamp);
            shared.sound.publish(&apex_audio::AudioFrame { stalled: true, listener: sound::listener(&car), ..Default::default() });
        }
        for _ in 0..if paused { 0 } else { plan.steps } {
            tape.step(&controls);
            touch_before(&mut contact, &mut car);
            race_view = race_step(&mut contact, None);
            out = car.step(&controls, dt);
            let (impulse, scrape) = touch_after(&mut contact, &car, dt);
            sound_tap.touch(impulse, scrape);
            shared.sound.publish(sound_tap.update(&car, &out, &controls, venue.track.as_deref(), dt));
            // Rack torque (ISO, + = turns wheel left) to device (+ = right).
            // Column friction and damping are added on the FFB thread.
            let device = -out.steering_torque * cfg.ffb_gain / cfg.base_max_torque_nm;
            ffb_out = device;
            ffb.set_torque_stamped(device, input_stamp);
            profile_plot!("ffb command", device);
            ffb_meter = Some(clip.update(device, dt));

            steps += 1;
            let sim_time = steps as f64 * dt;
            if let Some(track) = &venue.track {
                let ev = timer.update(track, car.position, Some(&wheel_contacts(&car, &out)), sim_time);
                for line in laps::event_lines(&ev, &timer) {
                    println!("{line}");
                }
            }
            distance += car.body_velocity().x.abs() * dt;
            if let Some(d) = &mut dash_out
                && steps.is_multiple_of(DASH_EVERY)
            {
                d.publish(&dash_frame(&car, &out, &controls, &timer, sim_time, distance));
            }
            // Every step to the live stream (1 kHz), every 10th to the log.
            let log = steps.is_multiple_of(10);
            if log || streamer.is_some() {
                let t = (now - start).as_secs_f64();
                telemetry_row(&mut row, t, &car, &out, &controls, ffb_out, venue.track.as_deref(), &mut track_hint);
                if let Some(s) = &streamer {
                    s.push(&row);
                }
                if log {
                    rec.record(&row);
                }
            }
            if let Some(track) = &venue.track {
                field.stepped(track, steps, dt);
            }
        }

        if let Ok(mut s) = shared.snapshot.lock() {
            *s = Snapshot::of(&car, &out, &controls, steps as f64 * dt, &s);
            s.hud = hud_data(&car, &out, &controls, lock_deg, ffb_meter, &timer, steps as f64 * dt);
            s.hud.race = race_view;
            s.hud.paused = paused;
            s.input_stamp = input_stamp;
        }
        if field.snapshots(&mut field_shots, &mut field_sounds) {
            publish_field(shared, 0, &field_shots, &field_sounds);
        }

        let t = (now - start).as_secs_f64();
        if t >= next_print {
            next_print += 0.5;
            // The FFB thread clamps the command to -1..=1 and then scales
            // it by ffb_max_output: it clips above 1, not above the cap.
            let clip = if ffb_out.abs() > 1.0 { "CLIP" } else { "" };
            let lap = timer.current(steps as f64 * dt).map_or("  -:--.---".to_string(), format_lap);
            println!(
                "{lap} {:4.0}km/h G{}{} {:4.0}rpm T{:3.0} B{:3.0} C{:3.0} | steer{:5.0} | lat{:5.2}g lon{:5.2}g | rack{:5.1}Nm {:3.0}%{clip}",
                car.body_velocity().x * 3.6,
                gear_label(out.drivetrain.gear),
                if out.drivetrain.grinding {
                    " GRIND"
                } else if out.drivetrain.knocked_out {
                    " OUT"
                } else if out.drivetrain.cranking {
                    " CRANK"
                } else if out.drivetrain.stalled {
                    " STALL"
                } else {
                    ""
                },
                out.drivetrain.rpm,
                controls.throttle * 100.0,
                controls.brake * 100.0,
                controls.clutch.unwrap_or(0.0) * 100.0,
                controls.steering_wheel_angle.to_degrees(),
                out.acceleration.y / GRAVITY,
                out.acceleration.x / GRAVITY,
                out.steering_torque,
                ffb_out.abs() * 100.0
            );
        }
        profile_scope!("physics sleep");
        sleeper.sleep_until(now + PHYSICS_LOOP_SLEEP);
    };

    // The dash goes back to idle and the beacon exits.
    drop(dash_out);
    let stats = ffb.stats();
    let ffb_latency = ffb.latency();
    let ffb_device_name = ffb.device_name().to_string();
    let ffb_result = ffb.stop();
    fs::create_dir_all("out/drive")?;
    let path = "out/drive/session.csv";
    rec.write_csv(BufWriter::new(File::create(path)?))?;
    let finished = field.finish();
    save_replay(tape, &car, finished.digest, record);
    // The pads this session ends with, for the next (APE-238).
    if let Some(p) = car.pad_thickness() {
        match pads::save(Path::new(pads::PADS_PATH), car_file, p) {
            Ok(()) => println!("pads:   {:.2} / {:.2} / {:.2} / {:.2} mm left, kept in {} (--pads carried)", p[FL] * 1e3, p[FR] * 1e3, p[RL] * 1e3, p[RR] * 1e3, pads::PADS_PATH),
            Err(e) => eprintln!("warning: the pads were not kept: {e}"),
        }
    }
    finish_session(&contact)?;
    if let Ok(mut s) = shared.session.lock() {
        *s = contact.as_ref().and_then(|c| c.race.clone());
    }
    println!(
        "\nsession: {:.0} s, {resets} resets, {:.0} ms of physics dropped (hitches)",
        (Instant::now() - start).as_secs_f64(),
        dropped.as_secs_f64() * 1e3
    );
    if !timer.laps.is_empty() {
        let valid = timer.laps.iter().filter(|l| l.valid()).count();
        println!("laps: {} ({valid} valid), best {}, ideal {}", timer.laps.len(), hud::lap_text(timer.best()), hud::lap_text(timer.ideal()));
    }
    if let Some(t) = &finished.timing {
        println!("field: {t}");
    }
    // The robots' level against yours (APE-34).
    if let (Some(yours), Some(theirs)) = (timer.best(), finished.best) {
        let level = venue.robots.pace_for(&venue.def) / Autopilot::reference_pace(&venue.def) * 100.0;
        println!(
            "robots: best lap {} at level {level:.0}; yours {} ({:+.3} s): to race them evenly, try --ai-level {:.0}",
            format_lap(theirs),
            format_lap(yours),
            yours - theirs,
            suggested_level(level, theirs, yours)
        );
    }
    print_contact(&contact);
    print_ffb_stats(&stats);
    println!("latency, input to force ({}):", ffb_device_name);
    print_ffb_latency(&ffb_latency);
    println!("telemetry: {path}");
    print_stream_stats(streamer.as_ref());
    ffb_result?;
    result.map(|()| ffb_measured(&ffb_latency))
}
