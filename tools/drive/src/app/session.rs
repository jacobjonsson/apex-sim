use apex_core::phase::{self, Phase};
use apex_core::clock::FixedStep;
use apex_core::latency::{self, Measured};
use apex_core::telemetry::CsvRecorder;
use apex_core::{profile, profile_frame, profile_plot, profile_scope};
use apex_platform::console;
use apex_platform::dinput::{AXIS_COUNT, Access, DirectInput};
use apex_platform::ffb::{ColumnFeel, DeviceSelector, FfbConfig, ForceFeedback, OutputWindow, RimScale, SoftLock};
use crate::dash;
use crate::pads;
use crate::hud::{self, ClipMeter};
use crate::laps::{self, wheel_contacts};
use crate::replay::{CarInputs, TapeWriter, Taped};
use crate::scene::Snapshot;
use crate::sound::SoundTap;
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
use super::config::{ButtonMap, CONFIG_PATH, ControlsConfig, ShifterInput, ShifterMap, clutch_line, shifter_for_car, gear_label, parse_config, retired_key_notes};
use super::display::DisplayArgs;
use super::AnyResult;
use super::render_loop::render_loop;
use super::step_meter::StepMeter;
use super::shared::{PHYSICS_HZ, PHYSICS_LOOP_SLEEP, PhysicsOut, Shared, handoffs, hud_data, steering_lock_deg};
use super::telemetry::{FFB_LANE, FfbRow, ffb_measured, print_ffb_latency, print_ffb_stats, print_stream_stats, start_stream, telemetry_channels, telemetry_row, write_latency_summary};
use super::venue::{Ended, Venue, format_lap, recover, save_replay, surface_text};

const STARTER_MAX_CRANK: f64 = 3.0;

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
    pub(crate) fn update(&mut self, car: &Car, pressed: bool, held: bool, time: f64) -> bool {
        if pressed {
            self.crank_until = time + STARTER_MAX_CRANK;
        }
        let d = car.drivetrain();
        let running = !d.stalled() && d.rpm() >= 0.5 * car.model().drivetrain().engine.idle_rpm;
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
    let mut cfg = parse_config(&cfg_text).map_err(|e| format!("{CONFIG_PATH}: {e}"))?;
    for note in retired_key_notes(&cfg_text) {
        println!("config: {note}");
    }
    if let Some(g) = gain_override {
        cfg.ffb_gain = g;
    }
    if no_dash {
        cfg.dash.enabled = false;
    }
    console::install_ctrl_c_handler()?;
    let venue = &Venue { brake_pedal: cfg.brake_pedal(), aids: cfg.driver_aids(), ..venue.clone() };

    let shared = Arc::new(Shared::default());
    let (to_render, from_physics) = handoffs();
    let physics_thread = {
        let (cfg, venue, car_file, shared, record) = (cfg.clone(), venue.clone(), car_file.to_string(), Arc::clone(&shared), record.to_path_buf());
        thread::Builder::new()
            .name("physics".into())
            .spawn(move || physics(cfg, &venue, &car_file, &shared, to_render, stream_port, &record))?
    };

    let render_result = render_loop(&cfg, venue, &shared, from_physics, &physics_thread, display, &[], None);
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
    Ok(Ended { restart: shared.restart.load(Ordering::SeqCst) })
}

const SESSION_CSV: &str = "out/drive/session.csv";
const SESSION_LATENCY_PATH: &str = "out/drive/session_latency.csv";
pub(crate) fn column_feel(column: &ColumnParams, gain: f64, base_max_torque: f64, half_rotation: f64) -> ColumnFeel {
    ColumnFeel::at_rim(column.friction, column.damping, column.friction_speed, RimScale { gain, base_max_torque, half_rotation })
}

const DASH_EVERY: u64 = 10;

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
        rpm: out.drivetrain.mean_rpm,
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

fn physics(cfg: ControlsConfig, venue: &Venue, car_file: &str, shared: &Arc<Shared>, mut to_render: PhysicsOut, stream_port: Option<u16>, record: &Path) -> AnyResult<Vec<Measured>> {
    profile::thread_name("physics");
    let mut snap = Snapshot::default();
    let def = &venue.def;
    let di = DirectInput::new()?;
    let pedal_info = di
        .devices()?
        .into_iter()
        .find(|d| d.product_name.contains(&cfg.pedal_device))
        .ok_or_else(|| format!("pedals {:?} not found", cfg.pedal_device))?;
    let mut pedals = di.open(&pedal_info, Access::Shared)?;
    let steering = &def.params.steering;
    let car_gain = cfg.car_ffb_gain(steering);
    let half_rotation = (cfg.wheel_rotation_deg / 2.0).to_radians();
    let car_lock = steering.lock();
    let mut streamer = start_stream(stream_port, true);
    let ffb = ForceFeedback::start(FfbConfig {
        device: DeviceSelector::ProductNameContains(cfg.wheel_device.clone()),
        max_output: cfg.ffb_max_output,
        soft_lock: Some(SoftLock::at_car_lock(car_lock, half_rotation)),
        column: Some(column_feel(&steering.felt_column(), car_gain, cfg.base_max_torque_nm, half_rotation)),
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
    println!("clutch: {}", clutch_line(&cfg));
    let (car_shifter, shifter_note) = shifter_for_car(def.params.gearbox.shift, cfg.shifter.as_ref());
    if let Some(note) = shifter_note {
        println!("{note}");
    }
    let mut shifter: Option<(&ShifterMap, ShifterInput)> = match car_shifter {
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
        "ffb:    gain {} x {} = {} on a {} N m base, scaled to {:.0}% (and capped there); column friction {} N m, damping {} N m s/rad (car)",
        cfg.ffb_gain,
        steering.ffb_scale_text(),
        car_gain,
        cfg.base_max_torque_nm,
        cfg.ffb_max_output * 100.0,
        steering.felt_column().friction,
        steering.felt_column().damping,
    );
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
    let mut barriers = venue.barriers();
    if venue.pit_box().is_some() {
        println!("practice: you start in the pit lane; the lap timing starts at the start/finish line");
    }
    let mut tape = TapeWriter::new(&venue.replay_header("driver"));
    let mut timer = LapTimer::new();
    let mut track_hint = None;
    fs::create_dir_all("out/drive")?;
    let mut rec = CsvRecorder::start(telemetry_channels(), BufWriter::new(File::create(SESSION_CSV)?))?;
    let mut row = Vec::with_capacity(telemetry_channels().len());

    let start = Instant::now();
    let mut last = start;
    let mut next_print = 0.5;
    let mut prev_buttons = 0u128;
    let mut starter = StarterButton::default();
    let mut out = CarOutput::default();
    let mut controls = Controls::default();
    let mut ffb_out = 0.0;
    let mut ffb_window = OutputWindow::EMPTY;
    let mut clip = ClipMeter::new();
    let mut ffb_meter = None;
    let lock_deg = steering_lock_deg(def);
    let mut dropped = Duration::ZERO;
    let mut resets = 0;
    let mut steps: u64 = 0;
    let mut wear = crate::wear::Wear::default();
    let mut meter = StepMeter::on_this_thread();

    let result: AnyResult<()> = loop {
        profile_frame!("physics");
        profile_scope!("physics tick");
        if console::stop_requested() || shared.stop.load(Ordering::SeqCst) {
            break Ok(());
        }
        if shared.restart.load(Ordering::SeqCst) {
            println!("-- restart --");
            break Ok(());
        }
        if !ffb.is_running() {
            break Err("force-feedback thread stopped".into());
        }
        let now = Instant::now();
        let plan = clock.advance(now - last);
        last = now;
        dropped += plan.dropped;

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
        let wheel_axes = if cfg.wheel_clutch() { ffb.wheel_axes() } else { [0.0; AXIS_COUNT] };
        controls.clutch = cfg.read_clutch(&p.axes, &wheel_axes);
        let (wheel, wheel_stamp) = ffb.wheel_position_stamped();
        controls.steering_wheel_angle = -wheel * half_rotation;
        let input_stamp = latency::oldest(wheel_stamp, pedal_stamp);

        let buttons = ffb.wheel_buttons();
        let b = &cfg.buttons;
        if ButtonMap::pressed(b.pause, buttons, prev_buttons) {
            let paused = !shared.paused.fetch_xor(true, Ordering::SeqCst);
            println!("{}", if paused { "-- paused --" } else { "-- going on --" });
        }
        if ButtonMap::pressed(b.reset, buttons, prev_buttons) || shared.reset.swap(false, Ordering::SeqCst) {
            recover(venue, &mut car, &mut tape);
            timer.abort();
            resets += 1;
        }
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

        let paused = shared.paused.load(Ordering::SeqCst);
        if paused {
            ffb_out = 0.0;
            ffb.set_torque_stamped(0.0, input_stamp);
            to_render.sound.publish(&apex_audio::AudioFrame { stalled: true, ..Default::default() });
        }
        for _ in 0..if paused { 0 } else { plan.steps } {
            meter.begin();
            tape.step(&controls);
            crate::walls::before_step(&mut barriers, &mut car);
            out = car.step(&controls, dt);
            wear = wear.grown(&crate::wear::Exposure::of(&car, &out, dt));
            let (impulse, scrape) = crate::walls::impulse_and_scrape(&barriers, &car, dt);
            sound_tap.touch(impulse, scrape);
            to_render.sound.publish(sound_tap.update(&car, &out, &controls, venue.track.as_deref(), dt));
            let device = -out.steering_torque * car_gain / cfg.base_max_torque_nm;
            ffb_out = device;
            ffb.set_torque_stamped(device, input_stamp);
            profile_plot!("ffb command", device);
            ffb_meter = Some(clip.update(device, dt));

            steps += 1;
            let sim_time = steps as f64 * dt;
            let lap_events = venue.track.as_ref().map(|track| timer.update(track, car.state.position, Some(&wheel_contacts(&car, &out)), sim_time));
            distance += car.body_velocity().x.abs() * dt;
            if let Some(d) = &mut dash_out
                && steps.is_multiple_of(DASH_EVERY)
            {
                d.publish(&dash_frame(&car, &out, &controls, &timer, sim_time, distance));
            }
            let log = steps.is_multiple_of(10);
            if log || streamer.is_some() {
                let _phase = phase::enter(Phase::Telemetry);
                let t = (now - start).as_secs_f64();
                ffb_window = ffb_window.merge(ffb.take_output_window());
                telemetry_row(&mut row, t, &car, &out, &controls, FfbRow { command: ffb_out, thread: ffb_window }, venue.track.as_deref(), &mut track_hint);
                if let Some(s) = &streamer {
                    s.push(&row);
                }
                if log {
                    rec.record(&row);
                    ffb_window = OutputWindow::EMPTY;
                }
            }
            meter.end();
            if let Some(ev) = lap_events {
                for line in laps::event_lines(&ev, &timer) {
                    println!("{line}");
                }
            }
        }

        snap = Snapshot { wear, ..Snapshot::of(&car, &out, &controls, steps as f64 * dt, &snap) };
        snap.hud = hud_data(&car, &out, &controls, lock_deg, ffb_meter, &timer, steps as f64 * dt);
        snap.hud.paused = paused;
        snap.input_stamp = input_stamp;
        to_render.snapshot.publish(&snap);

        let t = (now - start).as_secs_f64();
        if t >= next_print {
            next_print += 0.5;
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

    drop(dash_out);
    let stats = ffb.stats();
    let ffb_latency = ffb.latency();
    let ffb_device_name = ffb.device_name().to_string();
    let ffb_result = ffb.stop();
    let pool_misses = rec.pool_misses();
    rec.finish()?;
    save_replay(tape, &car, record);
    if let Some(p) = car.pad_thickness() {
        match pads::save(Path::new(pads::PADS_PATH), car_file, p) {
            Ok(()) => println!("pads:   {:.2} / {:.2} / {:.2} / {:.2} mm left, kept in {} (--pads carried)", p[FL] * 1e3, p[FR] * 1e3, p[RL] * 1e3, p[RR] * 1e3, pads::PADS_PATH),
            Err(e) => eprintln!("warning: the pads were not kept: {e}"),
        }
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
    meter.print();
    print_ffb_stats(&stats);
    println!("latency, input to force ({}):", ffb_device_name);
    print_ffb_latency(&ffb_latency);
    println!("telemetry: {SESSION_CSV}");
    if pool_misses > 0 {
        println!("telemetry: {pool_misses} chunks allocated on the physics thread (the pool was dry)");
    }
    print_stream_stats(streamer.as_ref());
    ffb_result?;
    result.map(|()| ffb_measured(&ffb_latency))
}
