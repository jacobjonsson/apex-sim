//! `drive preview`: the renderer check with a robot driving, and the GPU
//! budget report.

use apex_core::math::Vec3;
use apex_core::latency;
use apex_core::{profile, profile_frame, profile_plot, profile_scope};
use apex_platform::ffb::{FfbConfig, ForceFeedback, SimulatedAxis};
use crate::hud::ClipMeter;
use crate::laps::{self, wheel_contacts};
use crate::replay::{TapeWriter, Taped};
use crate::field::{self, Focus, Stepper};
use crate::quality::{Budget, Check};
use crate::scene::Snapshot;
use crate::sound::SoundTap;
use crate::test_scene;
use apex_track::LapTimer;
use apex_platform::timing::{PreciseSleeper, set_current_thread_time_critical};
use apex_vehicle::{CarOutput, Controls};
use std::f64::consts::{FRAC_PI_2, PI};
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::Path;
use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};
use super::config::{CONFIG_PATH, ControlsConfig, render_only_config};
use super::display::{DisplayArgs, Shot, ShotView};
use super::AnyResult;
use super::racing::{marshal_focus, print_contact, publish_field, race_step, recover, touch_after, touch_before, traffic};
use super::render_loop::{RenderReport, render_loop};
use super::shared::{PHYSICS_HZ, PHYSICS_LOOP_SLEEP, PREVIEW_FFB_SCALE, SIMULATED_WRITE_TIME, Shared, hud_data, repeatable_steps, steering_lock_deg};
use super::telemetry::{FFB_LANE, PhysicsStepTime, ffb_measured, print_ffb_latency, print_ffb_stats, print_stream_stats, start_stream, telemetry_channels, telemetry_row, write_latency_summary};
use super::venue::{Robot, Venue, save_replay};
use super::summary::{BusyTime, RunTiming};

/// `drive preview`'s latency summary.
pub(crate) const PREVIEW_LATENCY_PATH: &str = "out/drive/preview_latency.csv";

pub(crate) fn preview(venue: &Venue, seconds: f64, display: &DisplayArgs, stream_port: Option<u16>, record: &Path, robot: Robot) -> AnyResult<(RenderReport, Vec<Check>)> {
    // Other runs on this machine's GPU wait for this one (`gpu_lock`).
    let gpu = apex_platform::gpu_lock::acquire("drive preview")?;
    // The robot mid-grid, cars ahead of it and behind (APE-24).
    let venue = &venue.clone().with_field(display.field.unwrap_or(1), Focus::Middle, venue.robots);
    let cfg: Option<ControlsConfig> = fs::read_to_string(CONFIG_PATH).ok().and_then(|s| toml::from_str(&s).ok());
    // The FFB meter shows what the configured wheel would get (nothing
    // is sent to any device).
    let ffb_scale = cfg.as_ref().map(|c| c.ffb_gain / c.base_max_torque_nm);
    let shared = Arc::new(Shared::default());
    let lock_deg = steering_lock_deg(&venue.def);
    // The FFB thread runs against a simulated wheel (no device): the
    // robot turns it, physics stamps each torque with the wheel poll it
    // read, and the writes block ~1 ms like the real base's. This times
    // the software part of input to force exactly as `drive` runs it.
    let half_rotation = (cfg.as_ref().map_or(900.0, |c| c.wheel_rotation_deg) / 2.0).to_radians();
    let wheel_axis = SimulatedAxis::default();
    // The stream starts first: its FFB lane's producer goes to the FFB
    // thread, which pushes its output there every tick.
    let mut streamer = start_stream(stream_port, true);
    let output_tap = streamer.as_mut().and_then(|s| s.take_producer(FFB_LANE));
    let ffb = Arc::new(ForceFeedback::start_simulated(FfbConfig { output_tap, ..Default::default() }, wheel_axis.clone(), SIMULATED_WRITE_TIME)?);
    let repeatable = display.repeatable;
    let physics_thread = {
        let (venue, shared, ffb, record) = (venue.clone(), Arc::clone(&shared), Arc::clone(&ffb), record.to_path_buf());
        thread::Builder::new().name("physics".into()).spawn(move || -> AnyResult<(Option<BusyTime>, Option<String>)> {
            profile::thread_name("physics");
            if let Err(e) = set_current_thread_time_critical() {
                eprintln!("warning: could not raise thread priority: {e}");
            }
            let sleeper = PreciseSleeper::new()?;
            let device_scale = ffb_scale.unwrap_or(PREVIEW_FFB_SCALE);
            let mut car = venue.new_car();
            let mut sound_tap = SoundTap::new(&car);
            let mut tape = TapeWriter::new(&venue.replay_header("robot (drive preview)"));
            let mut pilot = robot.pilot(&venue);
            let mut field = venue.new_field(&pilot);
            let mut contact = venue.track.as_ref().map(|t| field::touching(&car, &mut field, &venue.def, t, venue.walls()));
            let mut marshal = field::marshal::Marshal::default();
            let mut field_shots = Vec::with_capacity(field.len());
            let mut field_sounds = Vec::with_capacity(field.len());
            field.snapshots(&mut field_shots);
            field.sounds(&mut field_sounds);
            publish_field(&shared, 0, &field_shots, &field_sounds);
            // On its own thread (see field.rs), but in step with the
            // frames under --repeatable.
            let mut field = {
                let shared = Arc::clone(&shared);
                Stepper::new(field, venue.track.as_ref(), 1.0 / f64::from(PHYSICS_HZ), repeatable, move |first, s, a| publish_field(&shared, first, s, a))?
            };
            let mut timer = LapTimer::new();
            let mut clip = ClipMeter::new();
            let mut meter = None;
            let mut race_view = None;
            let mut c = Controls::default();
            let dt = 1.0 / f64::from(PHYSICS_HZ);
            // The car where it stands, then wait for the render loop's
            // first frame: the renderer takes seconds to start (shaders,
            // sky, scenery), and a run timed from here ended that much
            // before the shots due late in it, which were dropped
            // (APE-139).
            if let Ok(mut s) = shared.snapshot.lock() {
                *s = Snapshot::of(&car, &CarOutput::default(), &c, 0.0, &s);
            }
            while !shared.rendering.load(Ordering::SeqCst) && !shared.stop.load(Ordering::SeqCst) {
                thread::sleep(Duration::from_millis(1));
            }
            let start = Instant::now();
            let mut steps = 0u64;
            let mut out = CarOutput::default();
            let mut row = Vec::with_capacity(telemetry_channels().len());
            let mut track_hint = None;
            let mut step_time = PhysicsStepTime::default();
            let mut stream_time = Duration::ZERO;
            // `--repeatable`: the run is this many steps, each frame's
            // asked for by the render loop (APE-148).
            let total = repeatable_steps(seconds);
            let running = |steps: u64| if repeatable { steps < total } else { start.elapsed().as_secs_f64() < seconds };
            while !shared.stop.load(Ordering::SeqCst) && running(steps) {
                profile_frame!("physics");
                profile_scope!("physics tick");
                let now = Instant::now();
                // The robot's "pedals" are read now; the wheel was polled
                // by the FFB thread up to a tick ago.
                let (_, wheel_stamp) = ffb.wheel_position_stamped();
                let input_stamp = latency::oldest(wheel_stamp, latency::stamp(now));
                if shared.reset.swap(false, Ordering::SeqCst) {
                    recover(&venue, &mut car, &mut tape, &contact);
                    pilot.reset();
                    timer.abort();
                }
                let target = if repeatable {
                    match shared.wanted_steps(steps) {
                        Some(wanted) => wanted.min(total),
                        None => break,
                    }
                } else {
                    (start.elapsed().as_secs_f64() / dt) as u64
                };
                let busy = Instant::now();
                while steps < target {
                    touch_before(&mut contact, &mut car);
                    race_view = race_step(&mut contact, Some(&mut pilot));
                    marshal_focus(&mut marshal, &venue, &mut car, &contact, &mut tape, &mut pilot, dt);
                    c = match &venue.track {
                        Some(track) => pilot.controls_in_traffic(track, &mut Taped { car: &mut car, tape: &mut tape }, &out, traffic(&contact), 0, dt),
                        None => {
                            let err = 15.0 - car.body_velocity().x;
                            Controls { steering_wheel_angle: 0.6, throttle: (0.5 * err).clamp(0.0, 1.0), brake: 0.0, clutch: None }
                        }
                    };
                    tape.step(&c);
                    out = car.step(&c, dt);
                    let (impulse, scrape) = touch_after(&mut contact, &car, dt);
                    sound_tap.touch(impulse, scrape);
                    shared.sound.publish(sound_tap.update(&car, &out, &c, venue.track.as_deref(), dt));
                    steps += 1;
                    wheel_axis.set(-c.steering_wheel_angle / half_rotation);
                    let device = -out.steering_torque * device_scale;
                    ffb.set_torque_stamped(device, input_stamp);
                    profile_plot!("ffb command", device);
                    meter = ffb_scale.map(|scale| clip.update(-out.steering_torque * scale, dt));
                    if let Some(s) = &streamer {
                        let t0 = Instant::now();
                        let t = (now - start).as_secs_f64();
                        telemetry_row(&mut row, t, &car, &out, &c, device, venue.track.as_deref(), &mut track_hint);
                        s.push(&row);
                        stream_time += t0.elapsed();
                    }
                    if let Some(track) = &venue.track {
                        let ev = timer.update(track, car.position, Some(&wheel_contacts(&car, &out)), steps as f64 * dt);
                        for line in laps::event_lines(&ev, &timer) {
                            println!("robot {line}");
                        }
                        // The others after the robot's force went out.
                        field.stepped(track, steps, dt);
                    }
                }
                step_time.add(busy.elapsed());
                if let Ok(mut s) = shared.snapshot.lock() {
                    *s = Snapshot::of(&car, &out, &c, steps as f64 * dt, &s);
                    s.hud = hud_data(&car, &out, &c, lock_deg, meter, &timer, steps as f64 * dt);
                    s.hud.race = race_view;
                    s.input_stamp = input_stamp;
                }
                if field.snapshots(&mut field_shots, &mut field_sounds) {
                    publish_field(&shared, 0, &field_shots, &field_sounds);
                }
                if repeatable {
                    // The frame waiting for these steps may go on.
                    shared.steps_done(steps);
                } else {
                    // Paced like `drive`'s physics loop.
                    profile_scope!("physics sleep");
                    sleeper.sleep_until(now + PHYSICS_LOOP_SLEEP);
                }
            }
            let busy = step_time.percentiles();
            step_time.print(streamer.is_some());
            let finished = field.finish();
            let field_digest = finished.digest;
            let field_timing = finished.timing.clone();
            if let Some(t) = finished.timing {
                println!("field: {t}");
            }
            print_contact(&contact);
            print_stream_stats(streamer.as_ref());
            if streamer.is_some() && steps > 0 {
                println!("telemetry on the physics thread: {:.0} ns per step (row + push)", stream_time.as_secs_f64() * 1e9 / steps as f64);
            }
            save_replay(tape, &car, field_digest, &record);
            Ok((busy, field_timing))
        })?
    };
    let cfg_for_render = render_only_config(cfg.as_ref());
    // Screenshots: cockpit at 40 % of the run, chase (from 50 %) at 90 %,
    // and the car from around it in between (each waits a little for a
    // corner); with the test scene, first that from its own cameras.
    let shots: Vec<Shot> = match &display.shots {
        Some(dir) => {
            fs::create_dir_all(dir)?;
            let mut shots = Vec::new();
            if display.test_scene {
                let anchor = test_scene::anchor(venue.track.as_deref());
                let [wide, close, discs] = test_scene::cameras(&anchor, cfg_for_render.vertical_fov_deg.to_radians());
                shots.push(Shot { at: 0.05 * seconds, path: dir.join("preview_test_scene.png"), view: ShotView::Fixed(wide), min_steer: 0.0, until: 0.0, wheel_left: false });
                shots.push(Shot { at: 0.08 * seconds, path: dir.join("preview_test_scene_close.png"), view: ShotView::Fixed(close), min_steer: 0.0, until: 0.0, wheel_left: false });
                shots.push(Shot { at: 0.09 * seconds, path: dir.join("preview_test_scene_discs.png"), view: ShotView::Fixed(discs), min_steer: 0.0, until: 0.0, wheel_left: false });
            }
            let cg = venue.def.params.mass.cg_height;
            let front_axle = venue.def.params.geometry.wheelbase * (1.0 - venue.def.params.mass.weight_front);
            let orbit = |bearing: f64, distance: f64, height: f64, target: Vec3| ShotView::Orbit { bearing, distance, height, target };
            // (from, until, min steer, name, view): fractions of the run.
            // The live camera turns to the chase view at 50 %.
            let views = [
                (0.40, 0.49, 0.06, "preview_cockpit.png", ShotView::Live),
                (0.52, 0.62, 0.06, "preview_front34.png", orbit(0.65, 4.6, 0.55, Vec3::new(0.2, 0.0, -0.1))),
                (0.60, 0.70, 0.04, "preview_side.png", orbit(FRAC_PI_2, 5.2, 0.15, Vec3::new(0.0, 0.0, -0.05))),
                (0.66, 0.78, 0.06, "preview_wheel.png", orbit(0.42, 2.5, 0.05, Vec3::new(front_axle, 0.6, 0.27 - cg))),
                // The left front from inboard, across the nose: the
                // brake disc inside the rim, hidden from outside.
                (0.80, 0.80, 0.0, "preview_disc.png", orbit(-0.1, 2.2, 0.6, Vec3::new(front_axle, 0.54, 0.27 - cg))),                    (0.74, 0.86, 0.04, "preview_rear34.png", orbit(PI - 0.6, 4.4, 0.6, Vec3::new(-0.3, 0.0, -0.1))),
                (0.90, 0.90, 0.0, "preview_chase.png", ShotView::Live),
                // The chase view and the car from above in a tight corner.
                (0.55, 0.97, 0.10, "preview_chase_corner.png", ShotView::Live),
                (0.55, 0.97, 0.10, "preview_top.png", orbit(PI, 0.6, 5.5, Vec3::new(0.25, 0.0, -0.3))),
                // From the sun's side, a little round: the car's shadow
                // on the track beyond it, and on itself.
                (0.45, 0.50, 0.0, "preview_shadow.png", ShotView::SunOrbit { bearing: 0.5, distance: 5.0, height: 2.2, target: Vec3::new(-0.3, 0.0, -0.3) }),
                // The left mirror from the driver's eye, zoomed in: what
                // is behind the car, mirrored.
                (0.35, 0.35, 0.0, "preview_mirror.png", ShotView::Mirror(0.25)),
                // The plank's sparks (APE-236), low from behind and from
                // the side, the first times they fly (a car that
                // bottoms out: the AV-21 over Cadwell's Mountain); at
                // the end of the run if they never do.
                (0.0, 0.99, 0.0, "preview_sparks.png", ShotView::Sparks { bearing: PI - 0.35, distance: 3.4, height: 0.25, target: Vec3::new(-0.6, 0.0, -0.25) }),
                (0.0, 0.99, 0.0, "preview_sparks_side.png", ShotView::Sparks { bearing: FRAC_PI_2 + 0.5, distance: 3.0, height: 0.1, target: Vec3::new(-0.8, 0.0, -0.25) }),
            ];
            for (at, until, min_steer, name, view) in views {
                shots.push(Shot { at: at * seconds, until: until * seconds, min_steer, path: dir.join(name), view, wheel_left: false });
            }
            // The cockpit with the steering wheel turned as the robot
            // drives: left past 40 deg, right past 20 deg (set on the old
            // Apex Park, whose right-handers were open); each taken at its
            // end if never.
            let cockpit = [(0.15, 0.97, 0.7, true, "preview_cockpit_left.png"), (0.15, 0.97, -0.35, false, "preview_cockpit_right.png")];
            for (at, until, min_steer, wheel_left, name) in cockpit {
                shots.push(Shot { at: at * seconds, until: until * seconds, min_steer, path: dir.join(name), view: ShotView::Cockpit, wheel_left });
            }
            // The scenery from its own cameras: the start lights from
            // the grid as the fourth column lights (the sequence starts
            // a second into the render), the pits, a tight bend's
            // barriers, the circuit from above.
            if venue.track.is_some() {
                let view = ShotView::Scenery("preview_scenery_gantry.png");
                shots.push(Shot { at: 4.4, until: 4.4, min_steer: 0.0, path: dir.join("preview_scenery_gantry.png"), view, wheel_left: false });
                let names = ["preview_scenery_pits.png", "preview_scenery_bend.png", "preview_scenery_overview.png", "preview_scenery_trees.png", "preview_scenery_horizon.png", "preview_scenery_conifer.png"];
                for (k, name) in names.into_iter().enumerate() {
                    let at = (0.10 + 0.02 * k as f64) * seconds;
                    shots.push(Shot { at, until: at, min_steer: 0.0, path: dir.join(name), view: ShotView::Scenery(name), wheel_left: false });
                }
            }
            // And posed: the rim drawn a quarter and a half turn either
            // way, to check its sign and the spokes from the seat.
            for (k, deg) in [90, -90, 180].into_iter().enumerate() {
                let name = format!("preview_cockpit_posed{deg:+}.png");
                let view = ShotView::CockpitPosed(f64::from(deg).to_radians());
                let at = (0.20 + 0.02 * k as f64) * seconds;
                shots.push(Shot { at, until: at, min_steer: 0.0, path: dir.join(name), view, wheel_left: false });
            }
            // The hands on the rim from above the nose: at a quarter to
            // three, half way through the left hand's first regrip (40
            // deg, sliding along the rim), and shuffled round at a
            // quarter and a half turn.
            for (k, deg) in [0, 40, 90, 180].into_iter().enumerate() {
                let name = format!("preview_hands{deg:+}.png");
                let view = ShotView::HandsPosed(f64::from(deg).to_radians());
                let at = (0.27 + 0.02 * k as f64) * seconds;
                shots.push(Shot { at, until: at, min_steer: 0.0, path: dir.join(name), view, wheel_left: false });
            }
            shots
        }
        None => Vec::new(),
    };
    let render_result = render_loop(&cfg_for_render, venue, &shared, &physics_thread, display, &shots, Some(seconds));
    shared.stop.store(true, Ordering::SeqCst);
    let (busy, field_timing) = physics_thread.join().map_err(|_| "physics thread panicked")??;
    let ffb_latency = ffb.latency();
    let ffb_stats = ffb.stats();
    drop(ffb);
    let mut report = render_result?;
    println!("preview ok: {:.0} fps average", report.fps);
    println!("{}", gpu.summary());
    print_ffb_stats(&ffb_stats);
    println!("latency, input to force (simulated wheel, {} ms writes):", SIMULATED_WRITE_TIME.as_millis());
    print_ffb_latency(&ffb_latency);
    report.photon.print();
    let mut rows = ffb_measured(&ffb_latency);
    rows.extend(report.photon.measured());
    report.timing = RunTiming::new(&ffb_stats, &rows, busy, field_timing);
    write_latency_summary(Path::new(PREVIEW_LATENCY_PATH), &rows)?;
    let budget = display.gpu_budget.map_or_else(Budget::default, |frame_ms| Budget { frame_ms });
    // A recording's frames wait for the copy out and the encoder: not
    // the rig's frame rate, so no budget (APE-352).
    let checks = match &report.gpu {
        _ if display.record.on() => Vec::new(),
        Some(g) => budget.check(g.frame_p99_ms, [g.shadow_ms, g.mirror_ms, g.scene_ms, g.effects_ms, g.depth_ms, g.ao_ms, g.ssr_ms, g.post_ms]),
        None => Vec::new(),
    };
    if display.record.on() {
        println!("gpu budget: not checked (recording)");
    } else if checks.is_empty() {
        println!("gpu budget: not checked (no GPU timestamps)");
    } else {
        println!("gpu budget ({:.3} ms per frame at p99, half a {:.0} Hz frame; passes their share on the mean):", budget.frame_ms, crate::quality::TARGET_HZ);
        for c in &checks {
            println!("{}", c.line());
        }
        write_budget_csv(Path::new(PREVIEW_GPU_PATH), &checks)?;
    }
    Ok((report, checks))
}

/// Where the preview writes its GPU budget lines, and the bench its
/// table.
pub(crate) const PREVIEW_GPU_PATH: &str = "out/drive/preview_gpu.csv";
fn write_budget_csv(path: &Path, checks: &[Check]) -> AnyResult<()> {
    if let Some(dir) = path.parent() {
        fs::create_dir_all(dir)?;
    }
    let mut w = BufWriter::new(File::create(path)?);
    writeln!(w, "check,statistic,measured_ms,budget_ms,verdict")?;
    for c in checks {
        writeln!(w, "{},{},{:.4},{:.4},{}", c.name, c.statistic, c.measured, c.limit, if c.pass() { "PASS" } else { "FAIL" })?;
    }
    w.flush()?;
    Ok(())
}

/// An error naming every check over budget: a run that does not hold
/// the rig's frame rate fails, loudly.
pub(crate) fn budget_verdict(checks: &[Check]) -> AnyResult<()> {
    let over: Vec<String> = checks.iter().filter(|c| !c.pass()).map(|c| format!("{} {:.3} > {:.3} ms", c.name, c.measured, c.limit)).collect();
    if over.is_empty() { Ok(()) } else { Err(format!("GPU over budget: {}", over.join(", ")).into()) }
}
