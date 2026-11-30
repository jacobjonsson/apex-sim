use apex_render::Diagnostic;
use apex_core::math::Vec3;
use apex_core::latency;
use apex_core::profile;
use crate::replay::Tape;
use crate::scene::Snapshot;
use crate::sound::SoundTap;
use apex_platform::timing::PreciseSleeper;
use std::f64::consts::PI;
use std::fs;
use std::path::Path;
use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};
use super::config::{ControlsConfig, read_config_file, render_only_config};
use super::display::{DisplayArgs, Shot, ShotView};
use super::AnyResult;
use super::playback::{Playback, open};
use super::render_loop::render_loop;
use super::shared::{PHYSICS_LOOP_SLEEP, PREVIEW_FFB_SCALE, Shared, handoffs, hud_data, steering_lock_deg};
use super::telemetry::{FfbRow, print_stream_stats, start_stream, telemetry_channels, telemetry_row};
use super::venue::Venue;

fn hardest_slides(tape: &Tape, venue: &Venue, count: usize, gap: f64) -> Vec<(f64, f64)> {
    let mut pb = Playback::new(tape, venue);
    let mut lines = Vec::new();
    let mut power = Vec::new();
    while pb.step(&mut lines) {
        lines.clear();
        power.push((pb.time(), pb.out.corners.iter().map(|c| c.wheel.slip_power).fold(0.0, f64::max)));
    }
    let mut order: Vec<usize> = (0..power.len()).collect();
    order.sort_by(|&a, &b| power[b].1.total_cmp(&power[a].1));
    let mut picked: Vec<(f64, f64)> = Vec::new();
    for i in order {
        if picked.len() == count || power[i].1 <= 0.0 {
            break;
        }
        if picked.iter().all(|p| (p.0 - power[i].0).abs() >= gap) {
            picked.push(power[i]);
        }
    }
    picked.sort_by(|a, b| a.0.total_cmp(&b.0));
    picked
}

pub(crate) fn play(path: &Path, speed: f64, display: &DisplayArgs, stream_port: Option<u16>) -> AnyResult<()> {
    let (tape, venue) = open(path)?;
    let duration = tape.steps() as f64 * tape.header.dt / speed.max(1e-3);
    let shots: Vec<Shot> = match &display.shots {
        Some(dir) => {
            fs::create_dir_all(dir)?;
            hardest_slides(&tape, &venue, 6, 3.0)
                .into_iter()
                .filter(|&(t, _)| t + 0.6 < duration * speed)
                .enumerate()
                .map(|(k, (t, power))| {
                    let at = (t + 0.6) / speed.max(1e-3);
                    println!("  shot {}: slide of {:.0} kW at {t:.1} s", k + 1, power / 1e3);
                    let view = ShotView::Orbit { bearing: PI, distance: 9.0, height: 7.0, target: Vec3::ZERO };
                    Shot { at, until: at, min_steer: 0.0, path: dir.join(format!("replay_slide_{}.png", k + 1)), view, wheel_left: false, diagnostic: Diagnostic::Beauty }
                })
                .collect()
        }
        None => Vec::new(),
    };
    let cfg: Option<ControlsConfig> = read_config_file();
    let steering = &venue.def.params.steering;
    let device_scale = cfg.as_ref().map_or(PREVIEW_FFB_SCALE * steering.ffb_scale(), |c| c.car_ffb_command_per_nm(steering));
    let shared = Arc::new(Shared::default());
    let (mut to_render, from_physics) = handoffs();
    let lock_deg = steering_lock_deg(&venue.def);
    let physics_thread = {
        let (venue, shared) = (venue.clone(), Arc::clone(&shared));
        thread::Builder::new().name("physics".into()).spawn(move || -> AnyResult<()> {
            profile::thread_name("physics");
            let sleeper = PreciseSleeper::new()?;
            let mut pb = Playback::new(&tape, &venue);
            let mut sound_tap = SoundTap::new(&pb.car);
            let streamer = start_stream(stream_port, false);
            let mut row = Vec::with_capacity(telemetry_channels().len());
            let mut track_hint = None;
            let mut lines = Vec::new();
            let mut ended: Option<Instant> = None;
            let (mut played, mut last) = (0.0, Instant::now());
            let mut snap = Snapshot::default();
            while !shared.stop.load(Ordering::SeqCst) {
                let now = Instant::now();
                if !shared.paused.load(Ordering::SeqCst) {
                    played += (now - last).as_secs_f64() * speed;
                }
                last = now;
                if shared.restart.swap(false, Ordering::SeqCst) {
                    println!("replay: from the start");
                    pb = Playback::new(&tape, &venue);
                    sound_tap = SoundTap::new(&pb.car);
                    (played, ended) = (0.0, None);
                }
                if let Some(at) = ended {
                    if at.elapsed() > Duration::from_secs(1) {
                        break;
                    }
                } else {
                    let target = (played / pb.dt) as u64;
                    while pb.steps() < target {
                        if !pb.step(&mut lines) {
                            ended = Some(now);
                            break;
                        }
                        sound_tap.touch(pb.touch.0, pb.touch.1);
                        to_render.sound.publish(sound_tap.update(&pb.car, &pb.out, &pb.controls, venue.track.as_deref(), pb.dt));
                        for line in lines.drain(..) {
                            println!("replay {line}");
                        }
                        if let Some(s) = &streamer {
                            let device = -pb.out.steering_torque * device_scale;
                            let t = pb.time();
                            telemetry_row(&mut row, t, &pb.car, &pb.out, &pb.controls, FfbRow::command(device), venue.track.as_deref(), &mut track_hint);
                            s.push(&row);
                        }
                    }
                }
                snap = Snapshot { wear: pb.wear, ..Snapshot::of(&pb.car, &pb.out, &pb.controls, pb.time(), &snap) };
                snap.hud = hud_data(&pb.car, &pb.out, &pb.controls, lock_deg, None, &pb.timer, pb.time());
                snap.hud.paused = shared.paused.load(Ordering::SeqCst);
                snap.input_stamp = latency::stamp(now);
                to_render.snapshot.publish(&snap);
                sleeper.sleep_until(now + PHYSICS_LOOP_SLEEP);
            }
            print_stream_stats(streamer.as_ref());
            println!("{}", pb.verdict(&tape)?);
            Ok(())
        })?
    };
    let render_result = render_loop(&render_only_config(cfg.as_ref()), &venue, &shared, from_physics, &physics_thread, display, &shots, None);
    shared.stop.store(true, Ordering::SeqCst);
    physics_thread.join().map_err(|_| "physics thread panicked")??;
    let report = render_result?;
    println!("render: {:.0} fps average", report.fps);
    Ok(())
}
