//! `drive replay`: plays a recorded session back.

use apex_core::math::Vec3;
use apex_core::latency;
use apex_core::profile;
use crate::race;
use crate::laps::{self, wheel_contacts};
use crate::replay::{self, Tape};
use crate::field::board::FocusContact;
use crate::field::{self, Field};
use crate::scene::Snapshot;
use crate::sound::SoundTap;
use apex_track::LapTimer;
use apex_platform::timing::PreciseSleeper;
use apex_tire::thermal::ZERO_CELSIUS;
use apex_vehicle::{Car, CarOutput, Controls};
use std::f64::consts::PI;
use std::fs;
use std::path::Path;
use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};
use super::config::{CONFIG_PATH, ControlsConfig, render_only_config};
use super::display::{DisplayArgs, Shot, ShotView};
use super::AnyResult;
use super::racing::{publish_field, race_step, touch_after, touch_before};
use super::render_loop::render_loop;
use super::shared::{PHYSICS_LOOP_SLEEP, PREVIEW_FFB_SCALE, Shared, hud_data, steering_lock_deg};
use super::telemetry::{print_stream_stats, start_stream, telemetry_channels, telemetry_row};
use super::venue::{Venue, surface_text, track_mismatch};

/// A replay being played into a car: the tape's commands and controls,
/// the car, and lap timing as the session had it.
pub(crate) struct Playback<'a> {
    player: replay::Player<'a>,
    venue: &'a Venue,
    pub(crate) dt: f64,
    pub(crate) car: Car,
    pub(crate) out: CarOutput,
    pub(crate) controls: Controls,
    timer: LapTimer,
    /// The other cars, driven again from their setup (APE-27), and
    /// their contacts with the recorded car (APE-28).
    field: Field,
    contact: Option<FocusContact>,
    /// The last step's contact impulse and friction power, for the
    /// sound.
    pub(crate) touch: (f64, f64),
    /// The race, as the recorded car saw it.
    race: Option<race::RaceView>,
}

impl<'a> Playback<'a> {
    pub(crate) fn new(tape: &'a Tape, venue: &'a Venue) -> Self {
        let mut field = if venue.field > 1 { venue.new_field(&venue.robots.pilot(venue)) } else { Field::default().racing(venue.race, venue.number()) };
        let car = venue.new_car();
        let contact = venue.track.as_ref().map(|t| field::touching(&car, &mut field, &venue.def, t, venue.walls()));
        Self {
            player: tape.player(),
            venue,
            dt: tape.header.dt,
            car,
            out: CarOutput::default(),
            controls: Controls::default(),
            timer: LapTimer::new(),
            field,
            contact,
            touch: (0.0, 0.0),
            race: None,
        }
    }

    /// Steps played so far.
    pub(crate) fn steps(&self) -> u64 {
        self.player.steps()
    }

    fn time(&self) -> f64 {
        self.steps() as f64 * self.dt
    }

    /// One recorded step; false at the end of the tape. Timing events
    /// come back as console lines.
    pub(crate) fn step(&mut self, lines: &mut Vec<String>) -> bool {
        let resets = self.player.resets();
        let venue = self.venue;
        let Some(c) = self.player.next_step(&mut self.car, |old| venue.reset_car(old)) else {
            return false;
        };
        if self.player.resets() != resets {
            self.timer.abort();
            lines.push("-- reset --".into());
        }
        self.controls = c;
        touch_before(&mut self.contact, &mut self.car);
        self.race = race_step(&mut self.contact, None);
        self.out = self.car.step(&c, self.dt);
        self.touch = touch_after(&mut self.contact, &self.car, self.dt);
        if let Some(track) = &self.venue.track {
            let t = self.time();
            let ev = self.timer.update(track, self.car.position, Some(&wheel_contacts(&self.car, &self.out)), t);
            lines.extend(laps::event_lines(&ev, &self.timer));
            self.field.step(track, self.dt);
        }
        true
    }

    /// Whether the car, and the other cars, ended where the recording
    /// did. Err if not.
    pub(crate) fn verdict(&self, tape: &Tape) -> AnyResult<String> {
        let car = self.car_verdict(tape)?;
        let ended = tape.end.is_some_and(|e| self.steps() >= e.steps);
        match (tape.field_digest, self.field.is_empty()) {
            (Some(want), false) if ended => {
                let got = self.field.digest();
                if got == want {
                    Ok(format!("{car}; the {} other cars too (field digest {got:016x})", self.field.len()))
                } else {
                    Err(format!("replay DIVERGED: the other cars' digest {got:016x}, recording ended at {want:016x} (the car itself: {car})").into())
                }
            }
            (None, false) if ended => Ok(format!("{car}; the {} other cars were not recorded at the end (nothing to compare)", self.field.len())),
            _ => Ok(car),
        }
    }

    /// The recorded car's part of [`Self::verdict`].
    fn car_verdict(&self, tape: &Tape) -> AnyResult<String> {
        let digest = self.car.state_digest();
        match tape.end {
            Some(e) if self.steps() < e.steps => {
                Ok(format!("stopped after {} of {} steps: nothing to compare", self.steps(), e.steps))
            }
            Some(e) if digest == e.digest => Ok(format!(
                "ends bit-identical to the recording: state digest {digest:016x} after {} steps ({:.3} s)",
                e.steps,
                self.time()
            )),
            Some(e) => Err(format!(
                "replay DIVERGED: state digest {digest:016x} after {} steps, recording ended at {:016x} \
                 (different build, or changed car, tire or track data?)",
                self.steps(),
                e.digest
            )
            .into()),
            None => Ok(format!(
                "the file has no end marker (session cut short): {} steps played, state digest {digest:016x}",
                self.steps()
            )),
        }
    }
}

/// The `count` hardest slides of a session, at least `gap` s apart: (time
/// [s], peak tire friction power [W]), in time order. Plays the tape
/// through once, headless.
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

/// `drive replay FILE`: a recorded session played into a fresh car,
/// shown like the preview (or `headless`). No devices, no force
/// feedback.
pub(crate) fn play(path: &Path, headless: bool, speed: f64, display: &DisplayArgs, stream_port: Option<u16>) -> AnyResult<()> {
    let tape = Tape::read(path)?;
    let h = &tape.header;
    let venue = Venue::from_replay(h, Path::new("data"))?;
    let duration = tape.steps() as f64 * h.dt / speed.max(1e-3);
    println!(
        "replay {}: {} steps ({:.1} s) by {}, {} bytes",
        path.display(),
        tape.steps(),
        tape.steps() as f64 * h.dt,
        h.source,
        tape.size_bytes()
    );
    println!(
        "  car {}, {}; air {:.0} degC, road {:.0} degC, tires {}, brakes {}{}{}",
        h.car,
        match &venue.track {
            Some(t) => format!("{} [{}] ({})", t.name(), h.track_id.as_deref().or(h.track.as_deref()).unwrap_or("?"), surface_text(t)),
            None => "proving ground".into(),
        },
        h.air - ZERO_CELSIUS,
        h.road - ZERO_CELSIUS,
        if h.warm_tires { "warm" } else { "at ambient" },
        if h.warm_brakes { "warm" } else { "at ambient" },
        if h.thermal_grip { "" } else { " (grip not affected)" },
        if h.auto_start { "" } else { ", no auto-start" },
    );
    if h.cold_engine {
        println!("  engine started cold, at the air's temperature");
    }
    if venue.new_car().state_digest() != h.start_digest {
        println!("  WARNING: the car as set up now differs from the recording's (changed car or tire data?): it will not replay exactly");
    }
    if let Some(w) = track_mismatch(h, &venue) {
        println!("  WARNING: {w}");
    }
    if headless {
        let wall = Instant::now();
        let mut pb = Playback::new(&tape, &venue);
        let mut lines = Vec::new();
        while pb.step(&mut lines) {
            for line in lines.drain(..) {
                println!("  {line}");
            }
        }
        println!("{:.0} s played in {:.2} s", pb.time(), wall.elapsed().as_secs_f64());
        println!("{}", pb.verdict(&tape)?);
        return Ok(());
    }

    // Screenshots: the car from behind and above just after each of
    // the hardest slides (at least 3 s apart), looking over its marks.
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
                    Shot { at, until: at, min_steer: 0.0, path: dir.join(format!("replay_slide_{}.png", k + 1)), view, wheel_left: false }
                })
                .collect()
        }
        None => Vec::new(),
    };
    let cfg: Option<ControlsConfig> = fs::read_to_string(CONFIG_PATH).ok().and_then(|s| toml::from_str(&s).ok());
    let device_scale = cfg.as_ref().map_or(PREVIEW_FFB_SCALE, |c| c.ffb_gain / c.base_max_torque_nm);
    let shared = Arc::new(Shared::default());
    if venue.field > 1 {
        // Any car in the field can be followed (APE-27).
        shared.can_follow.store(true, Ordering::SeqCst);
        println!("  {} cars: Left/Right arrows follow the previous/next car", venue.field);
        if let Some(n) = display.follow {
            shared.follow.store(n, Ordering::SeqCst);
        }
    }
    let lock_deg = steering_lock_deg(&venue.def);
    let physics_thread = {
        let (venue, shared) = (venue.clone(), Arc::clone(&shared));
        thread::Builder::new().name("physics".into()).spawn(move || -> AnyResult<()> {
            profile::thread_name("physics");
            let sleeper = PreciseSleeper::new()?;
            let mut pb = Playback::new(&tape, &venue);
            let (mut field_shots, mut field_sounds) = (Vec::new(), Vec::new());
            let mut sound_tap = SoundTap::new(&pb.car);
            let streamer = start_stream(stream_port, false);
            let mut row = Vec::with_capacity(telemetry_channels().len());
            let mut track_hint = None;
            let mut lines = Vec::new();
            let mut ended: Option<Instant> = None;
            // The replay's clock [s]: it stands while paused (P), and
            // F5 plays the session again from the start (APE-42).
            let (mut played, mut last) = (0.0, Instant::now());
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
                    // Hold the last frame a moment, then close.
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
                        shared.sound.publish(sound_tap.update(&pb.car, &pb.out, &pb.controls, venue.track.as_deref(), pb.dt));
                        for line in lines.drain(..) {
                            println!("replay {line}");
                        }
                        if let Some(s) = &streamer {
                            let device = -pb.out.steering_torque * device_scale;
                            let t = pb.time();
                            telemetry_row(&mut row, t, &pb.car, &pb.out, &pb.controls, device, venue.track.as_deref(), &mut track_hint);
                            s.push(&row);
                        }
                    }
                }
                if let Ok(mut s) = shared.snapshot.lock() {
                    *s = Snapshot::of(&pb.car, &pb.out, &pb.controls, pb.time(), &s);
                    s.hud = hud_data(&pb.car, &pb.out, &pb.controls, lock_deg, None, &pb.timer, pb.time());
                    s.hud.race = pb.race;
                    s.hud.paused = shared.paused.load(Ordering::SeqCst);
                    s.input_stamp = latency::stamp(now);
                }
                if !pb.field.is_empty() {
                    pb.field.snapshots(&mut field_shots);
                    pb.field.sounds(&mut field_sounds);
                    publish_field(&shared, 0, &field_shots, &field_sounds);
                }
                sleeper.sleep_until(now + PHYSICS_LOOP_SLEEP);
            }
            print_stream_stats(streamer.as_ref());
            println!("{}", pb.verdict(&tape)?);
            Ok(())
        })?
    };
    let render_result = render_loop(&render_only_config(cfg.as_ref()), &venue, &shared, &physics_thread, display, &shots, None);
    shared.stop.store(true, Ordering::SeqCst);
    physics_thread.join().map_err(|_| "physics thread panicked")??;
    let report = render_result?;
    println!("render: {:.0} fps average", report.fps);
    Ok(())
}
