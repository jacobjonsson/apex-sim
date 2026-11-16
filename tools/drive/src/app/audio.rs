//! `drive audio`: the robot's or a replay's sound to a WAV.

use apex_core::math::Vec3;
use crate::laps::{self, wheel_contacts};
use crate::replay::{Tape, TapeWriter, Taped};
use crate::field;
use crate::sound::{self, SoundTap};
use apex_track::LapTimer;
use apex_vehicle::CarOutput;
use std::path::Path;
use std::time::Instant;
use super::AnyResult;
use super::playback::Playback;
use super::racing::{marshal_focus, race_step, touch_after, touch_before, traffic};
use super::shared::PHYSICS_HZ;
use super::venue::{Robot, Venue, track_mismatch};

/// `drive audio [SECONDS]`: the robot drives headless for SECONDS and its
/// sound goes to a WAV file, with the other cars' (`--field`, APE-26)
/// as heard from its seat, or from trackside at `listen_at` [m along
/// the lap], 6 m beyond the left edge, facing the track (the robot's
/// own car then one of the field heard from there).
pub(crate) fn render_robot_audio(venue: &Venue, seconds: f64, robot: Robot, out_path: &Path, volume: f32, listen_at: Option<f64>) -> AnyResult<()> {
    let track = venue.track.as_ref().ok_or("drive audio needs a track")?;
    let mut car = venue.new_car();
    let mut tape = TapeWriter::new(&venue.replay_header("robot (drive audio)"));
    let mut pilot = robot.pilot(venue);
    let mut field = venue.new_field(&pilot);
    let mut contact = venue.track.as_ref().map(|t| field::touching(&car, &mut field, &venue.def, t, venue.walls()));
    let mut tap = SoundTap::new(&car);
    let dt = 1.0 / f64::from(PHYSICS_HZ);
    let block = sound::block_steps(dt);
    let mut out = CarOutput::default();
    let mut frames = Vec::with_capacity((seconds / dt) as usize);
    let mut others: Vec<Vec<apex_audio::OtherCar>> = Vec::new();
    // The cars' numbers in `others` order: the field's, then this car's
    // when it is heard from trackside.
    let mut numbers: Vec<u32> = field.rivals.iter().map(|r| r.number).collect();
    let trackside = listen_at.map(|at| {
        let st = track.stations()[track.station_index(at)];
        let p = st.centre + st.left * (st.half_width + 6.0) + Vec3::new(0.0, 0.0, 1.2);
        let face = -st.left;
        let v = |x: Vec3| [x.x, x.y, x.z];
        numbers.push(venue.number());
        apex_audio::Listener { position: v(p), forward: v(face), left: v(st.tangent), velocity: [0.0; 3] }
    });
    if let Some(at) = listen_at {
        println!("listening from trackside at s = {:.0} m, 6 m beyond the left edge", at.rem_euclid(track.length()));
    }
    let peak = sound::peak_torque(&car);
    let mut focus_impacts = 0.0;
    let mut marshal = field::marshal::Marshal::default();
    let mut timer = LapTimer::new();
    for step in 0..(seconds / dt) as u64 {
        touch_before(&mut contact, &mut car);
        race_step(&mut contact, Some(&mut pilot));
        marshal_focus(&mut marshal, venue, &mut car, &contact, &mut tape, &mut pilot, dt);
        let c = pilot.controls_in_traffic(track, &mut Taped { car: &mut car, tape: &mut tape }, &out, traffic(&contact), 0, dt);
        tape.step(&c);
        out = car.step(&c, dt);
        let (impulse, scrape) = touch_after(&mut contact, &car, &mut out, dt);
        tap.touch(impulse, scrape);
        focus_impacts += impulse;
        let mut frame = *tap.update(&car, &out, &c, Some(track), dt);
        field.step(track, dt);
        if let Some(l) = trackside {
            // Trackside: this car is one of the field, nothing on board.
            frame = apex_audio::AudioFrame { stalled: true, listener: l, ..Default::default() };
        }
        frames.push(frame);
        if (step as usize + 1).is_multiple_of(block) {
            let mut cars = Vec::with_capacity(field.len() + 1);
            field.sounds(&mut cars);
            if trackside.is_some() {
                cars.push(sound::other_car(&car, &out, &c, peak, focus_impacts));
            }
            others.push(cars);
        }
        let ev = timer.update(track, car.position, Some(&wheel_contacts(&car, &out)), (step + 1) as f64 * dt);
        for line in laps::event_lines(&ev, &timer) {
            println!("robot {line}");
        }
    }
    let samples = write_audio(&frames, &others, dt, volume, out_path)?;
    if trackside.is_none() {
        print_plank_scrapes(&frames, &others, &samples, dt, volume);
    }
    if trackside.is_some() {
        print_passes(&frames, &others, &numbers, &samples, block as f64 * dt);
    } else if !field.is_empty() {
        // On board: what the field adds to the car's own sound.
        let alone = sound::render(&frames, &[], dt, volume);
        let rms = |x: &[f32]| (x.iter().map(|v| f64::from(*v).powi(2)).sum::<f64>() / x.len().max(1) as f64).sqrt();
        println!("field: {} other cars heard from the seat add {:+.1} dB to the car's own sound (RMS over the run)", field.len(), 20.0 * (rms(&samples) / rms(&alone).max(1e-9)).log10());
    }
    if let Some(t) = field.timing() {
        println!("field physics: {t}");
    }
    Ok(())
}

/// The plank scraping in `drive audio` (APE-236): each scrape (blocks
/// of the sound in which the skids' friction energy grew; a gap under
/// 0.1 s joins two) with its time, length and friction energy, and how
/// much louder the sound is over it than the same run rendered without
/// the plank. Nothing for a car that never touched.
fn print_plank_scrapes(frames: &[apex_audio::AudioFrame], others: &[Vec<apex_audio::OtherCar>], samples: &[f32], dt: f64, volume: f32) {
    let block = sound::block_steps(dt);
    let energy: Vec<f64> = frames.chunks(block).map(|c| c.last().map_or(0.0, |f| f.plank_energy)).collect();
    if energy.last().is_none_or(|&e| e <= 0.0) {
        return;
    }
    let quiet: Vec<apex_audio::AudioFrame> = frames.iter().map(|f| apex_audio::AudioFrame { plank_energy: 0.0, ..*f }).collect();
    let without = sound::render(&quiet, others, dt, volume);
    let per_block = samples.len() / energy.len().max(1);
    let rms = |x: &[f32], from: usize, to: usize| {
        let x = &x[from * per_block..(to * per_block).min(x.len())];
        (x.iter().map(|v| f64::from(*v).powi(2)).sum::<f64>() / x.len().max(1) as f64).sqrt()
    };
    let block_time = block as f64 * dt;
    let gap = (0.1 / block_time).ceil() as usize;
    let mut scrapes: Vec<(usize, usize)> = Vec::new();
    for k in 0..energy.len() {
        if energy[k] > if k == 0 { 0.0 } else { energy[k - 1] } {
            match scrapes.last_mut() {
                Some(s) if k <= s.1 + gap => s.1 = k + 1,
                _ => scrapes.push((k, k + 1)),
            }
        }
    }
    println!("plank: scraped {} times, {:.1} kJ of friction all told", scrapes.len(), energy.last().unwrap_or(&0.0) / 1e3);
    for &(a, b) in &scrapes {
        let e = energy[b - 1] - if a == 0 { 0.0 } else { energy[a - 1] };
        // Over the scrape and the touchdown's thud after it.
        let to = (b + 2).min(energy.len());
        let louder = 20.0 * (rms(samples, a, to) / rms(&without, a, to).max(1e-9)).log10();
        println!("  at {:.2} s for {:.0} ms: {:.0} J, the sound {louder:+.1} dB over the run without the plank", a as f64 * block_time, (b - a) as f64 * block_time * 1e3, e);
    }
}

/// The other cars as heard in `drive audio --field`: for each time a car
/// comes within 25 m of the listener, when, how close, its level then
/// over the run's quietest second, and its Doppler ratio a second
/// before and after; and how much the field adds to the whole.
fn print_passes(frames: &[apex_audio::AudioFrame], others: &[Vec<apex_audio::OtherCar>], numbers: &[u32], samples: &[f32], block_time: f64) {
    use apex_audio::field::Placement;
    let listener = |k: usize| frames[((k + 1) * frames.len() / others.len()).min(frames.len()) - 1].listener;
    let place = |k: usize, car: usize| others[k].get(car).map(|c| Placement::of(&listener(k), c));
    // RMS of the blocks in [from, to).
    let per_block = samples.len() / others.len().max(1);
    let rms = |from: usize, to: usize| {
        let x = &samples[from.min(others.len()) * per_block..to.min(others.len()) * per_block];
        (x.iter().map(|v| f64::from(*v).powi(2)).sum::<f64>() / x.len().max(1) as f64).sqrt()
    };
    let second = (1.0 / block_time).round() as usize;
    let quietest = (0..others.len().saturating_sub(second)).step_by(second / 4).map(|k| rms(k, k + second)).fold(f64::INFINITY, f64::min);
    let db = |x: f64| 20.0 * (x / quietest.max(1e-9)).log10();
    println!("passes (within 25 m of the listener; level over the quietest second, {:.1} dBFS):", 20.0 * quietest.max(1e-9).log10());
    let cars = others.iter().map(Vec::len).max().unwrap_or(0);
    let mut passes = 0;
    for car in 0..cars {
        let mut k = 1;
        while k + 1 < others.len() {
            let d = |k: usize| place(k, car).map_or(f64::INFINITY, |p| p.distance);
            if d(k) < 25.0 && d(k) <= d(k - 1) && d(k) < d(k + 1) {
                let at = k as f64 * block_time;
                let before = place(k.saturating_sub(second), car).map_or(1.0, |p| p.doppler);
                let after = place((k + second).min(others.len() - 1), car).map_or(1.0, |p| p.doppler);
                let level = rms(k.saturating_sub(second / 10), k + second / 10);
                if passes < 40 {
                    println!(
                        "  #{:<2} at {:6.2} s, {:4.1} m: {:+5.1} dB, Doppler {:.3} before, {:.3} after",
                        numbers.get(car).copied().unwrap_or(0),
                        at,
                        d(k),
                        db(level),
                        before,
                        after
                    );
                }
                passes += 1;
                k += second;
            }
            k += 1;
        }
    }
    println!("  {passes} passes in all");
}

/// `drive audio FILE [SECONDS]`: a recorded session's sound to a WAV file.
pub(crate) fn render_replay_audio(path: &Path, seconds: Option<f64>, out_path: &Path, volume: f32) -> AnyResult<()> {
    let tape = Tape::read(path)?;
    let venue = Venue::from_replay(&tape.header, Path::new("data"))?;
    if let Some(w) = track_mismatch(&tape.header, &venue) {
        eprintln!("warning: {w}");
    }
    let mut pb = Playback::new(&tape, &venue);
    let mut tap = SoundTap::new(&pb.car);
    let limit = seconds.map_or(u64::MAX, |s| (s / pb.dt) as u64);
    let mut frames = Vec::new();
    let mut lines = Vec::new();
    while pb.steps() < limit && pb.step(&mut lines) {
        lines.clear();
        tap.touch(pb.touch.0, pb.touch.1);
        frames.push(*tap.update(&pb.car, &pb.out, &pb.controls, venue.track.as_deref(), pb.dt));
    }
    write_audio(&frames, &[], pb.dt, volume, out_path).map(|_| ())
}

fn write_audio(frames: &[apex_audio::AudioFrame], others: &[Vec<apex_audio::OtherCar>], dt: f64, volume: f32, path: &Path) -> AnyResult<Vec<f32>> {
    let wall = Instant::now();
    let (samples, peak) = sound::render_wav(frames, others, dt, volume, path)?;
    let squeal = frames.iter().filter(|f| f.tires.iter().any(|t| t.slip_power > 3_000.0)).count();
    let kerb = frames.iter().filter(|f| f.tires.iter().any(|t| t.ground == apex_audio::Ground::Kerb)).count();
    let slip = {
        let mut p: Vec<f64> = frames.iter().flat_map(|f| f.tires.iter().map(|t| t.slip_power)).collect();
        p.sort_by(f64::total_cmp);
        let q = |x: f64| p.get(((p.len() as f64 - 1.0) * x) as usize).copied().unwrap_or(0.0);
        format!("p50 {:.0} / p90 {:.0} / p99 {:.0} / max {:.0} W", q(0.5), q(0.9), q(0.99), q(1.0))
    };
    println!(
        "audio: {} ({:.1} s, peak {:.2}, rendered in {:.2} s); squeal on {:.0} % of steps, kerbs {:.0} %; tire friction power {slip}",
        path.display(),
        frames.len() as f64 * dt,
        peak,
        wall.elapsed().as_secs_f64(),
        100.0 * squeal as f64 / frames.len().max(1) as f64,
        100.0 * kerb as f64 / frames.len().max(1) as f64,
    );
    Ok(samples)
}
