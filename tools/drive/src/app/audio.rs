//! `drive audio`: the robot's or a replay's sound to a WAV.

use crate::laps::{self, wheel_contacts};
use crate::replay::{Tape, TapeWriter, Taped};
use crate::sound::{self, SoundTap};
use apex_track::LapTimer;
use apex_vehicle::CarOutput;
use std::path::Path;
use std::time::Instant;
use super::AnyResult;
use super::playback::Playback;
use super::shared::PHYSICS_HZ;
use super::venue::{Robot, Venue, marshal_robot, track_mismatch};

/// `drive audio [SECONDS]`: the robot drives headless for SECONDS and its
/// sound goes to a WAV file.
pub(crate) fn render_robot_audio(venue: &Venue, seconds: f64, robot: Robot, out_path: &Path, volume: f32) -> AnyResult<()> {
    let track = venue.track.as_ref().ok_or("drive audio needs a track")?;
    let mut car = venue.new_car();
    let mut tape = TapeWriter::new(&venue.replay_header("robot (drive audio)"));
    let mut pilot = robot.pilot(venue);
    let mut barriers = venue.barriers();
    let mut tap = SoundTap::new(&car);
    let dt = 1.0 / f64::from(PHYSICS_HZ);
    let mut out = CarOutput::default();
    let mut frames = Vec::with_capacity((seconds / dt) as usize);
    let mut marshal = crate::marshal::Marshal::default();
    let mut timer = LapTimer::new();
    for step in 0..(seconds / dt) as u64 {
        crate::walls::before_step(&mut barriers, &mut car);
        marshal_robot(&mut marshal, venue, &mut car, &mut tape, &mut pilot, dt);
        let c = pilot.controls(track, &mut Taped { car: &mut car, tape: &mut tape }, &out, dt);
        tape.step(&c);
        out = car.step(&c, dt);
        let (impulse, scrape) = crate::walls::impulse_and_scrape(&barriers, &car, dt);
        tap.touch(impulse, scrape);
        frames.push(*tap.update(&car, &out, &c, Some(track), dt));
        let ev = timer.update(track, car.state.position, Some(&wheel_contacts(&car, &out)), (step + 1) as f64 * dt);
        for line in laps::event_lines(&ev, &timer) {
            println!("robot {line}");
        }
    }
    let samples = write_audio(&frames, dt, volume, out_path)?;
    print_plank_scrapes(&frames, &samples, dt, volume);
    Ok(())
}

/// The plank scraping in `drive audio` (APE-236): each scrape (blocks
/// of the sound in which the skids' friction energy grew; a gap under
/// 0.1 s joins two) with its time, length and friction energy, and how
/// much louder the sound is over it than the same run rendered without
/// the plank. Nothing for a car that never touched.
fn print_plank_scrapes(frames: &[apex_audio::AudioFrame], samples: &[f32], dt: f64, volume: f32) {
    let block = sound::block_steps(dt);
    let energy: Vec<f64> = frames.chunks(block).map(|c| c.last().map_or(0.0, |f| f.plank_energy)).collect();
    if energy.last().is_none_or(|&e| e <= 0.0) {
        return;
    }
    let quiet: Vec<apex_audio::AudioFrame> = frames.iter().map(|f| apex_audio::AudioFrame { plank_energy: 0.0, ..*f }).collect();
    let without = sound::render(&quiet, dt, volume);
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
    write_audio(&frames, pb.dt, volume, out_path).map(|_| ())
}

fn write_audio(frames: &[apex_audio::AudioFrame], dt: f64, volume: f32, path: &Path) -> AnyResult<Vec<f32>> {
    let wall = Instant::now();
    let (samples, peak) = sound::render_wav(frames, dt, volume, path)?;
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
