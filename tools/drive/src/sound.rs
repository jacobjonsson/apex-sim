use apex_core::fmath::PortableMath;
use apex_audio::{AudioFrame, Ground, Synth};
#[cfg(windows)]
use apex_core::latest::LatestReader;
#[cfg(windows)]
use apex_platform::audio::AudioOutput;
use apex_track::{Material, Track};
use apex_vehicle::{Car, CarOutput, Controls};
use std::io::BufWriter;
use std::path::Path;

pub const SAMPLE_RATE: u32 = 48_000;
const MATERIAL_EVERY: u64 = 5;
const BUMP_THRESHOLD: f64 = 0.5;

#[derive(Debug, Clone)]
pub struct SoundTap {
    frame: AudioFrame,
    peak_torque: f64,
    shaft_ref: f64,
    fast: [f64; 4],
    slow: [f64; 4],
    steps: u64,
}

impl SoundTap {
    pub fn new(car: &Car) -> Self {
        let p = car.model().drivetrain();
        let peak_torque = p.engine.torque_curve.iter().map(|c| c[1]).fold(1.0, f64::max);
        let first = p.gearbox.ratios.first().copied().unwrap_or(1.0);
        Self { frame: AudioFrame::default(), peak_torque, shaft_ref: peak_torque * first, fast: [0.0; 4], slow: [0.0; 4], steps: 0 }
    }

    pub fn touch(&mut self, impulse: f64, scrape: f64) {
        self.frame.impacts += impulse;
        self.frame.scrape = scrape;
    }

    pub fn update(&mut self, car: &Car, out: &CarOutput, controls: &Controls, track: Option<&Track>, dt: f64) -> &AudioFrame {
        let _phase = apex_core::phase::enter(apex_core::phase::Phase::Sound);
        let d = &out.drivetrain;
        let f = &mut self.frame;
        f.rpm = d.rpm;
        f.load = d.engine_torque / self.peak_torque;
        f.throttle = controls.throttle;
        f.limiter = d.limiter;
        f.cranking = d.cranking;
        f.stalled = d.stalled;
        f.input_rpm = d.input_rpm;
        f.shaft_load = d.shaft_torque / self.shaft_ref;
        if d.dog_bounce || d.dog_ratchet {
            f.dog_knocks += d.dog_impulse.abs().max(0.1);
        } else {
            f.dog_impulses += d.dog_impulse.abs();
        }
        f.crank_angle = d.crank_angle;
        f.compression = d.compression_torque;
        f.grinding = d.grinding;
        f.speed = car.state.velocity.length();
        f.plank_energy += out.aero.plank_power * dt;
        if out.aero.plank_skids > 0 {
            f.plank_slide = out.aero.plank_slide.length();
        }
        let (a_fast, a_slow) = (1.0 - (-dt * std::f64::consts::TAU * 15.0).pexp(), 1.0 - (-dt * std::f64::consts::TAU * 0.5).pexp());
        for (i, (t, c)) in f.tires.iter_mut().zip(&out.corners).enumerate() {
            t.slip_power = c.wheel.slip_power;
            t.load = c.fz;
            if self.steps == 0 {
                self.fast[i] = c.fz;
                self.slow[i] = c.fz;
            }
            self.fast[i] += a_fast * (c.fz - self.fast[i]);
            self.slow[i] += a_slow * (c.fz - self.slow[i]);
            let spike = (c.fz - self.fast[i]).abs() / self.slow[i].max(500.0) - BUMP_THRESHOLD;
            if spike > 0.0 {
                t.add_bump(spike * dt * 20.0);
            }
            if self.steps.is_multiple_of(MATERIAL_EVERY) {
                t.ground = track.map_or(Ground::Asphalt, |tr| ground(tr.material_at(c.contact)));
            }
        }
        self.steps += 1;
        &self.frame
    }
}

fn ground(m: Material) -> Ground {
    match m {
        Material::Asphalt => Ground::Asphalt,
        Material::Line => Ground::Line,
        Material::Kerb => Ground::Kerb,
        Material::Grass => Ground::Grass,
        Material::Gravel => Ground::Gravel,
        Material::RunoffAsphalt => Ground::Asphalt,
    }
}

#[derive(Debug, Clone, Copy)]
pub struct SoundArgs {
    pub enabled: bool,
    pub volume: f32,
}

impl Default for SoundArgs {
    fn default() -> Self {
        Self { enabled: true, volume: crate::menu::settings::DEFAULT_VOLUME as f32 }
    }
}

#[cfg(windows)]
pub fn start_output(mut frames: LatestReader<AudioFrame>, args: SoundArgs) -> Option<AudioOutput> {
    if !args.enabled {
        return None;
    }
    let mut synth = Synth::new(SAMPLE_RATE as f32);
    synth.mix.master = args.volume.clamp(0.0, 1.0);
    match AudioOutput::start(SAMPLE_RATE, move |buf| synth.render(frames.read(), buf)) {
        Ok(out) => {
            println!("sound: {} Hz stereo, {:.0} ms device buffer, volume {:.2} (--volume, --no-sound)", out.sample_rate(), f64::from(out.buffer_frames()) * 1e3 / f64::from(SAMPLE_RATE), args.volume);
            Some(out)
        }
        Err(e) => {
            eprintln!("warning: no sound: {e}");
            None
        }
    }
}

#[cfg(windows)]
pub fn print_stats(out: Option<&AudioOutput>) {
    if let Some(o) = out {
        let s = o.stats();
        println!("sound: {} blocks, {:.1} s rendered, {} underruns", s.blocks, s.frames as f64 / f64::from(SAMPLE_RATE), s.underruns);
    }
}

pub fn block_steps(dt: f64) -> usize {
    ((0.010 / dt).round() as usize).max(1)
}

pub fn render_wav(frames: &[AudioFrame], dt: f64, volume: f32, path: &Path) -> std::io::Result<(Vec<f32>, f32)> {
    let samples = render(frames, dt, volume);
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    apex_audio::wav::write(BufWriter::new(std::fs::File::create(path)?), &samples, 2, SAMPLE_RATE)?;
    let peak = samples.iter().fold(0.0, |m: f32, s| m.max(s.abs()));
    Ok((samples, peak))
}

pub fn render(frames: &[AudioFrame], dt: f64, volume: f32) -> Vec<f32> {
    let mut synth = Synth::new(SAMPLE_RATE as f32);
    synth.mix.master = volume;
    let block_steps = block_steps(dt);
    let block_frames = (block_steps as f64 * dt * f64::from(SAMPLE_RATE)).round() as usize;
    let mut samples = Vec::with_capacity(frames.len() / block_steps * block_frames * 2);
    let mut buf = vec![0.0f32; block_frames * 2];
    for chunk in frames.chunks(block_steps) {
        synth.render(chunk.last().expect("chunks are non-empty"), &mut buf);
        samples.extend_from_slice(&buf);
    }
    samples
}
