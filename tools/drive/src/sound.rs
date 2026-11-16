//! Car sound: the physics thread fills an [`AudioFrame`] every step
//! ([`SoundTap`]) and publishes it ([`SoundLink`]); the audio thread renders
//! it with an [`apex_audio::Synth`] ([`start_output`]). `drive audio` renders
//! the same sound to a WAV file instead ([`render_wav`]).
//!
//! Neither side ever waits on the other: both use `try_lock`, and a busy
//! lock just means the publish or read is skipped this time (physics
//! publishes again 1 ms later; the audio thread keeps the last frame).
//!
//! The other cars (APE-26): each field thread publishes its robots'
//! [`OtherCar`]s ([`FieldSoundLink`]) whenever it catches up; the synth
//! places them round the player's seat (`AudioFrame::listener`, from
//! [`SoundTap`]).

use apex_audio::{AudioFrame, Ground, Listener, OtherCar, Synth};
use apex_platform::audio::AudioOutput;
use apex_track::{Material, Track};
use apex_vehicle::{Car, CarOutput, Controls};
use std::io::BufWriter;
use std::path::Path;
use std::sync::{Arc, Mutex};

/// Output sample rate [Hz] (Windows converts to the device's own).
pub const SAMPLE_RATE: u32 = 48_000;
/// The material under each tire is looked up every this many steps.
const MATERIAL_EVERY: u64 = 5;
/// A load spike counts once the fast load is this far off the slow one
/// (fraction of the slow load).
const BUMP_THRESHOLD: f64 = 0.5;

/// Latest frame, shared between physics and audio.
#[derive(Debug, Default)]
pub struct SoundLink(Mutex<AudioFrame>);

impl SoundLink {
    /// Physics side: never waits.
    pub fn publish(&self, frame: &AudioFrame) {
        if let Ok(mut f) = self.0.try_lock() {
            *f = *frame;
        }
    }

    /// Audio side: never waits; `last` keeps its value if the lock is busy.
    pub fn read(&self, last: &mut AudioFrame) {
        if let Ok(f) = self.0.try_lock() {
            *last = *f;
        }
    }
}

/// The other cars' latest sound state, field threads to the audio thread.
#[derive(Debug, Default)]
pub struct FieldSoundLink(Mutex<Vec<OtherCar>>);

impl FieldSoundLink {
    /// A field thread's cars, `first` the index of its first: never waits
    /// (a busy lock skips this publish).
    pub fn publish(&self, first: usize, cars: &[OtherCar]) {
        if let Ok(mut f) = self.0.try_lock() {
            if f.len() < first + cars.len() {
                f.resize(first + cars.len(), OtherCar::default());
            }
            f[first..first + cars.len()].copy_from_slice(cars);
        }
    }

    /// Audio side: never waits; `last` keeps its value if the lock is busy.
    pub fn read(&self, last: &mut Vec<OtherCar>) {
        if let Ok(f) = self.0.try_lock() {
            last.clear();
            last.extend_from_slice(&f);
        }
    }
}

/// `car`'s sound state for another car's listener (`peak_torque` [N m]:
/// its engine's, for the load; `impacts` [N s]: its running total of
/// contact impulse).
pub fn other_car(car: &Car, out: &CarOutput, controls: &Controls, peak_torque: f64, impacts: f64) -> OtherCar {
    let d = &out.drivetrain;
    let v = |x: apex_core::math::Vec3| [x.x, x.y, x.z];
    OtherCar {
        rpm: d.rpm,
        load: d.engine_torque / peak_torque.max(1.0),
        throttle: controls.throttle,
        limiter: d.limiter,
        stalled: d.stalled,
        slip_power: out.corners.iter().map(|c| c.wheel.slip_power).sum(),
        position: v(car.position),
        velocity: v(car.velocity),
        impacts,
    }
}

/// The car's engine's peak torque [N m].
pub fn peak_torque(car: &Car) -> f64 {
    car.drivetrain().params().engine.torque_curve.iter().map(|c| c[1]).fold(1.0, f64::max)
}

/// Where the driver of `car` hears from: their head, facing forward.
pub fn listener(car: &Car) -> Listener {
    let v = |x: apex_core::math::Vec3| [x.x, x.y, x.z];
    let head = car.position + car.orientation.rotate(HEAD);
    Listener { position: v(head), forward: v(car.orientation.rotate(apex_core::math::Vec3::X)), left: v(car.orientation.rotate(apex_core::math::Vec3::Y)), velocity: v(car.velocity) }
}

/// The driver's head from the CG, body frame [m] (`car_model::HELMET`'s
/// place, near enough).
const HEAD: apex_core::math::Vec3 = apex_core::math::Vec3::new(-0.4, 0.0, 0.5);

/// Builds [`AudioFrame`]s from the car, one per physics step.
#[derive(Debug, Clone)]
pub struct SoundTap {
    frame: AudioFrame,
    peak_torque: f64,
    shaft_ref: f64,
    /// Load low-passed at ~15 Hz and ~0.5 Hz per tire [N].
    fast: [f64; 4],
    slow: [f64; 4],
    steps: u64,
}

impl SoundTap {
    pub fn new(car: &Car) -> Self {
        let p = car.drivetrain().params();
        let peak_torque = p.engine.torque_curve.iter().map(|c| c[1]).fold(1.0, f64::max);
        let first = p.gearbox.ratios.first().copied().unwrap_or(1.0);
        Self { frame: AudioFrame::default(), peak_torque, shaft_ref: peak_torque * first, fast: [0.0; 4], slow: [0.0; 4], steps: 0 }
    }

    /// The step's contacts (APE-30): their impulse [N s] adds to the
    /// running total, their friction power [W] is the scrape now.
    pub fn touch(&mut self, impulse: f64, scrape: f64) {
        self.frame.impacts += impulse;
        self.frame.scrape = scrape;
    }

    /// Fold in one physics step of `dt` and return the frame.
    pub fn update(&mut self, car: &Car, out: &CarOutput, controls: &Controls, track: Option<&Track>, dt: f64) -> &AudioFrame {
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
        // A bounce-out or a ratchet clacks; a gear going in clunks.
        if d.dog_bounce || d.dog_ratchet {
            f.dog_knocks += d.dog_impulse.abs().max(0.1);
        } else {
            f.dog_impulses += d.dog_impulse.abs();
        }
        f.crank_angle = d.crank_angle;
        f.compression = d.compression_torque;
        f.grinding = d.grinding;
        f.speed = car.velocity.length();
        f.listener = listener(car);
        // The plank scraping (APE-236): its energy as a running total.
        f.plank_energy += out.aero.plank_power * dt;
        if out.aero.plank_skids > 0 {
            f.plank_slide = out.aero.plank_slide.length();
        }
        let (a_fast, a_slow) = (1.0 - (-dt * std::f64::consts::TAU * 15.0).exp(), 1.0 - (-dt * std::f64::consts::TAU * 0.5).exp());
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
        // Paved run-off sounds like the track.
        Material::RunoffAsphalt => Ground::Asphalt,
    }
}

/// Sound settings from the command line.
#[derive(Debug, Clone, Copy)]
pub struct SoundArgs {
    pub enabled: bool,
    /// Master volume 0..1.
    pub volume: f32,
}

impl Default for SoundArgs {
    fn default() -> Self {
        Self { enabled: true, volume: crate::menu::settings::DEFAULT_VOLUME as f32 }
    }
}

/// Start playing what `link` (and `field`, the other cars) publishes.
/// Sound is optional: on failure this prints why and returns None.
pub fn start_output(link: Arc<SoundLink>, field: Arc<FieldSoundLink>, args: SoundArgs) -> Option<AudioOutput> {
    if !args.enabled {
        return None;
    }
    let mut synth = Synth::new(SAMPLE_RATE as f32);
    synth.mix.master = args.volume.clamp(0.0, 1.0);
    let mut frame = AudioFrame::default();
    let mut others = Vec::with_capacity(64);
    match AudioOutput::start(SAMPLE_RATE, move |buf| {
        link.read(&mut frame);
        field.read(&mut others);
        synth.render_with(&frame, &others, buf);
    }) {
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

/// Print the audio thread's counters (after a session).
pub fn print_stats(out: Option<&AudioOutput>) {
    if let Some(o) = out {
        let s = o.stats();
        println!("sound: {} blocks, {:.1} s rendered, {} underruns", s.blocks, s.frames as f64 / f64::from(SAMPLE_RATE), s.underruns);
    }
}

/// Physics steps per audio block in [`render_wav`]: 10 ms, like the
/// device's period.
pub fn block_steps(dt: f64) -> usize {
    ((0.010 / dt).round() as usize).max(1)
}

/// Render physics-rate `frames` (one per `dt`) to a stereo WAV at
/// [`SAMPLE_RATE`], one audio block per [`block_steps`] frames (as the
/// live audio thread would see them, roughly), with the other cars of
/// `others` (one list per block; none past its end). Returns the samples
/// (interleaved) and the peak.
pub fn render_wav(frames: &[AudioFrame], others: &[Vec<OtherCar>], dt: f64, volume: f32, path: &Path) -> std::io::Result<(Vec<f32>, f32)> {
    let samples = render(frames, others, dt, volume);
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    apex_audio::wav::write(BufWriter::new(std::fs::File::create(path)?), &samples, 2, SAMPLE_RATE)?;
    let peak = samples.iter().fold(0.0, |m: f32, s| m.max(s.abs()));
    Ok((samples, peak))
}

/// [`render_wav`]'s samples, without writing them.
pub fn render(frames: &[AudioFrame], others: &[Vec<OtherCar>], dt: f64, volume: f32) -> Vec<f32> {
    let mut synth = Synth::new(SAMPLE_RATE as f32);
    synth.mix.master = volume;
    let block_steps = block_steps(dt);
    let block_frames = (block_steps as f64 * dt * f64::from(SAMPLE_RATE)).round() as usize;
    let mut samples = Vec::with_capacity(frames.len() / block_steps * block_frames * 2);
    let mut buf = vec![0.0f32; block_frames * 2];
    for (k, chunk) in frames.chunks(block_steps).enumerate() {
        let cars = others.get(k).map_or(&[][..], Vec::as_slice);
        synth.render_with(chunk.last().expect("chunks are non-empty"), cars, &mut buf);
        samples.extend_from_slice(&buf);
    }
    samples
}
