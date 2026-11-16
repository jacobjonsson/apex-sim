//! Car sound synthesised from physics state.
//!
//! The physics thread fills an [`AudioFrame`] (engine, gearbox, tires,
//! surface, speed) every step; the audio thread renders blocks of stereo
//! samples with a [`Synth`], interpolating between the frames it sees. The
//! sound is procedural, not sampled: every part follows the physics directly.
//!
//! - **Engine**: a four-cylinder four-stroke fires twice per revolution.
//!   Each firing is a pressure pulse, strong under load and weak on the
//!   overrun, that rings a fixed bank of exhaust resonances, so the pitch
//!   follows rpm while the timbre stays put. Cylinders differ by a few
//!   percent (the half-order rumble), the limiter cuts firings, the
//!   overrun pops now and then, and the starter whines while cranking.
//!   A dead engine (cranked, dragged) puffs at each compression's top dead
//!   centre as the physics' crank angle passes it, so the cranking sound
//!   is as lumpy as the crank's speed, the starter labouring (louder) on
//!   each compression. Intake roar rises with throttle and rpm.
//! - **Gearbox**: straight-cut gear whine at the input shaft's mesh
//!   frequency, louder under driveline torque; a clunk when a gear's dogs
//!   go in, a rasp while they grind, and a bright metallic clack-clack when
//!   they bounce out or ratchet over each other instead.
//! - **Tires**: squeal from each tire's contact-patch friction power,
//!   pitched up with slip; rolling noise with speed; kerb rumble at the
//!   ridge-passing frequency; a swish on grass; a crunch of stones in a
//!   gravel trap, faster with speed; a thump on sharp load
//!   spikes. Left tires pan left, right tires right.
//! - **Wind**: filtered noise, quadratic in speed (open cockpit).
//! - **Contact** (APE-30): a hit (another car, a barrier) is a crunch, a
//!   low thump with a burst of noise, as loud as the impulse it took; a car
//!   sliding along a barrier or another car scrapes, a band of noise
//!   rising with the friction power.
//! - **Plank** (APE-236): the skids under the floor scraping the road, as
//!   loud as their friction power: a gritty hiss whose brightness follows
//!   the sliding speed (the road's stones passing under the skid), the
//!   floor's panels ringing, and a thud through the tub as it touches down.
//! - **Other cars** ([`field`], APE-26): a cheaper engine and squeal voice
//!   each, placed round the [`Listener`] (the player's seat): level and
//!   air absorption with distance, pan, Doppler. Mixed in before the
//!   master level and soft clip ([`Synth::render_with`]).
//!
//! Everything is deterministic: the same frames give the same samples.
//! Events shorter than an audio block (a gear going in, a load spike) reach
//! the audio thread as running totals in the frame, so none is lost
//! between blocks.

mod dsp;
pub mod field;
pub mod wav;

pub use field::{FieldVoices, Listener, OtherCar};

use dsp::{Bandpass, DcBlock, Decay, Noise, OnePole, Phase, pan, smoothstep};

/// What the ground under a tire is, for its sound.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Ground {
    #[default]
    Asphalt,
    /// Painted line: asphalt for sound.
    Line,
    /// Rumble strip: ridges every [`Synth::KERB_RIDGE_LENGTH`].
    Kerb,
    Grass,
    /// A gravel trap's stones: they crunch under the tread and rattle off.
    Gravel,
}

/// One tire's state, for sound.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TireFrame {
    /// Contact-patch friction power [W].
    pub slip_power: f64,
    /// Vertical load [N].
    pub load: f64,
    pub ground: Ground,
    /// Running total of load spikes (see [`TireFrame::add_bump`]) [-].
    pub bumps: f64,
}

impl TireFrame {
    /// Add a load spike of `size` (load change over static load, already
    /// past any threshold) to the running total.
    pub fn add_bump(&mut self, size: f64) {
        self.bumps += size.max(0.0);
    }
}

/// Everything the sound needs from one physics step.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AudioFrame {
    /// Engine speed [rpm].
    pub rpm: f64,
    /// Engine torque over its peak [-]: ~1 at full throttle, negative on
    /// the overrun.
    pub load: f64,
    /// Throttle pedal 0..1.
    pub throttle: f64,
    /// Rev limiter cutting.
    pub limiter: bool,
    /// Starter engaged.
    pub cranking: bool,
    /// Engine dead (no combustion).
    pub stalled: bool,
    /// Gearbox input shaft speed [rpm].
    pub input_rpm: f64,
    /// Driveline torque over its full-throttle first-gear value [-].
    pub shaft_load: f64,
    /// Running total of |dog impulse| of the gears that went in [N m s].
    pub dog_impulses: f64,
    /// Running total of |dog impulse| of the engagements that bounced out
    /// or ratcheted instead [N m s].
    pub dog_knocks: f64,
    /// Crank angle [rad, 0..4 pi], 0 at cylinder 1's compression top dead
    /// centre: a dead engine's compressions are heard from it.
    pub crank_angle: f64,
    /// The cylinders' gas torque on a dead engine [N m]: negative while
    /// compressing (the starter labours).
    pub compression: f64,
    /// Dogs grinding (H-pattern, gear refused).
    pub grinding: bool,
    /// Car speed [m/s].
    pub speed: f64,
    /// FL, FR, RL, RR.
    pub tires: [TireFrame; 4],
    /// Where the other cars are heard from (the player's seat).
    pub listener: Listener,
    /// Running total of contact impulse (cars, barriers) [N s].
    pub impacts: f64,
    /// Friction power of contacts sliding now [W].
    pub scrape: f64,
    /// Running total of the plank's friction energy [J] (APE-236): a
    /// touchdown lasts a few steps, so the synth takes the power from the
    /// energy over each block and none is lost between them.
    pub plank_energy: f64,
    /// How fast the skids slide over the road [m/s], as of their last
    /// contact.
    pub plank_slide: f64,
}

impl AudioFrame {
    fn lerp(&self, other: &Self, t: f64) -> Self {
        let l = |a: f64, b: f64| a + (b - a) * t;
        let mut f = *other;
        f.rpm = l(self.rpm, other.rpm);
        f.load = l(self.load, other.load);
        f.throttle = l(self.throttle, other.throttle);
        f.input_rpm = l(self.input_rpm, other.input_rpm);
        f.shaft_load = l(self.shaft_load, other.shaft_load);
        f.speed = l(self.speed, other.speed);
        f.scrape = l(self.scrape, other.scrape);
        f.compression = l(self.compression, other.compression);
        // The crank turns on through the wrap at 4 pi: the short way round.
        let turn = (other.crank_angle - self.crank_angle).rem_euclid(CYCLE);
        let turn = if turn > 0.5 * CYCLE { turn - CYCLE } else { turn };
        f.crank_angle = (self.crank_angle + turn * t).rem_euclid(CYCLE);
        for (o, (a, b)) in f.tires.iter_mut().zip(self.tires.iter().zip(&other.tires)) {
            o.slip_power = l(a.slip_power, b.slip_power);
            o.load = l(a.load, b.load);
        }
        f
    }
}

/// Mix levels, all linear gains (1 = as designed).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mix {
    pub master: f32,
    pub engine: f32,
    pub gearbox: f32,
    pub tires: f32,
    pub road: f32,
    pub wind: f32,
    /// The other cars ([`field`]).
    pub others: f32,
}

impl Default for Mix {
    fn default() -> Self {
        Self { master: 0.7, engine: 1.0, gearbox: 1.0, tires: 1.0, road: 1.0, wind: 1.0, others: 1.0 }
    }
}

/// One four-stroke cycle of the crank [rad].
const CYCLE: f64 = 4.0 * std::f64::consts::PI;

/// Firing strength by cylinder in firing order: small differences make the
/// half-order rumble of a real four.
const CYLINDER_TRIM: [f32; 4] = [1.0, 0.92, 1.07, 0.96];
/// Exhaust resonances [Hz, Q, gain]: fixed, so the timbre does not slide
/// with rpm.
const EXHAUST_FORMANTS: [(f32, f32, f32); 4] = [(130.0, 1.6, 1.0), (390.0, 2.5, 0.75), (1050.0, 3.0, 0.32), (2500.0, 3.0, 0.12)];
/// Gearbox mesh teeth on the input shaft (straight-cut).
const MESH_TEETH: f32 = 23.0;
/// Starter-to-crank gear ratio (pinion on the ring gear).
const STARTER_RATIO: f32 = 11.0;
/// The plank scrape is heard from / is full at this friction power [W]
/// (its amplitude by the square root between): a light
/// touch at 60 m/s with 0.4 friction is ~1 kW per 40 N, the AV-21 landing
/// on its floor over Cadwell's Mountain ~50 kW.
const PLANK_START: f32 = 500.0;
const PLANK_FULL: f32 = 30_000.0;
/// Spacing of the road's stones under a skid [m] [est: 6-14 mm surfacing
/// aggregate]: the scrape's brightness is the sliding speed over it.
const PLANK_STONES: f32 = 0.010;
/// Squeal starts / is full at this friction power per tire [W]. The robot
/// at the limit (1.1 g) runs 3.4 kW at p99 of steps; a real slide runs
/// 15-55 kW (`drive audio` prints the spread).
const SQUEAL_START: f32 = 3_000.0;
const SQUEAL_FULL: f32 = 15_000.0;

#[derive(Debug, Clone)]
struct TireVoice {
    squeal: [Bandpass; 2],
    road: OnePole,
    grass: OnePole,
    /// Gravel: each stone's tick (its envelope, a band of bright noise).
    stone: Decay,
    stone_tone: Bandpass,
    kerb_phase: Phase,
    kerb_lp: OnePole,
    thump: Decay,
    thump_lp: OnePole,
    bumps_seen: f64,
    wobble: Phase,
}

impl TireVoice {
    fn new(sr: f32) -> Self {
        Self {
            squeal: [Bandpass::new(1000.0, 14.0, sr), Bandpass::new(1600.0, 9.0, sr)],
            road: OnePole::default(),
            grass: OnePole::default(),
            stone: Decay::default(),
            stone_tone: Bandpass::new(2500.0, 1.5, sr),
            kerb_phase: Phase::default(),
            kerb_lp: OnePole::default(),
            thump: Decay::default(),
            thump_lp: OnePole::default(),
            bumps_seen: 0.0,
            wobble: Phase::default(),
        }
    }
}

/// Renders car sound from [`AudioFrame`]s.
#[derive(Debug, Clone)]
pub struct Synth {
    sample_rate: f32,
    pub mix: Mix,
    prev: AudioFrame,
    first: bool,
    noise: Noise,
    // Engine.
    firing: Phase,
    cylinder: usize,
    pulse: Decay,
    formants: [Bandpass; 4],
    thump_lp: OnePole,
    pop: Decay,
    cut: u32,
    intake: Bandpass,
    starter: Phase,
    starter_lp: OnePole,
    /// The compression top dead centre (half revolutions) the crank was
    /// last past, for a dead engine's puffs.
    crank_tdc: f64,
    // Gearbox.
    mesh: Phase,
    clunk: Decay,
    clunk_tone: Phase,
    dogs_seen: f64,
    grind: Bandpass,
    grind_mod: Phase,
    knocks_seen: f64,
    clack: Decay,
    clack_taps: Phase,
    clack_ring: Bandpass,
    clack_tone: Phase,
    // Contact.
    impacts_seen: f64,
    crash: Decay,
    crash_lp: OnePole,
    crash_body: Bandpass,
    scrape: Bandpass,
    // Plank (APE-236): its own noise, so the rest of the car's is the
    // same with or without it.
    plank_noise: Noise,
    plank_seen: f64,
    /// This block's scrape level (0 .. 1) and the level now, eased to it.
    plank_target: f32,
    plank_level: OnePole,
    plank_hiss: Bandpass,
    plank_ring: Bandpass,
    plank_grit: OnePole,
    plank_thud: Decay,
    plank_body: Bandpass,
    // Tires and wind.
    tires: [TireVoice; 4],
    wind: OnePole,
    wind_hp: DcBlock,
    dc: [DcBlock; 2],
    // Other cars, rendered into `scratch` each block.
    field: FieldVoices,
    scratch: Vec<f32>,
}

impl Synth {
    /// Rumble-strip ridge wavelength [m] (matches apex-track's kerbs).
    pub const KERB_RIDGE_LENGTH: f64 = 0.5;

    pub fn new(sample_rate: f32) -> Self {
        let sr = sample_rate;
        Self {
            sample_rate: sr,
            mix: Mix::default(),
            prev: AudioFrame::default(),
            first: true,
            noise: Noise::new(0x5EED),
            firing: Phase::default(),
            cylinder: 0,
            pulse: Decay::default(),
            formants: EXHAUST_FORMANTS.map(|(f, q, _)| Bandpass::new(f, q, sr)),
            thump_lp: OnePole::default(),
            pop: Decay::default(),
            cut: 0,
            intake: Bandpass::new(700.0, 1.5, sr),
            starter: Phase::default(),
            starter_lp: OnePole::default(),
            crank_tdc: 0.0,
            mesh: Phase::default(),
            clunk: Decay::default(),
            clunk_tone: Phase::default(),
            dogs_seen: 0.0,
            grind: Bandpass::new(2200.0, 2.0, sr),
            grind_mod: Phase::default(),
            knocks_seen: 0.0,
            clack: Decay::default(),
            clack_taps: Phase::default(),
            clack_ring: Bandpass::new(1900.0, 5.0, sr),
            clack_tone: Phase::default(),
            impacts_seen: 0.0,
            crash: Decay::default(),
            crash_lp: OnePole::default(),
            crash_body: Bandpass::new(140.0, 1.2, sr),
            scrape: Bandpass::new(2300.0, 3.0, sr),
            plank_noise: Noise::new(0x51D_B10C),
            plank_seen: 0.0,
            plank_target: 0.0,
            plank_level: OnePole::default(),
            plank_hiss: Bandpass::new(3000.0, 1.2, sr),
            plank_ring: Bandpass::new(720.0, 6.0, sr),
            plank_grit: OnePole::default(),
            plank_thud: Decay::default(),
            plank_body: Bandpass::new(95.0, 1.5, sr),
            tires: std::array::from_fn(|_| TireVoice::new(sr)),
            wind: OnePole::default(),
            wind_hp: DcBlock::default(),
            dc: [DcBlock::default(), DcBlock::default()],
            field: FieldVoices::new(sr),
            scratch: Vec::new(),
        }
    }

    pub fn sample_rate(&self) -> f32 {
        self.sample_rate
    }

    /// Render `out.len() / 2` interleaved stereo frames, moving from the
    /// previous frame's state to `frame` across the block.
    pub fn render(&mut self, frame: &AudioFrame, out: &mut [f32]) {
        self.render_with(frame, &[], out);
    }

    /// [`Self::render`] with the other cars `others` (each at the same
    /// index from block to block) heard from `frame.listener`.
    pub fn render_with(&mut self, frame: &AudioFrame, others: &[OtherCar], out: &mut [f32]) {
        self.scratch.clear();
        if !others.is_empty() {
            self.scratch.resize(out.len(), 0.0);
            self.field.render_add(&frame.listener, others, &mut self.scratch);
        }
        if self.first {
            self.prev = *frame;
            self.dogs_seen = frame.dog_impulses;
            self.knocks_seen = frame.dog_knocks;
            self.crank_tdc = (frame.crank_angle / std::f64::consts::PI).floor();
            self.impacts_seen = frame.impacts;
            self.plank_seen = frame.plank_energy;
            for (v, t) in self.tires.iter_mut().zip(&frame.tires) {
                v.bumps_seen = t.bumps;
            }
            self.first = false;
        }
        let n = out.len() / 2;
        self.events(frame, n);
        let prev = self.prev;
        for (i, s) in out.as_chunks_mut::<2>().0.iter_mut().enumerate() {
            let f = prev.lerp(frame, (i + 1) as f64 / n as f64);
            let others = match self.scratch.get(2 * i..2 * i + 2) {
                Some(o) => (o[0], o[1]),
                None => (0.0, 0.0),
            };
            let (l, r) = self.sample(&f, others);
            s[0] = l;
            s[1] = r;
        }
        self.prev = *frame;
    }

    /// Discrete events since the last block (running totals in the frame).
    fn events(&mut self, f: &AudioFrame, frames: usize) {
        let sr = self.sample_rate;
        // The plank's power over this block; a touchdown thuds once.
        let energy = f.plank_energy - self.plank_seen;
        self.plank_seen = f.plank_energy;
        let power = if frames > 0 { (energy.max(0.0) * f64::from(sr) / frames as f64) as f32 } else { 0.0 };
        // The sound's power a share of the friction power: its amplitude
        // by the square root, faded in over the lightest touches.
        let level = (power / PLANK_FULL).sqrt().min(1.0) * smoothstep(0.5 * PLANK_START, PLANK_START, power);
        if self.plank_target < 0.02 && level > 0.05 {
            self.plank_thud.trigger(level.sqrt(), 0.06, sr);
        }
        self.plank_target = level;
        let dogs = f.dog_impulses - self.dogs_seen;
        self.dogs_seen = f.dog_impulses;
        if dogs > 0.0 {
            // ~2 N m s is a firm shift; clamp so a money shift is loud, not painful.
            let level = (dogs / 2.0).sqrt().clamp(0.15, 1.0) as f32;
            self.clunk.trigger(level, 0.035, sr);
            self.clunk_tone.0 = 0.0;
        }
        let knocks = f.dog_knocks - self.knocks_seen;
        self.knocks_seen = f.dog_knocks;
        if knocks > 0.0 {
            // The dogs skating off each other: a few sharp taps, brighter
            // than a gear going in.
            let level = (knocks / 1.0).sqrt().clamp(0.3, 1.0) as f32;
            self.clack.trigger(level, 0.05, sr);
            self.clack_taps.0 = 0.0;
        }
        let hit = f.impacts - self.impacts_seen;
        self.impacts_seen = f.impacts;
        if hit > 0.5 {
            // ~2 kN s (a firm knock) is half scale; a crash is full.
            self.crash.trigger((hit / 8000.0).sqrt().clamp(0.08, 1.0) as f32, 0.09, sr);
        }
        for (v, t) in self.tires.iter_mut().zip(&f.tires) {
            let b = t.bumps - v.bumps_seen;
            v.bumps_seen = t.bumps;
            if b > 0.0 {
                v.thump.trigger((b * 2.0).min(1.0) as f32, 0.05, sr);
            }
        }
    }

    fn sample(&mut self, f: &AudioFrame, others: (f32, f32)) -> (f32, f32) {
        let engine = self.engine(f) * self.mix.engine;
        let gearbox = self.gearbox(f) * self.mix.gearbox;
        let wind = self.wind(f) * self.mix.wind;
        let contact = (self.contact(f) + self.plank(f)) * self.mix.road;
        // The engine sits behind the driver: centred. Gearbox likewise.
        let mut l = engine + gearbox + wind + contact + others.0 * self.mix.others;
        let mut r = engine + gearbox + wind + contact + others.1 * self.mix.others;
        let speed = f.speed as f32;
        for i in 0..4 {
            let (tl, tr) = self.tire(i, f, speed);
            l += tl;
            r += tr;
        }
        let m = self.mix.master;
        let l = self.dc[0].process(l * m);
        let r = self.dc[1].process(r * m);
        // Soft clip: never past full scale, gentle below it.
        (l.tanh(), r.tanh())
    }

    fn engine(&mut self, f: &AudioFrame) -> f32 {
        let sr = self.sample_rate;
        let rpm = f.rpm.max(0.0) as f32;
        let load = f.load as f32;
        let running = !f.stalled;
        // Four-stroke four: two firings per revolution.
        let firing_rate = rpm / 60.0 * 2.0;
        // Running, the firings follow the rpm; dead, each compression's top
        // dead centre as the crank passes it (every half turn on a four).
        let tdc = (f.crank_angle / std::f64::consts::PI).floor();
        let past_tdc = tdc != self.crank_tdc;
        self.crank_tdc = tdc;
        let fires = if running { rpm > 30.0 && self.firing.advance(firing_rate, sr) } else { past_tdc && rpm > 5.0 };
        if fires {
            self.cylinder = (self.cylinder + 1) % 4;
            let trim = CYLINDER_TRIM[self.cylinder];
            let period = 1.0 / firing_rate.max(1.0);
            let mut strength = if running {
                if load >= 0.0 { 0.28 + 0.72 * load.min(1.2) } else { 0.16 }
            } else {
                // Compression only (cranking or dragged dead).
                0.10
            };
            if running && f.limiter {
                // Ignition cut in bursts (fire 4, cut 4): the limiter's stutter.
                self.cut = self.cut.wrapping_add(1);
                if (self.cut / 4) % 2 == 1 {
                    strength = 0.04;
                }
            }
            if running && load < -0.02 && rpm > 3500.0 && self.noise.unit() < 0.035 {
                // Unburnt mixture lighting in the hot exhaust.
                self.pop.trigger(0.9, 0.012, sr);
            }
            self.pulse.trigger(strength * trim, (0.22 * period).clamp(0.0012, 0.008), sr);
        }
        let env = self.pulse.next();
        let excite = env * (0.65 + 0.35 * self.noise.sample());
        let brightness = 0.55 + 0.6 * load.clamp(0.0, 1.0);
        let mut y = 0.0;
        for (k, (bp, &(_, _, g))) in self.formants.iter_mut().zip(&EXHAUST_FORMANTS).enumerate() {
            let gain = if k >= 2 { g * brightness } else { g };
            y += gain * bp.process(excite);
        }
        self.thump_lp.set_cutoff(260.0, sr);
        y += 0.9 * self.thump_lp.process(excite);
        let pop = self.pop.next();
        y += pop * self.noise.sample() * 0.8;

        // Intake roar with throttle.
        self.intake.set(500.0 + rpm * 0.12, 1.4, sr);
        let roar = self.intake.process(self.noise.sample()) * (f.throttle as f32) * (rpm / 7000.0).min(1.2) * 0.35;

        // Starter whine while cranking.
        let mut starter = 0.0;
        if f.cranking {
            self.starter.advance(rpm.max(150.0) / 60.0 * STARTER_RATIO, sr);
            self.starter_lp.set_cutoff(900.0, sr);
            // Labouring (louder) against each compression.
            let labour = (-f.compression as f32 / 80.0).clamp(0.0, 1.0);
            starter = self.starter_lp.process(self.starter.saw()) * 0.25 * (0.7 + 0.6 * labour);
        }
        let level = 0.35 + 0.65 * (rpm / 6500.0).min(1.15);
        (y * 2.2 + roar) * level + starter
    }

    fn gearbox(&mut self, f: &AudioFrame) -> f32 {
        let sr = self.sample_rate;
        let mesh_freq = f.input_rpm.abs() as f32 / 60.0 * MESH_TEETH;
        self.mesh.advance(mesh_freq, sr);
        let x = self.mesh.0 * std::f32::consts::TAU;
        let whine_level = if mesh_freq > 40.0 { 0.012 + 0.035 * (f.shaft_load.abs() as f32).min(1.5) } else { 0.0 };
        let whine = (x.sin() + 0.35 * (2.0 * x).sin()) * whine_level;

        let c = self.clunk.next();
        let mut clunk = 0.0;
        if c > 0.0 {
            self.clunk_tone.advance(75.0, sr);
            clunk = c * (0.6 * self.clunk_tone.sin() + 0.4 * self.noise.sample() * (c * c));
        }
        let k = self.clack.next();
        let mut clack = 0.0;
        if k > 0.0 {
            // Taps ~25 ms apart, each a sharp ring of the casing.
            self.clack_taps.advance(40.0, sr);
            self.clack_tone.advance(420.0, sr);
            let tap = (1.0 - self.clack_taps.0).powi(12);
            clack = k * tap * (self.clack_ring.process(self.noise.sample()) * 3.0 + 0.4 * self.clack_tone.sin());
        } else {
            self.clack_ring.process(0.0);
        }
        let mut grind = 0.0;
        if f.grinding {
            self.grind_mod.advance(32.0, sr);
            grind = self.grind.process(self.noise.sample()) * (0.5 + 0.5 * self.grind_mod.saw()) * 0.6;
        }
        whine + clunk * 0.7 + grind + clack * 0.8
    }

    fn tire(&mut self, i: usize, f: &AudioFrame, speed: f32) -> (f32, f32) {
        let sr = self.sample_rate;
        let t = &f.tires[i];
        let n1 = self.noise.sample();
        let n2 = self.noise.sample();
        let v = &mut self.tires[i];
        let rolling = smoothstep(0.3, 3.0, speed);
        let mut squeal = 0.0;
        let mut surface;
        match t.ground {
            Ground::Asphalt | Ground::Line | Ground::Kerb => {
                let p = t.slip_power as f32;
                let amount = smoothstep(SQUEAL_START, SQUEAL_FULL, p) * rolling;
                if amount > 0.0 {
                    // Pitch rises as the tire slides harder; a slow wobble keeps it alive.
                    v.wobble.advance(5.5 + i as f32 * 0.7, sr);
                    let pitch = 850.0 + 500.0 * smoothstep(SQUEAL_START, 3.0 * SQUEAL_FULL, p) + 25.0 * v.wobble.sin();
                    v.squeal[0].set(pitch, 14.0, sr);
                    v.squeal[1].set(pitch * 1.62, 9.0, sr);
                    squeal = (v.squeal[0].process(n1) * 3.2 + v.squeal[1].process(n1) * 1.4) * amount * 0.22;
                } else {
                    v.squeal[0].process(0.0);
                    v.squeal[1].process(0.0);
                }
                v.road.set_cutoff(120.0 + speed * 9.0, sr);
                surface = v.road.process(n2) * (speed / 50.0).min(1.6).powf(1.2) * 0.08;
                if t.ground == Ground::Kerb {
                    let ridge = speed / Synth::KERB_RIDGE_LENGTH as f32;
                    v.kerb_phase.advance(ridge, sr);
                    let bump = (std::f32::consts::PI * v.kerb_phase.0).sin().powi(6);
                    v.kerb_lp.set_cutoff(400.0, sr);
                    surface += v.kerb_lp.process(bump + 0.15 * n2) * (speed / 20.0).min(1.0) * 0.45;
                }
            }
            Ground::Grass => {
                v.grass.set_cutoff(700.0 + speed * 10.0, sr);
                surface = v.grass.process(n2) * (speed / 25.0).min(1.3) * 0.35;
            }
            Ground::Gravel => {
                // Stones struck by the tread: ticks of bright noise at
                // random, more of them the faster it rolls (a tread ~0.2 m
                // long over ~1.5 cm stones: some hundreds a second at
                // speed), each a few milliseconds; under them the duller
                // rush of the bed shifting.
                let rate = 30.0 + 18.0 * speed;
                if self.noise.unit() < rate / sr {
                    let strike = 0.4 + 0.6 * self.noise.unit();
                    v.stone.trigger(strike, 0.003, sr);
                }
                v.stone_tone.set(1800.0 + 900.0 * (n1 * 0.5 + 0.5), 1.5, sr);
                let tick = v.stone_tone.process(n1) * v.stone.next() * 6.0;
                v.grass.set_cutoff(400.0 + speed * 8.0, sr);
                let bed = v.grass.process(n2);
                surface = (tick + 0.5 * bed) * (speed / 20.0).min(1.3) * rolling * 0.4;
            }
        }
        let thump_env = v.thump.next();
        v.thump_lp.set_cutoff(140.0, sr);
        let thump = v.thump_lp.process(thump_env * (0.7 + 0.3 * n1)) * 1.2;
        let mono = squeal * self.mix.tires + (surface + thump) * self.mix.road;
        // Left tires (FL, RL) left, right tires right; not hard-panned.
        let (gl, gr) = pan(if i.is_multiple_of(2) { -0.6 } else { 0.6 });
        (mono * gl, mono * gr)
    }

    /// Crunch and scrape.
    fn contact(&mut self, f: &AudioFrame) -> f32 {
        let sr = self.sample_rate;
        let env = self.crash.next();
        let mut y = 0.0;
        if env > 0.0 {
            // Noise only while something sounds: the rest of the car's
            // noise stays as it was without contact.
            let n = self.noise.sample();
            self.crash_lp.set_cutoff(900.0, sr);
            y += (self.crash_lp.process(n) * 1.4 + self.crash_body.process(n) * 3.0) * env;
        } else {
            self.crash_body.process(0.0);
        }
        let s = smoothstep(500.0, 30_000.0, f.scrape as f32);
        if s > 0.0 {
            y += self.scrape.process(self.noise.sample()) * s * 0.5;
        }
        y
    }

    /// The plank scraping (APE-236): a gritty hiss, brighter the faster
    /// the skids slide (the road's stones passing under them at
    /// [`PLANK_STONES`] apart), the floor's panels ringing, and the thud
    /// of the touchdown through the tub. Silent, and no noise drawn,
    /// without contact.
    fn plank(&mut self, f: &AudioFrame) -> f32 {
        let sr = self.sample_rate;
        // ~5 ms to reach the block's level: a touchdown starts sharp.
        self.plank_level.set_cutoff(30.0, sr);
        let level = self.plank_level.process(self.plank_target);
        let thud = self.plank_thud.next();
        if level < 1e-4 && thud <= 0.0 {
            return 0.0;
        }
        let n = self.plank_noise.sample();
        let slide = (f.plank_slide as f32).max(0.0);
        self.plank_hiss.set((slide / PLANK_STONES).clamp(900.0, 6500.0), 1.2, sr);
        // Grit: the hiss comes in bursts as the bigger stones strike.
        self.plank_grit.set_cutoff(60.0 + 3.0 * slide, sr);
        let g = self.plank_grit.process(self.plank_noise.sample()) * 3.0;
        let grit = 0.35 + g * g;
        let scrape = self.plank_hiss.process(n) * grit * 0.9 + self.plank_ring.process(n) * 1.2;
        let body = self.plank_body.process(n) * thud * 4.0;
        // Right under the seat, through the tub: as loud as a barrier
        // scrape at its fullest.
        scrape * level + body
    }

    fn wind(&mut self, f: &AudioFrame) -> f32 {
        let sr = self.sample_rate;
        let speed = f.speed as f32;
        if speed < 1.0 {
            return 0.0;
        }
        self.wind.set_cutoff(250.0 + speed * 22.0, sr);
        let w = self.wind_hp.process(self.wind.process(self.noise.sample()));
        w * (speed / 60.0).powi(2).min(1.8) * 0.4
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SR: f32 = 48_000.0;

    fn idle() -> AudioFrame {
        AudioFrame { rpm: 1000.0, load: 0.15, ..Default::default() }
    }

    fn render(frames: &[AudioFrame], block: usize) -> Vec<f32> {
        let mut s = Synth::new(SR);
        let mut out = Vec::new();
        let mut buf = vec![0.0; block * 2];
        for f in frames {
            s.render(f, &mut buf);
            out.extend_from_slice(&buf);
        }
        out
    }

    fn hold(f: AudioFrame, seconds: f32) -> Vec<f32> {
        let blocks = (seconds * SR / 480.0) as usize;
        render(&vec![f; blocks], 480)
    }

    fn rms(x: &[f32]) -> f32 {
        (x.iter().map(|v| v * v).sum::<f32>() / x.len() as f32).sqrt()
    }

    /// Goertzel power of `freq` in the left channel.
    fn tone(x: &[f32], freq: f32) -> f32 {
        let w = std::f32::consts::TAU * freq / SR;
        let c = 2.0 * w.cos();
        let (mut s1, mut s2) = (0.0f32, 0.0f32);
        let n = x.len() / 2;
        for i in 0..n {
            let s = x[2 * i] + c * s1 - s2;
            s2 = s1;
            s1 = s;
        }
        (s1 * s1 + s2 * s2 - c * s1 * s2).sqrt() / n as f32
    }

    #[test]
    fn deterministic_finite_and_bounded() {
        let mut f = AudioFrame { rpm: 6500.0, load: 1.0, throttle: 1.0, speed: 40.0, ..Default::default() };
        f.tires[0].slip_power = 40_000.0;
        f.tires[1].ground = Ground::Kerb;
        let a = hold(f, 0.5);
        let b = hold(f, 0.5);
        assert_eq!(a, b);
        assert!(a.iter().all(|v| v.is_finite() && v.abs() < 1.0));
    }

    #[test]
    fn silent_when_dead_and_still() {
        let f = AudioFrame { stalled: true, ..Default::default() };
        assert!(rms(&hold(f, 0.3)) < 1e-4);
    }

    #[test]
    fn engine_pitch_follows_rpm() {
        // At 3000 rpm a four fires at 100 Hz: that line stands well above
        // its neighbours between harmonics.
        let x = hold(AudioFrame { rpm: 3000.0, load: 0.8, throttle: 0.8, ..Default::default() }, 1.0);
        let fire = tone(&x, 100.0);
        assert!(fire > 3.0 * tone(&x, 75.0) && fire > 3.0 * tone(&x, 125.0), "{fire} vs {} {}", tone(&x, 75.0), tone(&x, 125.0));
        let y = hold(AudioFrame { rpm: 6000.0, load: 0.8, throttle: 0.8, ..Default::default() }, 1.0);
        assert!(tone(&y, 200.0) > 3.0 * tone(&y, 150.0));
    }

    #[test]
    fn louder_under_load_and_with_revs() {
        let quiet = rms(&hold(idle(), 0.5));
        let part = rms(&hold(AudioFrame { rpm: 4000.0, load: 0.3, throttle: 0.3, ..Default::default() }, 0.5));
        let full = rms(&hold(AudioFrame { rpm: 6500.0, load: 1.0, throttle: 1.0, ..Default::default() }, 0.5));
        assert!(quiet < part && part < full, "{quiet} {part} {full}");
        assert!(full > 0.08 && full < 0.6, "full-load level {full}");
    }

    #[test]
    fn limiter_cuts_firings() {
        let on = AudioFrame { rpm: 7000.0, load: 1.0, throttle: 1.0, ..Default::default() };
        let cut = AudioFrame { limiter: true, ..on };
        // The cut makes the level stutter: short-window loudness varies
        // far more than with every cylinder firing.
        let stutter = |x: &[f32]| {
            let w: Vec<f32> = x.chunks(2 * 240).map(rms).collect();
            let mean = w.iter().sum::<f32>() / w.len() as f32;
            (w.iter().map(|v| (v - mean).powi(2)).sum::<f32>() / w.len() as f32).sqrt() / mean
        };
        let (c, o) = (stutter(&hold(cut, 0.5)), stutter(&hold(on, 0.5)));
        assert!(c > 2.0 * o, "cut {c} on {o}");
    }

    #[test]
    fn squeal_only_past_the_threshold() {
        let base = AudioFrame { stalled: true, speed: 25.0, ..Default::default() };
        let mut gentle = base;
        gentle.tires[0].slip_power = 1_500.0;
        let mut sliding = base;
        sliding.tires[0].slip_power = 30_000.0;
        let (g, s) = (hold(gentle, 0.5), hold(sliding, 0.5));
        let band = |x: &[f32]| (900..1400).step_by(50).map(|f| tone(x, f as f32)).sum::<f32>();
        assert!(band(&s) > 5.0 * band(&g), "{} vs {}", band(&s), band(&g));
        // Front left squeals left.
        let l: f32 = s.chunks(2).map(|c| c[0] * c[0]).sum();
        let r: f32 = s.chunks(2).map(|c| c[1] * c[1]).sum();
        assert!(l > 1.5 * r);
    }

    #[test]
    fn kerb_rumbles_at_the_ridge_frequency() {
        let mut f = AudioFrame { stalled: true, speed: 25.0, ..Default::default() };
        f.tires[0].ground = Ground::Kerb;
        let x = hold(f, 1.0);
        // 25 m/s over 0.5 m ridges: 50 Hz.
        assert!(tone(&x, 50.0) > 3.0 * tone(&x, 35.0));
    }

    /// Gravel crunches: louder than grass at the same speed, brighter, and
    /// it grows with speed.
    #[test]
    fn gravel_crunches_louder_and_brighter_than_grass() {
        let on = |ground: Ground, speed: f32| {
            let mut f = AudioFrame { stalled: true, speed: speed as f64, ..Default::default() };
            f.tires.iter_mut().for_each(|t| t.ground = ground);
            hold(f, 1.0)
        };
        let (gravel, grass) = (on(Ground::Gravel, 20.0), on(Ground::Grass, 20.0));
        assert!(rms(&gravel) > 1.2 * rms(&grass), "gravel {} grass {}", rms(&gravel), rms(&grass));
        assert!(tone(&gravel, 2200.0) > 2.0 * tone(&grass, 2200.0));
        assert!(rms(&on(Ground::Gravel, 30.0)) > rms(&on(Ground::Gravel, 8.0)));
        assert!(gravel.iter().all(|v| v.is_finite() && v.abs() < 1.0));
    }

    #[test]
    fn gear_clunk_fires_once_per_event() {
        let a = AudioFrame { stalled: true, ..Default::default() };
        let b = AudioFrame { dog_impulses: 1.5, ..a };
        // Event in the 3rd block, then nothing new.
        let x = render(&[a, a, b, b, b, b, b, b, b, b], 480);
        let block = |k: usize| rms(&x[k * 960..(k + 1) * 960]);
        assert!(block(1) < 1e-4);
        assert!(block(2) > 0.02, "{}", block(2));
        assert!(block(9) < 0.2 * block(2));
    }

    /// A dead engine puffs as the crank passes each compression's top dead
    /// centre (every pi on a four), not on the rpm: no puff while the
    /// crank angle stands still, one in the block that crosses a TDC.
    #[test]
    fn dead_engine_puffs_at_each_compression() {
        let dead = AudioFrame { stalled: true, rpm: 300.0, crank_angle: 0.5, ..Default::default() };
        assert!(rms(&hold(dead, 0.3)) < 1e-4, "puffs with the crank still");
        // The crank moves on by pi / 4 a block: a TDC in every fourth.
        let frames: Vec<AudioFrame> =
            (0..24).map(|k| AudioFrame { crank_angle: (0.5 + 0.25 * std::f64::consts::PI * k as f64) % CYCLE, ..dead }).collect();
        let x = render(&frames, 480);
        let block = |k: usize| rms(&x[k * 960..(k + 1) * 960]);
        // Block k moves the crank from frame k - 1's angle to frame k's:
        // 0.5 + k pi / 4 passes pi in block 4, 2 pi in block 8, ...
        for k in [4, 8, 12, 16, 20] {
            assert!(block(k) > 3.0 * block(k - 1).max(1e-5), "block {k}: {} vs {}", block(k), block(k - 1));
        }
        // (Block 16 passes the wrap at 4 pi.)
    }

    /// A bounce-out or ratchet clacks, brighter than a gear going in with
    /// the same impulse, once.
    #[test]
    fn bounce_out_clacks() {
        let a = AudioFrame { stalled: true, ..Default::default() };
        let band = |x: &[f32]| (1600..2300).step_by(100).map(|f| tone(x, f as f32)).sum::<f32>() / rms(x);
        let knock = render(&[a, a, AudioFrame { dog_knocks: 1.0, ..a }, AudioFrame { dog_knocks: 1.0, ..a }], 480);
        let clunk = render(&[a, a, AudioFrame { dog_impulses: 1.0, ..a }, AudioFrame { dog_impulses: 1.0, ..a }], 480);
        assert!(rms(&knock[2 * 960..]) > 0.02, "{}", rms(&knock[2 * 960..]));
        assert!(band(&knock[2 * 960..]) > 2.0 * band(&clunk[2 * 960..]), "{} vs {}", band(&knock[2 * 960..]), band(&clunk[2 * 960..]));
        let later = render(&[a, a, AudioFrame { dog_knocks: 1.0, ..a }].iter().copied().chain(std::iter::repeat_n(AudioFrame { dog_knocks: 1.0, ..a }, 30)).collect::<Vec<_>>(), 480);
        assert!(rms(&later[30 * 960..]) < 1e-3, "clacks on: {}", rms(&later[30 * 960..]));
    }

    /// A hit crunches, as loud as the impulse, once; a slide along a
    /// barrier scrapes while it lasts.
    #[test]
    fn contact_crunches_and_scrapes() {
        let quiet = AudioFrame { stalled: true, ..Default::default() };
        let knock = AudioFrame { impacts: 200.0, ..quiet };
        let crash = AudioFrame { impacts: 10_000.0, ..quiet };
        let level = |hit: AudioFrame| {
            let mut frames = vec![quiet, quiet];
            frames.extend(std::iter::repeat_n(hit, 60));
            let x = render(&frames, 480);
            (rms(&x[2 * 960..3 * 960]), rms(&x[61 * 960..]))
        };
        let (k, k_late) = (level(knock), level(knock).1);
        let c = level(crash);
        assert!(k.0 > 0.005 && c.0 > 2.0 * k.0, "knock {} crash {}", k.0, c.0);
        assert!(k_late < 0.05 * k.0, "rings on: {k_late} half a second after {}", k.0);
        let scraping = rms(&hold(AudioFrame { scrape: 20_000.0, ..quiet }, 0.3));
        assert!(scraping > 0.02, "scrape {scraping}");
        assert!(rms(&hold(quiet, 0.3)) < 1e-4);
    }

    /// The plank scrapes as loud as its friction power, from the energy
    /// over each block (a touchdown between two blocks is heard), brighter
    /// the faster it slides; silent without contact, and the car's other
    /// noise is the same with or without one.
    #[test]
    fn the_plank_scrapes_by_its_power_and_speed() {
        let quiet = AudioFrame { stalled: true, ..Default::default() };
        assert!(rms(&hold(quiet, 0.3)) < 1e-4);
        // `power` [W] for 30 blocks of 10 ms at `slide` [m/s].
        let scrape = |power: f64, slide: f64| {
            let mut frames = vec![quiet, quiet];
            let mut e = 0.0;
            for _ in 0..30 {
                e += power * 0.01;
                frames.push(AudioFrame { plank_energy: e, plank_slide: slide, ..quiet });
            }
            render(&frames, 480)[2 * 960..].to_vec()
        };
        let (light, hard) = (rms(&scrape(2_000.0, 50.0)), rms(&scrape(40_000.0, 50.0)));
        assert!(light > 1e-3 && hard > 3.0 * light, "light {light} hard {hard}");
        // Brighter at speed: more of it in 4-6 kHz.
        let bright = |x: &[f32]| (4000..6000).step_by(250).map(|f| tone(x, f as f32)).sum::<f32>() / rms(x);
        let (slow, fast) = (scrape(40_000.0, 12.0), scrape(40_000.0, 60.0));
        assert!(bright(&fast) > 2.0 * bright(&slow), "slow {} fast {}", bright(&slow), bright(&fast));
        // A touchdown inside one block (8 ms of it, then nothing) is heard.
        let mut frames = vec![quiet, quiet, AudioFrame { plank_energy: 400.0, plank_slide: 50.0, ..quiet }];
        frames.extend(std::iter::repeat_n(AudioFrame { plank_energy: 400.0, plank_slide: 50.0, ..quiet }, 30));
        let x = render(&frames, 480);
        assert!(rms(&x[2 * 960..4 * 960]) > 0.01, "touchdown {}", rms(&x[2 * 960..4 * 960]));
        assert!(rms(&x[30 * 960..]) < 1e-3, "rings on {}", rms(&x[30 * 960..]));
        // The engine's sound is untouched by a scrape before it.
        let engine = AudioFrame { rpm: 5000.0, load: 0.8, throttle: 0.8, speed: 30.0, ..Default::default() };
        let mut a = vec![engine; 40];
        let b = a.clone();
        for (k, f) in a.iter_mut().enumerate().take(10) {
            f.plank_energy = 100.0 * k as f64;
            f.plank_slide = 50.0;
        }
        for f in a.iter_mut().skip(10) {
            f.plank_energy = 900.0;
            f.plank_slide = 50.0;
        }
        let (xa, xb) = (render(&a, 480), render(&b, 480));
        let late = 30 * 960;
        let diff: f32 = xa[late..].iter().zip(&xb[late..]).map(|(p, q)| (p - q).abs()).fold(0.0, f32::max);
        // (But for the output's DC blocker, slowly forgetting the scrape:
        // drawn from the car's own noise, the two would differ by ~0.1.)
        assert!(diff < 5e-3, "{diff}");
    }

    #[test]
    fn block_size_does_not_change_the_sound_much() {
        // Same frames per second, different block sizes: same level.
        let f = AudioFrame { rpm: 5000.0, load: 0.9, throttle: 0.9, speed: 30.0, ..Default::default() };
        let a = rms(&render(&vec![f; 100], 480));
        let b = rms(&render(&vec![f; 400], 120));
        assert!((a / b - 1.0).abs() < 0.1, "{a} {b}");
    }
}
