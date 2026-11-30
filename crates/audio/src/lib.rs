#![deny(clippy::disallowed_types)]

mod dsp;
mod voice;
pub mod wav;

use dsp::{Bandpass, DcBlock, Decay, Noise, OnePole, Phase, pan, smoothstep};
pub use voice::{EngineVoice, FORMANTS, IntakeVoice, MAX_CYLINDERS, PopVoice, TurboVoice};

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TurboFrame {
    pub boost: f64,
    pub shaft: f64,
    pub wastegate: f64,
    pub blow_offs: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Ground {
    #[default]
    Asphalt,
    Line,
    Kerb,
    Grass,
    Gravel,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TireFrame {
    pub slip_power: f64,
    pub load: f64,
    pub ground: Ground,
    pub bumps: f64,
}

impl TireFrame {
    pub fn add_bump(&mut self, size: f64) {
        self.bumps += size.max(0.0);
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AudioFrame {
    pub rpm: f64,
    pub load: f64,
    pub throttle: f64,
    pub limiter: bool,
    pub ignition_cut: bool,
    pub turbo: TurboFrame,
    pub cranking: bool,
    pub stalled: bool,
    pub input_rpm: f64,
    pub shaft_load: f64,
    pub dog_impulses: f64,
    pub dog_knocks: f64,
    pub crank_angle: f64,
    pub compression: f64,
    pub grinding: bool,
    pub speed: f64,
    pub tires: [TireFrame; 4],
    pub impacts: f64,
    pub scrape: f64,
    pub plank_energy: f64,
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
        f.turbo.boost = l(self.turbo.boost, other.turbo.boost);
        f.turbo.shaft = l(self.turbo.shaft, other.turbo.shaft);
        f.turbo.wastegate = l(self.turbo.wastegate, other.turbo.wastegate);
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

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mix {
    pub master: f32,
    pub engine: f32,
    pub gearbox: f32,
    pub tires: f32,
    pub road: f32,
    pub wind: f32,
}

impl Default for Mix {
    fn default() -> Self {
        Self { master: 0.7, engine: 1.0, gearbox: 1.0, tires: 1.0, road: 1.0, wind: 1.0 }
    }
}

const CYCLE: f64 = 4.0 * std::f64::consts::PI;

const BRIGHT_FORMANTS_FROM: usize = 2;
const CUT_FIRING: f32 = 0.04;
const MESH_TEETH: f32 = 23.0;
const STARTER_RATIO: f32 = 11.0;
const PLANK_START: f32 = 500.0;
const PLANK_FULL: f32 = 30_000.0;
const PLANK_STONES: f32 = 0.010;
const SQUEAL_START: f32 = 3_000.0;
const SQUEAL_FULL: f32 = 15_000.0;

#[derive(Debug, Clone)]
struct TireVoice {
    squeal: [Bandpass; 2],
    road: OnePole,
    grass: OnePole,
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

#[derive(Debug, Clone, Copy)]
struct Tone {
    cylinders: usize,
    firing_intervals: [f32; MAX_CYLINDERS],
    cylinder_trim: [f32; MAX_CYLINDERS],
    formant_gains: [f32; FORMANTS],
    pulse_share: f32,
    body_hz: f32,
    body_gain: f32,
    loud_rpm: f32,
    intake: IntakeVoice,
    pops: PopVoice,
}

impl Tone {
    fn of(v: &EngineVoice) -> Self {
        Self {
            cylinders: v.cylinders.clamp(1, MAX_CYLINDERS),
            firing_intervals: EngineVoice::per_cylinder(&v.firing_intervals),
            cylinder_trim: EngineVoice::per_cylinder(&v.cylinder_trim),
            formant_gains: v.exhaust_formants.map(|[_, _, g]| g),
            pulse_share: v.pulse_share,
            body_hz: v.body_hz,
            body_gain: v.body_gain,
            loud_rpm: v.loud_rpm,
            intake: v.intake,
            pops: v.pops,
        }
    }
}

#[derive(Debug, Clone)]
struct TurboSound {
    voice: TurboVoice,
    noise: Noise,
    whistle: Phase,
    hiss: Bandpass,
    flutter: Phase,
    flutter_tone: Bandpass,
    blow_offs_seen: f64,
    blow_off: Decay,
    blow_off_tone: Bandpass,
}

impl TurboSound {
    fn new(voice: TurboVoice, sr: f32) -> Self {
        Self {
            voice,
            noise: Noise::new(0x7_0B0),
            whistle: Phase::default(),
            hiss: Bandpass::new(0.5 * voice.whistle_hz, 2.0, sr),
            flutter: Phase::default(),
            flutter_tone: Bandpass::new(900.0, 1.8, sr),
            blow_offs_seen: 0.0,
            blow_off: Decay::default(),
            blow_off_tone: Bandpass::new(2800.0, 0.9, sr),
        }
    }

    fn sample(&mut self, t: &TurboFrame, sr: f32) -> f32 {
        let v = self.voice;
        let shaft = (t.shaft as f32).clamp(0.0, 1.2);
        let boost = (t.boost as f32).clamp(0.0, 1.5);
        let gate = (t.wastegate as f32).clamp(0.0, 1.0);
        let env = self.blow_off.next();
        if shaft < 0.02 && gate <= 0.0 && env <= 0.0 {
            return 0.0;
        }
        let pitch = v.whistle_hz * shaft;
        self.whistle.advance(pitch, sr);
        let spin = shaft * shaft;
        let whistle = self.whistle.sin() * v.whistle_gain * spin * (0.35 + 0.65 * boost.min(1.0));
        self.hiss.set((0.5 * pitch).max(200.0), 2.0, sr);
        let hiss = self.hiss.process(self.noise.sample()) * v.hiss_gain * spin * boost;
        let mut flutter = 0.0;
        if gate > 0.0 {
            self.flutter.advance(v.flutter_hz * (0.7 + 0.6 * shaft), sr);
            let tap = (1.0 - self.flutter.fraction).powi(6);
            flutter = self.flutter_tone.process(self.noise.sample()) * 6.0 * tap * gate * v.flutter_gain * (0.4 + 0.6 * shaft);
        }
        let mut whoosh = 0.0;
        if env > 0.0 {
            whoosh = self.blow_off_tone.process(self.noise.sample()) * 2.0 * env * v.blow_off_gain;
        }
        whistle + hiss + flutter + whoosh
    }

    fn events(&mut self, t: &TurboFrame, sr: f32) {
        let lifts = t.blow_offs - self.blow_offs_seen;
        self.blow_offs_seen = t.blow_offs;
        if lifts > 0.0 {
            self.blow_off.trigger(lifts.min(1.0) as f32, self.voice.blow_off_s / 3.0, sr);
        }
    }
}

#[derive(Debug, Clone)]
pub struct Synth {
    sample_rate: f32,
    pub mix: Mix,
    prev: AudioFrame,
    first: bool,
    noise: Noise,
    tone: Tone,
    firing: Phase,
    cylinder: usize,
    pulse: Decay,
    formants: [Bandpass; FORMANTS],
    thump_lp: OnePole,
    pop: Decay,
    crackle_noise: Noise,
    cut: u32,
    intake: Bandpass,
    turbo: Option<TurboSound>,
    starter: Phase,
    starter_lp: OnePole,
    crank_tdc: f64,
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
    impacts_seen: f64,
    crash: Decay,
    crash_lp: OnePole,
    crash_body: Bandpass,
    scrape: Bandpass,
    plank_noise: Noise,
    plank_seen: f64,
    plank_target: f32,
    plank_level: OnePole,
    plank_hiss: Bandpass,
    plank_ring: Bandpass,
    plank_grit: OnePole,
    plank_thud: Decay,
    plank_body: Bandpass,
    tires: [TireVoice; 4],
    wind: OnePole,
    wind_hp: DcBlock,
    dc: [DcBlock; 2],
}

impl Synth {
    pub const KERB_RIDGE_LENGTH: f64 = 0.5;

    pub fn new(sample_rate: f32, voice: &EngineVoice) -> Self {
        let sr = sample_rate;
        let tone = Tone::of(voice);
        Self {
            sample_rate: sr,
            mix: Mix::default(),
            prev: AudioFrame::default(),
            first: true,
            noise: Noise::new(0x5EED),
            tone,
            firing: Phase::default(),
            cylinder: 0,
            pulse: Decay::default(),
            formants: voice.exhaust_formants.map(|[f, q, _]| Bandpass::new(f, q, sr)),
            thump_lp: OnePole::default(),
            pop: Decay::default(),
            crackle_noise: Noise::new(0x0C2A_CC1E),
            cut: 0,
            intake: Bandpass::new(tone.intake.base_hz, tone.intake.q, sr),
            turbo: voice.turbo.map(|t| TurboSound::new(t, sr)),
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
        }
    }

    pub fn sample_rate(&self) -> f32 {
        self.sample_rate
    }

    pub fn render(&mut self, frame: &AudioFrame, out: &mut [f32]) {
        if self.first {
            self.prev = *frame;
            self.dogs_seen = frame.dog_impulses;
            self.knocks_seen = frame.dog_knocks;
            self.crank_tdc = (frame.crank_angle / std::f64::consts::PI).floor();
            self.impacts_seen = frame.impacts;
            self.plank_seen = frame.plank_energy;
            if let Some(t) = &mut self.turbo {
                t.blow_offs_seen = frame.turbo.blow_offs;
            }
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
            let (l, r) = self.sample(&f);
            s[0] = l;
            s[1] = r;
        }
        self.prev = *frame;
    }

    fn events(&mut self, f: &AudioFrame, frames: usize) {
        let sr = self.sample_rate;
        let energy = f.plank_energy - self.plank_seen;
        self.plank_seen = f.plank_energy;
        let power = if frames > 0 { (energy.max(0.0) * f64::from(sr) / frames as f64) as f32 } else { 0.0 };
        let level = (power / PLANK_FULL).sqrt().min(1.0) * smoothstep(0.5 * PLANK_START, PLANK_START, power);
        if self.plank_target < 0.02 && level > 0.05 {
            self.plank_thud.trigger(level.sqrt(), 0.06, sr);
        }
        self.plank_target = level;
        let dogs = f.dog_impulses - self.dogs_seen;
        self.dogs_seen = f.dog_impulses;
        if dogs > 0.0 {
            let level = (dogs / 2.0).sqrt().clamp(0.15, 1.0) as f32;
            self.clunk.trigger(level, 0.035, sr);
            self.clunk_tone.fraction = 0.0;
        }
        let knocks = f.dog_knocks - self.knocks_seen;
        self.knocks_seen = f.dog_knocks;
        if knocks > 0.0 {
            let level = (knocks / 1.0).sqrt().clamp(0.3, 1.0) as f32;
            self.clack.trigger(level, 0.05, sr);
            self.clack_taps.fraction = 0.0;
        }
        let hit = f.impacts - self.impacts_seen;
        self.impacts_seen = f.impacts;
        if hit > 0.5 {
            self.crash.trigger((hit / 8000.0).sqrt().clamp(0.08, 1.0) as f32, 0.09, sr);
        }
        if let Some(t) = &mut self.turbo {
            t.events(&f.turbo, sr);
        }
        for (v, t) in self.tires.iter_mut().zip(&f.tires) {
            let b = t.bumps - v.bumps_seen;
            v.bumps_seen = t.bumps;
            if b > 0.0 {
                v.thump.trigger((b * 2.0).min(1.0) as f32, 0.05, sr);
            }
        }
    }

    fn sample(&mut self, f: &AudioFrame) -> (f32, f32) {
        let engine = self.engine(f) * self.mix.engine;
        let gearbox = self.gearbox(f) * self.mix.gearbox;
        let wind = self.wind(f) * self.mix.wind;
        let contact = (self.contact(f) + self.plank(f)) * self.mix.road;
        let mut l = engine + gearbox + wind + contact;
        let mut r = engine + gearbox + wind + contact;
        let speed = f.speed as f32;
        for i in 0..4 {
            let (tl, tr) = self.tire(i, f, speed);
            l += tl;
            r += tr;
        }
        let m = self.mix.master;
        let l = self.dc[0].process(l * m);
        let r = self.dc[1].process(r * m);
        (l.tanh(), r.tanh())
    }

    fn engine(&mut self, f: &AudioFrame) -> f32 {
        let sr = self.sample_rate;
        let rpm = f.rpm.max(0.0) as f32;
        let load = f.load as f32;
        let running = !f.stalled;
        let tone = self.tone;
        let cylinders = tone.cylinders;
        let firing_rate = rpm / 60.0 * (cylinders as f32 / 2.0);
        let tdc = (f.crank_angle / (CYCLE / cylinders as f64)).floor();
        let past_tdc = tdc != self.crank_tdc;
        self.crank_tdc = tdc;
        let interval = tone.firing_intervals[self.cylinder];
        let fires = if running { rpm > 30.0 && self.firing.advance(firing_rate / interval, sr) } else { past_tdc && rpm > 5.0 };
        if fires {
            self.cylinder = (self.cylinder + 1) % cylinders;
            let trim = tone.cylinder_trim[self.cylinder];
            let period = 1.0 / firing_rate.max(1.0);
            let mut strength = if running {
                if load >= 0.0 { 0.28 + 0.72 * load.min(1.2) } else { 0.16 }
            } else {
                0.10
            };
            if running && f.limiter {
                self.cut = self.cut.wrapping_add(1);
                if (self.cut / cylinders as u32) % 2 == 1 {
                    strength = CUT_FIRING;
                }
            }
            if running && load < -0.02 && rpm > tone.pops.min_rpm && self.noise.unit() < tone.pops.chance {
                self.pop.trigger(tone.pops.level, 0.012, sr);
            }
            if running && f.ignition_cut && tone.pops.cut_crackle > 0.0 {
                strength = CUT_FIRING;
                if self.crackle_noise.unit() < tone.pops.cut_crackle {
                    let bang = 0.75 + 0.5 * self.crackle_noise.unit();
                    self.pop.trigger(tone.pops.level * bang, 0.02, sr);
                }
            }
            self.pulse.trigger(strength * trim, (tone.pulse_share * period).clamp(0.0012, 0.008), sr);
        }
        let env = self.pulse.next();
        let excite = env * (0.65 + 0.35 * self.noise.sample());
        let brightness = 0.55 + 0.6 * load.clamp(0.0, 1.0);
        let mut y = 0.0;
        for (k, (bp, &g)) in self.formants.iter_mut().zip(&tone.formant_gains).enumerate() {
            let gain = if k >= BRIGHT_FORMANTS_FROM { g * brightness } else { g };
            y += gain * bp.process(excite);
        }
        self.thump_lp.set_cutoff(tone.body_hz, sr);
        y += tone.body_gain * self.thump_lp.process(excite);
        let pop = self.pop.next();
        y += pop * self.noise.sample() * 0.8;

        let intake = tone.intake;
        self.intake.set(intake.base_hz + rpm * intake.hz_per_rpm, intake.q, sr);
        let roar = self.intake.process(self.noise.sample()) * (f.throttle as f32) * (rpm / intake.full_rpm).min(1.2) * intake.gain;

        let mut starter = 0.0;
        if f.cranking {
            self.starter.advance(rpm.max(150.0) / 60.0 * STARTER_RATIO, sr);
            self.starter_lp.set_cutoff(900.0, sr);
            let labour = (-f.compression as f32 / 80.0).clamp(0.0, 1.0);
            starter = self.starter_lp.process(self.starter.saw()) * 0.25 * (0.7 + 0.6 * labour);
        }
        let level = 0.35 + 0.65 * (rpm / tone.loud_rpm).min(1.15);
        let voice = (y * 2.2 + roar) * level + starter;
        match &mut self.turbo {
            Some(t) => voice + t.sample(&f.turbo, sr),
            None => voice,
        }
    }

    fn gearbox(&mut self, f: &AudioFrame) -> f32 {
        let sr = self.sample_rate;
        let mesh_freq = f.input_rpm.abs() as f32 / 60.0 * MESH_TEETH;
        self.mesh.advance(mesh_freq, sr);
        let x = self.mesh.fraction * std::f32::consts::TAU;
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
            self.clack_taps.advance(40.0, sr);
            self.clack_tone.advance(420.0, sr);
            let tap = (1.0 - self.clack_taps.fraction).powi(12);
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
                    let bump = (std::f32::consts::PI * v.kerb_phase.fraction).sin().powi(6);
                    v.kerb_lp.set_cutoff(400.0, sr);
                    surface += v.kerb_lp.process(bump + 0.15 * n2) * (speed / 20.0).min(1.0) * 0.45;
                }
            }
            Ground::Grass => {
                v.grass.set_cutoff(700.0 + speed * 10.0, sr);
                surface = v.grass.process(n2) * (speed / 25.0).min(1.3) * 0.35;
            }
            Ground::Gravel => {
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
        let (gl, gr) = pan(if i.is_multiple_of(2) { -0.6 } else { 0.6 });
        (mono * gl, mono * gr)
    }

    fn contact(&mut self, f: &AudioFrame) -> f32 {
        let sr = self.sample_rate;
        let env = self.crash.next();
        let mut y = 0.0;
        if env > 0.0 {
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

    fn plank(&mut self, f: &AudioFrame) -> f32 {
        let sr = self.sample_rate;
        self.plank_level.set_cutoff(30.0, sr);
        let level = self.plank_level.process(self.plank_target);
        let thud = self.plank_thud.next();
        if level < 1e-4 && thud <= 0.0 {
            return 0.0;
        }
        let n = self.plank_noise.sample();
        let slide = (f.plank_slide as f32).max(0.0);
        self.plank_hiss.set((slide / PLANK_STONES).clamp(900.0, 6500.0), 1.2, sr);
        self.plank_grit.set_cutoff(60.0 + 3.0 * slide, sr);
        let g = self.plank_grit.process(self.plank_noise.sample()) * 3.0;
        let grit = 0.35 + g * g;
        let scrape = self.plank_hiss.process(n) * grit * 0.9 + self.plank_ring.process(n) * 1.2;
        let body = self.plank_body.process(n) * thud * 4.0;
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

    fn four() -> EngineVoice {
        EngineVoice {
            cylinders: 4,
            firing_intervals: vec![1.0; 4],
            cylinder_trim: vec![1.0, 0.92, 1.07, 0.96],
            exhaust_formants: [[130.0, 1.6, 1.0], [390.0, 2.5, 0.75], [1050.0, 3.0, 0.32], [2500.0, 3.0, 0.12]],
            pulse_share: 0.22,
            body_hz: 260.0,
            body_gain: 0.9,
            loud_rpm: 6500.0,
            intake: IntakeVoice { base_hz: 500.0, hz_per_rpm: 0.12, q: 1.4, gain: 0.35, full_rpm: 7000.0 },
            pops: PopVoice { min_rpm: 3500.0, chance: 0.035, level: 0.9, cut_crackle: 0.0 },
            turbo: None,
        }
    }

    fn turbo_four() -> EngineVoice {
        EngineVoice {
            pops: PopVoice { cut_crackle: 0.6, ..four().pops },
            turbo: Some(TurboVoice { whistle_hz: 6000.0, whistle_gain: 0.06, hiss_gain: 0.05, flutter_hz: 22.0, flutter_gain: 0.5, blow_off_gain: 0.6, blow_off_s: 0.3 }),
            ..four()
        }
    }

    fn render_with(voice: &EngineVoice, frames: &[AudioFrame], block: usize) -> Vec<f32> {
        let mut s = Synth::new(SR, voice);
        let mut out = Vec::new();
        let mut buf = vec![0.0; block * 2];
        for f in frames {
            s.render(f, &mut buf);
            out.extend_from_slice(&buf);
        }
        out
    }

    fn render(frames: &[AudioFrame], block: usize) -> Vec<f32> {
        render_with(&four(), frames, block)
    }

    fn hold_with(voice: &EngineVoice, f: AudioFrame, seconds: f32) -> Vec<f32> {
        let blocks = (seconds * SR / 480.0) as usize;
        render_with(voice, &vec![f; blocks], 480)
    }

    fn hold(f: AudioFrame, seconds: f32) -> Vec<f32> {
        hold_with(&four(), f, seconds)
    }

    #[test]
    fn the_ff1600_file_states_the_four_this_synth_was_tuned_on() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/cars/ff1600_placeholder.toml");
        let car: toml::Table = toml::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
        let voice: EngineVoice = car["sound"].clone().try_into().unwrap();
        assert_eq!(voice, four());
        assert!(voice.validate().is_ok());
    }

    #[test]
    fn a_voice_is_checked() {
        assert!(four().validate().is_ok());
        assert!(turbo_four().validate().is_ok());
        let bad = [
            EngineVoice { cylinders: 0, ..four() },
            EngineVoice { cylinders: 6, ..four() },
            EngineVoice { firing_intervals: vec![0.5, 1.0, 1.0, 1.0], ..four() },
            EngineVoice { pulse_share: 0.0, ..four() },
            EngineVoice { pops: PopVoice { cut_crackle: 2.0, ..four().pops }, ..four() },
            EngineVoice { turbo: Some(TurboVoice { whistle_hz: 50.0, ..turbo_four().turbo.unwrap() }), ..four() },
        ];
        for v in bad {
            assert!(v.validate().is_err(), "{v:?}");
        }
    }

    #[test]
    fn firing_follows_the_cylinder_count() {
        let six = EngineVoice { cylinders: 6, firing_intervals: vec![1.0; 6], cylinder_trim: vec![1.0; 6], ..four() };
        let f = AudioFrame { rpm: 3000.0, load: 0.8, throttle: 0.8, ..Default::default() };
        let x = hold_with(&six, f, 1.0);
        assert!(tone(&x, 150.0) > 3.0 * tone(&x, 100.0) && tone(&x, 150.0) > 3.0 * tone(&x, 125.0), "{} vs {}", tone(&x, 150.0), tone(&x, 100.0));
    }

    #[test]
    fn uneven_firing_adds_the_half_orders() {
        let even = EngineVoice { cylinder_trim: vec![1.0; 4], ..four() };
        let lumpy = EngineVoice { firing_intervals: vec![0.6, 1.4, 0.6, 1.4], ..even.clone() };
        let f = AudioFrame { rpm: 3000.0, load: 0.8, throttle: 0.0, ..Default::default() };
        let (a, b) = (hold_with(&even, f, 1.0), hold_with(&lumpy, f, 1.0));
        assert!(tone(&b, 50.0) > 3.0 * tone(&a, 50.0), "{} vs {}", tone(&b, 50.0), tone(&a, 50.0));
        assert!(b.iter().all(|v| v.is_finite() && v.abs() < 1.0));
    }

    #[test]
    fn the_cut_crackles_only_where_the_car_says() {
        let lift = AudioFrame { rpm: 6500.0, load: -0.2, throttle: 1.0, ..Default::default() };
        let cut = AudioFrame { ignition_cut: true, ..lift };
        assert_eq!(hold(cut, 0.3), hold(lift, 0.3));
        let voice = turbo_four();
        let (quiet, crackle) = (hold_with(&voice, lift, 0.3), hold_with(&voice, cut, 0.3));
        let bright = |x: &[f32]| (2000..5000).step_by(250).map(|f| tone(x, f as f32)).sum::<f32>();
        assert!(bright(&crackle) > 2.0 * bright(&quiet), "{} vs {}", bright(&crackle), bright(&quiet));
    }

    #[test]
    fn no_turbo_ignores_the_turbo_frame() {
        let f = AudioFrame { rpm: 5000.0, load: 0.9, throttle: 0.9, ..Default::default() };
        let spooled = AudioFrame { turbo: TurboFrame { boost: 1.0, shaft: 0.9, wastegate: 1.0, blow_offs: 3.0 }, ..f };
        assert_eq!(hold(f, 0.3), hold(spooled, 0.3));
    }

    #[test]
    fn the_turbo_whistles_at_its_shaft_speed() {
        let voice = turbo_four();
        let f = AudioFrame { rpm: 5000.0, load: 0.9, throttle: 0.9, ..Default::default() };
        let spooled = AudioFrame { turbo: TurboFrame { boost: 1.0, shaft: 0.75, ..Default::default() }, ..f };
        let (off, on) = (hold_with(&voice, f, 0.5), hold_with(&voice, spooled, 0.5));
        assert!(tone(&on, 4500.0) > 5.0 * tone(&off, 4500.0), "{} vs {}", tone(&on, 4500.0), tone(&off, 4500.0));
        assert!(tone(&on, 4500.0) > 3.0 * tone(&on, 4000.0));
    }

    #[test]
    fn the_wastegate_flutters_and_a_lift_blows_off() {
        let voice = turbo_four();
        let f = AudioFrame { rpm: 5000.0, load: -0.1, throttle: 0.0, turbo: TurboFrame { boost: 0.3, shaft: 0.75, ..Default::default() }, ..Default::default() };
        let gate = AudioFrame { turbo: TurboFrame { wastegate: 1.0, ..f.turbo }, ..f };
        let (shut, open) = (hold_with(&voice, f, 0.5), hold_with(&voice, gate, 0.5));
        let added: Vec<f32> = open.iter().zip(&shut).map(|(a, b)| a - b).collect();
        let windows: Vec<f32> = added.chunks(2 * 96).map(rms).collect();
        assert!(rms(&added) > 0.03, "flutter {} under the engine {}", rms(&added), rms(&shut));
        let (lo, hi) = windows.iter().fold((f32::MAX, 0.0f32), |(lo, hi), &w| (lo.min(w), hi.max(w)));
        assert!(hi > 4.0 * lo, "flutter not modulated: {lo} .. {hi}");
        let lifted = AudioFrame { rpm: 5000.0, load: -0.1, throttle: 0.0, turbo: TurboFrame { shaft: 0.6, ..Default::default() }, ..Default::default() };
        let mut frames = vec![lifted; 2];
        frames.extend(std::iter::repeat_n(AudioFrame { turbo: TurboFrame { blow_offs: 1.0, ..lifted.turbo }, ..lifted }, 60));
        let (x, y) = (render_with(&voice, &frames, 480), render_with(&voice, &[lifted; 62], 480));
        let whoosh = |x: &[f32]| (2400..3300).step_by(100).map(|h| tone(x, h as f32)).sum::<f32>();
        assert!(whoosh(&x[2 * 960..12 * 960]) > 3.0 * whoosh(&y[2 * 960..12 * 960]), "{} vs {}", whoosh(&x[2 * 960..12 * 960]), whoosh(&y[2 * 960..12 * 960]));
        let tail = 50 * 960;
        let late: f32 = x[tail..].iter().zip(&y[tail..]).map(|(p, q)| (p - q).abs()).fold(0.0, f32::max);
        assert!(late < 0.05, "blows on: {late}");
    }

    fn rms(x: &[f32]) -> f32 {
        (x.iter().map(|v| v * v).sum::<f32>() / x.len() as f32).sqrt()
    }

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
        let l: f32 = s.chunks(2).map(|c| c[0] * c[0]).sum();
        let r: f32 = s.chunks(2).map(|c| c[1] * c[1]).sum();
        assert!(l > 1.5 * r);
    }

    #[test]
    fn kerb_rumbles_at_the_ridge_frequency() {
        let mut f = AudioFrame { stalled: true, speed: 25.0, ..Default::default() };
        f.tires[0].ground = Ground::Kerb;
        let x = hold(f, 1.0);
        assert!(tone(&x, 50.0) > 3.0 * tone(&x, 35.0));
    }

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
        let x = render(&[a, a, b, b, b, b, b, b, b, b], 480);
        let block = |k: usize| rms(&x[k * 960..(k + 1) * 960]);
        assert!(block(1) < 1e-4);
        assert!(block(2) > 0.02, "{}", block(2));
        assert!(block(9) < 0.2 * block(2));
    }

    #[test]
    fn dead_engine_puffs_at_each_compression() {
        let dead = AudioFrame { stalled: true, rpm: 300.0, crank_angle: 0.5, ..Default::default() };
        assert!(rms(&hold(dead, 0.3)) < 1e-4, "puffs with the crank still");
        let frames: Vec<AudioFrame> =
            (0..24).map(|k| AudioFrame { crank_angle: (0.5 + 0.25 * std::f64::consts::PI * k as f64) % CYCLE, ..dead }).collect();
        let x = render(&frames, 480);
        let block = |k: usize| rms(&x[k * 960..(k + 1) * 960]);
        for k in [4, 8, 12, 16, 20] {
            assert!(block(k) > 3.0 * block(k - 1).max(1e-5), "block {k}: {} vs {}", block(k), block(k - 1));
        }
    }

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

    #[test]
    fn the_plank_scrapes_by_its_power_and_speed() {
        let quiet = AudioFrame { stalled: true, ..Default::default() };
        assert!(rms(&hold(quiet, 0.3)) < 1e-4);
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
        let bright = |x: &[f32]| (4000..6000).step_by(250).map(|f| tone(x, f as f32)).sum::<f32>() / rms(x);
        let (slow, fast) = (scrape(40_000.0, 12.0), scrape(40_000.0, 60.0));
        assert!(bright(&fast) > 2.0 * bright(&slow), "slow {} fast {}", bright(&slow), bright(&fast));
        let mut frames = vec![quiet, quiet, AudioFrame { plank_energy: 400.0, plank_slide: 50.0, ..quiet }];
        frames.extend(std::iter::repeat_n(AudioFrame { plank_energy: 400.0, plank_slide: 50.0, ..quiet }, 30));
        let x = render(&frames, 480);
        assert!(rms(&x[2 * 960..4 * 960]) > 0.01, "touchdown {}", rms(&x[2 * 960..4 * 960]));
        assert!(rms(&x[30 * 960..]) < 1e-3, "rings on {}", rms(&x[30 * 960..]));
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
        assert!(diff < 5e-3, "{diff}");
    }

    #[test]
    fn block_size_does_not_change_the_sound_much() {
        let f = AudioFrame { rpm: 5000.0, load: 0.9, throttle: 0.9, speed: 30.0, ..Default::default() };
        let a = rms(&render(&vec![f; 100], 480));
        let b = rms(&render(&vec![f; 400], 120));
        assert!((a / b - 1.0).abs() < 0.1, "{a} {b}");
    }
}
