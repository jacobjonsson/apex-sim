//! The other cars on the track, heard from the listener's seat (APE-26).
//!
//! Each other car gets a cheaper voice than the player's [`crate::Synth`]:
//! its engine's firing pulses through the two lowest exhaust resonances and
//! a low thump, and a single band of tire squeal. Where it is relative to
//! the [`Listener`] sets, per audio block (and smoothly across it):
//!
//! - **Distance**: level falls as 1/d from [`REFERENCE_DISTANCE`] (the
//!   inverse-square law in pressure), and the air takes the highs, a
//!   low-pass falling from 16 kHz near to ~2 kHz at 200 m.
//! - **Direction**: equal-power pan from the side it is on, in the
//!   listener's frame (left of the car is left in the ears).
//! - **Doppler**: the classic f' = f (c - v_l) / (c - v_s), velocities
//!   along the line from the car to the listener; the firing rate and the
//!   resonances both shift, as a passing car's whole sound does.
//!
//! A car beyond [`AUDIBLE_DISTANCE`] is not rendered at all (its voice
//! keeps its state for when it comes back). Everything is deterministic.

use crate::dsp::{Bandpass, Decay, Noise, OnePole, Phase, pan, smoothstep};

/// Speed of sound [m/s] (air at 20 degC).
pub const SPEED_OF_SOUND: f64 = 343.0;
/// A car this close is as loud as it gets [m]; level falls as 1/d beyond.
pub const REFERENCE_DISTANCE: f64 = 3.0;
/// Its level at [`REFERENCE_DISTANCE`] against the player's own engine.
const REFERENCE_GAIN: f32 = 0.8;
/// Not rendered beyond this [m] (-46 dB under the reference).
pub const AUDIBLE_DISTANCE: f64 = 600.0;

/// Where the sound is heard from.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Listener {
    /// World frame [m].
    pub position: [f64; 3],
    /// Unit vectors: where the listener faces, and their left.
    pub forward: [f64; 3],
    pub left: [f64; 3],
    /// [m/s].
    pub velocity: [f64; 3],
}

/// Another car, for its sound.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct OtherCar {
    /// Engine speed [rpm], torque over peak [-], throttle 0..1.
    pub rpm: f64,
    pub load: f64,
    pub throttle: f64,
    pub limiter: bool,
    pub stalled: bool,
    /// Its four tires' contact-patch friction power [W].
    pub slip_power: f64,
    /// World frame [m], [m/s].
    pub position: [f64; 3],
    pub velocity: [f64; 3],
    /// Running total of its contact impulse [N s] (APE-30: its hits are
    /// heard too).
    pub impacts: f64,
}

/// What a car's place does to its sound, at one instant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Placement {
    pub distance: f64,
    /// Linear level [-].
    pub gain: f32,
    /// -1 left .. +1 right.
    pub pan: f32,
    /// Frequency ratio heard over sent [-].
    pub doppler: f32,
    /// Air absorption low-pass cutoff [Hz].
    pub cutoff: f32,
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

impl Placement {
    /// `car` as `listener` hears it.
    pub fn of(listener: &Listener, car: &OtherCar) -> Self {
        let rel = sub(car.position, listener.position);
        let distance = dot(rel, rel).sqrt().max(0.1);
        // From the car to the listener.
        let u = rel.map(|x| -x / distance);
        let (v_listener, v_source) = (dot(listener.velocity, u), dot(car.velocity, u));
        let doppler = ((SPEED_OF_SOUND - v_listener) / (SPEED_OF_SOUND - v_source).max(1.0)).clamp(0.5, 2.0) as f32;
        let side = dot(rel, listener.left) / distance;
        Self {
            distance,
            gain: REFERENCE_GAIN * (REFERENCE_DISTANCE / distance.max(REFERENCE_DISTANCE)) as f32,
            pan: (-side) as f32,
            doppler,
            cutoff: (16_000.0 / (1.0 + distance / 30.0)) as f32,
        }
    }
}

/// Exhaust resonances of the cheap voice [Hz, Q, gain]: the player's two
/// lowest.
const FORMANTS: [(f32, f32, f32); 2] = [(130.0, 1.6, 1.0), (390.0, 2.5, 0.75)];

#[derive(Debug, Clone)]
struct Voice {
    firing: Phase,
    pulse: Decay,
    formants: [Bandpass; 2],
    thump: OnePole,
    squeal: Bandpass,
    air: [OnePole; 2],
    noise: Noise,
    crash: Decay,
    crash_lp: OnePole,
    impacts_seen: Option<f64>,
    /// Last block's placement (None before its first).
    last: Option<Placement>,
}

impl Voice {
    fn new(k: usize, sr: f32) -> Self {
        Self {
            firing: Phase::default(),
            pulse: Decay::default(),
            formants: FORMANTS.map(|(f, q, _)| Bandpass::new(f, q, sr)),
            thump: OnePole::default(),
            squeal: Bandpass::new(1100.0, 10.0, sr),
            air: [OnePole::default(), OnePole::default()],
            noise: Noise::new(0xC0FFEE ^ (k as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)),
            crash: Decay::default(),
            crash_lp: OnePole::default(),
            impacts_seen: None,
            last: None,
        }
    }

    /// One mono sample of `car` with its frequencies scaled by `doppler`.
    fn sample(&mut self, car: &OtherCar, doppler: f32, sr: f32) -> f32 {
        let rpm = car.rpm.max(0.0) as f32;
        let load = car.load as f32;
        let firing_rate = rpm / 60.0 * 2.0 * doppler;
        if rpm > 30.0 && self.firing.advance(firing_rate, sr) {
            let mut strength = if car.stalled {
                0.10
            } else if load >= 0.0 {
                0.28 + 0.72 * load.min(1.2)
            } else {
                0.16
            };
            if car.limiter && self.noise.unit() < 0.5 {
                strength = 0.04;
            }
            let period = 1.0 / firing_rate.max(1.0);
            self.pulse.trigger(strength, (0.22 * period).clamp(0.0012, 0.008), sr);
        }
        let env = self.pulse.next();
        let excite = env * (0.65 + 0.35 * self.noise.sample());
        let mut y = 0.0;
        for (bp, &(f, q, g)) in self.formants.iter_mut().zip(&FORMANTS) {
            bp.set(f * doppler, q, sr);
            y += g * bp.process(excite);
        }
        self.thump.set_cutoff(260.0 * doppler, sr);
        y += 0.9 * self.thump.process(excite);
        let level = 0.35 + 0.65 * (rpm / 6500.0).min(1.15);
        let mut out = y * 2.2 * level;
        let hit = self.crash.next();
        if hit > 0.0 {
            self.crash_lp.set_cutoff(900.0 * doppler, sr);
            out += self.crash_lp.process(self.noise.sample()) * hit * 2.0;
        }
        // Squeal from all four tires' friction power together.
        let p = car.slip_power as f32;
        let amount = smoothstep(4.0 * crate::SQUEAL_START, 4.0 * crate::SQUEAL_FULL, p);
        if amount > 0.0 {
            self.squeal.set(1100.0 * doppler, 10.0, sr);
            out += self.squeal.process(self.noise.sample()) * amount * 0.9;
        }
        out
    }
}

/// The other cars' voices.
#[derive(Debug, Clone)]
pub struct FieldVoices {
    sample_rate: f32,
    voices: Vec<Voice>,
}

impl FieldVoices {
    pub fn new(sample_rate: f32) -> Self {
        Self { sample_rate, voices: Vec::new() }
    }

    /// Add `cars` (the same car at the same index from block to block) as
    /// `listener` hears them to `out` (interleaved stereo, pre-master),
    /// their placement moving from the last block's to this one's.
    pub fn render_add(&mut self, listener: &Listener, cars: &[OtherCar], out: &mut [f32]) {
        let sr = self.sample_rate;
        while self.voices.len() < cars.len() {
            let k = self.voices.len();
            self.voices.push(Voice::new(k, sr));
        }
        let n = out.len() / 2;
        for (voice, car) in self.voices.iter_mut().zip(cars) {
            let now = Placement::of(listener, car);
            let then = voice.last.unwrap_or(now);
            let hit = car.impacts - voice.impacts_seen.unwrap_or(car.impacts);
            voice.impacts_seen = Some(car.impacts);
            if hit > 0.5 {
                voice.crash.trigger((hit / 8000.0).sqrt().clamp(0.08, 1.0) as f32, 0.09, sr);
            }
            voice.last = Some(now);
            if now.distance > AUDIBLE_DISTANCE && then.distance > AUDIBLE_DISTANCE {
                continue;
            }
            for (i, s) in out.as_chunks_mut::<2>().0.iter_mut().enumerate() {
                let t = (i + 1) as f32 / n as f32;
                let mix = |a: f32, b: f32| a + (b - a) * t;
                let (gain, side, doppler, cutoff) = (mix(then.gain, now.gain), mix(then.pan, now.pan), mix(then.doppler, now.doppler), mix(then.cutoff, now.cutoff));
                let mono = voice.sample(car, doppler, sr) * gain;
                // Two poles: the highs go faster with distance.
                voice.air[0].set_cutoff(cutoff, sr);
                voice.air[1].set_cutoff(cutoff, sr);
                let once = voice.air[0].process(mono);
                let y = voice.air[1].process(once);
                let (l, r) = pan(side);
                s[0] += y * l;
                s[1] += y * r;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SR: f32 = 48_000.0;

    fn listener() -> Listener {
        Listener { position: [0.0; 3], forward: [1.0, 0.0, 0.0], left: [0.0, 1.0, 0.0], velocity: [0.0; 3] }
    }

    fn car(x: f64, y: f64, vx: f64) -> OtherCar {
        OtherCar { rpm: 6000.0, load: 1.0, throttle: 1.0, position: [x, y, 0.0], velocity: [vx, 0.0, 0.0], ..Default::default() }
    }

    fn rms(x: &[f32], channel: usize) -> f32 {
        (x.chunks(2).map(|c| c[channel] * c[channel]).sum::<f32>() / (x.len() / 2) as f32).sqrt()
    }

    fn hold(l: &Listener, c: &OtherCar, seconds: f32) -> Vec<f32> {
        let mut v = FieldVoices::new(SR);
        let mut out = Vec::new();
        for _ in 0..(seconds * 100.0) as usize {
            let mut buf = vec![0.0; 960];
            v.render_add(l, std::slice::from_ref(c), &mut buf);
            out.extend_from_slice(&buf);
        }
        out
    }

    #[test]
    fn doppler_is_up_approaching_and_down_receding() {
        let l = listener();
        // Ahead, coming at us at 50 m/s; behind, going away.
        let toward = Placement::of(&l, &car(100.0, 0.0, -50.0));
        let away = Placement::of(&l, &car(-100.0, 0.0, -50.0));
        assert!((toward.doppler - (343.0 / 293.0) as f32).abs() < 1e-4, "{}", toward.doppler);
        assert!((away.doppler - (343.0 / 393.0) as f32).abs() < 1e-4, "{}", away.doppler);
        // Listener moving towards a still car.
        let moving = Listener { velocity: [30.0, 0.0, 0.0], ..l };
        assert!((Placement::of(&moving, &car(50.0, 0.0, 0.0)).doppler - (373.0 / 343.0) as f32).abs() < 1e-4);
    }

    #[test]
    fn level_falls_as_one_over_distance_and_pans_to_its_side() {
        let l = listener();
        let near = Placement::of(&l, &car(0.0, 6.0, 0.0));
        let far = Placement::of(&l, &car(0.0, 60.0, 0.0));
        assert!((near.gain / far.gain - 10.0).abs() < 1e-3);
        assert!(near.pan < -0.99, "a car on the left pans left: {}", near.pan);
        assert!(Placement::of(&l, &car(0.0, -6.0, 0.0)).pan > 0.99);
        assert!(far.cutoff < near.cutoff);
        // Rendered: a car on the left is louder in the left ear, and ten
        // times as far is about a tenth as loud.
        let a = hold(&l, &car(0.0, 6.0, 0.0), 0.5);
        let b = hold(&l, &car(0.0, 60.0, 0.0), 0.5);
        assert!(rms(&a, 0) > 20.0 * rms(&a, 1));
        let ratio = rms(&a, 0) / rms(&b, 0);
        assert!((6.0..20.0).contains(&ratio), "near over far {ratio}");
        assert!(a.iter().all(|v| v.is_finite()));
    }

    #[test]
    fn a_car_out_of_earshot_costs_nothing_and_says_nothing() {
        let x = hold(&listener(), &car(1000.0, 0.0, 0.0), 0.2);
        assert!(x.iter().all(|&v| v == 0.0));
    }
}
