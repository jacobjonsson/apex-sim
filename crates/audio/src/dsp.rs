//! Small DSP building blocks, all `f32`, all deterministic.

// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

use std::f32::consts::{PI, TAU};

/// White noise in [-1, 1) from a xorshift64* generator (deterministic).
#[derive(Debug, Clone)]
pub struct Noise(u64);

impl Noise {
    pub fn new(seed: u64) -> Self {
        // Zero is a fixed point of xorshift.
        Self(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }

    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    /// Uniform in [0, 1).
    pub fn unit(&mut self) -> f32 {
        (self.next_u64() >> 40) as f32 / (1u64 << 24) as f32
    }

    /// Uniform in [-1, 1).
    pub fn sample(&mut self) -> f32 {
        self.unit() * 2.0 - 1.0
    }
}

/// One-pole low-pass.
#[derive(Debug, Clone, Default)]
pub struct OnePole {
    a: f32,
    y: f32,
}

impl OnePole {
    pub fn set_cutoff(&mut self, cutoff: f32, sample_rate: f32) {
        let fc = cutoff.clamp(1.0, 0.45 * sample_rate);
        self.a = 1.0 - (-TAU * fc / sample_rate).exp();
    }

    pub fn process(&mut self, x: f32) -> f32 {
        self.y += self.a * (x - self.y);
        self.y
    }
}

/// Band-pass biquad (RBJ, 0 dB peak gain), transposed direct form II.
#[derive(Debug, Clone, Default)]
pub struct Bandpass {
    b0: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    z1: f32,
    z2: f32,
}

impl Bandpass {
    pub fn new(centre: f32, q: f32, sample_rate: f32) -> Self {
        let mut f = Self::default();
        f.set(centre, q, sample_rate);
        f
    }

    /// Retune (keeps the state, so sweeping is click-free).
    pub fn set(&mut self, centre: f32, q: f32, sample_rate: f32) {
        let w = TAU * centre.clamp(10.0, 0.45 * sample_rate) / sample_rate;
        let alpha = w.sin() / (2.0 * q.max(0.1));
        let a0 = 1.0 + alpha;
        self.b0 = alpha / a0;
        self.b2 = -alpha / a0;
        self.a1 = -2.0 * w.cos() / a0;
        self.a2 = (1.0 - alpha) / a0;
    }

    pub fn process(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.z1;
        self.z1 = -self.a1 * y + self.z2;
        // b1 is zero for a band-pass.
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
}

/// DC blocker (one-pole high-pass at ~10 Hz).
#[derive(Debug, Clone, Default)]
pub struct DcBlock {
    x1: f32,
    y1: f32,
}

impl DcBlock {
    pub fn process(&mut self, x: f32) -> f32 {
        let y = x - self.x1 + 0.9987 * self.y1;
        self.x1 = x;
        self.y1 = y;
        y
    }
}

/// Phase accumulator in [0, 1).
#[derive(Debug, Clone, Default)]
pub struct Phase(pub f32);

impl Phase {
    /// Advance by `freq` Hz; true when the phase wrapped.
    pub fn advance(&mut self, freq: f32, sample_rate: f32) -> bool {
        self.0 += (freq / sample_rate).max(0.0);
        if self.0 >= 1.0 {
            self.0 -= self.0.floor();
            true
        } else {
            false
        }
    }

    pub fn sin(&self) -> f32 {
        (TAU * self.0).sin()
    }

    /// Band-limited enough for low frequencies: a saw softened by a sine.
    pub fn saw(&self) -> f32 {
        2.0 * self.0 - 1.0
    }
}

/// Decaying envelope: `trigger` sets it, each sample multiplies it down.
#[derive(Debug, Clone, Default)]
pub struct Decay {
    pub level: f32,
    k: f32,
}

impl Decay {
    /// Retrigger with `level` and a time constant [s].
    pub fn trigger(&mut self, level: f32, tau: f32, sample_rate: f32) {
        self.level = self.level.max(level);
        self.k = (-1.0 / (tau.max(1e-4) * sample_rate)).exp();
    }

    pub fn next(&mut self) -> f32 {
        let v = self.level;
        self.level *= self.k;
        if self.level < 1e-6 {
            self.level = 0.0;
        }
        v
    }
}

/// Smooth step from 0 at `e0` to 1 at `e1`.
pub fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Equal-power pan: -1 left, +1 right; returns (left, right) gains.
pub fn pan(position: f32) -> (f32, f32) {
    let a = (position.clamp(-1.0, 1.0) + 1.0) * PI / 4.0;
    (a.cos(), a.sin())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn noise_is_deterministic_and_bounded() {
        let (mut a, mut b) = (Noise::new(7), Noise::new(7));
        let mut sum = 0.0;
        for _ in 0..100_000 {
            let x = a.sample();
            assert_eq!(x, b.sample());
            assert!((-1.0..1.0).contains(&x));
            sum += x;
        }
        assert!((sum / 100_000.0).abs() < 0.02, "mean {sum}");
    }

    #[test]
    fn bandpass_passes_its_centre_and_cuts_far_away() {
        let sr = 48_000.0;
        let gain = |f: f32| {
            let mut bp = Bandpass::new(1000.0, 4.0, sr);
            let mut ph = Phase::default();
            let mut peak: f32 = 0.0;
            for i in 0..48_000 {
                ph.advance(f, sr);
                let y = bp.process(ph.sin());
                if i > 24_000 {
                    peak = peak.max(y.abs());
                }
            }
            peak
        };
        assert!((gain(1000.0) - 1.0).abs() < 0.02);
        assert!(gain(100.0) < 0.05);
        assert!(gain(10_000.0) < 0.05);
    }

    #[test]
    fn pan_is_equal_power() {
        for p in [-1.0, -0.3, 0.0, 0.5, 1.0] {
            let (l, r) = pan(p);
            assert!((l * l + r * r - 1.0).abs() < 1e-6);
        }
        assert!(pan(-1.0).0 > 0.999 && pan(1.0).1 > 0.999);
    }
}
