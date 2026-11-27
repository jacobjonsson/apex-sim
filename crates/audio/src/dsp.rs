#![deny(clippy::disallowed_types)]

use std::f32::consts::{PI, TAU};

#[derive(Debug, Clone)]
pub struct Noise(u64);

impl Noise {
    pub fn new(seed: u64) -> Self {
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

    pub fn unit(&mut self) -> f32 {
        (self.next_u64() >> 40) as f32 / (1u64 << 24) as f32
    }

    pub fn sample(&mut self) -> f32 {
        self.unit() * 2.0 - 1.0
    }
}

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
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
}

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

#[derive(Debug, Clone, Default)]
pub struct Phase {
    pub fraction: f32,
    step: f32,
}

impl Phase {
    pub fn advance(&mut self, freq: f32, sample_rate: f32) -> bool {
        self.step = (freq / sample_rate).max(0.0);
        self.fraction += self.step;
        if self.fraction >= 1.0 {
            self.fraction -= self.fraction.floor();
            true
        } else {
            false
        }
    }

    pub fn sin(&self) -> f32 {
        (TAU * self.fraction).sin()
    }

    pub fn saw(&self) -> f32 {
        2.0 * self.fraction - 1.0 - poly_blep(self.fraction, self.step.min(0.5))
    }
}

fn poly_blep(t: f32, dt: f32) -> f32 {
    if dt <= 0.0 {
        0.0
    } else if t < dt {
        let x = t / dt;
        2.0 * x - x * x - 1.0
    } else if t > 1.0 - dt {
        let x = (t - 1.0) / dt;
        x * x + 2.0 * x + 1.0
    } else {
        0.0
    }
}

#[derive(Debug, Clone, Default)]
pub struct Decay {
    pub level: f32,
    k: f32,
}

impl Decay {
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

pub fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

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

    struct Aliasing {
        below_4k_db: f64,
        whole_band_db: f64,
    }

    fn aliasing(freq: f32, saw: impl Fn(&Phase) -> f32) -> Aliasing {
        let (sr, n) = (48_000.0, 4_800);
        let hz_per_bin = sr as f64 / n as f64;
        let mut ph = Phase::default();
        let x: Vec<f64> = (0..n)
            .map(|_| {
                ph.advance(freq, sr);
                saw(&ph) as f64
            })
            .collect();
        let harmonic_bin = (freq as f64 / hz_per_bin).round() as usize;
        let (mut harmonic, mut alias, mut alias_below_4k) = (0.0, 0.0, 0.0);
        for bin in 1..n / 2 {
            let w = std::f64::consts::TAU * bin as f64 / n as f64;
            let (re, im) = x.iter().enumerate().fold((0.0, 0.0), |(re, im), (i, v)| {
                (re + v * (w * i as f64).cos(), im - v * (w * i as f64).sin())
            });
            let power = re * re + im * im;
            if bin % harmonic_bin == 0 {
                harmonic += power;
            } else {
                alias += power;
                if (bin as f64) * hz_per_bin < 4_000.0 {
                    alias_below_4k += power;
                }
            }
        }
        let db = |p: f64| 10.0 * (p / harmonic).log10();
        Aliasing { below_4k_db: db(alias_below_4k), whole_band_db: db(alias) }
    }

    #[test]
    fn saw_is_band_limited() {
        for freq in [70.0, 530.0, 1_230.0] {
            let naive = aliasing(freq, |p| 2.0 * p.fraction - 1.0);
            let blep = aliasing(freq, Phase::saw);
            let report = format!(
                "{freq} Hz: below 4 kHz naive {:.1} dB, band-limited {:.1} dB; whole band naive {:.1} dB, band-limited {:.1} dB",
                naive.below_4k_db, blep.below_4k_db, naive.whole_band_db, blep.whole_band_db
            );
            assert!(naive.below_4k_db > -40.0, "{report}");
            assert!(blep.below_4k_db < -60.0, "{report}");
            assert!(blep.whole_band_db < naive.whole_band_db - 15.0, "{report}");
        }
    }

    #[test]
    fn saw_stays_in_range_and_centred() {
        let mut ph = Phase::default();
        let mut sum = 0.0;
        for _ in 0..48_000 {
            ph.advance(55.0, 48_000.0);
            let y = ph.saw();
            assert!((-1.0..=1.0).contains(&y), "{y}");
            sum += y as f64;
        }
        assert!((sum / 48_000.0).abs() < 0.01, "mean {}", sum / 48_000.0);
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
