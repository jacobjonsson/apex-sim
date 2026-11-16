//! Particles: spray and mist off a wet track, dust and grass clippings off
//! it, tire smoke from a sliding tire, sparks off a scraping plank.
//!
//! Simulated here on the CPU and drawn by the renderer as lit, soft,
//! camera-facing billboards (`Effects::particles`). A few thousand
//! particles step in microseconds, the emitters need the physics' state per
//! wheel (which surface, how fast, how hard it slides), and a CPU
//! simulation is deterministic and testable; the GPU's work is the drawing,
//! where the cost is.
//!
//! Each particle stands for a cloud of what it is (a puff of droplets, of
//! dust, of smoke), so it grows as it spreads and fades as it thins. It
//! moves through still air: quadratic drag towards the air's speed, over a
//! length that sets its terminal velocity (`sqrt(g L)`: millimetre droplets
//! fall at ~4 m/s, mist and dust hang), gravity less any buoyancy, and the
//! ground it was thrown from, which stops (or swallows) it.
//!
//! Sparks (APE-236) are the titanium a plank's skids lose, torn off as
//! fine grains that burn in the air: each particle is one grain, a
//! fraction of a millimetre, white hot as it leaves and cooling as it
//! flies. It glows as a black body at its temperature
//! ([`crate::blackbody::glow`]), and is drawn as the streak it makes over
//! a 1/60 s exposure.

use apex_core::math::Vec3;

/// Particles alive at most; beyond this the oldest give way to new ones.
pub const MAX_PARTICLES: usize = 8192;

/// Standard gravity [m/s^2].
const G: f64 = 9.81;

/// What a particle is, which sets how it moves, grows, fades and is shaded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ParticleKind {
    /// Water droplets thrown off a wet tire: a dense, falling puff.
    Spray,
    /// Fine water droplets hanging behind the car: a large, faint plume.
    Mist,
    /// Dry soil kicked up off the track: a brown, drifting cloud.
    Dust,
    /// Grass clippings and clods: small solid bits that fly and fall.
    Grass,
    /// Tire smoke: white-grey, billowing, rising a little.
    Smoke,
    /// A burning grain of titanium off a plank's skid (APE-236): glowing,
    /// streaking, bouncing off the road.
    Spark,
    /// Stones thrown out of a gravel trap: small hard bits that fly far
    /// and drop.
    Stone,
}

impl ParticleKind {
    pub const ALL: [Self; 7] = [Self::Spray, Self::Mist, Self::Dust, Self::Grass, Self::Smoke, Self::Spark, Self::Stone];
    /// What a wheel throws (`ALL` but sparks).
    pub const WHEEL: [Self; 6] = [Self::Spray, Self::Mist, Self::Dust, Self::Grass, Self::Smoke, Self::Stone];

    /// The shaders' number for it (`PARTICLE_*` in shaders.hlsl).
    pub fn id(self) -> u32 {
        match self {
            Self::Spray => 0,
            Self::Mist => 1,
            Self::Dust => 2,
            Self::Grass => 3,
            Self::Smoke => 4,
            Self::Spark => 5,
            Self::Stone => 6,
        }
    }

    /// How a particle of this kind behaves.
    pub fn behaviour(self) -> Behaviour {
        match self {
            // ~1 mm droplets: terminal velocity ~4 m/s (sqrt(9.81 x 1.5)).
            Self::Spray => Behaviour { drag_length: 1.5, gravity: 1.0, life: 0.9, growth: 0.9, opacity: 0.22, dies_on_ground: true },
            // ~0.1 mm droplets: they hang (0.5 m/s) and spread into a plume.
            Self::Mist => Behaviour { drag_length: 0.03, gravity: 1.0, life: 1.8, growth: 0.8, opacity: 0.06, dies_on_ground: true },
            Self::Dust => Behaviour { drag_length: 0.02, gravity: 1.0, life: 2.6, growth: 0.8, opacity: 0.35, dies_on_ground: false },
            // Bits a centimetre or two across: they fly (~6 m/s terminal).
            Self::Grass => Behaviour { drag_length: 4.0, gravity: 1.0, life: 1.6, growth: 0.0, opacity: 1.0, dies_on_ground: false },
            // Hot smoke: lighter than the air round it, it rises slowly.
            Self::Smoke => Behaviour { drag_length: 0.02, gravity: -0.03, life: 3.2, growth: 0.9, opacity: 0.55, dies_on_ground: false },
            // A titanium grain ~0.3 mm across (4500 kg/m^3; a sphere's drag
            // coefficient ~0.45): terminal velocity sqrt(4 g d rho / (3 Cd
            // rho_air)) ~ 5.6 m/s, so L = v_t^2 / g ~ 3.2 m. Thrown at tens
            // of m/s it slows within a few metres. Burning titanium lasts
            // a few tenths of a second [est] before it is out.
            Self::Spark => Behaviour { drag_length: 3.2, gravity: 1.0, life: 0.35, growth: 0.0, opacity: 1.0, dies_on_ground: false },
            // A stone ~1 cm across (2600 kg/m^3, drag coefficient ~0.45):
            // terminal velocity ~25 m/s, L = v_t^2 / g ~ 64 m. It flies
            // ballistically and lands within the second.
            Self::Stone => Behaviour { drag_length: 64.0, gravity: 1.0, life: 1.2, growth: 0.0, opacity: 1.0, dies_on_ground: false },
        }
    }
}

/// How a kind of particle moves, grows and fades.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Behaviour {
    /// Quadratic drag: deceleration |v| v / L relative to the air [m];
    /// the terminal velocity is sqrt(g L) (with full gravity).
    pub drag_length: f64,
    /// Share of gravity it feels; negative rises (buoyant smoke).
    pub gravity: f64,
    /// Lifetime [s].
    pub life: f64,
    /// Radius grown per second [m/s] as the cloud spreads.
    pub growth: f64,
    /// Opacity at its densest.
    pub opacity: f64,
    /// Swallowed by the ground (water); otherwise it settles on it.
    pub dies_on_ground: bool,
}

/// A particle as the renderer draws it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Particle {
    /// Centre, world [m].
    pub position: Vec3,
    /// Radius of the billboard [m].
    pub radius: f32,
    /// 0 .. 1.
    pub opacity: f32,
    pub kind: ParticleKind,
    /// 0 .. 1, fixed for the particle: varies its shape and turns it.
    pub seed: f32,
    /// Velocity, world [m/s]: a spark is drawn as the streak it makes.
    pub velocity: Vec3,
    /// Light it emits, linear sRGB in the renderer's units (a sunlit white
    /// card = 1; [`crate::blackbody`]): a spark's glow, 0 for the rest.
    pub glow: [f32; 3],
}

/// A spark's temperature at `t` (0 .. 1) of its life [K]: titanium burns
/// at ~3000 K [est: its oxide's boiling point caps the flame], white; the
/// grain cools as it burns out, through yellow and orange.
pub fn spark_temperature(t: f64) -> f64 {
    3000.0 - 1400.0 * t.clamp(0.0, 1.0).powf(0.7)
}

/// Emissivity of a burning titanium grain under its oxide [est].
pub const SPARK_EMISSIVITY: f64 = 0.7;

/// [`crate::blackbody::glow`] of a spark at temperature `t` [K], from a
/// table (every 25 K from 1500 to 3100 K, built once): a few hundred
/// sparks a frame would cost a few hundred spectral integrals.
pub fn spark_glow(t: f64) -> [f32; 3] {
    const FROM: f64 = 1500.0;
    const STEP: f64 = 25.0;
    const N: usize = 65;
    static TABLE: std::sync::OnceLock<Vec<[f32; 3]>> = std::sync::OnceLock::new();
    let table = TABLE.get_or_init(|| (0..N).map(|k| crate::blackbody::glow(FROM + STEP * k as f64, SPARK_EMISSIVITY)).collect());
    let x = ((t - FROM) / STEP).clamp(0.0, (N - 1) as f64);
    let k = (x as usize).min(N - 2);
    let f = (x - k as f64) as f32;
    let (a, b) = (table[k], table[k + 1]);
    [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f]
}

/// What to emit: `count` particles of `kind` from `position` [m] (spread
/// over `scatter` [m] each way), moving at `velocity` [m/s] give or take
/// `spread` [m/s] each way, `radius` [m] across at birth, never below
/// `ground` (world z [m]), `opacity` times as dense as its kind, growing
/// `grow` times as fast and living `life` times as long (1, 1, 1: as the
/// kind is; a few particles can stand in for many).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Emission {
    pub kind: ParticleKind,
    pub position: Vec3,
    pub scatter: f64,
    pub velocity: Vec3,
    pub spread: Vec3,
    pub radius: f64,
    pub ground: f64,
    pub opacity: f64,
    pub grow: f64,
    pub life: f64,
}

#[derive(Debug, Clone, Copy)]
struct Live {
    position: Vec3,
    velocity: Vec3,
    age: f64,
    life: f64,
    radius: f64,
    ground: f64,
    /// Times the kind's opacity and growth.
    opacity: f64,
    grow: f64,
    kind: ParticleKind,
    seed: f32,
}

/// The particles alive, stepped through time.
#[derive(Debug, Clone)]
pub struct ParticleSystem {
    live: Vec<Live>,
    /// Where the next particle goes once full (cycles: about the oldest).
    cursor: usize,
    rng: u64,
}

impl Default for ParticleSystem {
    fn default() -> Self {
        Self::new()
    }
}

impl ParticleSystem {
    pub fn new() -> Self {
        Self { live: Vec::with_capacity(MAX_PARTICLES), cursor: 0, rng: 0x9e37_79b9_7f4a_7c15 }
    }

    /// Particles alive.
    pub fn len(&self) -> usize {
        self.live.len()
    }

    pub fn is_empty(&self) -> bool {
        self.live.is_empty()
    }

    /// Remove every particle (a reset).
    pub fn clear(&mut self) {
        self.live.clear();
        self.cursor = 0;
    }

    /// Uniform in [0, 1) (xorshift64*).
    fn uniform(&mut self) -> f64 {
        self.rng ^= self.rng >> 12;
        self.rng ^= self.rng << 25;
        self.rng ^= self.rng >> 27;
        (self.rng.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 11) as f64 / (1u64 << 53) as f64
    }

    /// In [-1, 1], peaked at 0 (the sum of two uniforms).
    fn signed(&mut self) -> f64 {
        self.uniform() + self.uniform() - 1.0
    }

    /// Add `count` particles as `e` says.
    pub fn emit(&mut self, e: &Emission, count: usize) {
        let b = e.kind.behaviour();
        for _ in 0..count {
            let jitter = |s: &mut Self, k: f64| Vec3::new(s.signed() * k, s.signed() * k, s.signed() * k);
            let mut position = e.position + jitter(self, e.scatter);
            position.z = position.z.max(e.ground);
            let velocity = e.velocity + Vec3::new(self.signed() * e.spread.x, self.signed() * e.spread.y, self.signed() * e.spread.z);
            let life = b.life * e.life * (0.7 + 0.6 * self.uniform());
            let p = Live {
                position,
                velocity,
                age: 0.0,
                life,
                radius: e.radius * (0.75 + 0.5 * self.uniform()),
                ground: e.ground,
                opacity: e.opacity,
                grow: e.grow,
                kind: e.kind,
                seed: self.uniform() as f32,
            };
            if self.live.len() < MAX_PARTICLES {
                self.live.push(p);
            } else {
                self.cursor %= MAX_PARTICLES;
                self.live[self.cursor] = p;
                self.cursor += 1;
            }
        }
    }

    /// Move every particle on by `dt` [s] through still air; the old and
    /// the swallowed go.
    pub fn step(&mut self, dt: f64) {
        if dt <= 0.0 {
            return;
        }
        for p in &mut self.live {
            let b = p.kind.behaviour();
            p.age += dt;
            // Gravity, then quadratic drag solved implicitly (stable for
            // any step: v / (1 + |v| dt / L)).
            p.velocity.z -= b.gravity * G * dt;
            let speed = p.velocity.length();
            p.velocity = p.velocity * (1.0 / (1.0 + speed * dt / b.drag_length));
            p.position += p.velocity * dt;
            p.radius += b.growth * p.grow * dt;
            if p.position.z < p.ground {
                p.position.z = p.ground;
                if b.dies_on_ground {
                    p.age = p.life;
                } else {
                    // Settles: stops falling, skids to a stop.
                    p.velocity = Vec3::new(p.velocity.x * 0.3, p.velocity.y * 0.3, 0.0);
                }
            }
        }
        self.live.retain(|p| p.age < p.life);
        self.cursor = self.cursor.min(self.live.len());
    }

    /// What to draw now, in no particular order.
    pub fn particles(&self, out: &mut Vec<Particle>) {
        out.clear();
        out.extend(self.live.iter().map(|p| {
            let b = p.kind.behaviour();
            let t = p.age / p.life;
            // A spark is as bright as it is hot, not faded.
            let (opacity, glow) = match p.kind {
                ParticleKind::Spark => (1.0, spark_glow(spark_temperature(t))),
                _ => ((b.opacity * p.opacity * fade(t)).min(1.0) as f32, [0.0; 3]),
            };
            Particle { position: p.position, radius: p.radius as f32, opacity, kind: p.kind, seed: p.seed, velocity: p.velocity, glow }
        }));
    }
}

/// Opacity over a particle's life `t` (0 .. 1): in over the first tenth,
/// thinning out after.
pub fn fade(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    (t / 0.1).min(1.0) * (1.0 - t).powf(1.5)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn emission(kind: ParticleKind, velocity: Vec3) -> Emission {
        Emission { kind, position: Vec3::new(100.0, -50.0, 1.0), scatter: 0.0, velocity, spread: Vec3::ZERO, radius: 0.1, ground: 0.0, opacity: 1.0, grow: 1.0, life: 1.0 }
    }

    fn run(sys: &mut ParticleSystem, seconds: f64) {
        for _ in 0..(seconds * 240.0).round() as usize {
            sys.step(1.0 / 240.0);
        }
    }

    fn only(sys: &ParticleSystem) -> Live {
        assert_eq!(sys.len(), 1);
        sys.live[0]
    }

    /// Droplets thrown at the car's speed stop within a few metres (the
    /// drag); let go from rest they fall towards their terminal velocity,
    /// sqrt(g L), as v_t tanh(g t / v_t).
    #[test]
    fn spray_stops_and_falls_at_its_terminal_velocity() {
        let mut sys = ParticleSystem::new();
        let mut e = emission(ParticleKind::Spray, Vec3::new(50.0, 0.0, 0.0));
        e.position.z = 100.0;
        e.ground = -1e9;
        sys.emit(&e, 1);
        run(&mut sys, 0.5);
        let p = only(&sys);
        let travelled = p.position.x - e.position.x;
        assert!(travelled > 2.0 && travelled < 8.0, "thrown {travelled:.2} m in 0.5 s");
        assert!(p.velocity.x < 3.0, "{:?}", p.velocity);
        sys.clear();
        sys.emit(&Emission { velocity: Vec3::ZERO, ..e }, 1);
        run(&mut sys, 0.6);
        let terminal = (G * ParticleKind::Spray.behaviour().drag_length).sqrt();
        let expected = terminal * (G * 0.6 / terminal).tanh();
        let fall = -only(&sys).velocity.z;
        assert!((fall - expected).abs() < 0.03 * expected, "{fall:.3} vs {expected:.3}");
        assert!((3.5..4.5).contains(&terminal));
    }

    /// Mist and dust hang (well under 1 m/s), smoke rises.
    #[test]
    fn mist_and_dust_hang_and_smoke_rises() {
        for (kind, lo, hi) in [(ParticleKind::Mist, -0.7, -0.2), (ParticleKind::Dust, -0.6, -0.2), (ParticleKind::Smoke, 0.03, 0.2)] {
            let mut sys = ParticleSystem::new();
            let mut e = emission(kind, Vec3::new(30.0, 5.0, 0.0));
            e.position.z = 20.0;
            sys.emit(&e, 1);
            run(&mut sys, 1.0);
            let p = only(&sys);
            assert!(p.velocity.x.abs() < 0.2 && (lo..hi).contains(&p.velocity.z), "{kind:?}: {:?}", p.velocity);
            assert!(p.radius > e.radius + 0.5 * kind.behaviour().growth, "{kind:?} spreads");
        }
    }

    /// Water landing is swallowed; grass and dust settle on the ground.
    #[test]
    fn the_ground_swallows_water_and_stops_the_rest() {
        let mut sys = ParticleSystem::new();
        sys.emit(&emission(ParticleKind::Spray, Vec3::new(0.0, 0.0, -2.0)), 1);
        run(&mut sys, 0.6);
        assert!(sys.is_empty());
        sys.emit(&emission(ParticleKind::Grass, Vec3::new(8.0, 0.0, 3.0)), 1);
        run(&mut sys, 1.2);
        let p = only(&sys);
        assert_eq!(p.position.z, 0.0);
        assert!(p.velocity.length() < 0.5, "{:?}", p.velocity);
    }

    /// Each lives about its kind's life (0.7 .. 1.3 of it), fading in and
    /// out; the opacity drawn follows.
    #[test]
    fn a_particle_standing_in_for_more_is_denser_and_grows_faster() {
        let e = emission(ParticleKind::Spray, Vec3::ZERO);
        let mut one = ParticleSystem::new();
        one.emit(&e, 1);
        let mut more = ParticleSystem::new();
        more.emit(&Emission { opacity: 2.0, grow: 1.5, ..e }, 1);
        one.step(0.3);
        more.step(0.3);
        let (mut a, mut b) = (Vec::new(), Vec::new());
        one.particles(&mut a);
        more.particles(&mut b);
        assert!((b[0].opacity / a[0].opacity - 2.0).abs() < 1e-5);
        let grown = |p: &Particle| f64::from(p.radius);
        // Same seed, same birth radius: the growth differs by half.
        assert!(((grown(&b[0]) - grown(&a[0])) - 0.5 * 0.3 * ParticleKind::Spray.behaviour().growth).abs() < 1e-5);
        // Never more than opaque.
        let mut solid = ParticleSystem::new();
        solid.emit(&Emission { opacity: 100.0, ..e }, 1);
        solid.step(0.05);
        solid.particles(&mut a);
        assert!(a[0].opacity <= 1.0);
    }

    #[test]
    fn particles_live_their_life_and_fade() {
        let mut sys = ParticleSystem::new();
        let mut e = emission(ParticleKind::Smoke, Vec3::ZERO);
        e.position.z = 5.0;
        sys.emit(&e, 200);
        let life = ParticleKind::Smoke.behaviour().life;
        run(&mut sys, 0.69 * life);
        assert_eq!(sys.len(), 200);
        run(&mut sys, 0.62 * life);
        assert!(sys.is_empty());
        assert_eq!(fade(0.0), 0.0);
        assert!((fade(0.1) - 0.9f64.powf(1.5)).abs() < 1e-12);
        assert_eq!(fade(1.0), 0.0);
        let mut out = Vec::new();
        sys.emit(&e, 3);
        sys.step(0.2);
        sys.particles(&mut out);
        assert_eq!(out.len(), 3);
        assert!(out.iter().all(|p| p.opacity > 0.0 && p.opacity <= 0.55 && p.kind == ParticleKind::Smoke));
    }

    /// Full: new particles replace old ones, never more than the cap.
    #[test]
    fn the_cap_holds_and_new_particles_win() {
        let mut sys = ParticleSystem::new();
        let mut e = emission(ParticleKind::Dust, Vec3::ZERO);
        sys.emit(&e, MAX_PARTICLES);
        e.position = Vec3::new(-7.0, 0.0, 1.0);
        sys.emit(&e, 100);
        assert_eq!(sys.len(), MAX_PARTICLES);
        assert_eq!(sys.live.iter().filter(|p| p.position.x == -7.0).count(), 100);
        sys.clear();
        assert!(sys.is_empty());
    }

    /// A spark (APE-236) thrown at 50 m/s slows within metres (a 0.3 mm
    /// titanium grain's drag) and bounces along the road; it leaves white
    /// hot, brighter than a sunlit card, and cools to orange as it burns
    /// out, its streak following its velocity.
    #[test]
    fn a_spark_flies_a_few_metres_and_cools_from_white_to_orange() {
        let mut sys = ParticleSystem::new();
        let mut e = Emission { radius: 3e-4, ..emission(ParticleKind::Spark, Vec3::new(50.0, 0.0, 1.0)) };
        e.position.z = 0.05;
        sys.emit(&e, 1);
        sys.step(0.01);
        let mut out = Vec::new();
        sys.particles(&mut out);
        let hot = out[0];
        assert!(hot.velocity.x > 40.0 && hot.opacity == 1.0);
        let lum = |g: [f32; 3]| 0.2126 * g[0] + 0.7152 * g[1] + 0.0722 * g[2];
        assert!(lum(hot.glow) > 10.0, "white hot: {:?}", hot.glow);
        // A warm white (3000 K, a halogen lamp's), white where it saturates.
        assert!(hot.glow[1] > 0.4 * hot.glow[0] && hot.glow[2] > 0.08 * hot.glow[0], "white, not red: {:?}", hot.glow);
        run(&mut sys, 0.2);
        let p = only(&sys);
        let travelled = p.position.x - e.position.x;
        assert!((2.0..8.0).contains(&travelled), "{travelled:.2} m");
        assert_eq!(p.position.z, 0.0, "on the road");
        sys.particles(&mut out);
        let cool = out[0];
        assert!(lum(cool.glow) < 0.2 * lum(hot.glow) && cool.glow[1] < 0.3 * cool.glow[0], "orange: {:?}", cool.glow);
        // The table follows the spectral integral.
        for t in [1600.0, 2213.0, 2950.0] {
            let (a, b) = (spark_glow(t), crate::blackbody::glow(t, SPARK_EMISSIVITY));
            assert!((lum(a) / lum(b) - 1.0).abs() < 0.05, "{t}: {a:?} {b:?}");
        }
        run(&mut sys, 0.4);
        assert!(sys.is_empty(), "burnt out");
    }

    /// Scatter and spread stay within their bounds, and the same seed
    /// gives the same particles.
    #[test]
    fn emission_is_bounded_and_repeatable() {
        let e = Emission { scatter: 0.2, spread: Vec3::new(1.0, 2.0, 0.5), ..emission(ParticleKind::Spray, Vec3::new(10.0, 0.0, 1.0)) };
        let (mut a, mut b) = (ParticleSystem::new(), ParticleSystem::new());
        a.emit(&e, 500);
        b.emit(&e, 500);
        for (p, q) in a.live.iter().zip(&b.live) {
            assert_eq!(p.position, q.position);
            let d = p.position - e.position;
            assert!(d.x.abs() <= 0.2 && d.y.abs() <= 0.2 && d.z.abs() <= 0.2);
            let v = p.velocity - e.velocity;
            assert!(v.x.abs() <= 1.0 && v.y.abs() <= 2.0 && v.z.abs() <= 0.5);
        }
        let spread = a.live.iter().map(|p| p.velocity.y).fold(0.0f64, |m, v| m.max(v.abs()));
        assert!(spread > 1.0, "{spread}");
    }
}
