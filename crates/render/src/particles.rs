use apex_core::math::Vec3;

pub const MAX_PARTICLES: usize = 8192;

const G: f64 = 9.81;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ParticleKind {
    Spray,
    Mist,
    Dust,
    Grass,
    Smoke,
    Spark,
    Stone,
}

impl ParticleKind {
    pub const ALL: [Self; 7] = [Self::Spray, Self::Mist, Self::Dust, Self::Grass, Self::Smoke, Self::Spark, Self::Stone];
    pub const WHEEL: [Self; 6] = [Self::Spray, Self::Mist, Self::Dust, Self::Grass, Self::Smoke, Self::Stone];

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

    pub fn behaviour(self) -> Behaviour {
        match self {
            Self::Spray => Behaviour { drag_length: 1.5, gravity: 1.0, life: 0.9, growth: 0.9, opacity: 0.22, dies_on_ground: true },
            Self::Mist => Behaviour { drag_length: 0.03, gravity: 1.0, life: 1.8, growth: 0.8, opacity: 0.06, dies_on_ground: true },
            Self::Dust => Behaviour { drag_length: 0.02, gravity: 1.0, life: 2.6, growth: 0.8, opacity: 0.35, dies_on_ground: false },
            Self::Grass => Behaviour { drag_length: 4.0, gravity: 1.0, life: 1.6, growth: 0.0, opacity: 1.0, dies_on_ground: false },
            Self::Smoke => Behaviour { drag_length: 0.02, gravity: -0.03, life: 3.2, growth: 0.9, opacity: 0.55, dies_on_ground: false },
            Self::Spark => Behaviour { drag_length: 3.2, gravity: 1.0, life: 0.35, growth: 0.0, opacity: 1.0, dies_on_ground: false },
            Self::Stone => Behaviour { drag_length: 64.0, gravity: 1.0, life: 1.2, growth: 0.0, opacity: 1.0, dies_on_ground: false },
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Behaviour {
    pub drag_length: f64,
    pub gravity: f64,
    pub life: f64,
    pub growth: f64,
    pub opacity: f64,
    pub dies_on_ground: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Particle {
    pub position: Vec3,
    pub radius: f32,
    pub opacity: f32,
    pub kind: ParticleKind,
    pub seed: f32,
    pub velocity: Vec3,
    pub glow: [f32; 3],
}

pub fn spark_temperature(t: f64) -> f64 {
    3000.0 - 1400.0 * t.clamp(0.0, 1.0).powf(0.7)
}

pub const SPARK_EMISSIVITY: f64 = 0.7;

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
    opacity: f64,
    grow: f64,
    kind: ParticleKind,
    seed: f32,
}

#[derive(Debug, Clone)]
pub struct ParticleSystem {
    live: Vec<Live>,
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

    pub fn len(&self) -> usize {
        self.live.len()
    }

    pub fn is_empty(&self) -> bool {
        self.live.is_empty()
    }

    pub fn clear(&mut self) {
        self.live.clear();
        self.cursor = 0;
    }

    fn uniform(&mut self) -> f64 {
        self.rng ^= self.rng >> 12;
        self.rng ^= self.rng << 25;
        self.rng ^= self.rng >> 27;
        (self.rng.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 11) as f64 / (1u64 << 53) as f64
    }

    fn signed(&mut self) -> f64 {
        self.uniform() + self.uniform() - 1.0
    }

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

    pub fn step(&mut self, dt: f64) {
        if dt <= 0.0 {
            return;
        }
        for p in &mut self.live {
            let b = p.kind.behaviour();
            p.age += dt;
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
                    p.velocity = Vec3::new(p.velocity.x * 0.3, p.velocity.y * 0.3, 0.0);
                }
            }
        }
        self.live.retain(|p| p.age < p.life);
        self.cursor = self.cursor.min(self.live.len());
    }

    pub fn particles(&self, out: &mut Vec<Particle>) {
        out.clear();
        out.extend(self.live.iter().map(|p| {
            let b = p.kind.behaviour();
            let t = p.age / p.life;
            let (opacity, glow) = match p.kind {
                ParticleKind::Spark => (1.0, spark_glow(spark_temperature(t))),
                _ => ((b.opacity * p.opacity * fade(t)).min(1.0) as f32, [0.0; 3]),
            };
            Particle { position: p.position, radius: p.radius as f32, opacity, kind: p.kind, seed: p.seed, velocity: p.velocity, glow }
        }));
    }
}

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
        assert!(((grown(&b[0]) - grown(&a[0])) - 0.5 * 0.3 * ParticleKind::Spray.behaviour().growth).abs() < 1e-5);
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
        assert!(hot.glow[1] > 0.4 * hot.glow[0] && hot.glow[2] > 0.08 * hot.glow[0], "white, not red: {:?}", hot.glow);
        run(&mut sys, 0.2);
        let p = only(&sys);
        let travelled = p.position.x - e.position.x;
        assert!((2.0..8.0).contains(&travelled), "{travelled:.2} m");
        assert_eq!(p.position.z, 0.0, "on the road");
        sys.particles(&mut out);
        let cool = out[0];
        assert!(lum(cool.glow) < 0.2 * lum(hot.glow) && cool.glow[1] < 0.3 * cool.glow[0], "orange: {:?}", cool.glow);
        for t in [1600.0, 2213.0, 2950.0] {
            let (a, b) = (spark_glow(t), crate::blackbody::glow(t, SPARK_EMISSIVITY));
            assert!((lum(a) / lum(b) - 1.0).abs() < 0.05, "{t}: {a:?} {b:?}");
        }
        run(&mut sys, 0.4);
        assert!(sys.is_empty(), "burnt out");
    }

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
