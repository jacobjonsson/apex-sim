//! What the cars' wheels throw into the air, for the renderer: spray and a
//! mist of fine droplets off a wet track, dust and grass clippings off it,
//! smoke from a sliding tire. Emitted from each car's state per wheel (its
//! surface, its speed over the ground, how hard it slides: the same
//! friction energy per metre the skid marks follow) and simulated by
//! `apex_render::particles` on the simulation's clock, so a paused replay
//! holds still. Rendering only: nothing here feeds back into physics.
//!
//! Every car has its own emitter ([`CarEmitter`]): the robot, the field
//! round it (`field.rs`), and the AI cars to come, from their
//! [`Snapshot`]s. A wet pack would throw tens of thousands of particles, so
//! they share a budget ([`ParticleBudget`], by quality preset). The
//! player's car comes first: its spray is the look. The rest is split each
//! frame between the others by their distance from the camera
//! ([`allocate`]), the nearest getting most, and each car throws its share
//! of what its wheels would, each particle denser and bigger for the ones
//! it stands in for, and shorter lived. A car far off, or behind the camera (in the mirrors at most),
//! throws a few big puffs of mist only.
//!
//! A plank scraping the road throws sparks (APE-236): the titanium its
//! skids lose, one particle per grain ([`SPARK_GRAIN`]), so their number
//! follows the wear (load times sliding speed), from where the skids
//! touch, at a share of their sliding speed. Titanium lights only when it
//! is torn off fast ([`SPARK_IGNITION`]). Sparks are few and brief: they
//! are outside the budget, but for the far cars (none).

use crate::quality::Quality;
use crate::scene::Snapshot;
use apex_core::math::Vec3;
use apex_render::particles::{Emission, Particle, ParticleKind, ParticleSystem};
use apex_track::{Material as Surface, Track};

/// What a wheel runs on, as far as what it throws goes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ground {
    /// Asphalt, paint, kerbs (and the proving ground's paving).
    Hard,
    /// Grass and the soil under it, on the verges and off the track mesh.
    Soft,
    /// A gravel trap: stones and their dust.
    Gravel,
}

impl Ground {
    /// What a wheel on `material` runs on (None: off every track mesh,
    /// the terrain's grass).
    pub fn of(material: Option<Surface>) -> Self {
        match material {
            None | Some(Surface::Grass) => Ground::Soft,
            Some(Surface::Gravel) => Ground::Gravel,
            Some(Surface::Asphalt | Surface::Line | Surface::Kerb | Surface::RunoffAsphalt) => Ground::Hard,
        }
    }
}

/// A spark is one grain of the titanium a skid loses: ~0.3 mm across
/// [est: the fine end of grinding sparks], pi/6 d^3 [m^3].
pub const SPARK_GRAIN: f64 = std::f64::consts::FRAC_PI_6 * 0.3e-3 * 0.3e-3 * 0.3e-3;
/// Drawn this big [m]: the burning grain in its flame, ~0.6 mm across
/// [est].
pub const SPARK_RADIUS: f64 = 0.3e-3;
/// The skids' sliding speed [m/s] at which torn-off titanium starts to
/// burn / always does [est: grinding titanium sparks above a few m/s].
pub const SPARK_IGNITION: [f64; 2] = [3.0, 12.0];
/// The most sparks a car throws in one frame (a crash onto the floor).
pub const MAX_SPARKS_PER_FRAME: f64 = 600.0;

/// Particles per second a wheel throws, by kind (`ParticleKind::WHEEL`'s
/// order: spray, mist, dust, grass, smoke, stones), on `ground` with `water` on
/// it (0 dry .. 1 wet), at `speed` over the ground [m/s], sliding with
/// `skid` [J/m] of friction energy per metre; a rear wheel throws more
/// spray (it runs in the fronts' wake, through water they have stirred).
pub fn rates(ground: Ground, water: f64, speed: f64, skid: f64, rear: bool) -> [f64; 6] {
    let water = water.clamp(0.0, 1.0);
    let dry = (1.0 - water) * (1.0 - water);
    let spray = water * smoothstep(3.0, 15.0, speed) * (60.0 + 6.0 * speed) * if rear { 1.5 } else { 1.0 };
    let mist = water * smoothstep(8.0, 30.0, speed) * 0.8 * speed;
    let (dust, grass, smoke, stones) = match ground {
        Ground::Soft => (
            dry * smoothstep(2.0, 10.0, speed) * (1.5 * speed + skid / 50.0),
            smoothstep(1.0, 6.0, speed) * (2.0 * speed + skid / 20.0) * (1.0 - 0.5 * water),
            0.0,
            0.0,
        ),
        // Smoke from a tire sliding hard on a dry surface: a lockup or
        // wheelspin, past where the skid marks are already dark.
        Ground::Hard => (0.0, 0.0, (1.0 - water) * smoothstep(600.0, 1500.0, skid) * 80.0, 0.0),
        // A gravel trap: dustier than grass (the fines between the
        // stones), and stones thrown off the tread, more as it slides.
        Ground::Gravel => (
            dry * smoothstep(2.0, 10.0, speed) * (2.5 * speed + skid / 30.0),
            0.0,
            0.0,
            smoothstep(1.0, 6.0, speed) * (1.5 * speed + skid / 25.0),
        ),
    };
    [spray, mist, dust, grass, smoke, stones]
}

/// Particles alive at most [particles], every car's together.
///
/// The effects pass's cost is the pixels the puffs cover, and the other
/// cars' are in front of the camera: from the cockpit the player's own
/// spray is behind the eye (in the chase view it is the picture), the
/// pack's fills the windscreen. So the player's car keeps its own, and the
/// others share far fewer, most of them the nearest's.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ParticleBudget {
    /// The player's car's, at most (its wet spray at full speed is about
    /// 1700).
    pub own: f64,
    /// Every other car's together.
    pub others: f64,
}

impl ParticleBudget {
    pub fn of(q: Quality) -> Self {
        let others = match q {
            Quality::High => 500.0,
            Quality::Medium => 400.0,
            Quality::Low => 300.0,
        };
        Self { own: 2400.0, others }
    }

    /// The cap on every car's together.
    pub fn total(&self) -> f64 {
        self.own + self.others
    }
}


/// A car throwing `share` of its particles draws each this many times as
/// dense, at most [`MAX_DENSER`]: by the square root, so a thinned plume
/// keeps some of its body.
pub fn denser(share: f64) -> f64 {
    (1.0 / share.max(1e-6)).sqrt().min(MAX_DENSER)
}

/// ... and growing this many times as fast, at most [`MAX_BIGGER`]: by
/// the fourth root, so its few puffs overlap into a plume rather than
/// show as blobs (each covers more pixels, the pass's cost: the share's
/// square root of what its whole spray would).
pub fn bigger(share: f64) -> f64 {
    (1.0 / share.max(1e-6)).powf(0.25).min(MAX_BIGGER)
}
/// The most a thinned car's particles grow faster.
pub const MAX_BIGGER: f64 = 1.8;

/// ... and living this share of their time, at least [`MIN_LIFE`]: a
/// car's spray stays where it was thrown while the car, and the cars
/// behind it, drive on, so the cars ahead's old puffs stream back past
/// the camera, each big on the screen. They cost most of the pass
/// (shortening them to half took the pack's share of it from 0.086 to
/// 0.028 ms on triple screens), so a thinned plume is a shorter one.
pub fn shorter(share: f64) -> f64 {
    share.clamp(0.0, 1.0).powf(0.25).max(MIN_LIFE)
}
/// The shortest a thinned car's particles live, as a share of their kind's
/// life.
pub const MIN_LIFE: f64 = 0.5;
/// The most a thinned car's particles are made denser.
pub const MAX_DENSER: f64 = 2.0;
/// ... and its mist: a big faint puff made much denser shows as a ball
/// hanging over the track, not a haze.
pub const MAX_DENSER_MIST: f64 = 1.3;
/// A car this far from the camera [m] has half the nearest's claim on the
/// budget (it falls with the square of the distance beyond).
pub const BUDGET_NEAR: f64 = 12.0;
/// A car more than [`BEHIND_SLACK`] behind the camera counts as this many
/// times as far: its spray is out of view but for the mirrors.
pub const BEHIND: f64 = 4.0;
/// How far behind the camera [m] a car may be and still count as in view
/// (a car alongside is, a wheel or two back).
pub const BEHIND_SLACK: f64 = 4.0;
/// Beyond this distance from the camera [m] (as counted for the budget,
/// times the preset's car detail) a car throws only mist, in a few big
/// puffs: its spray would be a few pixels.
pub const MIST_ONLY: f64 = 45.0;
/// A car throwing mist only throws this share of its mist's particles,
/// each this much bigger at birth [m].
const FAR_MIST_SHARE: f64 = 0.25;
const FAR_MIST_RADIUS: f64 = 0.7;

/// A car's claim on the particle budget at `distance` [m] from the camera.
pub fn weight(distance: f64) -> f64 {
    1.0 / (1.0 + (distance / BUDGET_NEAR).powi(2))
}

/// Split `total` particles between cars, each `(distance, demand)`: its
/// distance from the camera [m] (as counted: see [`BEHIND`]) and the
/// particles alive its wheels would keep in the air. Each gets a share by
/// its [`weight`], never more than its demand: what a car does not need
/// goes to the others in proportion (water filling). Into `out`, one per
/// car; they add up to at most `total`.
pub fn allocate(total: f64, cars: &[(f64, f64)], out: &mut Vec<f64>) {
    out.clear();
    out.resize(cars.len(), 0.0);
    let mut open: Vec<usize> = (0..cars.len()).filter(|&i| cars[i].1 > 0.0).collect();
    let mut left = total.max(0.0);
    while !open.is_empty() {
        let sum: f64 = open.iter().map(|&i| weight(cars[i].0)).sum();
        if sum <= 0.0 {
            break;
        }
        // Everyone whose share at this level covers their demand gets it;
        // the rest share what is left, at a higher level, until none does.
        let level = left / sum;
        let before = open.len();
        open.retain(|&i| {
            let (d, demand) = cars[i];
            if level * weight(d) >= demand {
                out[i] = demand;
                left -= demand;
                false
            } else {
                true
            }
        });
        if open.len() == before {
            for &i in &open {
                out[i] = level * weight(cars[i].0);
            }
            break;
        }
    }
}

/// One wheel as this frame's emission needs it.
#[derive(Debug, Clone, Copy, Default)]
struct WheelPlan {
    contact: Vec3,
    velocity: Vec3,
    /// The tread's speed [m/s]: what it throws things off at.
    tread: f64,
    /// Particles per second by kind.
    rate: [f64; 6],
}

/// What one car's four wheels throw: its tires' sizes and what it owes
/// from frame to frame. One per car, fed its [`Snapshot`] each frame.
#[derive(Debug, Clone)]
pub struct CarEmitter {
    /// Particles owed per wheel and kind: what the rates add up to, less
    /// what was emitted (rates times a frame are fractions).
    owed: [[f64; 6]; 4],
    /// Each tire's loaded radius [m] (FL, FR, RL, RR).
    radius: [f64; 4],
    /// This frame's: per wheel, and the car's axes.
    wheels: [WheelPlan; 4],
    forward: Vec3,
    left: Vec3,
    /// Mist only, in big puffs (far off).
    far: bool,
    /// The plank's material lost as of the last frame [m^3] (None before
    /// the first), and sparks owed this frame: where from, how fast.
    plank_seen: Option<f64>,
    sparks: f64,
    plank: crate::scene::PlankScrape,
}

impl CarEmitter {
    pub fn new(radius: [f64; 4]) -> Self {
        Self {
            owed: [[0.0; 6]; 4],
            radius,
            wheels: [WheelPlan::default(); 4],
            forward: Vec3::X,
            left: Vec3::Y,
            far: false,
            plank_seen: None,
            sparks: 0.0,
            plank: crate::scene::PlankScrape::default(),
        }
    }

    /// Work out what the wheels of `s` throw now (mist only when `far`).
    /// `track` None is the proving ground (paved); `water` the track's
    /// wetness, 0 .. 1. Returns the particles that keeps alive, at full
    /// rate: the car's demand on the budget.
    pub fn plan(&mut self, track: Option<&Track>, water: f64, s: &Snapshot, far: bool) -> f64 {
        self.forward = s.orientation.rotate(Vec3::X);
        self.left = s.orientation.rotate(Vec3::Y);
        self.far = far;
        // Sparks: a grain each of what the skids lost since the last
        // frame, if it was torn off fast enough to burn.
        let lost = s.plank.lost - self.plank_seen.unwrap_or(s.plank.lost);
        self.plank_seen = Some(s.plank.lost);
        let speed = s.plank.slide.length();
        if lost > 0.0 && !far {
            self.sparks = (self.sparks + lost / SPARK_GRAIN * smoothstep(SPARK_IGNITION[0], SPARK_IGNITION[1], speed)).min(MAX_SPARKS_PER_FRAME);
            self.plank = s.plank;
            // They bounce on the road as drawn (its mesh can stand a few
            // centimetres off the physics' surface).
            let drawn = track.and_then(|t| t.render_surface(s.plank.point + Vec3::Z * 0.3)).map_or(s.plank.point.z, |(z, _)| z);
            self.plank.point.z = drawn;
        }
        let mut alive = 0.0;
        for (i, w) in s.wheels.iter().enumerate() {
            let v = w.velocity;
            let speed = v.x.hypot(v.y);
            let rate = if far {
                let mist = rates(Ground::Hard, water, speed, 0.0, i >= 2)[1] * FAR_MIST_SHARE;
                [0.0, mist, 0.0, 0.0, 0.0, 0.0]
            } else {
                let ground = match track {
                    None => Ground::Hard,
                    Some(t) => Ground::of(t.render_surface(w.contact + Vec3::new(0.0, 0.0, 0.3)).map(|(_, m)| m)),
                };
                rates(ground, water, speed, w.skid, i >= 2)
            };
            alive += ParticleKind::WHEEL.iter().zip(rate).map(|(k, r)| r * k.behaviour().life).sum::<f64>();
            self.wheels[i] = WheelPlan { contact: w.contact, velocity: v, tread: (w.omega * self.radius[i]).abs(), rate };
        }
        alive
    }

    /// Emit `share` (0 .. 1) of what was planned over `dt` [s] into
    /// `particles`, each standing in for the rest: [`denser`], [`bigger`],
    /// [`shorter`] lived.
    pub fn emit(&mut self, particles: &mut ParticleSystem, dt: f64, share: f64) {
        let (opacity, grow) = (denser(share), bigger(share));
        let life = shorter(share);
        for (i, w) in self.wheels.iter().enumerate() {
            let v = w.velocity;
            let along = Vec3::new(v.x, v.y, 0.0).try_normalize().unwrap_or(self.forward);
            let out = self.left * if i % 2 == 0 { 1.0 } else { -1.0 };
            let tread = w.tread;
            let r = self.radius[i];
            let base = w.contact - along * 0.15;
            for (k, kind) in ParticleKind::WHEEL.into_iter().enumerate() {
                self.owed[i][k] += w.rate[k] * share * dt;
                let n = self.owed[i][k].floor();
                if n < 1.0 {
                    continue;
                }
                self.owed[i][k] -= n;
                let e = match kind {
                    // Water off the back of the tread: up and out at a share
                    // of its speed, stopped by the air within a few metres.
                    ParticleKind::Spray => Emission {
                        kind,
                        position: base + Vec3::Z * 0.08,
                        scatter: 0.06,
                        velocity: v * 0.9 + Vec3::Z * (0.35 * tread) + out * (0.1 * tread),
                        spread: Vec3::new(0.15, 0.15, 0.2) * tread,
                        radius: 0.08,
                        ground: w.contact.z,
                        opacity,
                        grow,
                        life,
                    },
                    // Fine droplets hanging behind the tire, above it.
                    ParticleKind::Mist => Emission {
                        kind,
                        position: base + Vec3::Z * (1.1 * r) - along * 0.2,
                        scatter: 0.2,
                        velocity: v * 0.7 + Vec3::Z * 0.3,
                        spread: Vec3::new(2.0, 2.0, 0.5),
                        radius: if self.far { FAR_MIST_RADIUS } else { 0.25 },
                        ground: w.contact.z,
                        opacity: opacity.min(MAX_DENSER_MIST),
                        grow,
                        life,
                    },
                    ParticleKind::Dust => Emission {
                        kind,
                        position: base + Vec3::Z * 0.1,
                        scatter: 0.1,
                        velocity: v * 0.5 + Vec3::Z * (1.0 + 0.1 * tread),
                        spread: Vec3::new(1.5, 1.5, 1.0),
                        radius: 0.15,
                        ground: w.contact.z,
                        opacity,
                        grow,
                        life,
                    },
                    // Stones off the tread: flung up and out, fast.
                    ParticleKind::Stone => Emission {
                        kind,
                        position: base + Vec3::Z * 0.08,
                        scatter: 0.06,
                        velocity: v * 0.8 + Vec3::Z * (0.25 * tread) + out * (0.12 * tread),
                        spread: Vec3::new(0.15, 0.15, 0.12) * tread + Vec3::new(1.0, 1.0, 0.5),
                        radius: 0.012,
                        ground: w.contact.z,
                        opacity,
                        grow,
                        life,
                    },
                    // Clippings and clods off the tread, flung up and back.
                    ParticleKind::Grass => Emission {
                        kind,
                        position: base + Vec3::Z * 0.1,
                        scatter: 0.08,
                        velocity: v + Vec3::Z * (0.3 * tread) + out * (0.1 * tread),
                        spread: Vec3::new(0.2, 0.2, 0.15) * tread + Vec3::new(1.0, 1.0, 0.5),
                        radius: 0.025,
                        ground: w.contact.z,
                        opacity,
                        grow,
                        life,
                    },
                    ParticleKind::Smoke | ParticleKind::Spark => Emission {
                        kind,
                        position: base + Vec3::Z * 0.12,
                        scatter: 0.08,
                        velocity: v * 0.3,
                        spread: Vec3::new(1.0, 1.0, 0.5),
                        radius: 0.2,
                        ground: w.contact.z,
                        opacity,
                        grow,
                        life,
                    },
                };
                // Spread along the way the wheel came this step, not in a
                // bead at its end.
                let count = n as usize;
                for j in 0..count {
                    let back = v * (dt * (j as f64 + 0.5) / count as f64);
                    particles.emit(&Emission { position: e.position - back, ..e }, 1);
                }
            }
        }
    }
}

impl CarEmitter {
    /// Throw the sparks owed (whole ones; the rest wait for the next
    /// frame) over `dt` [s]: from where the skids touch, the grains leave
    /// at a share of the skids' sliding speed (torn off between the skid's
    /// speed and the road's), fanned out a little and bounced up off the
    /// road, spread along the way the skids came.
    pub fn throw_sparks(&mut self, particles: &mut ParticleSystem, dt: f64) {
        let n = self.sparks.floor();
        if n < 1.0 {
            return;
        }
        self.sparks -= n;
        let p = self.plank;
        let speed = p.slide.length();
        let e = Emission {
            kind: ParticleKind::Spark,
            position: p.point + Vec3::Z * 0.003,
            scatter: 0.02,
            velocity: p.slide * 0.6 + Vec3::Z * (0.05 * speed),
            spread: Vec3::new(0.2 * speed, 0.2 * speed, 0.05 * speed),
            radius: SPARK_RADIUS,
            ground: p.point.z,
            opacity: 1.0,
            grow: 1.0,
            life: 1.0,
        };
        let count = n as usize;
        for j in 0..count {
            let back = p.slide * (dt.min(0.02) * (j as f64 + 0.5) / count as f64);
            particles.emit(&Emission { position: e.position - back, ..e }, 1);
        }
    }
}

/// The particles every car's wheels throw, stepped on the simulation's
/// clock, inside the preset's budget.
#[derive(Debug, Clone)]
pub struct WheelEffects {
    particles: ParticleSystem,
    /// One per car, in the order they are passed to `update`.
    cars: Vec<CarEmitter>,
    /// A new car's tires' radii [m] (the robot's car: the field is it).
    radius: [f64; 4],
    budget: ParticleBudget,
    /// [`MIST_ONLY`] at the preset's car detail [m].
    mist_only: f64,
    /// Simulated time of the last update.
    last: Option<f64>,
    drawn: Vec<Particle>,
    demand: Vec<(f64, f64)>,
    share: Vec<f64>,
    /// Most particles alive at once; most sparks among them (drawn).
    peak: usize,
    peak_sparks: usize,
}

impl WheelEffects {
    /// Cars with tires of `radius` [m] (FL, FR, RL, RR), at quality `q`.
    pub fn new(radius: [f64; 4], q: Quality) -> Self {
        Self {
            particles: ParticleSystem::new(),
            cars: Vec::new(),
            radius,
            budget: ParticleBudget::of(q),
            mist_only: MIST_ONLY * q.preset().car_detail,
            last: None,
            drawn: Vec::new(),
            demand: Vec::new(),
            share: Vec::new(),
            peak: 0,
            peak_sparks: 0,
        }
    }

    /// Emit from where the wheels of `cars` are (the same cars in the same
    /// order every frame: the player's first, then the field) and step
    /// everything on by the simulated time since the last update (none if
    /// time stood still, ran back or jumped: a reset or a seek). `track`
    /// None is the proving ground (paved); `water` the track's wetness,
    /// 0 .. 1; `eye` and `forward` where the camera is and looks, which
    /// the budget is split by.
    pub fn update<'a>(&mut self, track: Option<&Track>, water: f64, cars: impl IntoIterator<Item = &'a Snapshot>, eye: Vec3, forward: Vec3) {
        let mut cars = cars.into_iter().peekable();
        let Some(time) = cars.peek().map(|s| s.time) else { return };
        let dt = time - self.last.unwrap_or(time);
        self.last = Some(time);
        if !(dt > 0.0 && dt < 0.25) {
            if dt != 0.0 {
                self.particles.clear();
            }
            return;
        }
        self.demand.clear();
        for (i, s) in cars.enumerate() {
            if self.cars.len() <= i {
                self.cars.push(CarEmitter::new(self.radius));
            }
            let to = s.position - eye;
            let mut distance = to.length();
            if to.dot(forward) < -BEHIND_SLACK {
                distance *= BEHIND;
            }
            let demand = self.cars[i].plan(track, water, s, distance > self.mist_only);
            self.demand.push((distance, demand));
        }
        self.cars.truncate(self.demand.len());
        // The player's car first, the others theirs.
        allocate(self.budget.others, &self.demand[1..], &mut self.share);
        self.share.insert(0, self.demand[0].1.min(self.budget.own));
        for (i, car) in self.cars.iter_mut().enumerate() {
            let (share, demand) = (self.share[i], self.demand[i].1);
            if demand > 0.0 {
                car.emit(&mut self.particles, dt, (share / demand).min(1.0));
            }
            car.throw_sparks(&mut self.particles, dt);
        }
        self.particles.step(dt);
        self.peak = self.peak.max(self.particles.len());
    }

    /// The particles to draw now.
    pub fn particles(&mut self) -> &[Particle] {
        self.particles.particles(&mut self.drawn);
        self.peak_sparks = self.peak_sparks.max(self.sparks());
        &self.drawn
    }

    /// Sparks among the particles last drawn ([`Self::particles`]).
    pub fn sparks(&self) -> usize {
        self.drawn.iter().filter(|p| p.kind == ParticleKind::Spark).count()
    }

    /// Sparks among the particles last drawn more than `behind` [m] behind
    /// the CG of `s` (out from under it).
    pub fn sparks_behind(&self, s: &Snapshot, behind: f64) -> usize {
        let fwd = s.orientation.rotate(Vec3::X);
        self.drawn.iter().filter(|p| p.kind == ParticleKind::Spark && (p.position - s.position).dot(fwd) < -behind).count()
    }

    /// Most sparks drawn at once so far.
    pub fn peak_sparks(&self) -> usize {
        self.peak_sparks
    }

    /// Most particles alive at once so far.
    pub fn peak(&self) -> usize {
        self.peak
    }

    pub fn budget(&self) -> ParticleBudget {
        self.budget
    }
}

fn smoothstep(e0: f64, e1: f64, x: f64) -> f64 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::WheelState;
    use apex_render::particles::MAX_PARTICLES;
    use std::path::PathBuf;

    const SPRAY: usize = 0;
    const MIST: usize = 1;
    const DUST: usize = 2;
    const GRASS: usize = 3;
    const SMOKE: usize = 4;

    #[test]
    fn what_a_wheel_throws_follows_the_surface_water_speed_and_slide() {
        // Standing still nothing, whatever the surface.
        for g in [Ground::Hard, Ground::Soft] {
            assert!(rates(g, 1.0, 0.0, 0.0, true).iter().all(|&r| r == 0.0));
        }
        // A wet track at speed: spray and mist, the rears more; a dry one
        // none.
        let wet = rates(Ground::Hard, 1.0, 40.0, 100.0, false);
        let wet_rear = rates(Ground::Hard, 1.0, 40.0, 100.0, true);
        assert!(wet[SPRAY] > 200.0 && wet[MIST] > 20.0 && wet_rear[SPRAY] > wet[SPRAY]);
        assert_eq!(rates(Ground::Hard, 0.0, 40.0, 100.0, false)[SPRAY], 0.0);
        // Damp: less.
        assert!(rates(Ground::Hard, 0.3, 40.0, 100.0, false)[SPRAY] < 0.5 * wet[SPRAY]);
        // Smoke only from a hard slide on a dry hard surface.
        assert_eq!(rates(Ground::Hard, 0.0, 30.0, 300.0, false)[SMOKE], 0.0);
        let lockup = rates(Ground::Hard, 0.0, 30.0, 2000.0, false);
        assert!(lockup[SMOKE] > 50.0 && lockup[DUST] == 0.0 && lockup[GRASS] == 0.0);
        assert_eq!(rates(Ground::Hard, 1.0, 30.0, 2000.0, false)[SMOKE], 0.0);
        // Off the track: grass, and dust when it is dry; more sliding.
        let grass = rates(Ground::Soft, 0.0, 20.0, 0.0, false);
        let sliding = rates(Ground::Soft, 0.0, 20.0, 1500.0, false);
        assert!(grass[GRASS] > 20.0 && grass[DUST] > 20.0 && grass[SMOKE] == 0.0);
        assert!(sliding[GRASS] > grass[GRASS] && sliding[DUST] > grass[DUST]);
        assert_eq!(rates(Ground::Soft, 1.0, 20.0, 0.0, false)[DUST], 0.0);
    }

    /// The budget: never more than the total, never more than a car asks
    /// for, the nearer of two cars asking alike gets more, and what one
    /// does not need goes to the others.
    #[test]
    fn the_budget_goes_to_the_nearest_cars_first_and_never_over_the_cap() {
        let mut out = Vec::new();
        // A 24-car pack asking 1800 each, rows 12 m apart.
        let pack: Vec<(f64, f64)> = (0..24).map(|i| (2.0 + 6.0 * f64::from(i), 1800.0)).collect();
        for total in [1000.0, 3000.0, 5000.0, 8000.0] {
            allocate(total, &pack, &mut out);
            let sum: f64 = out.iter().sum();
            assert!(sum <= total + 1e-6 && sum > 0.999 * total, "{total}: {sum}");
            assert!(out.iter().zip(&pack).all(|(a, c)| *a <= c.1 + 1e-9 && *a >= 0.0));
            for w in out.windows(2) {
                assert!(w[0] >= w[1], "{total}: nearer got less: {out:?}");
            }
            assert!(out[1] > 3.0 * out[23], "{total}: {out:?}");
        }
        // Enough for everyone: everyone gets what they ask.
        allocate(1e6, &pack, &mut out);
        assert!(out.iter().all(|&a| a == 1800.0));
        // A near car asking little: the rest of its share goes to the far.
        let cars = [(1.0, 100.0), (30.0, 5000.0)];
        allocate(3000.0, &cars, &mut out);
        assert_eq!(out[0], 100.0);
        assert!((out[1] - 2900.0).abs() < 1e-9);
        // A car asking nothing gets nothing; none at all is fine.
        allocate(3000.0, &[(1.0, 0.0), (50.0, 10.0)], &mut out);
        assert_eq!(out, vec![0.0, 10.0]);
        allocate(3000.0, &[], &mut out);
        assert!(out.is_empty());
    }

    #[test]
    fn the_presets_scale_the_budget() {
        let [low, medium, high] = Quality::ALL.map(ParticleBudget::of);
        assert!(low.others < medium.others && medium.others < high.others);
        assert!(low.total() < medium.total() && medium.total() < high.total() && high.total() <= MAX_PARTICLES as f64);
        // The robot's own wet spray (about 1700 alive at 40 m/s) fits
        // whole at every preset.
        assert!(Quality::ALL.iter().all(|&q| ParticleBudget::of(q).own > 2000.0));
        // A thinned car's particles: denser, within bounds.
        assert_eq!(denser(1.0), 1.0);
        assert!(denser(0.16) == 2.5f64.min(MAX_DENSER) && denser(0.001) == MAX_DENSER);
        assert!(shorter(1.0) == 1.0 && (shorter(0.6561) - 0.9).abs() < 1e-12 && shorter(0.001) == MIN_LIFE);
        assert!(bigger(1.0) == 1.0 && (bigger(1.0 / 16.0) - 2.0f64.min(MAX_BIGGER)).abs() < 1e-12 && bigger(0.001) == MAX_BIGGER);
    }

    fn data() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    /// A car at 40 m/s down the middle of `track` from station 60, its
    /// wheels where they would be, at `time` [s] from 10 s.
    fn car_at(track: &Track, time: f64) -> Snapshot {
        let st = &track.stations()[60];
        let heading = st.tangent;
        let mut s = Snapshot { time: 10.0 + time, ..Snapshot::default() };
        s.orientation = apex_core::math::Quat::from_axis_angle(Vec3::Z, heading.y.atan2(heading.x));
        let centre = st.centre + heading * (40.0 * time);
        let z = track.render_surface(centre + Vec3::new(0.0, 0.0, 1.0)).unwrap().0;
        s.position = Vec3::new(centre.x, centre.y, z + 0.3);
        s.velocity = heading * 40.0;
        for (i, w) in s.wheels.iter_mut().enumerate() {
            let side = if i % 2 == 0 { 1.0 } else { -1.0 };
            let ahead = if i < 2 { 0.9 } else { -1.3 };
            let p = centre + heading * ahead + st.left * (0.65 * side);
            let pz = track.render_surface(p + Vec3::new(0.0, 0.0, 1.0)).unwrap().0;
            *w = WheelState { contact: Vec3::new(p.x, p.y, pz), velocity: heading * 40.0, omega: 40.0 / 0.27, ..WheelState::default() };
        }
        s
    }

    /// A car at 40 m/s down the middle of a wet track for a second: spray
    /// fills the air behind and above its wheels, not ahead of them, and
    /// it stays near the ground; a dry track: nothing. A jump in time (a
    /// reset) clears them.
    #[test]
    fn spray_trails_a_car_on_a_wet_track() {
        let track = Track::load(&data(), "tracks/zandvoort.toml").unwrap();
        let run = |water: f64| {
            let mut fx = WheelEffects::new([0.27; 4], Quality::High);
            let mut s = car_at(&track, 0.0);
            for k in 0..240 {
                s = car_at(&track, f64::from(k) / 240.0);
                // The chase camera's place.
                let fwd = s.orientation.rotate(Vec3::X);
                fx.update(Some(&track), water, [&s], s.position - fwd * 5.0 + Vec3::Z * 1.5, fwd);
            }
            (fx, s)
        };
        let (mut dry, _) = run(0.0);
        assert!(dry.particles().is_empty());
        let (mut wet, s) = run(1.0);
        let fwd = s.orientation.rotate(Vec3::X);
        let ps = wet.particles().to_vec();
        assert!(ps.len() > 500, "{} particles", ps.len());
        let ahead = ps.iter().filter(|p| (p.position - s.position).dot(fwd) > 1.5).count();
        assert!(ahead < ps.len() / 50, "{ahead} of {} ahead of the car", ps.len());
        let behind = ps.iter().filter(|p| (p.position - s.position).dot(fwd) < -3.0).count();
        assert!(behind > ps.len() / 3, "{behind} of {} trail it", ps.len());
        assert!(ps.iter().all(|p| p.position.z < s.position.z + 4.0 && p.position.z > s.position.z - 1.0));
        assert!(ps.iter().any(|p| p.kind == ParticleKind::Mist) && ps.iter().any(|p| p.kind == ParticleKind::Spray));
        assert!(wet.peak() >= ps.len());
        // A reset: time jumps back.
        let mut back = s;
        back.time = 1.0;
        wet.update(Some(&track), 1.0, [&back], back.position, fwd);
        assert!(wet.particles().is_empty());
    }

    /// A car scraping its plank (APE-236) throws sparks: one per grain of
    /// what the skids lose, glowing, from where they touch and trailing
    /// the car; none when the plank loses nothing, none when it slides
    /// too slowly to light the titanium, and none from a far car.
    #[test]
    fn a_scraping_plank_throws_sparks_by_what_it_loses() {
        let track = Track::load(&data(), "tracks/zandvoort.toml").unwrap();
        // 0.2 s of the car at 40 m/s; its plank losing `rate` [m^3/s]
        // sliding at `slide` [m/s], seen from `eye` metres behind.
        let run = |rate: f64, slide: f64, back: f64| {
            let mut fx = WheelEffects::new([0.27; 4], Quality::High);
            let mut s = car_at(&track, 0.0);
            let mut most = 0;
            for k in 0..48 {
                s = car_at(&track, f64::from(k) / 240.0);
                let fwd = s.orientation.rotate(Vec3::X);
                s.plank = crate::scene::PlankScrape { lost: rate * f64::from(k) / 240.0, point: s.position - Vec3::Z * 0.3, slide: fwd * slide };
                fx.update(Some(&track), 0.0, [&s], s.position - fwd * back + Vec3::Z * 1.5, fwd);
                most = most.max(fx.particles().iter().filter(|p| p.kind == ParticleKind::Spark).count());
            }
            let sparks: Vec<Particle> = fx.particles().iter().filter(|p| p.kind == ParticleKind::Spark).copied().collect();
            (sparks, s, most)
        };
        // 25 mm^3/s: a skid on 1 kN sliding at 50 m/s.
        let rate = 25e-9;
        let (sparks, s, most) = run(rate, 40.0, 5.0);
        let thrown = rate * 47.0 / 240.0 / SPARK_GRAIN;
        assert!((most as f64) > 0.6 * thrown && (most as f64) <= thrown + 1.0, "{most} alive of {thrown:.0} thrown");
        let fwd = s.orientation.rotate(Vec3::X);
        assert!(sparks.iter().all(|p| p.glow[0] > 0.0 && p.velocity.length() < 40.0));
        let behind = sparks.iter().filter(|p| (p.position - s.position).dot(fwd) < 0.0).count();
        assert!(behind > sparks.len() / 2, "{behind} of {} trail the car", sparks.len());
        assert!(sparks.iter().all(|p| p.position.z < s.position.z + 1.5), "near the road");
        assert_eq!(run(0.0, 40.0, 5.0).2, 0, "nothing lost, no sparks");
        assert_eq!(run(rate, 1.0, 5.0).2, 0, "too slow to light");
        assert_eq!(run(rate, 40.0, 100.0).2, 0, "far off");
    }

    /// A wet 24-car field for two seconds, seen from the robot's cockpit:
    /// every car in view throws spray, the nearest the most and the far
    /// mist only; all of it inside the preset's budget, less at low than
    /// at high; and the robot's own spray as thick as it is alone.
    #[test]
    fn a_wet_field_throws_spray_inside_the_budget() {
        let track = Track::load(&data(), "tracks/zandvoort.toml").unwrap();
        let run = |q: Quality, n: usize| {
            let mut fx = WheelEffects::new([0.27; 4], q);
            let (mut hint, mut field) = (None, Vec::new());
            let mut s = car_at(&track, 0.0);
            let mut most = 0;
            for k in 0..480 {
                s = car_at(&track, f64::from(k) / 240.0);
                crate::field::pack::place(&track, &s, n, &mut hint, &mut field);
                let fwd = s.orientation.rotate(Vec3::X);
                fx.update(Some(&track), 1.0, std::iter::once(&s).chain(&field), s.position + Vec3::Z * 0.5, fwd);
                most = most.max(fx.particles().len());
            }
            let ps = fx.particles().to_vec();
            (fx, s, field, ps, most)
        };
        // Where a particle is from the car `c`: (metres behind it, across).
        let rel = |c: &Snapshot, p: &Particle| {
            let d = p.position - c.position;
            (-d.dot(c.orientation.rotate(Vec3::X)), d.dot(c.orientation.rotate(Vec3::Y)).abs())
        };
        // The robot's trail: up to 10 m behind it, between its wheels.
        let trail = |s: &Snapshot, ps: &[Particle]| {
            ps.iter()
                .filter(|p| {
                    let (back, across) = rel(s, p);
                    (-1.5..10.0).contains(&back) && across < 1.0
                })
                .count()
        };
        let (_, s, _, alone, _) = run(Quality::Low, 1);
        let alone = trail(&s, &alone);
        let mut totals = Vec::new();
        for q in Quality::ALL {
            let (fx, s, field, ps, most) = run(q, 24);
            assert!(most as f64 <= 1.1 * fx.budget().total(), "{}: {most} alive, budget {:?}", q.name(), fx.budget());
            totals.push(most);
            // The robot's own spray, whole.
            assert!(trail(&s, &ps) as f64 > 0.9 * alone as f64, "{}: robot's trail {} of {alone} alone", q.name(), trail(&s, &ps));
            // Each particle to the car it trails nearest (more across than
            // behind: the cars run two abreast).
            let mut cars = vec![s];
            cars.extend(&field);
            let mut by_car = vec![[0usize; 5]; cars.len()];
            let score = |c: &Snapshot, p: &Particle| match rel(c, p) {
                (back, across) if back > -1.5 => back + 4.0 * across,
                _ => f64::INFINITY,
            };
            for p in &ps {
                let i = (0..cars.len()).min_by(|&a, &b| score(&cars[a], p).total_cmp(&score(&cars[b], p))).unwrap();
                by_car[i][p.kind.id() as usize] += 1;
            }
            let fwd = s.orientation.rotate(Vec3::X);
            let ahead = |c: &Snapshot| (c.position - s.position).dot(fwd);
            let count = |i: usize| by_car[i].iter().sum::<usize>();
            // The first row throws spray, more than any car further
            // ahead; the last rows a few puffs of mist only, together.
            let near = (1..cars.len()).filter(|&i| (ahead(&cars[i]) - 12.0).abs() < 1.0).map(count).max().unwrap();
            let first = (1..cars.len()).filter(|&i| (0.0..20.0).contains(&ahead(&cars[i]))).collect::<Vec<_>>();
            assert_eq!(first.len(), 3);
            for &i in &first {
                assert!(by_car[i][SPRAY] > 0, "{}: car {i} at {:.0} m throws no spray: {:?}", q.name(), ahead(&cars[i]), by_car[i]);
            }
            for i in 1..cars.len() {
                if ahead(&cars[i]) > 20.0 {
                    assert!(count(i) < near, "{}: car {i} at {:.0} m: {:?}, first row {near}", q.name(), ahead(&cars[i]), by_car[i]);
                }
            }
            let last = (1..cars.len()).filter(|&i| ahead(&cars[i]) > 50.0).collect::<Vec<_>>();
            assert!(last.len() >= 4);
            assert!(last.iter().all(|&i| by_car[i][SPRAY] == 0), "{}: far cars throw spray", q.name());
            assert!(last.iter().map(|&i| by_car[i][MIST]).sum::<usize>() > 0, "{}: far cars throw nothing", q.name());
        }
        assert!(totals[0] < totals[1] && totals[1] < totals[2], "low, medium, high: {totals:?}");
    }
}
