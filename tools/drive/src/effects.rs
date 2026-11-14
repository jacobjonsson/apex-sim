//! What the car's wheels throw into the air, for the renderer: spray and a
//! mist of fine droplets off a wet track, dust and grass clippings off it,
//! smoke from a sliding tire. Emitted from the physics' state per wheel
//! (its surface, its speed over the ground, how hard it slides: the same
//! friction energy per metre the skid marks follow) and simulated by
//! `apex_render::particles` on the simulation's clock, so a paused replay
//! holds still. Rendering only: nothing here feeds back into physics.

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
}

/// Particles per second a wheel throws, by kind (`ParticleKind::ALL`'s
/// order: spray, mist, dust, grass, smoke), on `ground` with `water` on
/// it (0 dry .. 1 wet), at `speed` over the ground [m/s], sliding with
/// `skid` [J/m] of friction energy per metre; a rear wheel throws more
/// spray (it runs in the fronts' wake, through water they have stirred).
pub fn rates(ground: Ground, water: f64, speed: f64, skid: f64, rear: bool) -> [f64; 5] {
    let water = water.clamp(0.0, 1.0);
    let dry = (1.0 - water) * (1.0 - water);
    let spray = water * smoothstep(3.0, 15.0, speed) * (60.0 + 6.0 * speed) * if rear { 1.5 } else { 1.0 };
    let mist = water * smoothstep(8.0, 30.0, speed) * 0.8 * speed;
    let (dust, grass, smoke) = match ground {
        Ground::Soft => (
            dry * smoothstep(2.0, 10.0, speed) * (1.5 * speed + skid / 50.0),
            smoothstep(1.0, 6.0, speed) * (2.0 * speed + skid / 20.0) * (1.0 - 0.5 * water),
            0.0,
        ),
        // Smoke from a tire sliding hard on a dry surface: a lockup or
        // wheelspin, past where the skid marks are already dark.
        Ground::Hard => (0.0, 0.0, (1.0 - water) * smoothstep(600.0, 1500.0, skid) * 80.0),
    };
    [spray, mist, dust, grass, smoke]
}

/// The particles the car's wheels throw, stepped on the simulation's clock.
#[derive(Debug, Clone)]
pub struct WheelEffects {
    particles: ParticleSystem,
    /// Particles owed per wheel and kind: what the rates add up to, less
    /// what was emitted (rates times a frame are fractions).
    owed: [[f64; 5]; 4],
    /// Each tire's loaded radius [m] (FL, FR, RL, RR).
    radius: [f64; 4],
    /// Simulated time of the last update.
    last: Option<f64>,
    drawn: Vec<Particle>,
    /// Most particles alive at once.
    peak: usize,
}

impl WheelEffects {
    pub fn new(radius: [f64; 4]) -> Self {
        Self { particles: ParticleSystem::new(), owed: [[0.0; 5]; 4], radius, last: None, drawn: Vec::new(), peak: 0 }
    }

    /// Emit from where the wheels of `s` are and step everything on by the
    /// simulated time since the last update (none if time stood still, ran
    /// back or jumped: a reset or a seek). `track` None is the proving
    /// ground (paved); `water` the track's wetness, 0 .. 1.
    pub fn update(&mut self, track: Option<&Track>, water: f64, s: &Snapshot) {
        let dt = s.time - self.last.unwrap_or(s.time);
        self.last = Some(s.time);
        if !(dt > 0.0 && dt < 0.25) {
            if dt != 0.0 {
                self.particles.clear();
            }
            return;
        }
        let forward = s.orientation.rotate(Vec3::X);
        let left = s.orientation.rotate(Vec3::Y);
        for (i, w) in s.wheels.iter().enumerate() {
            let ground = match track.map(|t| t.render_surface(w.contact + Vec3::new(0.0, 0.0, 0.3))) {
                None => Ground::Hard,
                Some(Some((_, Surface::Asphalt | Surface::Line | Surface::Kerb))) => Ground::Hard,
                Some(_) => Ground::Soft,
            };
            let v = w.velocity;
            let speed = v.x.hypot(v.y);
            let rate = rates(ground, water, speed, w.skid, i >= 2);
            let along = Vec3::new(v.x, v.y, 0.0).try_normalize().unwrap_or(forward);
            let out = left * if i % 2 == 0 { 1.0 } else { -1.0 };
            // The tread's speed: what it throws things off at.
            let tread = (w.omega * self.radius[i]).abs();
            let r = self.radius[i];
            let base = w.contact - along * 0.15;
            for (k, kind) in ParticleKind::ALL.into_iter().enumerate() {
                self.owed[i][k] += rate[k] * dt;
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
                    },
                    // Fine droplets hanging behind the tire, above it.
                    ParticleKind::Mist => Emission {
                        kind,
                        position: base + Vec3::Z * (1.1 * r) - along * 0.2,
                        scatter: 0.2,
                        velocity: v * 0.7 + Vec3::Z * 0.3,
                        spread: Vec3::new(2.0, 2.0, 0.5),
                        radius: 0.25,
                        ground: w.contact.z,
                    },
                    ParticleKind::Dust => Emission {
                        kind,
                        position: base + Vec3::Z * 0.1,
                        scatter: 0.1,
                        velocity: v * 0.5 + Vec3::Z * (1.0 + 0.1 * tread),
                        spread: Vec3::new(1.5, 1.5, 1.0),
                        radius: 0.15,
                        ground: w.contact.z,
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
                    },
                    ParticleKind::Smoke => Emission {
                        kind,
                        position: base + Vec3::Z * 0.12,
                        scatter: 0.08,
                        velocity: v * 0.3,
                        spread: Vec3::new(1.0, 1.0, 0.5),
                        radius: 0.2,
                        ground: w.contact.z,
                    },
                };
                // Spread along the way the wheel came this step, not in a
                // bead at its end.
                let count = n as usize;
                for j in 0..count {
                    let back = v * (dt * (j as f64 + 0.5) / count as f64);
                    self.particles.emit(&Emission { position: e.position - back, ..e }, 1);
                }
            }
        }
        self.particles.step(dt);
        self.peak = self.peak.max(self.particles.len());
    }

    /// The particles to draw now.
    pub fn particles(&mut self) -> &[Particle] {
        self.particles.particles(&mut self.drawn);
        &self.drawn
    }

    /// Most particles alive at once so far.
    pub fn peak(&self) -> usize {
        self.peak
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

    fn data() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    /// A car at 40 m/s down the middle of a wet track for a second: spray
    /// fills the air behind and above its wheels, not ahead of them, and
    /// it stays near the ground; a dry track: nothing. A jump in time (a
    /// reset) clears them.
    #[test]
    fn spray_trails_a_car_on_a_wet_track() {
        let track = Track::load(&data(), "tracks/apex_park.toml").unwrap();
        let st = &track.stations()[60];
        let run = |water: f64| {
            let mut fx = WheelEffects::new([0.27; 4]);
            let mut s = Snapshot { time: 10.0, ..Snapshot::default() };
            let heading = st.tangent;
            s.orientation = apex_core::math::Quat::from_axis_angle(Vec3::Z, heading.y.atan2(heading.x));
            for k in 0..240 {
                s.time = 10.0 + f64::from(k) / 240.0;
                let centre = st.centre + heading * (40.0 * (s.time - 10.0));
                let z = track.render_surface(centre + Vec3::new(0.0, 0.0, 1.0)).unwrap().0;
                s.position = Vec3::new(centre.x, centre.y, z + 0.3);
                for (i, w) in s.wheels.iter_mut().enumerate() {
                    let side = if i % 2 == 0 { 1.0 } else { -1.0 };
                    let ahead = if i < 2 { 0.9 } else { -1.3 };
                    let p = centre + heading * ahead + st.left * (0.65 * side);
                    let pz = track.render_surface(p + Vec3::new(0.0, 0.0, 1.0)).unwrap().0;
                    *w = WheelState { contact: Vec3::new(p.x, p.y, pz), velocity: heading * 40.0, omega: 40.0 / 0.27, ..WheelState::default() };
                }
                fx.update(Some(&track), water, &s);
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
        wet.update(Some(&track), 1.0, &back);
        assert!(wet.particles().is_empty());
    }
}
