use apex_core::fmath::PortableMath;
use crate::quality::Quality;
use crate::scene::Snapshot;
use apex_core::math::Vec3;
use apex_render::Camera;
use apex_render::particles::{Emission, Particle, ParticleKind, ParticleSystem};
use apex_track::{Material as Surface, Track};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ground {
    Hard,
    Soft,
    Gravel,
}

impl Ground {
    pub fn of(material: Option<Surface>) -> Self {
        match material {
            None | Some(Surface::Grass) => Ground::Soft,
            Some(Surface::Gravel) => Ground::Gravel,
            Some(Surface::Asphalt | Surface::Line | Surface::Kerb | Surface::RunoffAsphalt) => Ground::Hard,
        }
    }
}

pub const SPARK_GRAIN: f64 = std::f64::consts::FRAC_PI_6 * 0.3e-3 * 0.3e-3 * 0.3e-3;
pub const SPARK_RADIUS: f64 = 0.3e-3;
pub const SPARK_IGNITION: [f64; 2] = [3.0, 12.0];
pub const MAX_SPARKS_PER_FRAME: f64 = 600.0;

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
        Ground::Hard => (0.0, 0.0, (1.0 - water) * smoothstep(600.0, 1500.0, skid) * 80.0, 0.0),
        Ground::Gravel => (
            dry * smoothstep(2.0, 10.0, speed) * (2.5 * speed + skid / 30.0),
            0.0,
            0.0,
            smoothstep(1.0, 6.0, speed) * (1.5 * speed + skid / 25.0),
        ),
    };
    [spray, mist, dust, grass, smoke, stones]
}

pub const BUDGET: f64 = 2400.0;

pub fn denser(share: f64) -> f64 {
    (1.0 / share.max(1e-6)).sqrt().min(MAX_DENSER)
}

pub fn bigger(share: f64) -> f64 {
    (1.0 / share.max(1e-6)).ppowf(0.25).min(MAX_BIGGER)
}
pub const MAX_BIGGER: f64 = 1.8;

pub fn shorter(share: f64) -> f64 {
    share.clamp(0.0, 1.0).ppowf(0.25).max(MIN_LIFE)
}
pub const MIN_LIFE: f64 = 0.5;
pub const MAX_DENSER: f64 = 2.0;
pub const MAX_DENSER_MIST: f64 = 1.3;
pub const BEHIND: f64 = 4.0;
pub const BEHIND_SLACK: f64 = 4.0;
pub const MIST_ONLY: f64 = 45.0;
const FAR_MIST_SHARE: f64 = 0.25;
const FAR_MIST_RADIUS: f64 = 0.7;

#[derive(Debug, Clone, Copy, Default)]
struct WheelPlan {
    contact: Vec3,
    velocity: Vec3,
    tread: f64,
    rate: [f64; 6],
}

#[derive(Debug, Clone)]
pub struct CarEmitter {
    owed: [[f64; 6]; 4],
    radius: [f64; 4],
    wheels: [WheelPlan; 4],
    forward: Vec3,
    left: Vec3,
    far: bool,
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

    pub fn plan(&mut self, track: Option<&Track>, water: f64, s: &Snapshot, far: bool) -> f64 {
        self.forward = s.orientation.rotate(Vec3::X);
        self.left = s.orientation.rotate(Vec3::Y);
        self.far = far;
        let lost = s.plank.lost - self.plank_seen.unwrap_or(s.plank.lost);
        self.plank_seen = Some(s.plank.lost);
        let speed = s.plank.slide.length();
        if lost > 0.0 && !far {
            self.sparks = (self.sparks + lost / SPARK_GRAIN * smoothstep(SPARK_IGNITION[0], SPARK_IGNITION[1], speed)).min(MAX_SPARKS_PER_FRAME);
            self.plank = s.plank;
            let drawn = track.and_then(|t| t.render_surface(s.plank.point + Vec3::Z * 0.3)).map_or(s.plank.point.z, |(z, _)| z);
            self.plank.point.z = drawn;
        }
        let mut alive = 0.0;
        for (i, w) in s.wheels.iter().enumerate() {
            let v = w.velocity;
            let speed = v.x.phypot(v.y);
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

fn half_height(vertical_fov: f64) -> f64 {
    (0.5 * vertical_fov).ptan()
}

#[derive(Debug, Clone)]
pub struct WheelEffects {
    particles: ParticleSystem,
    car: CarEmitter,
    mist_only: f64,
    lens: f64,
    last: Option<f64>,
    drawn: Vec<Particle>,
    peak: usize,
    peak_sparks: usize,
}

impl WheelEffects {
    pub fn new(radius: [f64; 4], q: Quality, driving_fov: f64) -> Self {
        Self {
            particles: ParticleSystem::new(),
            car: CarEmitter::new(radius),
            mist_only: MIST_ONLY * q.preset().car_detail,
            lens: half_height(driving_fov),
            last: None,
            drawn: Vec::new(),
            peak: 0,
            peak_sparks: 0,
        }
    }

    pub fn update(&mut self, track: Option<&Track>, water: f64, s: &Snapshot, camera: &Camera) {
        let time = s.time;
        let dt = time - self.last.unwrap_or(time);
        self.last = Some(time);
        if !(dt > 0.0 && dt < 0.25) {
            if dt != 0.0 {
                self.particles.clear();
            }
            return;
        }
        let to = s.position - camera.position;
        let mut distance = to.length() * half_height(camera.vertical_fov) / self.lens;
        if to.dot(camera.orientation.rotate(Vec3::X)) < -BEHIND_SLACK {
            distance *= BEHIND;
        }
        let demand = self.car.plan(track, water, s, distance > self.mist_only);
        if demand > 0.0 {
            self.car.emit(&mut self.particles, dt, (demand.min(BUDGET) / demand).min(1.0));
        }
        self.car.throw_sparks(&mut self.particles, dt);
        self.particles.step(dt);
        self.peak = self.peak.max(self.particles.len());
    }

    pub fn particles(&mut self) -> &[Particle] {
        self.particles.particles(&mut self.drawn);
        self.peak_sparks = self.peak_sparks.max(self.sparks());
        &self.drawn
    }

    pub fn sparks(&self) -> usize {
        self.drawn.iter().filter(|p| p.kind == ParticleKind::Spark).count()
    }

    pub fn sparks_behind(&self, s: &Snapshot, behind: f64) -> usize {
        let fwd = s.orientation.rotate(Vec3::X);
        self.drawn.iter().filter(|p| p.kind == ParticleKind::Spark && (p.position - s.position).dot(fwd) < -behind).count()
    }

    pub fn peak_sparks(&self) -> usize {
        self.peak_sparks
    }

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
    use apex_render::particles::MAX_PARTICLES;
    use std::path::PathBuf;

    const SPRAY: usize = 0;
    const MIST: usize = 1;
    const DUST: usize = 2;
    const GRASS: usize = 3;
    const SMOKE: usize = 4;

    #[test]
    fn what_a_wheel_throws_follows_the_surface_water_speed_and_slide() {
        for g in [Ground::Hard, Ground::Soft] {
            assert!(rates(g, 1.0, 0.0, 0.0, true).iter().all(|&r| r == 0.0));
        }
        let wet = rates(Ground::Hard, 1.0, 40.0, 100.0, false);
        let wet_rear = rates(Ground::Hard, 1.0, 40.0, 100.0, true);
        assert!(wet[SPRAY] > 200.0 && wet[MIST] > 20.0 && wet_rear[SPRAY] > wet[SPRAY]);
        assert_eq!(rates(Ground::Hard, 0.0, 40.0, 100.0, false)[SPRAY], 0.0);
        assert!(rates(Ground::Hard, 0.3, 40.0, 100.0, false)[SPRAY] < 0.5 * wet[SPRAY]);
        assert_eq!(rates(Ground::Hard, 0.0, 30.0, 300.0, false)[SMOKE], 0.0);
        let lockup = rates(Ground::Hard, 0.0, 30.0, 2000.0, false);
        assert!(lockup[SMOKE] > 50.0 && lockup[DUST] == 0.0 && lockup[GRASS] == 0.0);
        assert_eq!(rates(Ground::Hard, 1.0, 30.0, 2000.0, false)[SMOKE], 0.0);
        let grass = rates(Ground::Soft, 0.0, 20.0, 0.0, false);
        let sliding = rates(Ground::Soft, 0.0, 20.0, 1500.0, false);
        assert!(grass[GRASS] > 20.0 && grass[DUST] > 20.0 && grass[SMOKE] == 0.0);
        assert!(sliding[GRASS] > grass[GRASS] && sliding[DUST] > grass[DUST]);
        assert_eq!(rates(Ground::Soft, 1.0, 20.0, 0.0, false)[DUST], 0.0);
    }

    #[test]
    fn the_budget_fits_the_cars_spray() {
        const { assert!(BUDGET > 2000.0 && BUDGET <= MAX_PARTICLES as f64) };
        assert_eq!(denser(1.0), 1.0);
        assert!(denser(0.16) == 2.5f64.min(MAX_DENSER) && denser(0.001) == MAX_DENSER);
        assert!(shorter(1.0) == 1.0 && (shorter(0.6561) - 0.9).abs() < 1e-12 && shorter(0.001) == MIN_LIFE);
        assert!(bigger(1.0) == 1.0 && (bigger(1.0 / 16.0) - 2.0f64.min(MAX_BIGGER)).abs() < 1e-12 && bigger(0.001) == MAX_BIGGER);
    }

    const DRIVING_FOV: f64 = 0.87;

    fn chase(s: &Snapshot, back: f64) -> Camera {
        Camera { position: s.position - s.orientation.rotate(Vec3::X) * back + Vec3::Z * 1.5, orientation: s.orientation, vertical_fov: DRIVING_FOV }
    }

    fn data() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    fn car_at(track: &Track, time: f64) -> Snapshot {
        let st = &track.stations()[60];
        let heading = st.tangent;
        let mut s = Snapshot { time: 10.0 + time, ..Snapshot::default() };
        s.orientation = apex_core::math::Quat::from_axis_angle(Vec3::Z, heading.y.patan2(heading.x));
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

    #[test]
    fn spray_trails_a_car_on_a_wet_track() {
        let track = Track::load(&data(), "tracks/zandvoort.toml").unwrap();
        let run = |water: f64| {
            let mut fx = WheelEffects::new([0.27; 4], Quality::High, DRIVING_FOV);
            let mut s = car_at(&track, 0.0);
            for k in 0..240 {
                s = car_at(&track, f64::from(k) / 240.0);
                fx.update(Some(&track), water, &s, &chase(&s, 5.0));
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
        let mut back = s;
        back.time = 1.0;
        wet.update(Some(&track), 1.0, &back, &Camera { position: back.position, ..chase(&back, 0.0) });
        assert!(wet.particles().is_empty());
    }

    #[test]
    fn a_scraping_plank_throws_sparks_by_what_it_loses() {
        let track = Track::load(&data(), "tracks/zandvoort.toml").unwrap();
        let run = |rate: f64, slide: f64, back: f64| {
            let mut fx = WheelEffects::new([0.27; 4], Quality::High, DRIVING_FOV);
            let mut s = car_at(&track, 0.0);
            let mut most = 0;
            for k in 0..48 {
                s = car_at(&track, f64::from(k) / 240.0);
                let fwd = s.orientation.rotate(Vec3::X);
                s.plank = crate::scene::PlankScrape { lost: rate * f64::from(k) / 240.0, point: s.position - Vec3::Z * 0.3, slide: fwd * slide };
                fx.update(Some(&track), 0.0, &s, &chase(&s, back));

                most = most.max(fx.particles().iter().filter(|p| p.kind == ParticleKind::Spark).count());
            }
            let sparks: Vec<Particle> = fx.particles().iter().filter(|p| p.kind == ParticleKind::Spark).copied().collect();
            (sparks, s, most)
        };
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

    fn spray_seen_by(track: &Track, camera: impl Fn(&Snapshot) -> Camera) -> (usize, usize) {
        let mut fx = WheelEffects::new([0.27; 4], Quality::High, DRIVING_FOV);
        for k in 0..120 {
            let s = car_at(track, f64::from(k) / 240.0);
            fx.update(Some(track), 1.0, &s, &camera(&s));
        }
        let ps = fx.particles();
        (ps.iter().filter(|p| p.kind == ParticleKind::Spray).count(), ps.len())
    }

    #[test]
    fn a_zoomed_tv_camera_sees_spray_where_the_driving_view_sees_mist() {
        let track = Track::load(&data(), "tracks/zandvoort.toml").unwrap();
        let post = |s: &Snapshot| s.position + s.orientation.rotate(Vec3::Y) * 80.0 + Vec3::Z * crate::tv::HEIGHT;
        let tv = |s: &Snapshot| crate::tv::look_at(post(s), s.position);
        let (tv_spray, tv_all) = spray_seen_by(&track, tv);
        let (wide_spray, wide_all) = spray_seen_by(&track, |s| Camera { vertical_fov: DRIVING_FOV, ..tv(s) });
        assert!(tv_spray > 100, "the zoomed TV camera 80 m off: {tv_spray} spray of {tv_all}");
        assert!(wide_spray == 0 && wide_all > 0, "the driving lens 80 m off: {wide_spray} spray of {wide_all}");
        assert!(spray_seen_by(&track, |s| chase(s, 5.0)).0 > 100, "the chase view close behind");
    }
}
