//! The fuel in its tank (APE-220): the level, the free surface sloshing
//! about, and the pickup that runs dry when the fuel piles away from it.
//!
//! # The tank
//!
//! `[fuel.tank]` ([`TankParams`]) makes the tank a box `length` (fore-aft)
//! by `width` by `depth` with its floor level in the chassis. The fuel
//! fills it to the level `h = volume / (length width)`, so its centre of
//! mass sits `h / 2` above the floor and drops as the tank empties. The
//! floor is placed so a full tank's centre of mass is `[fuel] height`
//! (what APE-189 measured the car with).
//!
//! # Slosh
//!
//! The free surface is a plane with a slope along each axis of the tank,
//! `s = (s_x, s_y)` (rise per metre, positive: higher towards the front /
//! left). Under a steady specific force `f` (what an accelerometer reads,
//! body frame) the surface lies normal to it: `s = -(f_x, f_y) / f_z`, the
//! fuel piling to the back under power, forward under braking and to the
//! outside of a corner. Each slope follows its steady value as a damped
//! oscillator at the tank's first sloshing mode (a rectangular tank of
//! length `L` filled to `h`, linear wave theory):
//!
//! `omega^2 = (pi g / L) tanh(pi h / L)`
//!
//! `s'' = -omega^2 (s - s_steady) - 2 zeta omega s'`
//!
//! with `zeta` the baffles' and foam's damping (`slosh_damping`). The
//! equivalent pendulum's frequency falls as the tank empties (shallow-water
//! waves are slow): a 0.55 m wide tank sloshes sideways at ~1.1 Hz full and
//! ~0.4 Hz with 2 cm left.
//!
//! The fuel's centre of mass follows the slope. Along each axis the fuel's
//! section is the rectangle `L` by `depth` below the line `z = c + s x`,
//! clipped by the floor and the ceiling, `c` set so it holds the fuel
//! (`h L`); its area, moment and height come in closed form from the
//! integrals of the clipped line (solved for `c` by a safeguarded Newton
//! iteration). While the surface spans the floor and stays under the
//! ceiling the centroid moves `L^2 s / (12 h)` along and `L^2 s^2 / (24 h)`
//! up; steeper, the fuel is a wedge against the low wall, then (with
//! enough of it) climbs that wall to the ceiling, and the floor at the
//! other side runs dry. The two axes are taken one at a time and added
//! (exact while the surface spans the floor both ways). A brim-full tank
//! cannot slosh.
//!
//! The car moves the sloshing fuel's mass with it (`Car` integrates about
//! the moving CG and lets the chassis recoil against the fuel, so the CG
//! keeps its momentum while the fuel swings); the liquid's own moments of
//! inertia are left out.
//!
//! # Pickup and starvation
//!
//! The pickup sits at a point on the tank floor (`pickup_back`,
//! `pickup_left` from the floor's centre) and draws while the fuel over it
//! is deeper than `pickup_height`. A collector (`collector_l`: a swirl pot,
//! surge tank or a carburettor's float bowl and the line to it) feeds the
//! engine while the pickup sucks air, and refills at `refill_l_per_s` once
//! it is covered again. With the pickup uncovered and the collector empty
//! the engine starves: its combustion stops (it cuts) until fuel is back,
//! when it fires again if it is still turning fast enough (a bump start in
//! gear, or auto-start's cranking with the clutch free).

// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

use crate::GRAVITY;
use serde::Deserialize;
use std::f64::consts::PI;

/// The steepest surface the slosh is followed to (a 10 g corner).
const MAX_SLOPE: f64 = 10.0;

/// The tank as a box (APE-220), see the module docs.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TankParams {
    /// Inside dimensions [m]: fore-aft, across, floor to ceiling.
    pub length: f64,
    pub width: f64,
    pub depth: f64,
    /// Damping ratio of the first sloshing mode (foam and baffles).
    pub slosh_damping: f64,
    /// The pickup on the tank floor: behind and left of the floor's centre
    /// [m], and the depth of fuel over it below which it sucks air [m].
    #[serde(default)]
    pub pickup_back: f64,
    #[serde(default)]
    pub pickup_left: f64,
    pub pickup_height: f64,
    /// Fuel held between the pickup and the engine [l] (0: none).
    #[serde(default)]
    pub collector_l: f64,
    /// How fast the covered pickup refills the collector [l/s].
    #[serde(default)]
    pub refill_l_per_s: f64,
}

impl TankParams {
    /// The fuel's level over the floor [m] for `volume_l` litres.
    pub fn level(&self, volume_l: f64) -> f64 {
        volume_l * 1e-3 / (self.length * self.width)
    }

    /// The first sloshing mode's angular frequency [rad/s] along an axis
    /// of length `l` at level `h` and apparent gravity `g` [m/s^2].
    pub fn slosh_omega(l: f64, h: f64, g: f64) -> f64 {
        ((PI * g / l) * (PI * h / l).tanh()).sqrt()
    }

    /// The steady specific force [g] at which the pickup first sucks air
    /// with `volume_l` litres aboard, cornering (`lateral`: the fuel piled
    /// to the right, a left-hander; to the left if the pickup sits left)
    /// or braking (the fuel piled forward); None if it stays covered to
    /// 5 g (a full tank).
    pub fn starvation_g(&self, volume_l: f64, lateral: bool) -> Option<f64> {
        let h = self.level(volume_l);
        if h <= 0.0 {
            return Some(0.0);
        }
        let l = if lateral { self.width } else { self.length };
        // Cornering, the fuel piles away from the pickup's side (to the
        // right from the centreline); braking, forward.
        let away = if self.pickup_left >= 0.0 { -1.0 } else { 1.0 };
        let uncovered = |a: f64| {
            let slope = if lateral { [0.0, away * a] } else { [a, 0.0] };
            let f = FuelInTank { slope, slope_rate: [0.0; 2], collector: 0.0, starved: false };
            f.pickup_depth(self, volume_l) <= self.pickup_height
        };
        let _ = l;
        let max = 5.0;
        if uncovered(0.0) {
            return Some(0.0);
        }
        if !uncovered(max) {
            return None;
        }
        let (mut lo, mut hi) = (0.0, max);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if uncovered(mid) { hi = mid } else { lo = mid }
        }
        Some(hi)
    }

    pub fn validate(&self, capacity_l: f64) -> Result<(), String> {
        let checks = [
            (self.length > 0.05 && self.length < 3.0, "fuel.tank.length must be in (0.05, 3) m"),
            (self.width > 0.05 && self.width < 2.0, "fuel.tank.width must be in (0.05, 2) m"),
            (self.depth > 0.02 && self.depth < 1.0, "fuel.tank.depth must be in (0.02, 1) m"),
            (self.level(capacity_l) <= self.depth, "fuel.tank: capacity_l does not fit in length x width x depth"),
            ((0.0..=2.0).contains(&self.slosh_damping), "fuel.tank.slosh_damping must be in [0, 2]"),
            (self.pickup_back.abs() <= 0.5 * self.length, "fuel.tank.pickup_back must be inside the tank"),
            (self.pickup_left.abs() <= 0.5 * self.width, "fuel.tank.pickup_left must be inside the tank"),
            ((0.0..self.depth).contains(&self.pickup_height), "fuel.tank.pickup_height must be in [0, depth)"),
            (self.collector_l >= 0.0, "fuel.tank.collector_l must be >= 0"),
            (self.refill_l_per_s >= 0.0, "fuel.tank.refill_l_per_s must be >= 0"),
            (self.collector_l == 0.0 || self.refill_l_per_s > 0.0, "fuel.tank: a collector needs refill_l_per_s > 0"),
        ];
        match checks.iter().find(|(ok, _)| !ok) {
            Some((_, msg)) => Err((*msg).to_owned()),
            None => Ok(()),
        }
    }
}

/// The fuel's section along one axis (length `l`, depth `d`) with its
/// surface `z = c + s x` over the floor, `x` from the middle.
#[derive(Debug, Clone, Copy)]
struct Section {
    l: f64,
    d: f64,
    s: f64,
    c: f64,
    /// Level when flat [m] (the area over `l`).
    h: f64,
}

/// Integrals over `u` of the surface height clipped to `[0, d]`, `q(u)`:
/// of `q`, `u q` and `q^2 / 2`, from 0.
fn f0(u: f64, d: f64) -> f64 {
    if u <= 0.0 { 0.0 } else if u <= d { 0.5 * u * u } else { 0.5 * d * d + d * (u - d) }
}
fn f1(u: f64, d: f64) -> f64 {
    if u <= 0.0 { 0.0 } else if u <= d { u * u * u / 3.0 } else { d * d * d / 3.0 + 0.5 * d * (u * u - d * d) }
}
fn f2(u: f64, d: f64) -> f64 {
    if u <= 0.0 { 0.0 } else if u <= d { u * u * u / 6.0 } else { d * d * d / 6.0 + 0.5 * d * d * (u - d) }
}

/// Below this slope the surface counts as flat (the closed forms cancel).
const FLAT: f64 = 1e-6;

impl Section {
    /// The section holding level `h` with slope `s`.
    fn new(l: f64, d: f64, h: f64, s: f64) -> Self {
        let a = s.abs();
        if a < FLAT {
            return Self { l, d, s, c: h, h };
        }
        let half = 0.5 * a * l;
        let area = |c: f64| (f0(c + half, d) - f0(c - half, d)) / a;
        let width = |c: f64| ((c + half).clamp(0.0, d) - (c - half).clamp(0.0, d)) / a;
        let target = h * l;
        let (mut lo, mut hi) = (-half, d + half);
        let mut c = h;
        for _ in 0..60 {
            let e = area(c) - target;
            if e.abs() < 1e-12 * l * d {
                break;
            }
            if e > 0.0 { hi = c } else { lo = c }
            let w = width(c);
            let next = if w > 0.0 { c - e / w } else { f64::NAN };
            c = if next > lo && next < hi { next } else { 0.5 * (lo + hi) };
        }
        Self { l, d, s, c, h }
    }

    /// The centroid's move along the axis from the middle, and its height
    /// over the floor [m].
    fn centroid(&self) -> (f64, f64) {
        let (l, d, s, c, h) = (self.l, self.d, self.s, self.c, self.h);
        if s.abs() < FLAT {
            return (l * l * s / (12.0 * h), 0.5 * h);
        }
        let (u0, u1) = (c - 0.5 * s * l, c + 0.5 * s * l);
        let area = h * l;
        let moment = ((f1(u1, d) - f1(u0, d)) - c * (f0(u1, d) - f0(u0, d))) / (s * s);
        let height = (f2(u1, d) - f2(u0, d)) / s;
        (moment / area, height / area)
    }

    /// The fuel's depth at `x` from the middle [m].
    fn depth(&self, x: f64) -> f64 {
        (self.c + self.s * x).clamp(0.0, self.d)
    }
}

/// The fuel's motion in the tank and the feed to the engine.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FuelInTank {
    /// The free surface's slope fore-aft and across (positive: higher to
    /// the front, to the left) and its rate [1/s].
    pub slope: [f64; 2],
    pub slope_rate: [f64; 2],
    /// Fuel in the collector [l].
    pub collector: f64,
    /// The pickup sucks air and the collector is empty: no fuel to the
    /// engine.
    pub starved: bool,
}

impl FuelInTank {
    /// At rest, the collector full.
    pub fn new(tank: &TankParams) -> Self {
        Self { slope: [0.0; 2], slope_rate: [0.0; 2], collector: tank.collector_l, starved: false }
    }

    /// The fuel's centre of mass relative to the floor's centre (x forward,
    /// y left, z up) [m] for `volume_l` litres; None for an empty tank.
    pub fn centre(&self, tank: &TankParams, volume_l: f64) -> Option<[f64; 3]> {
        let h = tank.level(volume_l);
        if h <= 0.0 {
            return None;
        }
        let (x, zx) = Section::new(tank.length, tank.depth, h, self.slope[0]).centroid();
        let (y, zy) = Section::new(tank.width, tank.depth, h, self.slope[1]).centroid();
        Some([x, y, zx + zy - 0.5 * h])
    }

    /// The depth of fuel over the pickup [m] (0 with an empty tank).
    pub fn pickup_depth(&self, tank: &TankParams, volume_l: f64) -> f64 {
        let h = tank.level(volume_l);
        if h <= 0.0 {
            return 0.0;
        }
        let dx = Section::new(tank.length, tank.depth, h, self.slope[0]).depth(-tank.pickup_back);
        let dy = Section::new(tank.width, tank.depth, h, self.slope[1]).depth(tank.pickup_left);
        (dx + dy - h).max(0.0)
    }

    /// Advance the surface by `dt` under the specific force `f` (body frame
    /// [m/s^2], x forward, y left, z up) with `volume_l` litres aboard.
    pub fn slosh(&mut self, tank: &TankParams, volume_l: f64, f: [f64; 3], dt: f64) {
        let h = tank.level(volume_l);
        if h <= 0.0 {
            *self = Self { slope: [0.0; 2], slope_rate: [0.0; 2], ..*self };
            return;
        }
        // Apparent gravity along the body's z, kept from vanishing over a
        // crest (the fuel then lifts off the floor: not modelled).
        let g = f[2].max(0.25 * GRAVITY);
        for (k, l) in [tank.length, tank.width].into_iter().enumerate() {
            let w = TankParams::slosh_omega(l, h, g);
            let steady = -f[k] / g;
            let accel = -w * w * (self.slope[k] - steady) - 2.0 * tank.slosh_damping * w * self.slope_rate[k];
            self.slope_rate[k] += accel * dt;
            self.slope[k] += self.slope_rate[k] * dt;
            if self.slope[k].abs() > MAX_SLOPE {
                self.slope[k] = self.slope[k].clamp(-MAX_SLOPE, MAX_SLOPE);
                self.slope_rate[k] = 0.0;
            }
        }
    }

    /// Feed the engine for `dt` at `flow_l_per_s` with `volume_l` litres
    /// aboard; sets [`Self::starved`].
    pub fn feed(&mut self, tank: &TankParams, volume_l: f64, flow_l_per_s: f64, dt: f64) {
        let covered = self.pickup_depth(tank, volume_l) > tank.pickup_height;
        if covered {
            self.collector = (self.collector + tank.refill_l_per_s * dt).min(tank.collector_l.min(volume_l));
        } else {
            self.collector = (self.collector - flow_l_per_s * dt).max(0.0);
        }
        self.starved = !covered && self.collector <= 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tank() -> TankParams {
        TankParams {
            length: 0.30,
            width: 0.55,
            depth: 0.22,
            slosh_damping: 0.3,
            pickup_back: 0.12,
            pickup_left: 0.0,
            pickup_height: 0.005,
            collector_l: 0.0,
            refill_l_per_s: 0.0,
        }
    }

    /// The closed forms against the tilted rectangle and the wedge, and
    /// the fuel climbing the wall with the far floor dry.
    #[test]
    fn the_section_holds_the_fuel_as_it_tilts() {
        let (l, d) = (0.5, 0.2);
        // A tilted rectangle: spans the floor, under the ceiling.
        let (h, s) = (0.08, 0.2);
        let (x, z) = Section::new(l, d, h, s).centroid();
        assert!((x - l * l * s / (12.0 * h)).abs() < 1e-12 && (z - 0.5 * h - l * l * s * s / (24.0 * h)).abs() < 1e-12, "{x} {z}");
        // A wedge against the high wall: base b, centroid L/2 - b/3 along
        // and |s| b / 3 up.
        let (h, s): (f64, f64) = (0.02, -1.0);
        let b = (2.0 * h * l / s.abs()).sqrt();
        let sec = Section::new(l, d, h, s);
        let (x, z) = sec.centroid();
        assert!((x + 0.5 * l - b / 3.0).abs() < 1e-9 && (z - s.abs() * b / 3.0).abs() < 1e-9, "{x} {z}");
        assert_eq!(sec.depth(0.25), 0.0);
        assert!(sec.depth(-0.25) > 0.1);
        // Continuous where the surface meets the floor.
        let s0 = 2.0 * h / l;
        let (a, za) = Section::new(l, d, h, s0 * (1.0 - 1e-9)).centroid();
        let (c, zc) = Section::new(l, d, h, s0 * (1.0 + 1e-9)).centroid();
        assert!((a - c).abs() < 1e-9 && (za - zc).abs() < 1e-9);
        // A quarter full at 1.3 g: up the outer wall to the ceiling, the
        // middle dry (half full, the surface always crosses the middle);
        // brim-full, nothing moves.
        assert!((Section::new(l, d, 0.1, -1.3).depth(0.0) - 0.1).abs() < 1e-9);
        let sec = Section::new(l, d, 0.05, -1.3);
        assert_eq!(sec.depth(0.0), 0.0, "the middle runs dry");
        assert_eq!(sec.depth(-0.25), d, "pressed to the ceiling");
        let (x, _) = Section::new(l, d, d, 2.0).centroid();
        assert!(x.abs() < 1e-9, "{x}");
    }

    /// A steady force settles the surface normal to it; it overshoots by
    /// the damping's amount and rings at the tank's sloshing frequency.
    #[test]
    fn slosh_settles_normal_to_the_force() {
        let t = tank();
        let mut f = FuelInTank::new(&t);
        let volume = 10.0;
        let dt = 1e-3;
        let mut peak: f64 = 0.0;
        for _ in 0..20_000 {
            f.slosh(&t, volume, [0.0, 0.5 * GRAVITY, GRAVITY], dt);
            peak = peak.min(f.slope[1]);
        }
        assert!((f.slope[1] + 0.5).abs() < 1e-6, "{:?}", f.slope);
        let overshoot = -peak / 0.5 - 1.0;
        let zeta = t.slosh_damping;
        let expected = (-PI * zeta / (1.0 - zeta * zeta).sqrt()).exp();
        assert!((overshoot - expected).abs() < 0.02, "overshoot {overshoot} against {expected}");
    }
}
