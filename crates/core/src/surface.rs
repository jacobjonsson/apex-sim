//! What the tires drive on.
//!
//! The vehicle asks a [`Surface`] for the ground under each wheel; tracks
//! (`apex-track`) and the flat proving ground implement it. The car holds
//! its ground as a concrete enum (`apex_vehicle::Ground`) and reaches it by
//! static dispatch: no `dyn` in the step (docs/ARCHITECTURE.md, rule 3).

// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

use crate::math::Vec3;

/// How a material treats a tire.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceProperties {
    /// Friction relative to the surface the tire data was measured on
    /// (MF lambda_mu): 1.0 = dry racing asphalt.
    pub grip: f64,
    /// Rolling-resistance coefficient added to the tire's own (soft ground
    /// drags) [-].
    pub rolling_resistance: f64,
}

impl SurfaceProperties {
    pub const ASPHALT: Self = Self { grip: 1.0, rolling_resistance: 0.0 };
}

impl Default for SurfaceProperties {
    fn default() -> Self {
        Self::ASPHALT
    }
}

/// The ground under a query point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceContact {
    /// A point on the surface directly below (or above) the query, world [m].
    pub point: Vec3,
    /// Unit surface normal, pointing up out of the ground.
    pub normal: Vec3,
    pub properties: SurfaceProperties,
}

/// A ground the car can drive on. Callers name the concrete type (a
/// generic, or an enum over the grounds that exist), never `dyn Surface`.
pub trait Surface {
    /// The ground at the horizontal position of `p`. Where surfaces overlap
    /// (a bridge over a road), the highest one not far above `p` wins, so
    /// `p` should be near the wheel, not high above it.
    fn contact(&self, p: Vec3) -> SurfaceContact;

    /// The ground's height under `p` [m]: `contact(p).point.z`, bit for
    /// bit, without the normal and the material. What the tire envelope
    /// samples along a patch (`apex_vehicle::envelope`).
    fn height(&self, p: Vec3) -> f64 {
        self.contact(p).point.z
    }

    /// [`Self::contact`] at four points, in order: one call for the four
    /// wheels [FL, FR, RL, RR].
    fn contacts(&self, p: [Vec3; 4]) -> [SurfaceContact; 4] {
        p.map(|p| self.contact(p))
    }
}

/// The plane z = 0, asphalt everywhere.
#[derive(Debug, Clone, Copy, Default)]
pub struct FlatGround;

impl Surface for FlatGround {
    fn contact(&self, p: Vec3) -> SurfaceContact {
        SurfaceContact {
            point: Vec3::new(p.x, p.y, 0.0),
            normal: Vec3::Z,
            properties: SurfaceProperties::ASPHALT,
        }
    }

    fn height(&self, _p: Vec3) -> f64 {
        0.0
    }
}
