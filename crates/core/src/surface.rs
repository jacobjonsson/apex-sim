//! What the tires drive on.
//!
//! The vehicle asks a [`Surface`] for the ground under each wheel; tracks
//! (`apex-track`) and the flat proving ground implement it. Kept here in
//! core so vehicle and track crates don't depend on each other.

// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

use crate::math::Vec3;
use std::fmt::Debug;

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

pub trait Surface: Debug + Send + Sync {
    /// The ground at the horizontal position of `p`. Where surfaces overlap
    /// (a bridge over a road), the highest one not far above `p` wins, so
    /// `p` should be near the wheel, not high above it.
    fn contact(&self, p: Vec3) -> SurfaceContact;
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
}
