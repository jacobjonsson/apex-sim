#![deny(clippy::disallowed_types)]

use crate::math::Vec3;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceProperties {
    pub grip: f64,
    pub rolling_resistance: f64,
    pub wet_grip: f64,
}

impl SurfaceProperties {
    pub const ASPHALT: Self = Self::dry(1.0, 0.0);

    pub const fn dry(grip: f64, rolling_resistance: f64) -> Self {
        Self { grip, rolling_resistance, wet_grip: 1.0 }
    }
}

impl Default for SurfaceProperties {
    fn default() -> Self {
        Self::ASPHALT
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurfaceContact {
    pub point: Vec3,
    pub normal: Vec3,
    pub properties: SurfaceProperties,
}

pub trait Surface {
    fn contact(&self, p: Vec3) -> SurfaceContact;

    fn height(&self, p: Vec3) -> f64 {
        self.contact(p).point.z
    }

    fn contacts(&self, p: [Vec3; 4]) -> [SurfaceContact; 4] {
        p.map(|p| self.contact(p))
    }
}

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
