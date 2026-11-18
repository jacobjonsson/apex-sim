//! The ground the car drives on, as a concrete type (APE-391).
//!
//! The car asks its [`Ground`] for the contact under each wheel every step,
//! and the tire envelope asks it for heights along each patch: up to ~160
//! queries a step. An enum over the grounds that exist reaches each by
//! static dispatch, so they inline; `dyn Surface` could not
//! (docs/ARCHITECTURE.md, rule 3). The test and rig grounds are data here
//! too: a plane, a split-friction road, a road profile along x, the rig's
//! kerb strip.
//!
//! The track is held by an `Arc`, set once when the car is put on it: the
//! step only borrows it, never clones it (rule 2).

use crate::validation::{KerbStrip, SplitMu};
use apex_core::math::Vec3;
use apex_core::surface::{FlatGround, Surface, SurfaceContact, SurfaceProperties};
use apex_track::Track;
use std::sync::Arc;

/// What the car drives on.
#[derive(Debug, Clone, Default)]
pub enum Ground {
    /// The plane z = 0, asphalt everywhere ([`FlatGround`]): how
    /// `Car::new` starts.
    #[default]
    Flat,
    /// A track's surface: its mesh, materials and the terrain around it.
    Track(Arc<Track>),
    /// One material on a plane that falls `grade` per metre towards +x.
    Plane { grade: f64, properties: SurfaceProperties },
    /// Flat asphalt whose grip differs left and right of y = 0 (APE-264).
    SplitMu(SplitMu),
    /// A road along x, level across, asphalt: z = road(x), its normal
    /// straight up (bumps and steps for the suspension's tests).
    Road(fn(f64) -> f64),
    /// The chassis rig's kerb strip ([`KerbStrip`]).
    Kerb(KerbStrip),
}

impl Ground {
    /// The track, when the car is on one.
    pub fn track(&self) -> Option<&Arc<Track>> {
        match self {
            Self::Track(t) => Some(t),
            _ => None,
        }
    }
}

impl Surface for Ground {
    #[inline]
    fn contact(&self, p: Vec3) -> SurfaceContact {
        match self {
            Self::Flat => FlatGround.contact(p),
            Self::Track(t) => t.contact(p),
            Self::Plane { grade, properties } => SurfaceContact {
                point: Vec3::new(p.x, p.y, -grade * p.x),
                normal: Vec3::new(*grade, 0.0, 1.0).try_normalize().unwrap_or(Vec3::Z),
                properties: *properties,
            },
            Self::SplitMu(s) => s.contact(p),
            Self::Road(road) => SurfaceContact { point: Vec3::new(p.x, p.y, road(p.x)), normal: Vec3::Z, properties: SurfaceProperties::ASPHALT },
            Self::Kerb(k) => k.contact(p),
        }
    }

    #[inline]
    fn height(&self, p: Vec3) -> f64 {
        match self {
            Self::Flat => FlatGround.height(p),
            Self::Track(t) => t.height(p),
            Self::Plane { grade, .. } => -grade * p.x,
            Self::SplitMu(s) => s.height(p),
            Self::Road(road) => road(p.x),
            Self::Kerb(k) => k.height(p),
        }
    }

    /// One match for the four points, then each ground's own query.
    #[inline]
    fn contacts(&self, p: [Vec3; 4]) -> [SurfaceContact; 4] {
        match self {
            Self::Track(t) => t.contacts(p),
            _ => p.map(|p| self.contact(p)),
        }
    }
}

impl From<FlatGround> for Ground {
    fn from(_: FlatGround) -> Self {
        Self::Flat
    }
}

impl From<Arc<Track>> for Ground {
    fn from(track: Arc<Track>) -> Self {
        Self::Track(track)
    }
}

impl From<SplitMu> for Ground {
    fn from(s: SplitMu) -> Self {
        Self::SplitMu(s)
    }
}

impl From<KerbStrip> for Ground {
    fn from(k: KerbStrip) -> Self {
        Self::Kerb(k)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every ground's height is its contact's, bit for bit: the envelope
    /// samples heights where it used to take whole contacts.
    #[test]
    fn height_is_the_contacts_height() {
        let road: fn(f64) -> f64 = |x| 0.05 * (x * 3.0).sin();
        let grounds = [
            Ground::Flat,
            Ground::Plane { grade: 0.03, properties: SurfaceProperties::ASPHALT },
            Ground::SplitMu(SplitMu { left: 1.0, right: 0.3 }),
            Ground::Road(road),
            Ground::Kerb(KerbStrip),
        ];
        for g in &grounds {
            for k in 0..500 {
                let t = f64::from(k);
                let p = Vec3::new(-3.0 + 0.031 * t, (0.7 * t).sin() * 2.0, 0.2);
                assert_eq!(g.height(p).to_bits(), g.contact(p).point.z.to_bits(), "{g:?} at {p:?}");
            }
            let four = [Vec3::new(1.0, 0.5, 0.0), Vec3::new(1.0, -0.5, 0.0), Vec3::new(-1.0, 0.5, 0.0), Vec3::new(4.0, 0.6, 0.0)];
            assert_eq!(g.contacts(four), four.map(|p| g.contact(p)));
        }
    }
}
