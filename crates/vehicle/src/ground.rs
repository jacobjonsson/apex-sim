use crate::validation::{KerbStrip, SplitMu};
use apex_core::math::Vec3;
use apex_core::surface::{FlatGround, Surface, SurfaceContact, SurfaceProperties};
use apex_track::Track;
use std::sync::Arc;

#[derive(Debug, Clone, Default)]
pub enum Ground {
    #[default]
    Flat,
    Track(Arc<Track>),
    Plane { grade: f64, properties: SurfaceProperties },
    SplitMu(SplitMu),
    Road(fn(f64) -> f64),
    Kerb(KerbStrip),
}

impl Ground {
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
    use apex_core::fmath::PortableMath;

    #[test]
    fn height_is_the_contacts_height() {
        let road: fn(f64) -> f64 = |x| 0.05 * (x * 3.0).psin();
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
                let p = Vec3::new(-3.0 + 0.031 * t, (0.7 * t).psin() * 2.0, 0.2);
                assert_eq!(g.height(p).to_bits(), g.contact(p).point.z.to_bits(), "{g:?} at {p:?}");
            }
            let four = [Vec3::new(1.0, 0.5, 0.0), Vec3::new(1.0, -0.5, 0.0), Vec3::new(-1.0, 0.5, 0.0), Vec3::new(4.0, 0.6, 0.0)];
            assert_eq!(g.contacts(four), four.map(|p| g.contact(p)));
        }
    }
}
