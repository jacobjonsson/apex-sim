#![deny(clippy::disallowed_types)]

use serde::Deserialize;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GroundSpring {
    pub stiffness: f64,
    pub damping: f64,
    pub friction: f64,
}

#[derive(Debug, Clone, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct RolloverParams {
    pub points: Vec<[f64; 3]>,
    pub stiffness: f64,
    pub damping: f64,
    pub friction: f64,
}

impl RolloverParams {
    pub const MAX_POINTS: usize = 16;

    pub fn spring(&self) -> GroundSpring {
        GroundSpring { stiffness: self.stiffness, damping: self.damping, friction: self.friction }
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.points.is_empty() || self.points.iter().flatten().any(|v| !v.is_finite()) {
            return Err("rollover.points must list at least one finite [x, y, height] (m)".into());
        }
        if self.points.len() > Self::MAX_POINTS {
            return Err(format!("rollover.points: at most {}", Self::MAX_POINTS));
        }
        if self.points.iter().any(|p| p[2] <= 0.0) {
            return Err("rollover.points: height must be > 0 (above the ground at rest, m)".into());
        }
        let checks = [
            (self.stiffness > 0.0 && self.stiffness.is_finite(), "rollover.stiffness must be > 0 (N/m)"),
            (self.damping >= 0.0 && self.damping.is_finite(), "rollover.damping must be >= 0 (N s/m)"),
            ((0.0..=2.0).contains(&self.friction), "rollover.friction must be in 0 ..= 2"),
        ];
        match checks.iter().find(|(ok, _)| !ok) {
            Some((_, msg)) => Err((*msg).to_owned()),
            None => Ok(()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params() -> RolloverParams {
        RolloverParams { points: vec![[2.1, 0.12, 1.02]], stiffness: 3e5, damping: 6e3, friction: 0.5 }
    }

    #[test]
    fn a_point_under_the_floor_is_refused() {
        assert!(params().validate().is_ok());
        let low = RolloverParams { points: vec![[1.0, 0.0, 0.0]], ..params() };
        assert!(low.validate().unwrap_err().contains("height"));
        let none = RolloverParams { points: vec![], ..params() };
        assert!(none.validate().is_err());
        let soft = RolloverParams { stiffness: 0.0, ..params() };
        assert!(soft.validate().unwrap_err().contains("stiffness"));
    }
}
