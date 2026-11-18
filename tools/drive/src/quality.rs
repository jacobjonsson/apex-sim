//! Quality presets (`[display] quality`, `--quality`) and the GPU budget a
//! preview run is held to.
//!
//! The presets trade the renderer's costlier settings: MSAA, the shadow
//! map's size, ambient occlusion, reflections in the wet, texture filtering
//! and how far out the scenery and the other cars keep their detail. `high` is the full look
//! (and the default); `medium` and `low` are for a GPU that cannot hold the
//! rig's refresh rate with it. `msaa_samples`, `shadows` and
//! `ambient_occlusion` set in `[display]` override the preset's.
//!
//! The budget: at the rig's 240 Hz a frame lasts 4.17 ms, and the GPU may
//! take half of it ([`GPU_SHARE`]) at the 99th percentile, so a frame that
//! starts late or a busier view still makes the vblank, and the image is
//! never more than one refresh behind the physics. Each pass has its share
//! of that ([`PASS_SHARES`]), checked on its mean, so a pass that grows
//! shows by name before the whole frame runs over. Both are over the frames
//! shown: `--shots`' screenshot frames (drawn from their own camera, copied
//! out, never presented) are reported apart (APE-132).

use serde::{Deserialize, Serialize};

/// A quality preset.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Quality {
    Low,
    Medium,
    #[default]
    High,
}

/// What a preset sets.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Preset {
    /// MSAA samples per pixel (1 = off).
    pub msaa_samples: u32,
    pub shadows: bool,
    /// Each shadow cascade's size [texels].
    pub shadow_map_size: u32,
    pub ambient_occlusion: bool,
    /// Screen-space reflections on wet ground (cars and scenery in the
    /// puddles; without, the sky alone). Costs nothing while dry.
    pub reflections: bool,
    /// Anisotropic filtering of the track's textures (the grass and soil's
    /// at most 8x: `apex_render` `GROUND_ANISOTROPY`).
    pub anisotropy: u32,
    /// Scales the scenery's level-of-detail distances (trees, tyre walls).
    pub scenery_detail: f64,
    /// Scales how far off a car throws only mist (`effects.rs`).
    pub car_detail: f64,
}

impl Quality {
    pub const ALL: [Quality; 3] = [Quality::Low, Quality::Medium, Quality::High];

    pub fn name(self) -> &'static str {
        match self {
            Quality::Low => "low",
            Quality::Medium => "medium",
            Quality::High => "high",
        }
    }

    pub fn parse(s: &str) -> Result<Self, String> {
        Self::ALL.into_iter().find(|q| q.name() == s).ok_or_else(|| format!("quality {s:?}: expected low, medium or high"))
    }

    /// Shadows stay on at every level: a car's shadow under it is how the
    /// eye judges where it meets the track. 2x MSAA is the least: without
    /// it the barriers and kerbs crawl as the car moves.
    pub fn preset(self) -> Preset {
        match self {
            Quality::High => Preset {
                msaa_samples: 4,
                shadows: true,
                shadow_map_size: 2048,
                ambient_occlusion: true,
                reflections: true,
                anisotropy: 16,
                scenery_detail: 1.0,
                car_detail: 1.0,
            },
            Quality::Medium => Preset {
                msaa_samples: 2,
                shadows: true,
                shadow_map_size: 1536,
                ambient_occlusion: true,
                reflections: true,
                anisotropy: 8,
                scenery_detail: 0.75,
                car_detail: 0.75,
            },
            Quality::Low => Preset {
                msaa_samples: 2,
                shadows: true,
                shadow_map_size: 1024,
                ambient_occlusion: false,
                reflections: false,
                anisotropy: 4,
                scenery_detail: 0.5,
                car_detail: 0.5,
            },
        }
    }
}

/// The rig's refresh rate [Hz]: what the budget is for, whatever display a
/// run happens to be on.
pub const TARGET_HZ: f64 = 240.0;
/// Share of a refresh the GPU may take, at the 99th percentile.
pub const GPU_SHARE: f64 = 0.5;
/// Each pass's share of the frame budget, checked on its mean: shadows,
/// mirrors, scene, effects, depth, AO, screen-space reflections, post
/// (they add up to 1). The reflections' share came out of the mirrors' and
/// the AO's, which used about a third and three quarters of theirs
/// (APE-110). The depth (the half-resolution copy the AO and the
/// reflections read, and the 4x MSAA scene made readable) was timed with
/// the AO until APE-132: 0.040 of its 0.138 ms on high at 5760x1080, 83 %
/// of the 0.167 ms share. The AO keeps 0.06 (0.125 ms, 0.098 used) and the
/// depth gets 0.03 (0.063 ms): 0.02 from the AO's and 0.01 from the
/// shadows', which used two thirds of theirs (0.199 of 0.312 ms on high).
pub const PASS_SHARES: [(&str, f64); 8] =
    [("shadows", 0.14), ("mirrors", 0.06), ("scene", 0.45), ("effects", 0.09), ("depth", 0.03), ("ao", 0.06), ("ssr", 0.05), ("post", 0.12)];

/// One line of the budget: what was measured against what is allowed [ms].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Check {
    pub name: &'static str,
    /// What is measured: "p99" for the whole frame, "mean" for a pass.
    pub statistic: &'static str,
    pub measured: f64,
    pub limit: f64,
}

impl Check {
    pub fn pass(&self) -> bool {
        self.measured <= self.limit
    }

    pub fn line(&self) -> String {
        format!(
            "  {} gpu {:<8} {:>4} {:6.3} ms  [budget {:.3} ms, {:.0} %]",
            if self.pass() { "PASS" } else { "FAIL" },
            self.name,
            self.statistic,
            self.measured,
            self.limit,
            100.0 * self.measured / self.limit
        )
    }
}

/// The GPU's time per frame allowed [ms]: `frame_ms` at the 99th
/// percentile, each pass its share on its mean.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Budget {
    pub frame_ms: f64,
}

impl Default for Budget {
    fn default() -> Self {
        Self { frame_ms: GPU_SHARE * 1e3 / TARGET_HZ }
    }
}

impl Budget {
    /// The whole frame's 99th percentile and the passes' means [ms] (in
    /// [`PASS_SHARES`]' order) against the budget.
    pub fn check(&self, frame_p99: f64, pass_means: [f64; PASS_SHARES.len()]) -> Vec<Check> {
        let mut out = vec![Check { name: "frame", statistic: "p99", measured: frame_p99, limit: self.frame_ms }];
        for ((name, share), measured) in PASS_SHARES.into_iter().zip(pass_means) {
            out.push(Check { name, statistic: "mean", measured, limit: share * self.frame_ms });
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn presets_get_cheaper_from_high_to_low() {
        let [low, medium, high] = Quality::ALL.map(Quality::preset);
        assert_eq!(Quality::default(), Quality::High);
        for (a, b) in [(medium, high), (low, medium)] {
            assert!(a.msaa_samples <= b.msaa_samples && a.shadow_map_size <= b.shadow_map_size && a.anisotropy <= b.anisotropy);
            assert!(a.scenery_detail <= b.scenery_detail && a.car_detail <= b.car_detail);
            assert!(!a.ambient_occlusion || b.ambient_occlusion);
            assert!(!a.reflections || b.reflections);
        }
        assert!(Quality::ALL.iter().all(|q| q.preset().shadows && q.preset().msaa_samples >= 2));
        for q in Quality::ALL {
            assert_eq!(Quality::parse(q.name()), Ok(q));
        }
        assert!(Quality::parse("ultra").is_err());
    }

    #[test]
    fn the_budget_is_half_a_240_hz_frame_split_between_the_passes() {
        let b = Budget::default();
        assert!((b.frame_ms - 2.0833).abs() < 1e-3);
        let shares: f64 = PASS_SHARES.iter().map(|p| p.1).sum();
        assert!((shares - 1.0).abs() < 1e-12);
        // G5's triple-screen frame (Brands GP, 4x MSAA) is inside it.
        let checks = b.check(1.30, [0.124, 0.073, 0.604, 0.017, 0.035, 0.1, 0.0, 0.108]);
        assert!(checks.iter().all(Check::pass), "{checks:?}");
        // A scene pass at 1 ms fails by name, though the frame is in.
        let checks = b.check(1.9, [0.1, 0.07, 1.0, 0.02, 0.03, 0.1, 0.05, 0.1]);
        let failed: Vec<_> = checks.iter().filter(|c| !c.pass()).map(|c| c.name).collect();
        assert_eq!(failed, ["scene"]);
        assert!(checks[3].line().starts_with("  FAIL gpu scene"), "{}", checks[3].line());
    }
}
