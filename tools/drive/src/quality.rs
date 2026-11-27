use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Quality {
    Low,
    Medium,
    #[default]
    High,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Preset {
    pub msaa_samples: u32,
    pub shadows: bool,
    pub shadow_map_size: u32,
    pub ambient_occlusion: bool,
    pub reflections: bool,
    pub anisotropy: u32,
    pub scenery_detail: f64,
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

pub const TARGET_HZ: f64 = 240.0;
pub const GPU_SHARE: f64 = 0.5;
pub const PASS_SHARES: [(&str, f64); 8] =
    [("shadows", 0.14), ("mirrors", 0.06), ("scene", 0.45), ("effects", 0.09), ("depth", 0.03), ("ao", 0.06), ("ssr", 0.05), ("post", 0.12)];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Check {
    pub name: &'static str,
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
        let checks = b.check(1.368, [0.108, 0.075, 0.645, 0.027, 0.039, 0.093, 0.0, 0.208]);
        assert!(checks.iter().all(Check::pass), "{checks:?}");
        let checks = b.check(1.9, [0.1, 0.07, 1.0, 0.02, 0.03, 0.1, 0.05, 0.1]);
        let failed: Vec<_> = checks.iter().filter(|c| !c.pass()).map(|c| c.name).collect();
        assert_eq!(failed, ["scene"]);
        assert!(checks[3].line().starts_with("  FAIL gpu scene"), "{}", checks[3].line());
    }
}
