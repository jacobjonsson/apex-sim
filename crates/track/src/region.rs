use serde::Deserialize;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GroundRegion {
    #[default]
    Dunes,
    Mediterranean,
    Temperate,
}

#[derive(Debug)]
pub struct CoverClasses {
    pub names: [&'static str; 4],
    pub tones: [[f64; 3]; 3],
    pub lawn: [f64; 3],
}

const DUNES: CoverClasses = CoverClasses {
    names: ["sand", "marram grass", "scrub", "paved"],
    tones: [[0.26, 0.235, 0.175], [0.095, 0.095, 0.05], [0.03, 0.04, 0.016]],
    lawn: [0.066, 0.09, 0.026],
};

const MEDITERRANEAN: CoverClasses = CoverClasses {
    names: ["stony ground", "dry grass", "garrigue", "paved"],
    tones: [[0.3, 0.27, 0.205], [0.15, 0.125, 0.07], [0.035, 0.045, 0.025]],
    lawn: [0.075, 0.08, 0.035],
};

const TEMPERATE: CoverClasses = CoverClasses {
    names: ["bare earth", "long grass", "scrub", "paved"],
    tones: [[0.11, 0.09, 0.065], [0.075, 0.09, 0.035], [0.025, 0.04, 0.015]],
    lawn: [0.066, 0.09, 0.026],
};

impl GroundRegion {
    pub const ALL: [Self; 3] = [Self::Dunes, Self::Mediterranean, Self::Temperate];

    pub fn name(self) -> &'static str {
        match self {
            Self::Dunes => "dunes",
            Self::Mediterranean => "mediterranean",
            Self::Temperate => "temperate",
        }
    }

    pub fn classes(self) -> &'static CoverClasses {
        match self {
            Self::Dunes => &DUNES,
            Self::Mediterranean => &MEDITERRANEAN,
            Self::Temperate => &TEMPERATE,
        }
    }

    pub fn cover_tones(self) -> [[f32; 3]; 3] {
        self.classes().tones.map(|t| t.map(|v| v as f32))
    }

    pub fn mosaic(self, share: [f64; 4]) -> [f64; 3] {
        let c = self.classes();
        let tones = [c.tones[0], c.tones[1], c.tones[2], c.lawn];
        std::array::from_fn(|k| (0..4).map(|q| share[q] * tones[q][k]).sum())
    }

    pub fn guess(lat: f64, lon: f64, coastal_dunes: bool) -> Self {
        if coastal_dunes {
            Self::Dunes
        } else if (30.0..44.6).contains(&lat) && (-10.0..36.0).contains(&lon) {
            Self::Mediterranean
        } else {
            Self::Temperate
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dunes_keep_zandvoorts_tones() {
        assert_eq!(GroundRegion::Dunes.cover_tones(), [[0.26, 0.235, 0.175], [0.095, 0.095, 0.05], [0.03, 0.04, 0.016]]);
        assert_eq!(GroundRegion::default(), GroundRegion::Dunes);
    }

    #[test]
    fn guesses_the_region_from_where_a_circuit_is() {
        assert_eq!(GroundRegion::guess(43.25, 5.79, false), GroundRegion::Mediterranean, "Paul Ricard");
        assert_eq!(GroundRegion::guess(46.86, 3.16, false), GroundRegion::Temperate, "Magny-Cours");
        assert_eq!(GroundRegion::guess(50.33, 6.95, false), GroundRegion::Temperate, "the Nurburgring");
        assert_eq!(GroundRegion::guess(41.57, 2.26, false), GroundRegion::Mediterranean, "Barcelona");
        assert_eq!(GroundRegion::guess(52.39, 4.54, true), GroundRegion::Dunes, "Zandvoort");
    }

    #[test]
    fn each_region_reads_from_the_file() {
        for r in GroundRegion::ALL {
            #[derive(Deserialize)]
            struct F {
                region: GroundRegion,
            }
            let f: F = toml::from_str(&format!("region = {:?}", r.name())).unwrap();
            assert_eq!(f.region, r);
        }
    }
}
