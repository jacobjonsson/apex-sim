use apex_core::math::{Quat, Transform, Vec3};
use serde::Deserialize;
use std::path::Path;

const DEFAULT_BODY: &str = include_str!("../../../data/visual/bodies/ff1600.toml");

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Body {
    pub rims: Rims,
    pub driver: Driver,
    pub cockpit: Cockpit,
    pub mirrors: Mirrors,
    pub suspension: Suspension,
    pub exhaust: Exhaust,
    pub livery: LiveryPlaces,
    #[serde(default)]
    pub part: Vec<Part>,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rims {
    pub inches: f64,
    pub spokes: u32,
    pub spoke_half_width: f64,
    pub spoke_from: f64,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Driver {
    at: [f64; 3],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kit {
    Dash,
    Display,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Cockpit {
    pub kit: Kit,
    #[serde(default)]
    wheel: [f64; 2],
    #[serde(default)]
    grips_deg: Option<[f64; 2]>,
    #[serde(skip)]
    grip: Option<GripFit>,
    #[serde(skip)]
    column: Option<Quat>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GripFit {
    pub circle: f64,
    pub depth: f64,
    pub tube: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Hold {
    Shuffle,
    Grips { from: f64, to: f64 },
}

impl Hold {
    pub fn grips(self) -> Option<(f64, f64)> {
        match self {
            Hold::Shuffle => None,
            Hold::Grips { from, to } => Some((from, to)),
        }
    }
}

impl Cockpit {
    pub fn wheel_shift(&self) -> Vec3 {
        Vec3::new(self.wheel[0], 0.0, self.wheel[1])
    }

    pub fn grip(&self) -> GripFit {
        self.grip.unwrap_or(match self.kit {
            Kit::Dash => GripFit { circle: crate::cockpit::RIM_RADIUS, depth: 0.0, tube: crate::cockpit::GRIP_RADIUS },
            Kit::Display => GripFit { circle: crate::cockpit::RIM_RADIUS, depth: crate::cockpit::DISPLAY_GRIP_DEPTH, tube: crate::cockpit::DISPLAY_GRIP_TUBE },
        })
    }

    pub fn column(&self) -> Quat {
        self.column.unwrap_or_else(crate::cockpit::wheel_mount)
    }

    pub fn hold(&self) -> Hold {
        match self.grips_deg {
            None => Hold::Shuffle,
            Some([from, to]) => Hold::Grips { from: from.to_radians(), to: to.to_radians() },
        }
    }

    fn check(&self) -> Result<(), String> {
        match (self.kit, self.grips_deg) {
            (Kit::Dash, Some(_)) => Err("cockpit: the dash kit's rim is all grip: no grips_deg".into()),
            (Kit::Display, None) => Err("cockpit: the display kit's wheel needs its grips_deg".into()),
            (_, Some([from, to])) if !(0.0 < from && from < to && to < 180.0) => Err(format!("cockpit: grips_deg [{from}, {to}] must rise within 0 .. 180 deg from the top")),
            _ => Ok(()),
        }
    }
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Mirrors {
    face: [f64; 3],
    pub half: (f64, f64),
    aim: [f64; 3],
    stalk_from: [f64; 3],
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Suspension {
    pub front_rocker: (f64, f64),
    #[serde(default)]
    rear_spring_top: Option<(f64, f64)>,
    #[serde(default)]
    rear_rocker: Option<(f64, f64)>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RearSpring {
    Top((f64, f64)),
    Rocker((f64, f64)),
}

impl Suspension {
    pub fn rear(&self) -> RearSpring {
        match (self.rear_spring_top, self.rear_rocker) {
            (_, Some(k)) => RearSpring::Rocker(k),
            (Some(top), None) => RearSpring::Top(top),
            (None, None) => unreachable!("checked when the body is read"),
        }
    }

    fn check(&self) -> Result<(), String> {
        match (self.rear_spring_top, self.rear_rocker) {
            (Some(_), None) | (None, Some(_)) => Ok(()),
            _ => Err("suspension: one of rear_spring_top (coil-overs from the lower wishbones) or rear_rocker (pushrods to rockers, dampers inboard)".into()),
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Exhaust {
    path: Vec<[f64; 3]>,
    tail: [f64; 3],
    tip: [f64; 3],
    pub radius: f64,
    pub tip_radius: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Weight {
    Regular,
    Bold,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Decal {
    pub centre: (f64, f64),
    pub height: f64,
    pub panel: Finish,
    pub weight: Weight,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LiveryPlaces {
    pub nose_seam_x: f64,
    pub engine_cover_seam_x: f64,
    pub nose_number_x: f64,
    pub side_number: (f64, f64),
    pub decals: Vec<Decal>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Finish {
    Nose,
    Tub,
    EngineCover,
    Cowl,
    CockpitSide,
    Sidepod,
    Plain,
    Dark,
    Kit,
    Frame,
    Casting,
    Exhaust,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(tag = "shape", rename_all = "snake_case")]
pub enum Part {
    Loft(Loft),
    Wing(Wing),
    Plate(Plate),
    Tubes(Tubes),
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Loft {
    pub finish: Finish,
    #[serde(default)]
    pub mirror: bool,
    #[serde(default)]
    pub y: f64,
    pub sections: Vec<[f64; 5]>,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Wing {
    pub finish: Finish,
    #[serde(default)]
    pub mirror: bool,
    #[serde(default)]
    pub y: f64,
    pub x: f64,
    pub z: f64,
    pub chord: f64,
    pub span: f64,
    #[serde(default)]
    pub angle_deg: f64,
    pub thickness: f64,
    #[serde(default)]
    pub camber: f64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Plate {
    pub finish: Finish,
    #[serde(default)]
    pub mirror: bool,
    pub y: f64,
    pub thickness: f64,
    pub outline: Vec<[f64; 2]>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tubes {
    pub finish: Finish,
    #[serde(default)]
    pub mirror: bool,
    pub radius: f64,
    #[serde(default)]
    pub segments: Option<usize>,
    #[serde(default)]
    pub smooth: bool,
    pub points: Vec<[f64; 3]>,
}

fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

impl Part {
    pub fn finish(&self) -> Finish {
        match self {
            Part::Loft(p) => p.finish,
            Part::Wing(p) => p.finish,
            Part::Plate(p) => p.finish,
            Part::Tubes(p) => p.finish,
        }
    }

    pub fn mirrored(&self) -> bool {
        match self {
            Part::Loft(p) => p.mirror,
            Part::Wing(p) => p.mirror,
            Part::Plate(p) => p.mirror,
            Part::Tubes(p) => p.mirror,
        }
    }
}

impl Finish {
    pub fn painted(self) -> bool {
        matches!(self, Finish::Nose | Finish::Tub | Finish::EngineCover | Finish::Cowl | Finish::CockpitSide | Finish::Sidepod | Finish::Plain)
    }
}

impl Driver {
    pub fn at(&self) -> Vec3 {
        v3(self.at)
    }
}

impl Mirrors {
    pub fn face(&self) -> Vec3 {
        v3(self.face)
    }

    pub fn aim(&self) -> Vec3 {
        v3(self.aim)
    }

    pub fn stalk_from(&self) -> Vec3 {
        v3(self.stalk_from)
    }
}

impl Exhaust {
    pub fn path(&self, rear_axle_x: f64) -> Vec<Vec3> {
        let from_axle = |p: [f64; 3]| Vec3::new(rear_axle_x + p[0], p[1], p[2]);
        let mut path: Vec<Vec3> = self.path.iter().copied().map(v3).collect();
        path.push(from_axle(self.tail));
        path
    }

    pub fn tip(&self, rear_axle_x: f64) -> Vec3 {
        Vec3::new(rear_axle_x + self.tip[0], self.tip[1], self.tip[2])
    }
}

impl Rims {
    pub fn radius(&self) -> f64 {
        0.5 * self.inches * 0.0254
    }
}

impl Body {
    pub fn parse(text: &str) -> Result<Self, String> {
        let body: Body = toml::from_str(text).map_err(|e| e.to_string())?;
        body.check()?;
        Ok(body)
    }

    pub fn load(path: &Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("reading {}: {e}", path.display()))?;
        Self::parse(&text).map_err(|e| format!("{}: {e}", path.display()))
    }

    pub fn standard() -> Self {
        Self::parse(DEFAULT_BODY).expect("data/visual/bodies/ff1600.toml is a body")
    }

    pub fn for_car(file: Option<&Path>) -> Result<Self, String> {
        file.map_or_else(|| Ok(Self::standard()), Self::load)
    }

    fn check(&self) -> Result<(), String> {
        if self.rims.spokes == 0 || self.rims.inches <= 0.0 {
            return Err("rims: spokes and inches must be positive".into());
        }
        self.cockpit.check()?;
        self.suspension.check()?;
        for (k, part) in self.part.iter().enumerate() {
            let bad = match part {
                Part::Loft(l) => (l.sections.len() < 2).then_some("a loft needs two sections or more"),
                Part::Wing(w) => (w.chord <= 0.0 || w.span <= 0.0 || w.thickness <= 0.0).then_some("a wing needs a chord, a span and a thickness"),
                Part::Plate(p) => (p.outline.len() < 3 || p.thickness <= 0.0).then_some("a plate needs three corners or more and a thickness"),
                Part::Tubes(t) => (t.points.len() < 2 || t.radius <= 0.0).then_some("tubes need two points or more and a radius"),
            };
            if let Some(why) = bad {
                return Err(format!("part {}: {why}", k + 1));
            }
            if part.finish().painted() && matches!(part, Part::Tubes(_)) && part.finish() != Finish::Plain {
                return Err(format!("part {}: tubes carry no print: finish plain or a bare material", k + 1));
            }
        }
        let first = |f: Finish| self.part.iter().any(|p| matches!(p, Part::Loft(l) if l.finish == f));
        if self.cockpit.kit == Kit::Dash && !first(Finish::Cowl) {
            return Err("the dash kit's deflector stands on a cowl: a loft with finish cowl".into());
        }
        Ok(())
    }

    pub fn first_loft(&self, finish: Finish) -> Option<&Loft> {
        self.part.iter().find_map(|p| match p {
            Part::Loft(l) if l.finish == finish => Some(l),
            _ => None,
        })
    }

    pub fn eye(&self) -> Vec3 {
        crate::cockpit::EYE + self.driver.at()
    }

    pub fn helmet(&self) -> (Vec3, f64) {
        let (c, r) = crate::car_model::HELMET;
        (c + self.driver.at(), r)
    }

    pub fn seated(&self, eye: Option<Vec3>, wheel: Option<Transform>, grip: Option<GripFit>) -> Body {
        let mut b = self.clone();
        if let Some(eye) = eye {
            let at = eye - crate::cockpit::EYE;
            b.driver.at = [at.x, at.y, at.z];
        }
        if let Some(w) = wheel {
            let shift = w.translation - crate::cockpit::WHEEL_CENTRE - b.driver.at();
            b.cockpit.wheel = [shift.x, shift.z];
            b.cockpit.column = Some(w.rotation);
        }
        if grip.is_some() {
            b.cockpit.grip = grip;
        }
        b
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_bodies_in_data_load() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/visual/bodies");
        let mut n = 0;
        for entry in std::fs::read_dir(&dir).unwrap() {
            let path = entry.unwrap().path();
            if path.extension().is_some_and(|e| e == "toml") {
                Body::load(&path).unwrap();
                n += 1;
            }
        }
        assert!(n >= 1);
        let b = Body::standard();
        assert_eq!(b.rims.radius(), 0.5 * 13.0 * 0.0254);
        assert_eq!(b.driver.at(), Vec3::ZERO);
    }

    #[test]
    fn a_body_with_a_fault_says_where() {
        let mut text = DEFAULT_BODY.to_string();
        text.push_str("\n[[part]]\nshape = \"tubes\"\nfinish = \"frame\"\nradius = 0.01\npoints = [[0.0, 0.0, 0.0]]\n");
        let e = Body::parse(&text).unwrap_err();
        assert!(e.contains("tubes need two points"), "{e}");
        let unknown = DEFAULT_BODY.replace("finish = \"tub\"", "finish = \"tub\"\ncolour = 3");
        assert_ne!(unknown, DEFAULT_BODY);
        assert!(Body::parse(&unknown).is_err(), "an unknown key is an error");
    }

    #[test]
    fn the_hands_hold_what_the_kit_draws() {
        assert_eq!(Body::standard().cockpit.hold(), Hold::Shuffle);
        let f4 = include_str!("../../../data/visual/bodies/f4.toml");
        let hold = Body::parse(f4).unwrap().cockpit.hold();
        assert!(matches!(hold, Hold::Grips { from, to } if from > 0.0 && to < std::f64::consts::PI), "{hold:?}");
        let dash_with_grips = DEFAULT_BODY.replace("kit = \"dash\"", "kit = \"dash\"\ngrips_deg = [40.0, 140.0]");
        assert!(Body::parse(&dash_with_grips).unwrap_err().contains("all grip"));
        let no_grips = f4.replace("grips_deg", "#");
        assert!(Body::parse(&no_grips).unwrap_err().contains("needs its grips_deg"));
        let backwards = f4.replace("grips_deg = [48.0, 132.0]", "grips_deg = [132.0, 48.0]");
        assert_ne!(backwards, f4);
        assert!(Body::parse(&backwards).unwrap_err().contains("must rise"));
    }
}
