use crate::{Material, RUNOFF_DEPTH, RUNOFF_END_RAMP, RunoffDefinition, RunoffSurface, Station, VERGE_FLAT};
use serde::Deserialize;

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(untagged)]
pub enum RunoffProfile {
    Even(f64),
    Along(Vec<[f64; 2]>),
}

impl From<f64> for RunoffProfile {
    fn from(depth: f64) -> Self {
        Self::Even(depth)
    }
}

impl RunoffProfile {
    pub fn deepest(&self) -> f64 {
        match self {
            Self::Even(d) => *d,
            Self::Along(points) => points.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max),
        }
    }

    pub fn shallowest(&self) -> f64 {
        match self {
            Self::Even(d) => *d,
            Self::Along(points) => points.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min),
        }
    }

    pub fn at(&self, s: f64, from: f64, length: f64) -> f64 {
        let points = match self {
            Self::Even(d) => return *d,
            Self::Along(points) => points,
        };
        let into = |p: &[f64; 2]| (p[0] - from).rem_euclid(length);
        let here = (s - from).rem_euclid(length);
        let before = points.iter().filter(|p| into(p) <= here).max_by(|a, b| into(a).total_cmp(&into(b)));
        let after = points.iter().filter(|p| into(p) > here).min_by(|a, b| into(a).total_cmp(&into(b)));
        match (before, after) {
            (Some(a), Some(b)) => a[1] + (b[1] - a[1]) * (here - into(a)) / (into(b) - into(a)),
            (Some(p), None) | (None, Some(p)) => p[1],
            (None, None) => 0.0,
        }
    }

    pub fn toml(&self) -> String {
        match self {
            Self::Even(d) => format!("{d:.1}"),
            Self::Along(points) => format!("[{}]", points.iter().map(|p| format!("[{:.1}, {:.1}]", p[0], p[1])).collect::<Vec<_>>().join(", ")),
        }
    }

    fn check(&self, what: &str, range: [f64; 2]) -> Result<(), String> {
        let values: Vec<f64> = match self {
            Self::Even(d) => vec![*d],
            Self::Along(points) if points.is_empty() => return Err(format!("{what}: a profile needs at least one [s, depth] point")),
            Self::Along(points) => points.iter().flat_map(|p| [p[0], p[1]]).collect(),
        };
        if values.iter().any(|v| !v.is_finite()) {
            return Err(format!("{what}: not a number"));
        }
        let [lo, hi] = range;
        if self.shallowest() < lo || self.deepest() > hi {
            return Err(format!("{what} {}..{} must be in [{lo}, {hi}] m", self.shallowest(), self.deepest()));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Runoff {
    pub material: Material,
    pub depth: f64,
    pub height: f64,
    pub paved: f64,
}

pub(crate) fn runoff_stations(zones: &[RunoffDefinition], stations: &[Station], length: f64) -> Result<Vec<[Option<Runoff>; 2]>, String> {
    let n = stations.len();
    let mut out: Vec<[Option<Runoff>; 2]> = vec![[None; 2]; n];
    for (k, z) in zones.iter().enumerate() {
        if !((0.0..length).contains(&z.from) && (0.0..length).contains(&z.to) && z.from != z.to) {
            return Err(format!("[[runoff]] {k}: from {} and to {} must differ, each in [0, {length:.0}) m", z.from, z.to));
        }
        z.depth.check(&format!("[[runoff]] {k}: depth"), RUNOFF_DEPTH)?;
        if let Some(paved) = &z.paved {
            if z.surface != RunoffSurface::Gravel {
                return Err(format!("[[runoff]] {k}: a paved band goes in front of gravel; this zone is {}", z.surface.name()));
            }
            paved.check(&format!("[[runoff]] {k}: paved"), [0.0, RUNOFF_DEPTH[1]])?;
        }
        let span = (z.to - z.from).rem_euclid(length);
        for (i, st) in stations.iter().enumerate() {
            let into = (st.s - z.from).rem_euclid(length);
            if into > span {
                continue;
            }
            let depth = z.depth.at(st.s, z.from, length);
            let paved = z.paved.as_ref().map_or(0.0, |p| p.at(st.s, z.from, length));
            let x = (into.min(span - into) / RUNOFF_END_RAMP).min(1.0);
            let height = x * x * (3.0 - 2.0 * x);
            for &side in z.side.sides() {
                if out[i][side].is_some() {
                    let name = if side == 0 { "right" } else { "left" };
                    return Err(format!("[[runoff]] {k}: overlaps another zone on the {name} at s = {:.0} m", st.s));
                }
                out[i][side] = Some(Runoff { material: z.surface.material(), depth, height, paved });
            }
        }
    }
    let ds = length / n as f64;
    for side in 0..2 {
        for i in 0..n {
            let (before, after) = ((i + n - 1) % n, (i + 1) % n);
            if out[i][side].is_none() && out[before][side].is_some() && out[after][side].is_some() {
                out[i][side] = out[before][side];
            }
        }
        let end = area_ends(&out.iter().map(|r| r[side].is_some()).collect::<Vec<_>>(), ds);
        for (r, end) in out.iter_mut().zip(end) {
            let Some(r) = r[side].as_mut() else { continue };
            if r.depth > VERGE_FLAT {
                r.depth = r.depth.min(VERGE_FLAT + end);
            }
        }
        spread_at_most_one_to_one(&mut out, side, ds);
        for r in out.iter_mut().filter_map(|r| r[side].as_mut()) {
            r.paved = r.paved.clamp(0.0, r.depth);
        }
    }
    Ok(out)
}

fn spread_at_most_one_to_one(out: &mut [[Option<Runoff>; 2]], side: usize, ds: f64) {
    let n = out.len();
    for order in [true, false] {
        for k in 0..2 * n {
            let i = if order { k % n } else { (2 * n - 1 - k) % n };
            let before = if order { (i + n - 1) % n } else { (i + 1) % n };
            if let (Some(prev), Some(here)) = (out[before][side], out[i][side].as_mut()) {
                here.depth = here.depth.min(prev.depth.max(VERGE_FLAT) + ds);
            }
        }
    }
}

fn area_ends(on: &[bool], ds: f64) -> Vec<f64> {
    let n = on.len();
    let Some(start) = on.iter().position(|&b| !b) else { return vec![f64::INFINITY; n] };
    let count = |order: &mut dyn Iterator<Item = usize>| {
        let mut out = vec![0.0; n];
        let mut run = 0usize;
        for i in order {
            if on[i] {
                out[i] = run as f64 * ds;
                run += 1;
            } else {
                run = 0;
            }
        }
        out
    };
    let behind = count(&mut (1..=n).map(|k| (start + k) % n));
    let ahead = count(&mut (1..=n).map(|k| (start + n - k) % n));
    behind.iter().zip(&ahead).map(|(a, b)| a.min(*b)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Track;
    use apex_core::math::Vec3;

    const STRAIGHT: &str = r#"
        name = "long oval"
        width = 10.0
        roughness = 0.0
        points = [[0, 0, 0], [200, 0, 0], [400, 0, 0], [460, 60, 0], [400, 120, 0], [200, 120, 0], [0, 120, 0], [-60, 60, 0]]

        [[runoff]]
        surface = "asphalt"
        side = "right"
        from = 40
        to = 60
        depth = 8

        [[runoff]]
        surface = "gravel"
        side = "right"
        from = 61
        to = 160
        depth = [[61, 10], [110, 30], [160, 10]]
        paved = [[61, 4], [160, 4]]
    "#;

    #[test]
    fn a_profile_sets_the_depth_along_a_zone_and_touching_zones_make_one_area() {
        let t = Track::from_toml_str(STRAIGHT).unwrap();
        let at = |s: f64| t.runoff_at(t.station_index(s))[0].unwrap();
        assert!((at(110.0).depth - 30.0).abs() < 0.5 && (at(85.0).depth - 20.0).abs() < 0.6, "{:?} {:?}", at(110.0), at(85.0));
        assert_eq!(at(62.0).material, Material::Gravel);
        assert!(at(59.0).depth > 7.9 && at(62.0).depth > 9.5, "no ramp where two zones meet: {:?} {:?}", at(59.0), at(62.0));
        assert!(at(41.0).depth < VERGE_FLAT + 1.5, "the area's own end still widens at 45 degrees: {:?}", at(41.0));
    }

    #[test]
    fn a_paved_band_lies_in_front_of_the_gravel() {
        let t = Track::from_toml_str(STRAIGHT).unwrap();
        let i = t.station_index(110.0);
        let st = t.stations()[i];
        let edge = st.half_width + t.kerb_strip(i)[0];
        let at = |d: f64| t.material_at(st.centre - st.left * (edge + d) + Vec3::Z * 0.5);
        assert_eq!(at(2.0), Material::RunoffAsphalt);
        assert_eq!(at(10.0), Material::Gravel);
        assert_eq!(t.material_at(st.centre - st.left * (st.half_width + 0.5) + Vec3::Z * 0.5), Material::RunoffAsphalt, "the strip before the band is paved");
    }

    #[test]
    fn a_band_goes_only_in_front_of_gravel() {
        let text = STRAIGHT.replace("surface = \"asphalt\"\n        side = \"right\"\n        from = 40\n        to = 60\n        depth = 8", "surface = \"asphalt\"\n        side = \"right\"\n        from = 40\n        to = 60\n        depth = 8\n        paved = 2");
        assert!(Track::from_toml_str(&text).is_err());
    }
}
