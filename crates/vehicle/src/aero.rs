//! Aero map: downforce, balance and drag with ride height, yaw and roll
//! (APE-187).
//!
//! The car file's `[aero]` gives the reference coefficients: drag area
//! (CdA) and downforce area (ClA, -lift coefficient times area) at each
//! axle [m^2], for the car at its design ride height in straight air. An
//! optional `[aero.map]` scales each of the three by factors looked up from
//! the chassis state every step:
//!
//! - **Ride height** at a front and a rear reference point (default: on
//!   the axles), the floor's height above the ground: bilinear in a grid of
//!   front x rear ride heights. Heave moves both, pitch moves them apart
//!   (rake), so the grid covers both.
//! - **Yaw**, the angle between the body's x axis and the air (no wind:
//!   the sideslip of the CG), and **roll** relative to the ground: each a
//!   curve against |angle|, linear between points.
//!
//! The factors multiply. Front and rear downforce act above their axles, so
//! when the two factors differ the centre of pressure moves (the balance,
//! [`AeroCoefficients::front_share`]), not only the total. Lookups hold the
//! end values outside a grid or curve (no extrapolation).
//!
//! Without a map every factor is 1: the fixed coefficients, unchanged and
//! bit for bit what the car did before maps.
//!
//! # Ride height
//!
//! The car measures it each step from its own state ([`AeroAttitude`]): the
//! reference point is a point of the body, `ride_height` above the ground
//! with the car at rest at its design ride height. The ground under it is
//! sampled there (APE-211: one surface query per reference point), and the
//! height is taken along that ground's normal. So it includes the tires'
//! squash as well as the suspension travel, and a crest between the axles
//! brings the floor closer to the ground than the axles' contact patches
//! say (a dip, further). The old measure, against the line through the
//! front and rear contact-patch midpoints, is still reported
//! ([`crate::AeroOutput::axle_line_height`]) to compare.
//!
//! # Plank
//!
//! The floor itself stops at the ground: an optional `[plank]` puts skid
//! blocks under it ([`PlankParams`]), each a stiff spring-damper against
//! the ground under it (one surface query each) with sliding friction, so
//! a car that bottoms out rests and scrapes on them instead of sinking
//! through the road with the map held at its edge.
//!
//! The skids wear (APE-236) by Archard's law: the volume lost is the
//! wear coefficient times the load times the distance slid, so each
//! skid's face recedes at `k N v / A` (load `N`, sliding speed `v`, face
//! area `A`). A worn skid stands that much higher above the ground: it
//! touches later, and the floor runs that much lower before it does.
//! What a skid has lost is measured as real planks are after a session,
//! against a rule-style limit when the car file gives one.

// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

use serde::Deserialize;

/// The map in the car file, `[aero.map]`. All factors are dimensionless,
/// on the `[aero]` coefficients; heights [m], angles [deg].
#[derive(Debug, Clone, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AeroMap {
    /// Where the ride heights are measured: distance behind the front axle
    /// of the front and rear reference points [m]. Absent = the axles
    /// (0 and the wheelbase).
    #[serde(default)]
    pub reference_x: Option<[f64; 2]>,
    /// Ride height at the front and rear reference point with the car at
    /// rest [m]: where the grid's factors are 1.
    pub ride_height: [f64; 2],
    /// The grid's front ride heights (one row each) and rear ride heights
    /// (one column each) [m], increasing.
    pub front_heights: Vec<f64>,
    pub rear_heights: Vec<f64>,
    /// Factors on `downforce_front`, `downforce_rear` and `drag_area`, one
    /// row per front ride height. Drag absent = 1.
    pub front: Table,
    pub rear: Table,
    #[serde(default)]
    pub drag: Option<Table>,
    /// Factors against |yaw| and against |roll| relative to the ground;
    /// absent = 1.
    #[serde(default)]
    pub yaw: Option<AngleCurve>,
    #[serde(default)]
    pub roll: Option<AngleCurve>,
}

/// A table of factors in one row-major column (APE-392): row `r` is
/// `values[r * cols..(r + 1) * cols]`. The car file gives it as a list of
/// rows, all the same length.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(try_from = "Vec<Vec<f64>>")]
pub struct Table {
    rows: usize,
    cols: usize,
    values: Vec<f64>,
}

impl TryFrom<Vec<Vec<f64>>> for Table {
    type Error = String;

    fn try_from(rows: Vec<Vec<f64>>) -> Result<Self, String> {
        let cols = rows.first().map_or(0, Vec::len);
        if rows.iter().any(|r| r.len() != cols) {
            return Err("every row of a table must have as many values".into());
        }
        Ok(Self { rows: rows.len(), cols, values: rows.concat() })
    }
}

impl Table {
    pub fn rows(&self) -> usize {
        self.rows
    }

    pub fn cols(&self) -> usize {
        self.cols
    }

    /// Row `r`'s values.
    pub fn row(&self, r: usize) -> &[f64] {
        &self.values[r * self.cols..(r + 1) * self.cols]
    }

    /// Every value, row after row.
    pub fn values(&self) -> &[f64] {
        &self.values
    }
}

/// Factors against an angle, `[aero.map.yaw]` or `[aero.map.roll]`.
#[derive(Debug, Clone, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AngleCurve {
    /// From 0, increasing [deg].
    pub angles_deg: Vec<f64>,
    pub front: Vec<f64>,
    pub rear: Vec<f64>,
    /// Absent = 1.
    #[serde(default)]
    pub drag: Option<Vec<f64>>,
}

/// Skid blocks under the floor, `[plank]` in the car file (APE-211).
#[derive(Debug, Clone, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct PlankParams {
    /// Each skid's contact point: [distance behind the front axle, left of
    /// the centreline, height above the ground with the car at rest] [m].
    pub skids: Vec<[f64; 3]>,
    /// Each skid's stiffness against the ground [N/m] (the skid, the floor
    /// and its mounts in series).
    pub stiffness: f64,
    /// Each skid's damping [N s/m]; it only pushes (the skid does not stick
    /// to the ground as it lifts).
    pub damping: f64,
    /// Sliding friction coefficient against the road.
    pub friction: f64,
    /// Archard wear coefficient of a skid on the road [mm^3/(N m)]:
    /// volume lost per newton of load per metre slid (APE-236). Absent
    /// (with `skid_area_mm2`): the skids do not wear.
    #[serde(default)]
    pub wear_mm3_per_n_m: Option<f64>,
    /// Each skid's face on the road [mm^2]: the volume lost spread over it
    /// is the depth worn.
    #[serde(default)]
    pub skid_area_mm2: Option<f64>,
    /// Most a skid may lose before the car fails a plank check [mm]
    /// (rule-style, as real planks are measured after a session). Absent:
    /// none; wear is still reported.
    #[serde(default)]
    pub wear_limit_mm: Option<f64>,
}

impl PlankParams {
    /// The most skids a plank may have (the car's step keeps each one's
    /// sliding work in a fixed array).
    pub const MAX_SKIDS: usize = 8;

    /// Depth a skid's face recedes per newton of load per metre slid
    /// [m/(N m)] (the wear coefficient over the face's area); None without
    /// wear.
    pub fn wear_depth_per_n_m(&self) -> Option<f64> {
        Some(self.wear_mm3_per_n_m? * 1e-9 / (self.skid_area_mm2? * 1e-6))
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.skids.is_empty() || self.skids.iter().flatten().any(|v| !v.is_finite()) {
            return Err("plank.skids must list at least one finite [x, y, height] (m)".into());
        }
        if self.skids.len() > Self::MAX_SKIDS {
            return Err(format!("plank.skids: at most {} skids", Self::MAX_SKIDS));
        }
        if self.wear_mm3_per_n_m.is_some() != self.skid_area_mm2.is_some() {
            return Err("plank: give wear_mm3_per_n_m and skid_area_mm2 together, or neither".into());
        }
        if self.wear_mm3_per_n_m.is_some_and(|k| !(k > 0.0 && k.is_finite())) || self.skid_area_mm2.is_some_and(|a| !(a > 0.0 && a.is_finite())) {
            return Err("plank: wear_mm3_per_n_m and skid_area_mm2 must be > 0".into());
        }
        if self.wear_limit_mm.is_some_and(|l| !(l > 0.0 && l.is_finite())) {
            return Err("plank.wear_limit_mm must be > 0 (mm)".into());
        }
        if self.skids.iter().any(|s| s[2] <= 0.0) {
            return Err("plank.skids: height must be > 0 (above the ground at rest, m)".into());
        }
        let checks = [
            (self.stiffness > 0.0, "plank.stiffness must be > 0 (N/m)"),
            (self.damping >= 0.0, "plank.damping must be >= 0 (N s/m)"),
            ((0.0..=2.0).contains(&self.friction), "plank.friction must be in 0 ..= 2"),
        ];
        match checks.iter().find(|(ok, _)| !ok) {
            Some((_, msg)) => Err((*msg).to_owned()),
            None => Ok(()),
        }
    }
}

/// The chassis state the map is looked up with.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AeroAttitude {
    /// Front and rear ride height at the reference points [m].
    pub ride_height: [f64; 2],
    /// |Yaw| of the air relative to the body [rad], 0 ..= pi.
    pub yaw: f64,
    /// |Roll| relative to the ground [rad].
    pub roll: f64,
}

/// Downforce areas at each axle and drag area [m^2]: forces are these
/// times the dynamic pressure 0.5 rho v^2.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AeroCoefficients {
    pub front: f64,
    pub rear: f64,
    pub drag: f64,
}

impl AeroCoefficients {
    /// Total downforce area [m^2].
    pub fn total(&self) -> f64 {
        self.front + self.rear
    }

    /// Aero balance: share of the downforce on the front axle (0 with none).
    pub fn front_share(&self) -> f64 {
        let total = self.total();
        if total > 0.0 { self.front / total } else { 0.0 }
    }
}

/// Front, rear and drag factors.
type Factors = [f64; 3];

impl AeroMap {
    /// The reference points' distances behind the front axle [m].
    pub fn reference_x(&self, wheelbase: f64) -> [f64; 2] {
        self.reference_x.unwrap_or([0.0, wheelbase])
    }

    /// Front, rear and drag factors at `attitude`.
    pub fn factors(&self, attitude: &AeroAttitude) -> Factors {
        let [hf, hr] = attitude.ride_height;
        let grid = |t: &Table| bilinear(&self.front_heights, &self.rear_heights, t, hf, hr);
        let mut f = [grid(&self.front), grid(&self.rear), self.drag.as_ref().map_or(1.0, grid)];
        for (curve, angle) in [(&self.yaw, attitude.yaw), (&self.roll, attitude.roll)] {
            if let Some(c) = curve {
                let g = c.factors(angle.to_degrees());
                f = [f[0] * g[0], f[1] * g[1], f[2] * g[2]];
            }
        }
        f
    }

    pub fn validate(&self) -> Result<(), String> {
        let grid_ok = |name: &str, t: &Table| -> Result<(), String> {
            let shape = t.rows() == self.front_heights.len() && t.cols() == self.rear_heights.len();
            if !shape {
                return Err(format!(
                    "aero.map.{name} must have {} rows (front_heights) of {} (rear_heights)",
                    self.front_heights.len(),
                    self.rear_heights.len()
                ));
            }
            factors_ok(&format!("aero.map.{name}"), t.values().iter())
        };
        increasing("aero.map.front_heights", &self.front_heights, 2)?;
        increasing("aero.map.rear_heights", &self.rear_heights, 2)?;
        grid_ok("front", &self.front)?;
        grid_ok("rear", &self.rear)?;
        if let Some(d) = &self.drag {
            grid_ok("drag", d)?;
        }
        if !self.ride_height.iter().all(|h| h.is_finite() && *h > 0.0) {
            return Err("aero.map.ride_height must be > 0 (m)".into());
        }
        if self.reference_x.is_some_and(|x| !x.iter().all(|v| v.is_finite()) || x[0] >= x[1]) {
            return Err("aero.map.reference_x must be finite, front before rear (m behind the front axle)".into());
        }
        for (name, curve) in [("yaw", &self.yaw), ("roll", &self.roll)] {
            if let Some(c) = curve {
                c.validate(&format!("aero.map.{name}"))?;
            }
        }
        // At rest the car must see the [aero] coefficients.
        let rest = self.factors(&AeroAttitude { ride_height: self.ride_height, yaw: 0.0, roll: 0.0 });
        if rest.iter().any(|f| (f - 1.0).abs() > 0.01) {
            return Err(format!(
                "aero.map factors at ride_height must be 1 (the [aero] coefficients), got front {:.3}, rear {:.3}, drag {:.3}",
                rest[0], rest[1], rest[2]
            ));
        }
        Ok(())
    }
}

impl AngleCurve {
    fn factors(&self, deg: f64) -> Factors {
        let at = |v: &[f64]| linear(&self.angles_deg, v, deg);
        [at(&self.front), at(&self.rear), self.drag.as_deref().map_or(1.0, at)]
    }

    fn validate(&self, name: &str) -> Result<(), String> {
        increasing(&format!("{name}.angles_deg"), &self.angles_deg, 1)?;
        if self.angles_deg[0] != 0.0 {
            return Err(format!("{name}.angles_deg must start at 0"));
        }
        let n = self.angles_deg.len();
        for (what, v) in [("front", Some(&self.front)), ("rear", Some(&self.rear)), ("drag", self.drag.as_ref())] {
            let Some(v) = v else { continue };
            if v.len() != n {
                return Err(format!("{name}.{what} must have {n} values (one per angle)"));
            }
            factors_ok(&format!("{name}.{what}"), v.iter())?;
            if (v[0] - 1.0).abs() > 0.01 {
                return Err(format!("{name}.{what} must be 1 at 0 deg"));
            }
        }
        Ok(())
    }
}

fn increasing(name: &str, v: &[f64], min_len: usize) -> Result<(), String> {
    if v.len() < min_len || !v.iter().all(|x| x.is_finite()) || v.windows(2).any(|w| w[1] <= w[0]) {
        return Err(format!("{name} must have at least {min_len} finite values, increasing"));
    }
    Ok(())
}

fn factors_ok<'a>(name: &str, mut v: impl Iterator<Item = &'a f64>) -> Result<(), String> {
    if v.any(|f| !f.is_finite() || *f < 0.0) {
        return Err(format!("{name}: factors must be finite and >= 0 (no lift)"));
    }
    Ok(())
}

/// Index of the segment of increasing `xs` holding `x` and the fraction
/// along it, held at the ends.
fn segment(xs: &[f64], x: f64) -> (usize, f64) {
    if xs.len() < 2 || x.is_nan() || x <= xs[0] {
        return (0, 0.0);
    }
    let i = xs.partition_point(|&v| v <= x).min(xs.len() - 1) - 1;
    (i, ((x - xs[i]) / (xs[i + 1] - xs[i])).min(1.0))
}

/// `ys` against `xs`, linear between points, held at the ends.
fn linear(xs: &[f64], ys: &[f64], x: f64) -> f64 {
    if xs.len() < 2 {
        return ys[0];
    }
    let (i, t) = segment(xs, x);
    // Exact at the points (the design ride height gives exactly 1).
    if t == 0.0 {
        ys[i]
    } else if t == 1.0 {
        ys[i + 1]
    } else {
        ys[i] + t * (ys[i + 1] - ys[i])
    }
}

/// `table` (row, column) at (x along `rows`, y along `cols`), bilinear,
/// held at the edges.
fn bilinear(rows: &[f64], cols: &[f64], table: &Table, x: f64, y: f64) -> f64 {
    let (i, t) = segment(rows, x);
    let at = |r: usize| linear(cols, table.row(r), y);
    if t == 0.0 {
        return at(i);
    }
    let (a, b) = (at(i), at(i + 1));
    if t == 1.0 { b } else { a + t * (b - a) }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn table(rows: &[&[f64]]) -> Table {
        rows.iter().map(|r| r.to_vec()).collect::<Vec<_>>().try_into().unwrap()
    }

    fn map() -> AeroMap {
        AeroMap {
            reference_x: None,
            ride_height: [0.03, 0.05],
            front_heights: vec![0.01, 0.03, 0.05],
            rear_heights: vec![0.03, 0.05],
            front: table(&[&[1.2, 1.3], &[0.9, 1.0], &[0.8, 0.9]]),
            rear: table(&[&[1.1, 1.0], &[1.1, 1.0], &[1.0, 0.9]]),
            drag: None,
            yaw: Some(AngleCurve {
                angles_deg: vec![0.0, 10.0],
                front: vec![1.0, 0.9],
                rear: vec![1.0, 0.8],
                drag: Some(vec![1.0, 1.2]),
            }),
            roll: None,
        }
    }

    fn at(hf: f64, hr: f64, yaw_deg: f64) -> Factors {
        map().factors(&AeroAttitude { ride_height: [hf, hr], yaw: yaw_deg.to_radians(), roll: 0.0 })
    }

    #[test]
    fn grid_nodes_are_exact_and_between_is_bilinear() {
        assert_eq!(at(0.03, 0.05, 0.0), [1.0, 1.0, 1.0]);
        assert_eq!(at(0.01, 0.03, 0.0)[0], 1.2);
        let mid = at(0.02, 0.04, 0.0);
        assert!((mid[0] - 0.25 * (1.2 + 1.3 + 0.9 + 1.0)).abs() < 1e-12, "{mid:?}");
        assert!((mid[1] - 1.05).abs() < 1e-12, "{mid:?}");
    }

    #[test]
    fn held_at_the_edges() {
        assert_eq!(at(0.0, 0.0, 0.0), at(0.01, 0.03, 0.0));
        assert_eq!(at(0.2, 0.2, 0.0), at(0.05, 0.05, 0.0));
        assert_eq!(at(0.03, 0.05, 45.0), at(0.03, 0.05, 10.0));
    }

    #[test]
    fn yaw_multiplies_the_ride_height_factors() {
        let f = at(0.01, 0.05, 5.0);
        assert!((f[0] - 1.3 * 0.95).abs() < 1e-12 && (f[1] - 0.9).abs() < 1e-12 && (f[2] - 1.1).abs() < 1e-12, "{f:?}");
    }

    #[test]
    fn balance_moves_with_the_factors() {
        let c = |f: Factors| AeroCoefficients { front: 0.65 * f[0], rear: 1.18 * f[1], drag: 0.86 * f[2] };
        let rest = c(at(0.03, 0.05, 0.0)).front_share();
        // Nose down, tail up (braking): more front, less rear.
        assert!(c(at(0.02, 0.05, 0.0)).front_share() > rest + 0.02);
        assert_eq!(AeroCoefficients::default().front_share(), 0.0);
    }

    #[test]
    fn validation_catches_bad_maps() {
        assert_eq!(map().validate(), Ok(()));
        let bad = |edit: fn(&mut AeroMap), want: &str| {
            let mut m = map();
            edit(&mut m);
            let e = m.validate().expect_err(want);
            assert!(e.contains(want), "{e}");
        };
        bad(|m| m.front_heights = vec![0.03, 0.01, 0.05], "increasing");
        bad(|m| m.rear = table(&[&[1.1, 1.0], &[1.1, 1.0]]), "rows");
        bad(|m| m.front = table(&[&[1.2, 1.3], &[0.9, 1.1], &[0.8, 0.9]]), "must be 1");
        bad(|m| m.rear = table(&[&[-0.1, 1.0], &[1.1, 1.0], &[1.0, 0.9]]), ">= 0");
        // A ragged table does not parse.
        assert!(Table::try_from(vec![vec![1.0, 1.0], vec![1.0]]).is_err());
        bad(|m| m.ride_height[0] = 0.0, "ride_height");
        bad(|m| m.reference_x = Some([2.0, 0.0]), "reference_x");
        bad(|m| m.yaw.as_mut().unwrap().angles_deg[0] = 1.0, "start at 0");
        bad(|m| m.yaw.as_mut().unwrap().rear.push(0.5), "one per angle");
    }
}
