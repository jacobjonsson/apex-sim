//! Tracks.
//!
//! A track is defined by a closed centreline (control points with elevation
//! and banking, see `data/tracks/`). From it we build:
//!
//! - **Surface geometry:** cross-sections every metre (asphalt with painted
//!   edge lines, kerbs on the bends, a grass verge that slopes down to the
//!   surrounding terrain), triangulated and indexed in a uniform grid so a
//!   wheel's ground query costs a handful of triangle tests.
//! - **Materials:** grip and rolling resistance per surface, plus small
//!   height detail the geometry doesn't carry: kerb ridges and the
//!   roughness of asphalt and grass (deterministic noise), which is what
//!   makes the wheel come alive over a kerb or onto the grass.
//! - **A render mesh** with per-quad colours (kerb stripes, lines).
//! - **Centreline queries and lap timing.**
//!
//! Everything outside the track mesh is flat terrain at z = 0 (grass).

mod spline;

use apex_core::math::Vec3;
use apex_core::surface::{Surface, SurfaceContact, SurfaceProperties};
use serde::Deserialize;
use spline::Knot;
use std::f64::consts::{PI, TAU};
use std::path::Path;

/// Track definition, as stored in TOML.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TrackDefinition {
    pub name: String,
    /// Asphalt width [m].
    pub width: f64,
    /// Kerb width beyond the asphalt edge [m].
    #[serde(default = "defaults::kerb_width")]
    pub kerb_width: f64,
    /// Grass from the kerb out to the terrain [m].
    #[serde(default = "defaults::verge_width")]
    pub verge_width: f64,
    /// Kerbs line bends tighter than this radius [m].
    #[serde(default = "defaults::kerb_radius")]
    pub kerb_radius: f64,
    /// Amplitude of asphalt roughness [m].
    #[serde(default = "defaults::roughness")]
    pub roughness: f64,
    /// Cross-section spacing [m].
    #[serde(default = "defaults::spacing")]
    pub spacing: f64,
    /// Where the grid starts, behind the start/finish line [m].
    #[serde(default = "defaults::grid_offset")]
    pub grid_offset: f64,
    /// Closed centreline through these points, in driving order:
    /// [x, y, z] or [x, y, z, bank_deg] (bank: positive raises the left
    /// edge). The first point is the start/finish line.
    pub points: Vec<Vec<f64>>,
}

mod defaults {
    pub fn kerb_width() -> f64 {
        1.2
    }
    pub fn verge_width() -> f64 {
        14.0
    }
    pub fn kerb_radius() -> f64 {
        130.0
    }
    pub fn roughness() -> f64 {
        0.0015
    }
    pub fn spacing() -> f64 {
        1.0
    }
    pub fn grid_offset() -> f64 {
        15.0
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Material {
    Asphalt,
    Kerb,
    Grass,
}

impl Material {
    pub fn properties(self) -> SurfaceProperties {
        match self {
            Self::Asphalt => SurfaceProperties::ASPHALT,
            // Painted concrete: a little slippery.
            Self::Kerb => SurfaceProperties { grip: 0.85, rolling_resistance: 0.0 },
            // Dry grass on soil: low grip, soft (drags).
            Self::Grass => SurfaceProperties { grip: 0.55, rolling_resistance: 0.04 },
        }
    }

    /// Amplitude of height noise for this material, relative to the
    /// track's asphalt roughness.
    fn roughness_scale(self) -> f64 {
        match self {
            Self::Asphalt => 1.0,
            Self::Kerb => 0.5,
            Self::Grass => 8.0,
        }
    }
}

/// Kerb profile: rises this much over its first `KERB_RAMP` metres.
const KERB_HEIGHT: f64 = 0.03;
const KERB_RAMP: f64 = 0.25;
/// Rumble ridges across the kerb: amplitude and wavelength [m].
const KERB_RIDGE: f64 = 0.006;
const KERB_RIDGE_LENGTH: f64 = 0.5;
/// Kerbs reach full height this far from their ends [m] (no square edge
/// to hit when driving along them).
const KERB_END_RAMP: f64 = 4.0;
/// Grass sits a little below the asphalt.
const GRASS_DROP: f64 = 0.03;
/// Width of the painted edge line [m].
const LINE_WIDTH: f64 = 0.2;
/// Flat grass beyond the kerb before the verge slopes to the terrain [m].
const VERGE_FLAT: f64 = 3.0;
/// Kerb stripe length [m].
const STRIPE: f64 = 1.5;
/// Fraction of a bend's radius the inside of the cross-section may use, so
/// tight bends don't fold the mesh over itself.
const INNER_LIMIT: f64 = 0.8;

#[derive(Debug)]
pub enum TrackError {
    Io(std::io::Error),
    Parse(toml::de::Error),
    Invalid(String),
}

impl std::fmt::Display for TrackError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(e) => write!(f, "{e}"),
            Self::Parse(e) => write!(f, "{e}"),
            Self::Invalid(m) => write!(f, "{m}"),
        }
    }
}

impl std::error::Error for TrackError {}

/// A centreline sample.
#[derive(Debug, Clone, Copy)]
pub struct Station {
    /// Distance from the start/finish line [m].
    pub s: f64,
    pub centre: Vec3,
    /// Unit direction of travel.
    pub tangent: Vec3,
    /// Horizontal unit vector to the left.
    pub left: Vec3,
    /// Bank angle [rad], positive raises the left edge.
    pub bank: f64,
    /// Horizontal curvature [1/m], positive = bending left.
    pub curvature: f64,
}

/// A vertex of the render mesh.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RenderVertex {
    pub position: Vec3,
    pub normal: Vec3,
    /// Linear RGB.
    pub color: [f32; 3],
}

#[derive(Debug, Clone, Copy)]
struct Triangle {
    v: [u32; 3],
    normal: Vec3,
    material: Material,
    /// The quad's other half: `v` is [a, c, d] rather than [a, b, c] (a, b
    /// across the track on one cross-section; d, c on the next).
    second: bool,
}

#[derive(Debug, Clone, Copy)]
struct Node {
    position: Vec3,
    /// Distance along the track [m] (for kerb ridges).
    s: f64,
    /// Area-weighted average of the adjacent triangles' normals.
    normal: Vec3,
}

/// Where a point is relative to the centreline.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Location {
    /// Distance from the start/finish line [m], in [0, length).
    pub s: f64,
    /// Signed distance from the centreline, positive = left [m].
    pub offset: f64,
    /// Index of the nearest station (pass back as a hint).
    pub index: usize,
}

#[derive(Debug)]
pub struct Track {
    pub definition: TrackDefinition,
    stations: Vec<Station>,
    length: f64,
    /// Ring of cross-section nodes per station, plus a closing copy of the
    /// first ring at s = length.
    nodes: Vec<Node>,
    triangles: Vec<Triangle>,
    /// Kerb flag per station: [right, left].
    kerbs: Vec<[bool; 2]>,
    grid: Grid,
}

/// Nodes per cross-section, right outer edge to left outer edge.
const RING: usize = 12;

impl Track {
    pub fn load(data_dir: &Path, file: &str) -> Result<Self, TrackError> {
        let text = std::fs::read_to_string(data_dir.join(file)).map_err(TrackError::Io)?;
        Self::from_toml_str(&text)
    }

    pub fn from_toml_str(text: &str) -> Result<Self, TrackError> {
        let def: TrackDefinition = toml::from_str(text).map_err(TrackError::Parse)?;
        Self::build(def)
    }

    pub fn build(def: TrackDefinition) -> Result<Self, TrackError> {
        let invalid = |m: String| Err(TrackError::Invalid(m));
        if def.points.len() < 4 {
            return invalid("a track needs at least 4 points".into());
        }
        if !(def.width > 0.0 && def.kerb_width > 0.0 && def.verge_width > VERGE_FLAT && def.spacing > 0.0) {
            return invalid("width, kerb_width, spacing must be > 0 and verge_width > 3 m".into());
        }
        let mut knots: Vec<Knot> = Vec::with_capacity(def.points.len());
        for (i, p) in def.points.iter().enumerate() {
            match p.as_slice() {
                [x, y, z] => knots.push([*x, *y, *z, 0.0]),
                [x, y, z, bank] => knots.push([*x, *y, *z, bank.to_radians()]),
                _ => return invalid(format!("point {i}: expected [x, y, z] or [x, y, z, bank_deg]")),
            }
        }
        let (samples, length) = spline::resample_closed(&knots, def.spacing);
        let n = samples.len();
        let ds = length / n as f64;
        let at = |i: usize| {
            let k = samples[i % n];
            Vec3::new(k[0], k[1], k[2])
        };

        let mut stations: Vec<Station> = samples
            .iter()
            .enumerate()
            .map(|(i, k)| {
                let tangent = (at(i + 1) - at(i + n - 1)).try_normalize().unwrap_or(Vec3::X);
                let left = Vec3::new(-tangent.y, tangent.x, 0.0).try_normalize().unwrap_or(Vec3::Y);
                Station { s: i as f64 * ds, centre: at(i), tangent, left, bank: k[3], curvature: 0.0 }
            })
            .collect();
        let headings: Vec<f64> = stations.iter().map(|st| st.tangent.y.atan2(st.tangent.x)).collect();
        for (i, st) in stations.iter_mut().enumerate() {
            let d = (headings[(i + 1) % n] - headings[(i + n - 1) % n] + PI).rem_euclid(TAU) - PI;
            st.curvature = d / (2.0 * ds);
        }

        // Kerbs: where the bend (curvature averaged over 6 m) is tighter than
        // kerb_radius, extended 8 m either side.
        let window = (3.0 / ds).ceil() as isize;
        let smooth: Vec<f64> = (0..n as isize)
            .map(|i| {
                let sum: f64 = (-window..=window).map(|k| stations[(i + k).rem_euclid(n as isize) as usize].curvature).sum();
                sum / (2 * window + 1) as f64
            })
            .collect();
        let curved: Vec<bool> = smooth.iter().map(|k| k.abs() > 1.0 / def.kerb_radius).collect();
        let reach = (8.0 / ds).ceil() as isize;
        let kerbs: Vec<[bool; 2]> = (0..n as isize)
            .map(|i| {
                let any = (-reach..=reach).any(|k| curved[(i + k).rem_euclid(n as isize) as usize]);
                [any, any]
            })
            .collect();

        // Kerb height factor per station, 0 at a kerb's ends rising to 1.
        let ramp = (KERB_END_RAMP / ds).ceil() as isize;
        let kerb_height: Vec<[f64; 2]> = (0..n as isize)
            .map(|i| {
                std::array::from_fn(|side| {
                    if !kerbs[i as usize][side] {
                        return 0.0;
                    }
                    let gap = (1..=ramp)
                        .find(|&k| {
                            !kerbs[(i + k).rem_euclid(n as isize) as usize][side] || !kerbs[(i - k).rem_euclid(n as isize) as usize][side]
                        })
                        .unwrap_or(ramp + 1);
                    let x = ((gap - 1) as f64 * ds / KERB_END_RAMP).min(1.0);
                    x * x * (3.0 - 2.0 * x)
                })
            })
            .collect();

        // Inner limit: the tightest curvature within the cross-section's
        // reach along the track, on the side the track bends towards.
        let outer = 0.5 * def.width + def.kerb_width + def.verge_width;
        let span = (outer / ds).ceil() as isize;
        let mut inner_limit = vec![[f64::INFINITY; 2]; n];
        for i in 0..n as isize {
            for k in -span..=span {
                let c = stations[(i + k).rem_euclid(n as isize) as usize].curvature;
                if c.abs() > 1e-6 {
                    let side = usize::from(c > 0.0); // 1 = left is inside
                    let lim = &mut inner_limit[i as usize][side];
                    *lim = lim.min(INNER_LIMIT / c.abs());
                }
            }
        }

        let half = 0.5 * def.width;
        let kerb_end = half + def.kerb_width;
        for (i, lim) in inner_limit.iter().enumerate() {
            let tight = lim[0].min(lim[1]);
            if tight < kerb_end {
                return invalid(format!(
                    "bend at s = {:.0} m is too tight: radius ~{:.1} m for a {:.1} m wide track",
                    stations[i].s,
                    tight / INNER_LIMIT,
                    def.width
                ));
            }
        }

        // Cross-section nodes.
        let offsets = [
            half - LINE_WIDTH,
            half,
            half + KERB_RAMP,
            kerb_end,
            kerb_end + VERGE_FLAT,
            half + def.kerb_width + def.verge_width,
        ];
        let mut nodes = Vec::with_capacity((n + 1) * RING);
        for i in 0..=n {
            let st = stations[i % n];
            let s = if i == n { length } else { st.s };
            let banked_left = st.left * st.bank.cos() + Vec3::Z * st.bank.sin();
            let raise = kerb_height[i % n];
            let mut ring = [Vec3::ZERO; RING];
            for (side, sign) in [(0usize, -1.0), (1usize, 1.0)] {
                for (j, &d0) in offsets.iter().enumerate() {
                    let d = d0.min(inner_limit[i % n][side]);
                    let mut p = st.centre + banked_left * (sign * d);
                    match j {
                        2 | 3 => p.z += -GRASS_DROP + (KERB_HEIGHT + GRASS_DROP) * raise[side],
                        4 => p.z -= GRASS_DROP,
                        5 => p = Vec3::new(st.centre.x + st.left.x * sign * d, st.centre.y + st.left.y * sign * d, 0.0),
                        _ => {}
                    }
                    // Right side outer-to-inner, then left inner-to-outer.
                    let idx = if side == 0 { 5 - j } else { 6 + j };
                    ring[idx] = p;
                }
            }
            nodes.extend(ring.iter().map(|&position| Node { position, s, normal: Vec3::Z }));
        }

        let mut triangles = Vec::with_capacity(n * (RING - 1) * 2);
        for (i, &kerb) in kerbs.iter().enumerate() {
            for j in 0..RING - 1 {
                let material = strip_material(j, kerb);
                let a = (i * RING + j) as u32;
                let b = a + 1;
                let c = b + RING as u32;
                let d = a + RING as u32;
                for (second, v) in [(false, [a, b, c]), (true, [a, c, d])] {
                    let [p0, p1, p2] = v.map(|k| nodes[k as usize].position);
                    let Some(mut normal) = (p1 - p0).cross(p2 - p0).try_normalize() else { continue };
                    if normal.z < 0.0 {
                        normal = -normal;
                    }
                    triangles.push(Triangle { v, normal, material, second });
                }
            }
        }
        // Smooth vertex normals. The facets meet at small angles (up to ~0.7
        // deg on the banked hairpin), and a car crossing a facet edge at
        // speed would see its suspension velocity along the normal jump
        // (30 m/s x 0.012 rad = 0.35 m/s in one step): a kick at every edge,
        // felt as rumble and enough to bounce a lightly loaded wheel off the
        // road. Interpolating vertex normals makes the contact normal
        // continuous. The closing ring shares normals with the first.
        let mut sums = vec![Vec3::ZERO; nodes.len()];
        for t in &triangles {
            let [a, b, c] = t.v.map(|k| nodes[k as usize].position);
            let weighted = t.normal * (b - a).cross(c - a).length();
            for &k in &t.v {
                sums[k as usize] += weighted;
            }
        }
        for j in 0..RING {
            let total = sums[j] + sums[n * RING + j];
            sums[j] = total;
            sums[n * RING + j] = total;
        }
        for (node, sum) in nodes.iter_mut().zip(sums) {
            node.normal = sum.try_normalize().unwrap_or(Vec3::Z);
        }
        let grid = Grid::build(&nodes, &triangles, 4.0);
        Ok(Self { definition: def, stations, length, nodes, triangles, kerbs, grid })
    }

    pub fn name(&self) -> &str {
        &self.definition.name
    }

    /// Lap length along the centreline [m].
    pub fn length(&self) -> f64 {
        self.length
    }

    pub fn stations(&self) -> &[Station] {
        &self.stations
    }

    /// Nearest centreline position to `p` (horizontal). With a hint (the
    /// previous result's index) only nearby stations are searched.
    pub fn locate(&self, p: Vec3, hint: Option<usize>) -> Location {
        let n = self.stations.len();
        let dist2 = |i: usize| {
            let c = self.stations[i].centre;
            (c.x - p.x).powi(2) + (c.y - p.y).powi(2)
        };
        let best = match hint {
            Some(h) => {
                let r = 60isize;
                (-r..=r).map(|k| (h as isize + k).rem_euclid(n as isize) as usize).min_by(|&a, &b| dist2(a).total_cmp(&dist2(b)))
            }
            None => (0..n).min_by(|&a, &b| dist2(a).total_cmp(&dist2(b))),
        }
        .unwrap_or(0);
        let st = self.stations[best];
        let d = p - st.centre;
        let along = d.x * st.tangent.x + d.y * st.tangent.y;
        Location {
            s: (st.s + along).rem_euclid(self.length),
            offset: d.x * st.left.x + d.y * st.left.y,
            index: best,
        }
    }

    /// Grid position: on the centreline `grid_offset` behind the line,
    /// facing the direction of travel. Returns (x, y, yaw).
    pub fn start_position(&self) -> (f64, f64, f64) {
        let n = self.stations.len();
        let back = (self.definition.grid_offset / (self.length / n as f64)).round() as usize % n;
        let st = self.stations[(n - back) % n];
        (st.centre.x, st.centre.y, st.tangent.y.atan2(st.tangent.x))
    }

    /// Non-adjacent parts of the track whose verges overlap: (s1, s2,
    /// horizontal distance) for each offending pair, coarsely sampled.
    /// Overlapping verges still work (the higher surface wins), but asphalt
    /// that overlaps means the layout is broken.
    pub fn close_approaches(&self, min_distance: f64) -> Vec<(f64, f64, f64)> {
        let n = self.stations.len();
        let step = (5.0 / (self.length / n as f64)).ceil().max(1.0) as usize;
        let mut out = Vec::new();
        for i in (0..n).step_by(step) {
            for j in (i + step..n).step_by(step) {
                let (a, b) = (self.stations[i], self.stations[j]);
                let along = (b.s - a.s).min(self.length - (b.s - a.s));
                // Neighbours along the track are naturally close.
                if along < 2.0 * min_distance {
                    continue;
                }
                let d = ((a.centre.x - b.centre.x).powi(2) + (a.centre.y - b.centre.y).powi(2)).sqrt();
                if d < min_distance {
                    out.push((a.s, b.s, d));
                }
            }
        }
        out
    }

    /// Geometry for the renderer: one quad per strip per cross-section
    /// interval, flat-shaded with its material's colour.
    pub fn render_mesh(&self) -> (Vec<RenderVertex>, Vec<u32>) {
        let n = self.stations.len();
        let mut vertices = Vec::with_capacity(n * (RING - 1) * 4);
        let mut indices = Vec::with_capacity(n * (RING - 1) * 6);
        for i in 0..n {
            let s = self.stations[i].s;
            for j in 0..RING - 1 {
                let material = strip_material(j, self.kerbs[i]);
                let color = strip_color(j, material, s, self.definition.spacing);
                let q = [i * RING + j, i * RING + j + 1, (i + 1) * RING + j + 1, (i + 1) * RING + j]
                    .map(|k| self.nodes[k].position);
                let raw = (q[2] - q[0]).cross(q[3] - q[1]).try_normalize().unwrap_or(Vec3::Z);
                // Wind every triangle counter-clockwise seen from above (the
                // side its normal points to): the renderer culls the others.
                let (normal, order) = if raw.z < 0.0 { (-raw, [0, 2, 1, 0, 3, 2]) } else { (raw, [0, 1, 2, 0, 2, 3]) };
                let base = vertices.len() as u32;
                vertices.extend(q.iter().map(|&position| RenderVertex { position, normal, color }));
                indices.extend(order.map(|k| base + k));
            }
        }
        (vertices, indices)
    }

    /// The triangle under (x, y) chosen by the layering rule, with its
    /// barycentric weights.
    /// Surface height inside `tri` at barycentric weights `w`: a cubic
    /// (Catmull-Rom over the neighbouring cross-sections) along the quad's
    /// two lengthwise edges, blended linearly across. The flat facets kink
    /// in slope at every cross-section and along each quad's diagonal; a
    /// wheel crossing a kink at speed gets a step in vertical velocity, and
    /// with the unsprung mass on the tire spring a step every metre rang the
    /// 19 Hz wheel-hop mode (column rumble near the limit). Across the track
    /// the profile stays piecewise linear, so its designed creases (kerb,
    /// verge) stay sharp. Straight, level track gives the facets exactly.
    fn smooth_height(&self, tri: &Triangle, w: [f64; 3], p: Vec3) -> f64 {
        let a = tri.v[0] as usize;
        // Quad coordinates, u across (a -> b) and v along (a -> d): invert
        // the quad's bilinear map in plan view (Newton, from the triangle's
        // estimate, exact for a parallelogram). The estimate alone kinks
        // across the diagonal of a tapered quad, as on a tight bend.
        let corner = |k: usize| {
            let q = self.nodes[k].position;
            (q.x, q.y)
        };
        let (qa, qb, qc, qd) = (corner(a), corner(a + 1), corner(a + 1 + RING), corner(a + RING));
        let e = (qb.0 - qa.0, qb.1 - qa.1);
        let f = (qd.0 - qa.0, qd.1 - qa.1);
        let g = (qa.0 - qb.0 + qc.0 - qd.0, qa.1 - qb.1 + qc.1 - qd.1);
        let (mut u, mut v) = if tri.second { (w[1], w[1] + w[2]) } else { (w[1] + w[2], w[2]) };
        for _ in 0..3 {
            let r = (qa.0 + u * e.0 + v * f.0 + u * v * g.0 - p.x, qa.1 + u * e.1 + v * f.1 + u * v * g.1 - p.y);
            let (ju, jv) = ((e.0 + v * g.0, e.1 + v * g.1), (f.0 + u * g.0, f.1 + u * g.1));
            let det = ju.0 * jv.1 - jv.0 * ju.1;
            if det.abs() < 1e-12 {
                break;
            }
            u -= (r.0 * jv.1 - jv.0 * r.1) / det;
            v -= (ju.0 * r.1 - r.0 * ju.1) / det;
        }
        let rings = self.nodes.len() / RING - 1; // the closing ring repeats the first
        let (ring, j) = (a / RING, a % RING);
        let along = |j: usize| {
            let z = |k: isize| self.nodes[(ring as isize + k).rem_euclid(rings as isize) as usize * RING + j].position.z;
            catmull_rom(z(-1), z(0), z(1), z(2), v)
        };
        (1.0 - u) * along(j) + u * along(j + 1)
    }

    fn triangle_at(&self, p: Vec3) -> Option<(&Triangle, [f64; 3], f64)> {
        let cell = self.grid.cell(p.x, p.y)?;
        let mut best: Option<(&Triangle, [f64; 3], f64)> = None;
        for &t in cell {
            let tri = &self.triangles[t as usize];
            let [a, b, c] = tri.v.map(|k| self.nodes[k as usize].position);
            let Some(w) = barycentric(p, a, b, c) else { continue };
            let z = w[0] * a.z + w[1] * b.z + w[2] * c.z;
            // Highest surface not far above the query point; if every
            // candidate is above it, the lowest.
            let better = match best {
                None => true,
                Some((_, _, bz)) => {
                    let ok = z <= p.z + 0.5;
                    let best_ok = bz <= p.z + 0.5;
                    match (ok, best_ok) {
                        (true, true) => z > bz,
                        (true, false) => true,
                        (false, true) => false,
                        (false, false) => z < bz,
                    }
                }
            };
            if better {
                best = Some((tri, w, z));
            }
        }
        best
    }
}

impl Surface for Track {
    fn contact(&self, p: Vec3) -> SurfaceContact {
        let (material, mut z, normal, s) = match self.triangle_at(p) {
            Some((tri, w, _flat)) => {
                let s = tri.v.iter().zip(w).map(|(&k, wk)| self.nodes[k as usize].s * wk).sum::<f64>();
                let normal = tri
                    .v
                    .iter()
                    .zip(w)
                    .fold(Vec3::ZERO, |acc, (&k, wk)| acc + self.nodes[k as usize].normal * wk)
                    .try_normalize()
                    .unwrap_or(tri.normal);
                (tri.material, self.smooth_height(tri, w, p), normal, s)
            }
            None => (Material::Grass, 0.0, Vec3::Z, 0.0),
        };
        z += self.definition.roughness * material.roughness_scale() * roughness(p.x, p.y);
        if material == Material::Kerb {
            z += KERB_RIDGE * 0.5 * (1.0 - (TAU * s / KERB_RIDGE_LENGTH).cos());
        }
        // The plane through the surface point with the interpolated normal.
        SurfaceContact { point: Vec3::new(p.x, p.y, z), normal, properties: material.properties() }
    }
}

/// Strip j of a cross-section (between ring nodes j and j+1).
fn strip_material(j: usize, kerb: [bool; 2]) -> Material {
    match j {
        0 | 1 | 9 | 10 => Material::Grass,
        2 | 3 => if kerb[0] { Material::Kerb } else { Material::Grass },
        7 | 8 => if kerb[1] { Material::Kerb } else { Material::Grass },
        _ => Material::Asphalt,
    }
}

fn strip_color(j: usize, material: Material, s: f64, spacing: f64) -> [f32; 3] {
    match material {
        Material::Grass if j == 0 || j == 10 => [0.035, 0.09, 0.02],
        Material::Grass => [0.04, 0.11, 0.025],
        Material::Kerb => {
            if (s / STRIPE).floor() as i64 % 2 == 0 {
                [0.55, 0.03, 0.02]
            } else {
                [0.7, 0.7, 0.68]
            }
        }
        // Edge lines, and the start/finish line across the first interval.
        Material::Asphalt if j == 4 || j == 6 || s < 0.5 * spacing => [0.6, 0.6, 0.58],
        Material::Asphalt => [0.045, 0.045, 0.05],
    }
}

/// Barycentric weights of p in the horizontal projection of (a, b, c), or
/// None if p is outside (with a little tolerance for shared edges).
fn barycentric(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Option<[f64; 3]> {
    let (v0x, v0y) = (b.x - a.x, b.y - a.y);
    let (v1x, v1y) = (c.x - a.x, c.y - a.y);
    let (v2x, v2y) = (p.x - a.x, p.y - a.y);
    let den = v0x * v1y - v1x * v0y;
    if den.abs() < 1e-12 {
        return None;
    }
    let v = (v2x * v1y - v1x * v2y) / den;
    let w = (v0x * v2y - v2x * v0y) / den;
    let u = 1.0 - v - w;
    const EPS: f64 = -1e-9;
    (u >= EPS && v >= EPS && w >= EPS).then_some([u, v, w])
}

/// Uniform Catmull-Rom spline between `p1` (t = 0) and `p2` (t = 1).
fn catmull_rom(p0: f64, p1: f64, p2: f64, p3: f64, t: f64) -> f64 {
    let (m1, m2) = (0.5 * (p2 - p0), 0.5 * (p3 - p1));
    let (t2, t3) = (t * t, t * t * t);
    (2.0 * t3 - 3.0 * t2 + 1.0) * p1 + (t3 - 2.0 * t2 + t) * m1 + (-2.0 * t3 + 3.0 * t2) * p2 + (t3 - t2) * m2
}

/// Smooth height noise in [-1, 1]: three octaves of value noise with
/// wavelengths 6, 2 and 0.7 m.
fn roughness(x: f64, y: f64) -> f64 {
    const OCTAVES: [(f64, f64); 3] = [(6.0, 1.0), (2.0, 0.5), (0.7, 0.25)];
    let total: f64 = OCTAVES.iter().map(|o| o.1).sum();
    OCTAVES.iter().enumerate().map(|(k, &(l, a))| a * value_noise(x / l, y / l, k as u64)).sum::<f64>() / total
}

fn value_noise(x: f64, y: f64, seed: u64) -> f64 {
    let (x0, y0) = (x.floor(), y.floor());
    let (fx, fy) = (x - x0, y - y0);
    let smooth = |t: f64| t * t * (3.0 - 2.0 * t);
    let (sx, sy) = (smooth(fx), smooth(fy));
    let (ix, iy) = (x0 as i64, y0 as i64);
    let h = |dx: i64, dy: i64| hash(ix + dx, iy + dy, seed);
    let top = h(0, 0) + (h(1, 0) - h(0, 0)) * sx;
    let bottom = h(0, 1) + (h(1, 1) - h(0, 1)) * sx;
    top + (bottom - top) * sy
}

/// Deterministic lattice value in [-1, 1].
fn hash(x: i64, y: i64, seed: u64) -> f64 {
    let mut h = (x as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (y as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F) ^ seed.wrapping_mul(0x1656_67B1_9E37_79F9);
    h ^= h >> 33;
    h = h.wrapping_mul(0xFF51_AFD7_ED55_8CCD);
    h ^= h >> 33;
    (h >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
}

/// Uniform grid over the track's horizontal extent: each cell lists the
/// triangles whose bounding box touches it (compressed rows).
#[derive(Debug)]
struct Grid {
    min: (f64, f64),
    cell: f64,
    dims: (usize, usize),
    starts: Vec<u32>,
    items: Vec<u32>,
}

impl Grid {
    fn build(nodes: &[Node], triangles: &[Triangle], cell: f64) -> Self {
        let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
        for n in nodes {
            lo = (lo.0.min(n.position.x), lo.1.min(n.position.y));
            hi = (hi.0.max(n.position.x), hi.1.max(n.position.y));
        }
        let dims = (((hi.0 - lo.0) / cell).floor() as usize + 1, ((hi.1 - lo.1) / cell).floor() as usize + 1);
        let cells_of = |t: &Triangle| {
            let p = t.v.map(|k| nodes[k as usize].position);
            let x0 = ((p.iter().map(|q| q.x).fold(f64::MAX, f64::min) - lo.0) / cell).floor() as usize;
            let x1 = ((p.iter().map(|q| q.x).fold(f64::MIN, f64::max) - lo.0) / cell).floor() as usize;
            let y0 = ((p.iter().map(|q| q.y).fold(f64::MAX, f64::min) - lo.1) / cell).floor() as usize;
            let y1 = ((p.iter().map(|q| q.y).fold(f64::MIN, f64::max) - lo.1) / cell).floor() as usize;
            (x0..=x1).flat_map(move |x| (y0..=y1).map(move |y| y * dims.0 + x))
        };
        let mut counts = vec![0u32; dims.0 * dims.1 + 1];
        for t in triangles {
            for c in cells_of(t) {
                counts[c + 1] += 1;
            }
        }
        for i in 1..counts.len() {
            counts[i] += counts[i - 1];
        }
        let starts = counts.clone();
        let mut fill = counts;
        let mut items = vec![0u32; *starts.last().unwrap_or(&0) as usize];
        for (ti, t) in triangles.iter().enumerate() {
            for c in cells_of(t) {
                items[fill[c] as usize] = ti as u32;
                fill[c] += 1;
            }
        }
        Self { min: lo, cell, dims, starts, items }
    }

    fn cell(&self, x: f64, y: f64) -> Option<&[u32]> {
        let cx = (x - self.min.0) / self.cell;
        let cy = (y - self.min.1) / self.cell;
        if cx < 0.0 || cy < 0.0 || cx >= self.dims.0 as f64 || cy >= self.dims.1 as f64 {
            return None;
        }
        let c = cy as usize * self.dims.0 + cx as usize;
        Some(&self.items[self.starts[c] as usize..self.starts[c + 1] as usize])
    }
}

/// Lap timing at the start/finish line (s = 0).
#[derive(Debug, Clone, Default)]
pub struct LapTimer {
    hint: Option<usize>,
    last: Option<(f64, f64)>, // (s, time)
    lap_start: Option<f64>,
    pub laps: Vec<f64>,
}

impl LapTimer {
    pub fn new() -> Self {
        Self::default()
    }

    /// Time into the current lap, if one is being timed.
    pub fn current(&self, time: f64) -> Option<f64> {
        self.lap_start.map(|t| time - t)
    }

    pub fn best(&self) -> Option<f64> {
        self.laps.iter().copied().reduce(f64::min)
    }

    /// Forget the lap in progress (after a reset); the next crossing starts
    /// a new one.
    pub fn abort(&mut self) {
        self.lap_start = None;
        self.last = None;
        self.hint = None;
    }

    /// Feed the car's position; returns a lap time when a lap completes.
    /// Crossing the line backwards voids the lap in progress.
    pub fn update(&mut self, track: &Track, position: Vec3, time: f64) -> Option<f64> {
        let loc = track.locate(position, self.hint);
        self.hint = Some(loc.index);
        let length = track.length();
        let mut completed = None;
        if let Some((s0, t0)) = self.last {
            let forward = s0 > 0.75 * length && loc.s < 0.25 * length;
            let backward = s0 < 0.25 * length && loc.s > 0.75 * length;
            if forward {
                // Interpolate the crossing instant.
                let before = length - s0;
                let frac = before / (before + loc.s).max(1e-9);
                let crossing = t0 + frac * (time - t0);
                if let Some(start) = self.lap_start {
                    completed = Some(crossing - start);
                    self.laps.push(crossing - start);
                }
                self.lap_start = Some(crossing);
            } else if backward {
                self.lap_start = None;
            }
        }
        self.last = Some((loc.s, time));
        completed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const OVAL: &str = r#"
        name = "test oval"
        width = 10.0
        roughness = 0.0
        points = [[0, 0, 0], [100, 0, 0], [200, 0, 0], [260, 60, 0], [200, 120, 0], [100, 120, 0], [0, 120, 0], [-60, 60, 0]]
    "#;

    fn data() -> std::path::PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    #[test]
    fn surface_is_flat_asphalt_on_the_centreline_and_grass_beyond() {
        let t = Track::from_toml_str(OVAL).unwrap();
        let c = t.contact(Vec3::new(100.0, 0.0, 0.5));
        assert_eq!(c.properties, Material::Asphalt.properties());
        assert!(c.point.z.abs() < 1e-9 && (c.normal.z - 1.0).abs() < 1e-9, "{c:?}");
        // 8 m right of the straight: grass, a little lower.
        let g = t.contact(Vec3::new(100.0, -8.0, 0.5));
        assert_eq!(g.properties, Material::Grass.properties());
        assert!((g.point.z + GRASS_DROP).abs() < 1e-9);
        // Far away: terrain.
        let far = t.contact(Vec3::new(5000.0, 5000.0, 0.5));
        assert_eq!(far.point.z, 0.0);
    }

    #[test]
    fn bends_get_kerbs() {
        let t = Track::from_toml_str(OVAL).unwrap();
        // Apex of the right-hand end (centre ~ (200..260, 60)): x ~ 260.
        let loc = t.locate(Vec3::new(260.0, 60.0, 0.0), None);
        let st = t.stations()[loc.index];
        let kerb_point = st.centre + st.left * (5.0 + 0.7);
        let c = t.contact(kerb_point + Vec3::Z);
        assert_eq!(c.properties, Material::Kerb.properties());
        assert!(c.point.z > 0.02, "kerb raised: {}", c.point.z);
    }

    #[test]
    fn locate_and_start_position() {
        let t = Track::from_toml_str(OVAL).unwrap();
        let st = t.stations()[50];
        let loc = t.locate(st.centre + st.left * 2.0 + st.tangent * 0.3, None);
        assert!((loc.s - st.s - 0.3).abs() < 0.01 && (loc.offset - 2.0).abs() < 0.01, "{loc:?}");
        // Wrapping just before the line.
        let last = t.stations()[t.stations().len() - 1];
        assert!(t.locate(last.centre, Some(0)).s > t.length() - 2.0);
        let (x, y, yaw) = t.start_position();
        let loc = t.locate(Vec3::new(x, y, 0.0), None);
        assert!((loc.s - (t.length() - 15.0)).abs() < 1.0 && loc.offset.abs() < 0.01, "{loc:?}");
        let tangent = t.stations()[loc.index].tangent;
        assert!((yaw - tangent.y.atan2(tangent.x)).abs() < 1e-9);
    }

    #[test]
    fn lap_timer_times_forward_laps_and_voids_reversing() {
        let t = Track::from_toml_str(OVAL).unwrap();
        let mut timer = LapTimer::new();
        let speed = 50.0;
        let lap = t.length() / speed;
        let dt = 0.01;
        let mut time = 0.0;
        // Start 30 m before the line, drive 2 laps along the centreline.
        let stations = t.stations();
        let n = stations.len();
        let mut laps = Vec::new();
        while time < 2.0 * lap {
            let s = (t.length() - 30.0 + speed * time).rem_euclid(t.length());
            let i = ((s / t.length()) * n as f64) as usize % n;
            if let Some(l) = timer.update(&t, stations[i].centre, time) {
                laps.push(l);
            }
            time += dt;
        }
        assert_eq!(laps.len(), 1, "out lap untimed, then one full lap: {laps:?}");
        assert!((laps[0] - lap).abs() < 0.05, "{} vs {lap}", laps[0]);
    }

    #[test]
    fn too_tight_bend_is_rejected() {
        let tight = r#"
            name = "hairpin"
            width = 12.0
            points = [[0, 0, 0], [100, 0, 0], [104, 4, 0], [100, 8, 0], [0, 8, 0], [-4, 4, 0]]
        "#;
        assert!(matches!(Track::from_toml_str(tight), Err(TrackError::Invalid(_))));
    }

    /// The renderer culls back faces: every triangle must run counter-
    /// clockwise seen from the side its normal points to, and point up.
    #[test]
    fn render_mesh_triangles_wind_counter_clockwise_from_above() {
        for t in [Track::from_toml_str(OVAL).unwrap(), Track::load(&data(), "tracks/apex_park.toml").unwrap()] {
            let (v, idx) = t.render_mesh();
            let mut checked = 0;
            for tri in idx.chunks(3) {
                let [a, b, c] = [0, 1, 2].map(|k| v[tri[k] as usize]);
                let n = (b.position - a.position).cross(c.position - a.position);
                if n.length() < 1e-9 {
                    continue; // degenerate sliver
                }
                assert!(n.dot(a.normal) > 0.0, "triangle {tri:?} winds clockwise from its normal");
                assert!(a.normal.z > 0.0);
                checked += 1;
            }
            assert!(checked > 1000, "{checked}");
        }
    }

    #[test]
    fn bundled_track_is_sound() {
        let t = Track::load(&data(), "tracks/apex_park.toml").expect("track loads");
        let def = &t.definition;
        let reach = 0.5 * def.width + def.kerb_width;
        // Asphalt and kerbs of different parts of the lap never meet...
        let asphalt = t.close_approaches(2.0 * reach + 4.0);
        assert!(asphalt.is_empty(), "track overlaps itself: {asphalt:?}");
        // ...and neither do verges (that would layer grass over grass).
        let verges = t.close_approaches(2.0 * (reach + def.verge_width));
        assert!(verges.is_empty(), "verges overlap: {verges:?}");
        // Every centreline point is on asphalt.
        for st in t.stations().iter().step_by(7) {
            let c = t.contact(st.centre + Vec3::Z * 0.3);
            assert_eq!(c.properties, Material::Asphalt.properties(), "s = {}", st.s);
            assert!((c.point.z - st.centre.z).abs() < 0.02, "s = {}: {} vs {}", st.s, c.point.z, st.centre.z);
        }
        let tightest = t.stations().iter().map(|s| s.curvature.abs()).fold(0.0, f64::max);
        let grade = t
            .stations()
            .windows(2)
            .map(|w| ((w[1].centre.z - w[0].centre.z) / (w[1].s - w[0].s)).abs())
            .fold(0.0, f64::max);
        println!(
            "{}: {:.0} m, tightest radius {:.1} m, max grade {:.1} %, {} triangles",
            t.name(),
            t.length(),
            1.0 / tightest,
            100.0 * grade,
            t.triangles.len()
        );
        assert!(1.0 / tightest > 12.0);
    }
}

#[cfg(test)]
mod continuity_tests {
    use super::*;

    /// Walking a wheel's line over the bundled track (hills, banking, the
    /// hairpin), the contact normal never jumps: facet edges would kick the
    /// suspension (see the vertex-normal comment in `Track::build`).
    #[test]
    fn contact_normal_is_continuous_along_a_wheel_line() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let t = Track::load(&data, "tracks/apex_park.toml").unwrap();
        let st = t.stations();
        let n = st.len();
        let mut worst: f64 = 0.0;
        for offset in [-0.65, 0.65] {
            let mut prev: Option<Vec3> = None;
            for i in 0..n {
                let (a, b) = (st[i], st[(i + 1) % n]);
                for k in 0..20 {
                    let f = f64::from(k) / 20.0;
                    let p = a.centre + (b.centre - a.centre) * f + (a.left + (b.left - a.left) * f) * offset;
                    let normal = t.contact(p + Vec3::Z * 0.3).normal;
                    if let Some(n0) = prev {
                        worst = worst.max((normal - n0).length());
                    }
                    prev = Some(normal);
                }
            }
        }
        // Per 5 cm step; facet normals jumped by up to 0.012 rad.
        assert!(worst < 0.002, "normal jumped {worst:.4} rad");
    }

    /// The same walk for the surface height (roughness off): its slope along
    /// the line must not kink at facet edges, which rings the wheel-hop mode.
    #[test]
    fn surface_slope_is_continuous_along_a_wheel_line() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let text = std::fs::read_to_string(data.join("tracks/apex_park.toml")).unwrap();
        let mut def: TrackDefinition = toml::from_str(&text).unwrap();
        def.roughness = 0.0;
        let t = Track::build(def).unwrap();
        let st = t.stations();
        let n = st.len();
        let mut worst: f64 = 0.0;
        for offset in [-0.65, 0.65] {
            let mut prev: Option<(Vec3, f64)> = None;
            let mut prev_slope: Option<f64> = None;
            for i in 0..n {
                let (a, b) = (st[i], st[(i + 1) % n]);
                for k in 0..20 {
                    let f = f64::from(k) / 20.0;
                    let p = a.centre + (b.centre - a.centre) * f + (a.left + (b.left - a.left) * f) * offset;
                    let z = t.contact(p + Vec3::Z * 0.3).point.z;
                    if let Some((p0, z0)) = prev {
                        let ds = Vec3::new(p.x - p0.x, p.y - p0.y, 0.0).length();
                        let slope = (z - z0) / ds;
                        if let Some(s0) = prev_slope {
                            worst = worst.max((slope - s0).abs());
                        }
                        prev_slope = Some(slope);
                    }
                    prev = Some((p, z));
                }
            }
        }
        // Per 5 cm step; the flat facets kinked by up to 0.013.
        assert!(worst < 0.002, "slope kinked by {worst:.4}");
    }
}
