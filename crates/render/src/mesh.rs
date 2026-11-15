//! Procedural mesh toolkit: the primitives moving objects (the car) are
//! built from, in the object's own frame (metres, f32 is plenty at car
//! scale; the f64 pose is applied per instance, camera-relative).
//!
//! Every builder returns a closed mesh whose triangles run counter-clockwise
//! seen from outside (the renderer culls clockwise ones) with outward unit
//! normals: smooth across gentle bends and split at creases sharper than
//! [`CREASE_ANGLE`]. [`Mesh::open_edges`], [`Mesh::signed_volume`] and
//! [`Mesh::min_normal_agreement`] check that, for these and for anything
//! assembled from them.

use crate::MeshVertex;
use apex_core::math::{Quat, Vec3};
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Bends sharper than this (between neighbouring faces of a profile) get
/// split normals, i.e. a hard edge; gentler ones are shaded smooth.
pub const CREASE_ANGLE: f64 = 50.0 * PI / 180.0;

const WHITE: [f32; 3] = [1.0; 3];

/// Triangle mesh in object space: what [`crate::Renderer::add_mesh`] uploads.
/// Vertex colours (white from every builder) multiply the instance's
/// material colour.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Mesh {
    pub vertices: Vec<MeshVertex>,
    pub indices: Vec<u32>,
}

fn f32x3(v: Vec3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

fn vec3(v: [f32; 3]) -> Vec3 {
    Vec3::new(f64::from(v[0]), f64::from(v[1]), f64::from(v[2]))
}

impl Mesh {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn triangle_count(&self) -> usize {
        self.indices.len() / 3
    }

    fn push(&mut self, p: Vec3, n: Vec3) -> u32 {
        self.vertices.push(MeshVertex { position: f32x3(p), normal: f32x3(n), color: WHITE, uv: [0.0; 2] });
        (self.vertices.len() - 1) as u32
    }

    /// Add `other`'s triangles to this mesh.
    pub fn append(&mut self, other: &Mesh) {
        let base = self.vertices.len() as u32;
        self.vertices.extend_from_slice(&other.vertices);
        self.indices.extend(other.indices.iter().map(|i| i + base));
    }

    /// Rotated by `rotation`, then moved by `translation`.
    pub fn transformed(mut self, rotation: Quat, translation: Vec3) -> Self {
        for v in &mut self.vertices {
            v.position = f32x3(rotation.rotate(vec3(v.position)) + translation);
            v.normal = f32x3(rotation.rotate(vec3(v.normal)));
        }
        self
    }

    /// Stretched by `scale` along the object axes (all positive), normals
    /// kept perpendicular to the surface.
    pub fn scaled(mut self, scale: Vec3) -> Self {
        assert!(scale.x > 0.0 && scale.y > 0.0 && scale.z > 0.0, "mirroring would turn the mesh inside out");
        for v in &mut self.vertices {
            let p = vec3(v.position);
            let n = vec3(v.normal);
            v.position = f32x3(Vec3::new(p.x * scale.x, p.y * scale.y, p.z * scale.z));
            let n = Vec3::new(n.x / scale.x, n.y / scale.y, n.z / scale.z);
            v.normal = f32x3(n.try_normalize().unwrap_or(Vec3::Z));
        }
        self
    }

    /// Every vertex coloured `color` (linear RGB, multiplies the material).
    pub fn with_color(mut self, color: [f32; 3]) -> Self {
        for v in &mut self.vertices {
            v.color = color;
        }
        self
    }

    /// Axis-aligned bounds (min, max) of the vertices; zero for an empty mesh.
    pub fn bounds(&self) -> (Vec3, Vec3) {
        let mut it = self.vertices.iter().map(|v| vec3(v.position));
        let Some(first) = it.next() else { return (Vec3::ZERO, Vec3::ZERO) };
        it.fold((first, first), |(lo, hi), p| {
            (Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)), Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)))
        })
    }

    /// Positions welded at 1 um (seams and flat-shaded corners repeat a
    /// position with another normal) for the topology checks.
    fn welded(&self) -> Vec<[i64; 3]> {
        self.vertices.iter().map(|v| v.position.map(|c| (f64::from(c) * 1e6).round() as i64)).collect()
    }

    /// Triangles with two corners at the same (welded) position.
    pub fn degenerate_triangles(&self) -> usize {
        let w = self.welded();
        self.indices
            .as_chunks::<3>().0.iter()
            .filter(|t| w[t[0] as usize] == w[t[1] as usize] || w[t[1] as usize] == w[t[2] as usize] || w[t[0] as usize] == w[t[2] as usize])
            .count()
    }

    /// Edges (between welded positions) used more often in one direction
    /// than the other, counted with multiplicity. Zero for a closed,
    /// consistently wound (watertight) surface, or a union of them: closed
    /// parts that touch (two tubes meeting end to end) share cap edges, run
    /// once each way by each part. A hole's rim counts once per edge, a
    /// flipped triangle twice per edge. Degenerate triangles are ignored.
    pub fn open_edges(&self) -> usize {
        let w = self.welded();
        // Net uses of each undirected edge: +1 running from the smaller
        // welded position to the larger, -1 the other way.
        let mut net: HashMap<([i64; 3], [i64; 3]), i64> = HashMap::new();
        for t in self.indices.as_chunks::<3>().0 {
            let p = [w[t[0] as usize], w[t[1] as usize], w[t[2] as usize]];
            if p[0] == p[1] || p[1] == p[2] || p[0] == p[2] {
                continue;
            }
            for k in 0..3 {
                let (a, b) = (p[k], p[(k + 1) % 3]);
                let (key, d) = if a < b { ((a, b), 1) } else { ((b, a), -1) };
                *net.entry(key).or_default() += d;
            }
        }
        net.values().map(|n| n.unsigned_abs() as usize).sum()
    }

    /// Volume enclosed, by the divergence theorem: positive when a closed
    /// mesh winds counter-clockwise seen from outside [m^3].
    pub fn signed_volume(&self) -> f64 {
        self.indices
            .as_chunks::<3>().0.iter()
            .map(|t| {
                let [a, b, c] = [0, 1, 2].map(|k| vec3(self.vertices[t[k] as usize].position));
                a.dot(b.cross(c)) / 6.0
            })
            .sum()
    }

    /// The smallest cosine between a vertex normal and the normal of a
    /// (non-degenerate) triangle using it, over the whole mesh: positive
    /// means every normal points out of the side its triangles wind
    /// counter-clockwise towards. 1 for flat shading.
    pub fn min_normal_agreement(&self) -> f64 {
        let mut worst = 1.0f64;
        for t in self.indices.as_chunks::<3>().0 {
            let [a, b, c] = [0, 1, 2].map(|k| vec3(self.vertices[t[k] as usize].position));
            let face = (b - a).cross(c - a);
            if face.length() < 1e-12 {
                continue;
            }
            let face = face / face.length();
            for &i in t {
                worst = worst.min(vec3(self.vertices[i as usize].normal).dot(face));
            }
        }
        worst
    }

    /// The largest deviation of a vertex normal's length from 1.
    pub fn max_normal_length_error(&self) -> f64 {
        self.vertices.iter().map(|v| (vec3(v.normal).length() - 1.0).abs()).fold(0.0, f64::max)
    }
}

/// A box centred on the origin with full edge lengths `size`, flat-shaded.
pub fn cuboid(size: Vec3) -> Mesh {
    // (normal, u, v) with u x v = normal: corners run counter-clockwise
    // seen from outside.
    let faces = [
        (Vec3::X, Vec3::Y, Vec3::Z),
        (-Vec3::X, Vec3::Z, Vec3::Y),
        (Vec3::Y, Vec3::Z, Vec3::X),
        (-Vec3::Y, Vec3::X, Vec3::Z),
        (Vec3::Z, Vec3::X, Vec3::Y),
        (-Vec3::Z, Vec3::Y, Vec3::X),
    ];
    let mut m = Mesh::new();
    for (n, u, v) in faces {
        let base = m.vertices.len() as u32;
        for (su, sv) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            let c = (n + u * su + v * sv) * 0.5;
            m.push(Vec3::new(c.x * size.x, c.y * size.y, c.z * size.z), n);
        }
        m.indices.extend([0, 1, 2, 0, 2, 3].map(|i| base + i));
    }
    m
}

/// Surface of revolution about the z axis: `profile` is (radius, z) points
/// running counter-clockwise around the solid's half cross-section (r to the
/// right, z up: outward is on the right of the direction of travel), e.g.
/// from the bottom pole up the outside to the top pole. An open profile
/// should start and end on the axis (r = 0) to be closed; `closed_loop`
/// joins the last point back to the first (a torus). `segments` around.
/// Texture coordinates zero (shading that reads them as flags, such as
/// the trees' foliage, relies on it); [`lathe_uv`] gives them.
pub fn lathe(profile: &[[f64; 2]], segments: usize, closed_loop: bool) -> Mesh {
    revolve(profile, segments, closed_loop, false)
}

/// A [`lathe`] with texture coordinates (APE-183): u the share of a turn
/// (0 .. 1; each ring's vertex at angle 0 doubled so u runs on to 1 and no
/// triangle wraps back across the seam), v the distance along the profile
/// from its start [m].
pub fn lathe_uv(profile: &[[f64; 2]], segments: usize, closed_loop: bool) -> Mesh {
    revolve(profile, segments, closed_loop, true)
}

fn revolve(profile: &[[f64; 2]], segments: usize, closed_loop: bool, uv: bool) -> Mesh {
    let segments = segments.max(3);
    // Vertices round a ring: one more with texture coordinates (the seam).
    let around = if uv { segments + 1 } else { segments };
    let n = profile.len();
    let count = if closed_loop { n } else { n.saturating_sub(1) };
    // Non-degenerate profile segments and their (r, z) outward normals.
    let segs: Vec<(usize, usize, [f64; 2])> = (0..count)
        .filter_map(|k| {
            let (p, q) = (profile[k], profile[(k + 1) % n]);
            let (dr, dz) = (q[0] - p[0], q[1] - p[1]);
            let len = dr.hypot(dz);
            (len > 1e-12).then(|| (k, (k + 1) % n, [dz / len, -dr / len]))
        })
        .collect();
    let smooth = |a: [f64; 2], b: [f64; 2]| -> Option<[f64; 2]> {
        let cos = a[0] * b[0] + a[1] * b[1];
        if cos < CREASE_ANGLE.cos() {
            return None;
        }
        let (r, z) = (a[0] + b[0], a[1] + b[1]);
        let len = r.hypot(z);
        Some([r / len, z / len])
    };
    let angle = |j: usize| TAU * (j % segments) as f64 / segments as f64;
    let mut m = Mesh::new();
    let ns = segs.len();
    let mut along = 0.0;
    for (s, &(i0, i1, nrm)) in segs.iter().enumerate() {
        let len = (profile[i1][0] - profile[i0][0]).hypot(profile[i1][1] - profile[i0][1]);
        let (v0, v1) = (along as f32, (along + len) as f32);
        along += len;
        let has_prev = closed_loop || s > 0;
        let has_next = closed_loop || s + 1 < ns;
        let prev = segs[(s + ns - 1) % ns].2;
        let next = segs[(s + 1) % ns].2;
        let n0 = if has_prev { smooth(prev, nrm).unwrap_or(nrm) } else { nrm };
        let n1 = if has_next { smooth(nrm, next).unwrap_or(nrm) } else { nrm };
        // Ring of vertices at one end of the segment; a single vertex on
        // the axis (a pole), with the axis as its normal.
        let mut ring = |p: [f64; 2], nn: [f64; 2], v: f32| -> Vec<u32> {
            if p[0].abs() < 1e-12 {
                let up = if nn[1] >= 0.0 { 1.0 } else { -1.0 };
                let k = m.push(Vec3::new(0.0, 0.0, p[1]), Vec3::new(0.0, 0.0, up));
                if uv {
                    m.vertices[k as usize].uv = [0.5, v];
                }
                return vec![k; around];
            }
            (0..around)
                .map(|j| {
                    let (sin, cos) = angle(j).sin_cos();
                    let k = m.push(Vec3::new(p[0] * cos, p[0] * sin, p[1]), Vec3::new(nn[0] * cos, nn[0] * sin, nn[1]));
                    if uv {
                        m.vertices[k as usize].uv = [j as f32 / segments as f32, v];
                    }
                    k
                })
                .collect()
        };
        let a_ring = ring(profile[i0], n0, v0);
        let d_ring = ring(profile[i1], n1, v1);
        let (pole0, pole1) = (profile[i0][0].abs() < 1e-12, profile[i1][0].abs() < 1e-12);
        for j in 0..segments {
            let k = (j + 1) % around;
            // a -> b runs around (+angle), a -> d along the profile; their
            // cross product is the outward normal.
            let (a, b, c, d) = (a_ring[j], a_ring[k], d_ring[k], d_ring[j]);
            if !pole0 {
                m.indices.extend([a, b, d]);
            }
            if !pole1 {
                m.indices.extend([b, c, d]);
            }
        }
    }
    m
}

/// Rotation taking +z onto unit vector `dir` (the shortest arc). Poses a
/// unit tube (0 to +z) as a link between two points.
pub fn z_to(dir: Vec3) -> Quat {
    let axis = Vec3::Z.cross(dir);
    let cos = Vec3::Z.dot(dir).clamp(-1.0, 1.0);
    match axis.try_normalize() {
        Some(a) => Quat::from_axis_angle(a, cos.acos()),
        None if cos > 0.0 => Quat::IDENTITY,
        None => Quat::from_axis_angle(Vec3::X, PI),
    }
}

/// Solid round tube (a capped cylinder) from `a` to `b`. Suspension arms,
/// roll hoop, pushrods. A zero-length tube is an empty mesh.
pub fn tube(a: Vec3, b: Vec3, radius: f64, segments: usize) -> Mesh {
    let d = b - a;
    let len = d.length();
    let Some(dir) = d.try_normalize() else { return Mesh::new() };
    lathe(&[[0.0, 0.0], [radius, 0.0], [radius, len], [0.0, len]], segments, false).transformed(z_to(dir), a)
}

/// Sphere of `radius` about the origin (shift lights, ball joints).
pub fn sphere(radius: f64, segments: usize) -> Mesh {
    let rings = (segments / 2).max(2);
    let profile: Vec<[f64; 2]> = (0..=rings)
        .map(|i| {
            let a = -FRAC_PI_2 + PI * i as f64 / rings as f64;
            [if i == 0 || i == rings { 0.0 } else { radius * a.cos() }, radius * a.sin()]
        })
        .collect();
    lathe(&profile, segments, false)
}

/// Tire dimensions [m].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TireShape {
    /// Unloaded radius at the tread centre.
    pub outer_radius: f64,
    /// Bead seat (rim) radius: where the sidewall meets the wheel.
    pub rim_radius: f64,
    /// Section width at its widest (the sidewall bulge).
    pub width: f64,
}

impl TireShape {
    /// Cross-section (r, z about the wheel axis), counter-clockwise: out
    /// along one sidewall, round the shoulder, across the tread, back down
    /// the other sidewall and along the bead seat.
    pub fn profile(&self) -> Vec<[f64; 2]> {
        let (ro, ri, hw) = (self.outer_radius, self.rim_radius, 0.5 * self.width);
        let height = ro - ri;
        let shoulder = (0.3 * height).min(0.25 * self.width);
        // The bead is narrower than the bulge (a rim's width).
        let bead = 0.84 * hw;
        let mut side = Vec::new();
        // Sidewall: from the bead out to the shoulder, bulging to full width
        // and arriving square to the shoulder arc.
        for i in 0..8 {
            let t = f64::from(i) / 8.0;
            side.push([ri + t * (ro - shoulder - ri), bead + (hw - bead) * (t * FRAC_PI_2).sin()]);
        }
        // Shoulder arc into the tread.
        for i in 0..=6 {
            let a = FRAC_PI_2 * f64::from(i) / 6.0;
            side.push([ro - shoulder + shoulder * a.sin(), hw - shoulder + shoulder * a.cos()]);
        }
        // Lower half (z < 0) out to the tread, then back along the upper
        // half (z > 0), inwards.
        let mut p: Vec<[f64; 2]> = side.iter().map(|&[r, z]| [r, -z]).collect();
        p.extend(side.iter().rev().map(|&[r, z]| [r, z]));
        p
    }

    /// The tire as a closed torus-like solid about the y axis (the wheel's
    /// spin axis), centred on the origin.
    pub fn mesh(&self, segments: usize) -> Mesh {
        lathe(&self.profile(), segments, true).transformed(Quat::from_axis_angle(Vec3::X, -FRAC_PI_2), Vec3::ZERO)
    }
}

/// One cross-section of a [`loft`]: a closed outline (counter-clockwise
/// seen from the end the spine runs towards) around `center`, in the
/// section's own (side, up) coordinates. Side is horizontal and to the left
/// of the spine's direction, up is perpendicular to both (for a spine along
/// +x: y and z).
#[derive(Debug, Clone, PartialEq)]
pub struct LoftSection {
    pub center: Vec3,
    pub outline: Vec<[f64; 2]>,
}

/// An outline of `n` points round a superellipse with half-widths `a`
/// (side) and `b` (up): `exponent` 2 is an ellipse, larger is boxier.
/// Counter-clockwise, starting on the +side axis.
pub fn superellipse(a: f64, b: f64, exponent: f64, n: usize) -> Vec<[f64; 2]> {
    (0..n)
        .map(|i| {
            let t = TAU * i as f64 / n as f64;
            let (s, c) = t.sin_cos();
            let e = 2.0 / exponent;
            [a * c.signum() * c.abs().powf(e), b * s.signum() * s.abs().powf(e)]
        })
        .collect()
}

/// Sweep cross-sections along a spine (their centres, in order) into a
/// smooth skin; `caps` closes both ends with flat faces. Every section needs
/// the same number of points, corresponding in order. Bodywork: the tub,
/// nose, engine cover, sidepods. Texture coordinates zero; [`loft_uv`]
/// gives them.
pub fn loft(sections: &[LoftSection], caps: bool) -> Mesh {
    sweep(sections, caps, false)
}

/// A [`loft`] with texture coordinates in metres (APE-183): u along the
/// spine from the first section's centre, v round each outline from its
/// point 0 (the seam, doubled so v runs on past it) less half the
/// outline's length, so v is 0 halfway round from the seam and runs from
/// about -half to +half the outline's length. The caps take their end's
/// coordinates, their centre v = 0.
pub fn loft_uv(sections: &[LoftSection], caps: bool) -> Mesh {
    sweep(sections, caps, true)
}

fn sweep(sections: &[LoftSection], caps: bool, uv: bool) -> Mesh {
    let ns = sections.len();
    let Some(n) = sections.first().map(|s| s.outline.len()) else { return Mesh::new() };
    assert!(ns >= 2 && n >= 3, "a loft needs two sections of three points or more");
    assert!(sections.iter().all(|s| s.outline.len() == n), "loft sections differ in point count");
    // A clockwise outline would wind the skin inside out: reverse them all
    // (they correspond point for point, so all are reversed alike).
    let area: f64 = (0..n)
        .map(|j| {
            let (p, q) = (sections[0].outline[j], sections[0].outline[(j + 1) % n]);
            p[0] * q[1] - q[0] * p[1]
        })
        .sum();
    let outline = |i: usize, j: usize| if area < 0.0 { sections[i].outline[n - 1 - j] } else { sections[i].outline[j] };
    // Section frames from the spine.
    let tangents: Vec<Vec3> = (0..ns)
        .map(|i| {
            let (a, b) = (sections[i.saturating_sub(1)].center, sections[(i + 1).min(ns - 1)].center);
            (b - a).try_normalize().unwrap_or(Vec3::X)
        })
        .collect();
    let mut grid = Vec::with_capacity(ns * n);
    for (i, s) in sections.iter().enumerate() {
        let t = tangents[i];
        let side = Vec3::Z.cross(t).try_normalize().unwrap_or(Vec3::Y);
        let up = t.cross(side);
        for j in 0..n {
            let [u, v] = outline(i, j);
            grid.push(s.center + side * u + up * v);
        }
    }
    // Smooth normals: area-weighted face normals summed at each grid point.
    // With texture coordinates the skin's vertices are the grid's with each
    // outline's point 0 doubled at its end (`ex`), so they can run on past
    // it.
    let at = |i: usize, j: usize| i * n + j % n;
    let w = if uv { n + 1 } else { n };
    let ex = |i: usize, j: usize| (i * w + j % w) as u32;
    let mut normals = vec![Vec3::ZERO; ns * n];
    let mut tris = Vec::with_capacity((ns - 1) * n * 2);
    for i in 0..ns - 1 {
        for j in 0..n {
            // a -> b around the outline, a -> d along the spine: outward.
            let (a, b, c, d) = (at(i, j), at(i, j + 1), at(i + 1, j + 1), at(i + 1, j));
            let (ea, eb, ec, ed) = (ex(i, j), ex(i, j + 1), ex(i + 1, j + 1), ex(i + 1, j));
            for (t, e) in [([a, b, d], [ea, eb, ed]), ([b, c, d], [eb, ec, ed])] {
                let face = (grid[t[1]] - grid[t[0]]).cross(grid[t[2]] - grid[t[0]]);
                if face.length() < 1e-12 {
                    continue;
                }
                for k in t {
                    normals[k] += face;
                }
                tris.push(e);
            }
        }
    }
    let mut u = 0.0;
    let mut m = Mesh::new();
    for i in 0..ns {
        if i > 0 {
            u += (sections[i].center - sections[i - 1].center).length();
        }
        let length: f64 = (0..n).map(|j| (grid[at(i, j + 1)] - grid[at(i, j)]).length()).sum();
        let mut v = -0.5 * length;
        for j in 0..w {
            if j > 0 {
                v += (grid[at(i, j)] - grid[at(i, j - 1)]).length();
            }
            let k = m.push(grid[at(i, j)], normals[at(i, j)].try_normalize().unwrap_or(Vec3::Z));
            if uv {
                m.vertices[k as usize].uv = [u as f32, v as f32];
            }
        }
    }
    m.indices.extend(tris.iter().flatten());
    if caps {
        for (i, outward) in [(0, -tangents[0]), (ns - 1, tangents[ns - 1])] {
            let ring = &grid[i * n..(i + 1) * n];
            let centre = ring.iter().fold(Vec3::ZERO, |s, &p| s + p) / n as f64;
            // The cap's texture coordinates: the end's own, the centre at
            // v = 0 (all zero without them).
            let end_u = m.vertices[ex(i, 0) as usize].uv[0];
            let c = m.push(centre, outward);
            m.vertices[c as usize].uv = [end_u, 0.0];
            let base = m.vertices.len() as u32;
            for (j, &p) in ring.iter().enumerate() {
                let k = m.push(p, outward);
                m.vertices[k as usize].uv = m.vertices[ex(i, j) as usize].uv;
            }
            for j in 0..n as u32 {
                let (p, q) = (base + j, base + (j + 1) % n as u32);
                // The outline runs counter-clockwise seen from +tangent.
                if i == 0 {
                    m.indices.extend([c, q, p]);
                } else {
                    m.indices.extend([c, p, q]);
                }
            }
        }
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Closed, wound outward, unit normals agreeing with their faces.
    fn assert_solid(m: &Mesh, what: &str) {
        assert!(m.triangle_count() > 0, "{what}: empty");
        assert_eq!(m.degenerate_triangles(), 0, "{what}: degenerate triangles");
        assert_eq!(m.open_edges(), 0, "{what}: not watertight");
        assert!(m.signed_volume() > 0.0, "{what}: inside out (volume {})", m.signed_volume());
        assert!(m.max_normal_length_error() < 1e-5, "{what}: normals not unit length");
        assert!(m.min_normal_agreement() > 0.0, "{what}: a normal points into the surface ({})", m.min_normal_agreement());
        assert!(m.vertices.iter().all(|v| v.position.iter().chain(&v.normal).all(|c| c.is_finite())), "{what}: not finite");
    }

    fn close(a: Vec3, b: Vec3, tol: f64) -> bool {
        (a - b).length() < tol
    }

    #[test]
    fn cuboid_is_a_closed_box_of_the_given_size() {
        let size = Vec3::new(2.0, 1.0, 0.5);
        let m = cuboid(size);
        assert_solid(&m, "cuboid");
        assert!((m.signed_volume() - 1.0).abs() < 1e-6);
        assert!(close(m.bounds().0, size * -0.5, 1e-6) && close(m.bounds().1, size * 0.5, 1e-6));
        assert_eq!(m.min_normal_agreement(), 1.0, "flat shaded");
    }

    #[test]
    fn tube_runs_between_its_end_points() {
        let (a, b, r) = (Vec3::new(0.2, -0.3, 0.1), Vec3::new(-0.4, 0.5, 0.9), 0.015);
        let m = tube(a, b, r, 16);
        assert_solid(&m, "tube");
        // Volume of a 16-gon prism: n/2 r^2 sin(2 pi/n) L.
        let len = (b - a).length();
        let expected = 8.0 * r * r * (TAU / 16.0).sin() * len;
        assert!((m.signed_volume() - expected).abs() < 1e-3 * expected, "{} vs {expected}", m.signed_volume());
        // Every vertex within r of the segment, and the side normals radial
        // (perpendicular to the axis, pointing away from it).
        let dir = (b - a) / len;
        for v in &m.vertices {
            let p = vec3(v.position) - a;
            let along = p.dot(dir);
            assert!((-1e-6..=len + 1e-6).contains(&along));
            let radial = p - dir * along;
            assert!(radial.length() <= r + 1e-6);
            let n = vec3(v.normal);
            if radial.length() > 0.99 * r && n.dot(dir).abs() < 0.5 {
                assert!(n.dot(dir).abs() < 1e-5 && n.dot(radial) > 0.0);
            }
        }
        // Caps face along the axis, out of each end.
        assert!(m.vertices.iter().any(|v| close(vec3(v.normal), dir, 1e-6)));
        assert!(m.vertices.iter().any(|v| close(vec3(v.normal), -dir, 1e-6)));
        // Any direction, including straight down and zero length.
        assert_solid(&tube(Vec3::Z, Vec3::ZERO, 0.1, 8), "downward tube");
        assert_eq!(tube(Vec3::Z, Vec3::Z, 0.1, 8).triangle_count(), 0);
    }

    #[test]
    fn sphere_normals_point_away_from_its_centre() {
        let m = sphere(0.5, 24);
        assert_solid(&m, "sphere");
        let ideal = 4.0 / 3.0 * PI * 0.125;
        assert!((m.signed_volume() - ideal).abs() < 0.05 * ideal);
        for v in &m.vertices {
            let p = vec3(v.position);
            assert!((p.length() - 0.5).abs() < 1e-6);
            assert!(vec3(v.normal).dot(p / 0.5) > 0.99, "smooth, radial");
        }
    }

    #[test]
    fn lathe_creases_corners_and_smooths_curves() {
        // A cylinder: four corners at 90 deg, all creased.
        let m = lathe(&[[0.0, 0.0], [1.0, 0.0], [1.0, 2.0], [0.0, 2.0]], 32, false);
        assert_solid(&m, "lathe cylinder");
        assert!(m.min_normal_agreement() > 0.99, "creased corners: only the 32-gon's facets bend");
        for v in &m.vertices {
            let n = vec3(v.normal);
            assert!(n.z.abs() < 1e-6 || (n.z.abs() - 1.0).abs() < 1e-6, "flat caps, straight sides: {n:?}");
        }
        // A cone (frustum) with a gentle bend: normals averaged across it.
        let bend = lathe(&[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.9, 2.0], [0.0, 2.0]], 32, false);
        assert_solid(&bend, "lathe with a bend");
        // Both rings at the bend (one ending the lower segment, one
        // starting the upper) carry the same tilted, averaged normal.
        let tilts: Vec<f32> = bend.vertices.iter().filter(|v| (v.position[2] - 1.0).abs() < 1e-6).map(|v| v.normal[2]).collect();
        assert_eq!(tilts.len(), 64);
        assert!(tilts.iter().all(|&nz| (nz - tilts[0]).abs() < 1e-6 && nz > 0.04 && nz < 0.06), "{tilts:?}");
        // Profile given clockwise: inside out, which the volume reveals.
        let inverted = lathe(&[[0.0, 2.0], [1.0, 2.0], [1.0, 0.0], [0.0, 0.0]], 16, false);
        assert!(inverted.signed_volume() < 0.0);
    }

    #[test]
    fn lathe_uv_go_round_once_and_along_the_profile() {
        let m = lathe_uv(&[[0.0, 0.0], [1.0, 0.0], [1.0, 2.0], [0.0, 2.0]], 16, false);
        assert!(lathe(&[[0.0, 0.0], [1.0, 0.0], [1.0, 2.0], [0.0, 2.0]], 16, false).vertices.iter().all(|v| v.uv == [0.0; 2]), "plain lathe: no uv");
        let (lo, hi) = m.vertices.iter().fold(([f32::MAX; 2], [f32::MIN; 2]), |(lo, hi), v| {
            ([lo[0].min(v.uv[0]), lo[1].min(v.uv[1])], [hi[0].max(v.uv[0]), hi[1].max(v.uv[1])])
        });
        assert_eq!((lo[0], hi[0]), (0.0, 1.0), "u: one turn, the seam doubled");
        assert_eq!(lo[1], 0.0);
        assert!((hi[1] - 4.0).abs() < 1e-6, "v: the profile's length, 1 + 2 + 1 m: {}", hi[1]);
        // No triangle wraps back across the seam: u spans one segment.
        for t in m.indices.as_chunks::<3>().0 {
            let us: Vec<f32> = t.iter().map(|&k| m.vertices[k as usize].uv[0]).collect();
            let (a, b) = us.iter().fold((f32::MAX, f32::MIN), |(a, b), &u| (a.min(u), b.max(u)));
            assert!(b - a <= 1.0 / 16.0 + 1e-6 || a == 0.5 || b == 0.5, "triangle across the seam: {us:?}");
        }
    }

    #[test]
    fn loft_uv_are_metres_along_the_spine_and_round_the_outline() {
        // A 2 x 1 box section from x = 0 to 3: v runs -3 .. 3 round it.
        let section = |x: f64| LoftSection { center: Vec3::new(x, 0.0, 0.0), outline: vec![[-1.0, -0.5], [1.0, -0.5], [1.0, 0.5], [-1.0, 0.5]] };
        let m = loft_uv(&[section(0.0), section(3.0)], true);
        assert!(loft(&[section(0.0), section(3.0)], true).vertices.iter().all(|v| v.uv == [0.0; 2]), "plain loft: no uv");
        assert_solid(&m, "box loft");
        let us: Vec<f32> = m.vertices.iter().map(|v| v.uv[0]).collect();
        assert!(us.iter().all(|&u| u == 0.0 || u == 3.0), "{us:?}");
        let vs: Vec<f32> = m.vertices.iter().map(|v| v.uv[1]).collect();
        let (lo, hi) = vs.iter().fold((f32::MAX, f32::MIN), |(a, b), &v| (a.min(v), b.max(v)));
        assert!((lo + 3.0).abs() < 1e-6 && (hi - 3.0).abs() < 1e-6, "{lo} .. {hi}");
        // Halfway round from the seam (point 0, (-1, -0.5)) is point 2,
        // (1, 0.5): v = 0 there.
        let p2 = m.vertices.iter().find(|v| v.position == [0.0, 1.0, 0.5]).unwrap();
        assert!(p2.uv[1].abs() < 1e-6, "{:?}", p2.uv);
    }

    fn tire() -> TireShape {
        // A 13 in Formula Ford front: 0.27 m radius, 6 in rim, 0.165 wide.
        TireShape { outer_radius: 0.27, rim_radius: 0.165, width: 0.165 }
    }

    #[test]
    fn tire_is_a_closed_ring_about_the_spin_axis() {
        let t = tire();
        let m = t.mesh(48);
        assert_solid(&m, "tire");
        let (lo, hi) = m.bounds();
        // 48-gon: the tread's flats sit cos(pi/48) inside the true radius.
        let polygon = (PI / 48.0).cos();
        for (got, want) in [(hi.x, t.outer_radius), (hi.z, t.outer_radius), (-lo.x, t.outer_radius), (-lo.z, t.outer_radius)] {
            assert!(got <= want + 1e-6 && got >= want * polygon - 1e-6, "{got} vs {want}");
        }
        assert!((hi.y - 0.5 * t.width).abs() < 1e-6 && (lo.y + 0.5 * t.width).abs() < 1e-6, "width along the axis");
        // A hole through the middle for the wheel: nothing inside the rim.
        for v in &m.vertices {
            let r = f64::from(v.position[0]).hypot(f64::from(v.position[2]));
            assert!(r >= t.rim_radius - 1e-6 && r <= t.outer_radius + 1e-6);
        }
        // Volume between a ring of the section's area: Pappus, roughly.
        let ideal = PI * (t.outer_radius.powi(2) - t.rim_radius.powi(2)) * t.width;
        assert!(m.signed_volume() > 0.75 * ideal && m.signed_volume() < ideal, "{} vs {ideal}", m.signed_volume());
        // Tread normals point away from the axis, sidewalls away from the
        // centre plane: every normal leaves the section's middle.
        let mid = 0.5 * (t.outer_radius + t.rim_radius);
        for v in &m.vertices {
            let (x, y, z) = (f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2]));
            let r = x.hypot(z);
            let n = vec3(v.normal);
            let radial = Vec3::new(x / r, 0.0, z / r);
            let out = radial * (r - mid) + Vec3::Y * y;
            assert!(n.dot(out) > 0.0, "inward normal at r {r} y {y}");
        }
    }

    #[test]
    fn loft_skins_sections_into_a_closed_smooth_body() {
        // A tapering pod along +x, with a bend in the spine.
        let sections: Vec<LoftSection> = (0..6)
            .map(|i| {
                let x = 0.3 * f64::from(i);
                let s = 1.0 - 0.1 * f64::from(i);
                LoftSection { center: Vec3::new(x, 0.0, 0.05 * x * x), outline: superellipse(0.3 * s, 0.2 * s, 3.0, 20) }
            })
            .collect();
        let m = loft(&sections, true);
        assert_solid(&m, "loft");
        let (lo, hi) = m.bounds();
        assert!((lo.x - 0.0).abs() < 0.02 && (hi.x - 1.5).abs() < 0.02, "{lo:?} {hi:?}");
        assert!((hi.y - 0.3).abs() < 1e-6 && (lo.y + 0.3).abs() < 1e-6, "widest at the first section");
        // Smooth: neighbouring side normals differ by well under the crease.
        assert!(m.min_normal_agreement() > 0.8, "{}", m.min_normal_agreement());
        // Outline given clockwise: reversed, still outward.
        let cw: Vec<LoftSection> =
            sections.iter().map(|s| LoftSection { center: s.center, outline: s.outline.iter().rev().copied().collect() }).collect();
        let m2 = loft(&cw, true);
        assert_solid(&m2, "clockwise loft");
        assert!((m2.signed_volume() - m.signed_volume()).abs() < 1e-6);
        // Without caps it is an open tube: the end rings are the open edges.
        assert_eq!(loft(&sections, false).open_edges(), 2 * 20);
        // One triangle wound the wrong way: each of its edges now runs
        // twice the same way.
        let mut flipped = m.clone();
        flipped.indices.swap(0, 1);
        assert_eq!(flipped.open_edges(), 6);
        // Two closed parts touching along a cap still count as closed.
        let mut pair = tube(Vec3::ZERO, Vec3::Z, 0.1, 8);
        pair.append(&tube(Vec3::Z, Vec3::new(0.0, 0.0, 2.0), 0.1, 8));
        assert_eq!(pair.open_edges(), 0);
    }

    #[test]
    fn superellipse_hits_its_half_widths() {
        let o = superellipse(0.4, 0.25, 4.0, 16);
        assert_eq!(o.len(), 16);
        assert!((o[0][0] - 0.4).abs() < 1e-12 && o[0][1].abs() < 1e-12);
        assert!(o[4][0].abs() < 1e-6 && (o[4][1] - 0.25).abs() < 1e-12);
    }

    #[test]
    fn transforms_keep_meshes_solid() {
        let base = TireShape { outer_radius: 0.3, rim_radius: 0.2, width: 0.25 }.mesh(24);
        let q = Quat::from_axis_angle(Vec3::new(0.3, 1.0, 0.2).try_normalize().unwrap(), 0.8);
        let moved = base.clone().transformed(q, Vec3::new(5.0, -2.0, 1.0));
        assert_solid(&moved, "rotated tire");
        assert!((moved.signed_volume() - base.signed_volume()).abs() < 1e-6);
        let stretched = cuboid(Vec3::new(1.0, 1.0, 1.0)).scaled(Vec3::new(2.0, 0.5, 3.0));
        assert_solid(&stretched, "stretched box");
        assert!((stretched.signed_volume() - 3.0).abs() < 1e-6);
        let squashed = sphere(1.0, 16).scaled(Vec3::new(1.0, 1.0, 0.2));
        assert_solid(&squashed, "squashed sphere");
        let mut both = cuboid(Vec3::new(1.0, 1.0, 1.0));
        both.append(&sphere(0.2, 12).transformed(Quat::IDENTITY, Vec3::new(3.0, 0.0, 0.0)));
        assert_solid(&both, "two parts");
        assert_eq!(both.with_color([0.5; 3]).vertices[0].color, [0.5; 3]);
    }
}
