//! Circuit scenery for the renderer: meshes for what `apex_track::scenery`
//! places around a track (barriers, buildings, grandstands, the pits, the
//! start gantry, marshal posts, braking boards, trees), and the start
//! lights, which change from frame to frame.
//!
//! Everything that never moves is baked into static meshes, batched by
//! material and by 120 m square patches, so the renderer culls a patch at
//! a time (per view on triple screens) and draws each batch in one call.
//! Trees come in three levels of detail per patch: several lumpy clumps
//! with a trunk up close, one lump further out, a coarse one in the
//! distance (each patch switches as a whole at its distance range; finer
//! level-of-detail work is APE-59).

use apex_core::math::{Quat, Vec3};
use apex_render::mesh::{Mesh, cuboid, lathe, sphere, tube};
use apex_render::{Camera, Detail, Material, MeshId, MeshInstance, MeshVertex, StaticMesh};
use apex_track::Track;
use apex_track::scenery::{Barrier, BarrierKind, Block, BrakeBoard, Building, Gantry, Pits, Placement, Scenery, Tree};
use std::collections::HashMap;
use std::f64::consts::TAU;

/// Side of the square patches static scenery is batched in [m].
const PATCH: f64 = 120.0;
/// Trees: the detailed level up to this far from a patch's centre, the
/// single lump up to the next, the coarse one beyond [m].
const TREE_NEAR: f64 = 230.0;
const TREE_FAR: f64 = 700.0;
/// Tyre walls as stacks up to this far, a plain band beyond [m].
const TYRE_NEAR: f64 = 260.0;

/// How a batch is shaded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum Look {
    /// Vertex colours on a rough dielectric: concrete, buildings, tyres,
    /// boards, seats, bark.
    Matte,
    /// Galvanised steel: guard rails, posts, the gantry's frame.
    Steel,
    /// Leaves.
    Foliage,
    /// Chain-link fabric (see-through, no shadow).
    Fence,
    /// The pit lane's asphalt.
    Asphalt,
}

impl Look {
    fn material(self) -> Material {
        match self {
            Look::Matte => Material::glossy([1.0; 3], 0.85),
            Look::Steel => Material::metal([0.56, 0.57, 0.58], 0.45),
            Look::Foliage => Material::glossy([1.0; 3], 0.8).with_detail(Detail::Foliage),
            Look::Fence => Material::metal([0.5, 0.52, 0.54], 0.45).with_detail(Detail::Fence),
            Look::Asphalt => Material::glossy([1.0; 3], 0.8).with_detail(Detail::Asphalt),
        }
    }

    fn casts_shadows(self) -> bool {
        !matches!(self, Look::Fence | Look::Asphalt)
    }
}

/// A level of detail: drawn over this range of camera distance [m].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum Range {
    All,
    Near,
    Mid,
    Far,
    /// Tyre walls: stacks near, a band far.
    TyreNear,
    TyreFar,
}

impl Range {
    fn metres(self) -> [f64; 2] {
        match self {
            Range::All => [0.0, f64::INFINITY],
            Range::Near => [0.0, TREE_NEAR],
            Range::Mid => [TREE_NEAR, TREE_FAR],
            Range::Far => [TREE_FAR, f64::INFINITY],
            Range::TyreNear => [0.0, TYRE_NEAR],
            Range::TyreFar => [TYRE_NEAR, f64::INFINITY],
        }
    }
}

/// Geometry gathered per (look, patch, range), in the track frame.
#[derive(Default)]
struct Batches {
    map: HashMap<(Look, i64, i64, Range), Mesh>,
}

impl Batches {
    /// Adds `mesh` (track-frame coordinates) to the patch holding `at`.
    fn add(&mut self, look: Look, range: Range, at: Vec3, mesh: &Mesh) {
        let key = (look, (at.x / PATCH).floor() as i64, (at.y / PATCH).floor() as i64, range);
        self.map.entry(key).or_default().append(mesh);
    }

    fn into_static(self) -> Vec<StaticMesh> {
        let mut keys: Vec<_> = self.map.keys().copied().collect();
        keys.sort_by_key(|k| (k.1, k.2, k.0 as u8, k.3 as u8));
        let mut map = self.map;
        keys.into_iter()
            .filter_map(|key| {
                let mesh = map.remove(&key)?;
                if mesh.indices.is_empty() {
                    return None;
                }
                let (look, px, py, range) = key;
                let origin = Vec3::new((px as f64 + 0.5) * PATCH, (py as f64 + 0.5) * PATCH, 0.0);
                let vertices = mesh
                    .vertices
                    .iter()
                    .map(|v| MeshVertex {
                        position: [
                            (f64::from(v.position[0]) - origin.x) as f32,
                            (f64::from(v.position[1]) - origin.y) as f32,
                            v.position[2],
                        ],
                        ..*v
                    })
                    .collect();
                Some(StaticMesh {
                    origin,
                    vertices,
                    indices: mesh.indices,
                    material: look.material(),
                    draw_range: range.metres(),
                    cast_shadows: look.casts_shadows(),
                })
            })
            .collect()
    }
}

/// The scenery as the renderer takes it.
pub struct SceneryMeshes {
    /// Upload once with `Renderer::add_static_mesh`.
    pub statics: Vec<StaticMesh>,
    /// The start lights: where each lamp is and which way it faces.
    pub lamps: Vec<Lamp>,
    pub scenery: Scenery,
    /// Triangles in the statics (all levels of detail).
    pub triangles: usize,
}

/// One start light.
#[derive(Debug, Clone, Copy)]
pub struct Lamp {
    pub position: Vec3,
    pub orientation: Quat,
    /// Which column (0..5, left to right as the grid sees them); green
    /// lamps are column 5.
    pub column: usize,
    pub green: bool,
}

impl Lamp {
    /// Whether this lamp is on.
    pub fn lit(&self, lights: StartLights) -> bool {
        if self.green { lights.green } else { self.column < lights.reds }
    }
}

/// What the start lights show.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct StartLights {
    /// Red columns lit, 0..=5, from the left.
    pub reds: usize,
    pub green: bool,
}

impl StartLights {
    /// The start sequence at `t` seconds after it began: a red column
    /// more every second, all five held for 1.5 s, then out (the start).
    pub fn sequence(t: f64) -> Self {
        if t < 0.0 {
            return Self::default();
        }
        let reds = ((t / 1.0).floor() as usize + 1).min(5);
        if t >= 5.5 { Self::default() } else { Self { reds, green: false } }
    }
}

impl SceneryMeshes {
    /// Builds the meshes for `scenery` around `track`.
    pub fn build(track: &Track, scenery: Scenery) -> Self {
        let mut b = Batches::default();
        for barrier in &scenery.barriers {
            add_barrier(&mut b, barrier);
        }
        for building in &scenery.buildings {
            add_building(&mut b, building);
        }
        for stand in &scenery.grandstands {
            add_grandstand(&mut b, stand);
        }
        if let Some(p) = &scenery.pits {
            add_pits(&mut b, p);
        }
        let mut lamps = Vec::new();
        if let Some(g) = &scenery.gantry {
            lamps = add_gantry(&mut b, g, track);
        }
        for m in &scenery.marshal_posts {
            add_marshal_post(&mut b, m);
        }
        for board in &scenery.brake_boards {
            add_brake_board(&mut b, board);
        }
        for tree in &scenery.trees {
            add_tree(&mut b, tree);
        }
        let statics = b.into_static();
        let triangles = statics.iter().map(|m| m.indices.len() / 3).sum();
        Self { statics, lamps, scenery, triangles }
    }

    /// The lamp mesh (a lens facing +x), for `Renderer::add_mesh`.
    pub fn lamp_mesh() -> Mesh {
        tube(Vec3::ZERO, Vec3::new(0.05, 0.0, 0.0), 0.11, 12)
    }

    /// The start lights as mesh instances.
    pub fn light_instances(&self, lamp: MeshId, lights: StartLights, out: &mut Vec<MeshInstance>) {
        for l in &self.lamps {
            let lit = l.lit(lights);
            let material = match (lit, l.green) {
                // Bright; lamps keep their colour through the tone curve
                // however bright (APE-99).
                (true, false) => Material::emissive([1.6, 0.02, 0.005]),
                (true, true) => Material::emissive([0.02, 1.2, 0.08]),
                (false, false) => Material::glossy([0.06, 0.008, 0.006], 0.25),
                (false, true) => Material::glossy([0.006, 0.04, 0.01], 0.25),
            };
            out.push(MeshInstance::new(lamp, l.position, l.orientation, material));
        }
    }

    /// Cameras for the preview's scenery shots: (name, camera).
    pub fn cameras(&self, track: &Track, fov: f64) -> Vec<(&'static str, Camera)> {
        let mut out = Vec::new();
        let look = |from: Vec3, at: Vec3| {
            let d = at - from;
            Camera {
                position: from,
                orientation: Quat::from_axis_angle(Vec3::Z, d.y.atan2(d.x)) * Quat::from_axis_angle(Vec3::Y, -d.z.atan2(d.x.hypot(d.y))),
                vertical_fov: fov,
            }
        };
        let st = track.stations();
        // From the grid at the lights.
        if let Some(g) = &self.scenery.gantry {
            let (x, y, _) = track.start_position();
            let z = apex_track::scenery::ground_height(track, x, y);
            out.push(("preview_scenery_gantry.png", look(Vec3::new(x, y, z + 1.0), g.centre + Vec3::Z * (g.clearance + 0.5))));
        }
        // The pits from across the straight, above the barrier.
        if let Some(p) = &self.scenery.pits {
            let mid = p.lane[p.lane.len() / 2];
            let s = st[track.locate(mid[0], None).index];
            let across = s.left * -p.side.sign();
            let from = s.centre + across * (s.half_width + 6.0) - s.tangent * 45.0 + Vec3::Z * 6.0;
            out.push(("preview_scenery_pits.png", look(from, mid[1] + Vec3::Z * 2.0)));
        }
        // A tight bend's barriers from the verge before it.
        if let Some(tyres) = self.scenery.barriers.iter().filter(|b| b.kind == BarrierKind::TyreWall).max_by_key(|b| b.points.len()) {
            let at = tyres.points[tyres.points.len() / 2];
            let loc = track.locate(at, None);
            let back = st[(loc.index + st.len() - 60) % st.len()];
            let from = back.centre + Vec3::Z * 1.6;
            out.push(("preview_scenery_bend.png", look(from, at + Vec3::Z * 0.8)));
        }
        // The circuit from high above the start, along the straight.
        let s0 = st[0];
        let from = s0.centre - s0.tangent * 120.0 + Vec3::Z * 70.0;
        out.push(("preview_scenery_overview.png", look(from, s0.centre + s0.tangent * 250.0)));
        out
    }
}

// ---------------------------------------------------------------------------
// Shapes.

/// A closed solid swept along a polyline: `profile` is a closed polygon,
/// counter-clockwise in (across, up) as seen from ahead (across = to the
/// left of the path, up = +z, kept vertical), each of its edges coloured
/// by `color(edge)`. Flat-shaded across the profile, smooth along the
/// path; the ends are capped.
fn sweep(path: &[Vec3], profile: &[[f64; 2]], color: &dyn Fn(usize) -> [f32; 3]) -> Mesh {
    let mut m = Mesh::new();
    if path.len() < 2 || profile.len() < 3 {
        return m;
    }
    let dirs: Vec<Vec3> = (0..path.len())
        .map(|i| {
            let a = path[i.saturating_sub(1)];
            let b = path[(i + 1).min(path.len() - 1)];
            Vec3::new(b.x - a.x, b.y - a.y, 0.0).try_normalize().unwrap_or(Vec3::X)
        })
        .collect();
    let lefts: Vec<Vec3> = dirs.iter().map(|d| Vec3::Z.cross(*d)).collect();
    let at = |i: usize, p: [f64; 2]| path[i] + lefts[i] * p[0] + Vec3::Z * p[1];
    let n = profile.len();
    for k in 0..n {
        let (p, q) = (profile[k], profile[(k + 1) % n]);
        let (dl, du) = (q[0] - p[0], q[1] - p[1]);
        let len = dl.hypot(du);
        if len < 1e-9 {
            continue;
        }
        let (nl, nu) = (du / len, -dl / len);
        let c = color(k);
        let base = m.vertices.len() as u32;
        for (i, left) in lefts.iter().enumerate() {
            let normal = *left * nl + Vec3::Z * nu;
            for pt in [p, q] {
                push(&mut m, at(i, pt), normal, c);
            }
        }
        for i in 0..path.len() as u32 - 1 {
            let (a0, a1, b0, b1) = (base + 2 * i, base + 2 * i + 1, base + 2 * i + 2, base + 2 * i + 3);
            m.indices.extend([a0, a1, b1, a0, b1, b0]);
        }
    }
    // Caps.
    let tris = triangulate(profile);
    for (end, i, sign) in [(false, 0, -1.0), (true, path.len() - 1, 1.0)] {
        let base = m.vertices.len() as u32;
        let normal = dirs[i] * sign;
        for &p in profile {
            push(&mut m, at(i, p), normal, color(0));
        }
        for t in &tris {
            let t = t.map(|k| base + k as u32);
            m.indices.extend(if end { [t[0], t[1], t[2]] } else { [t[0], t[2], t[1]] });
        }
    }
    m
}

fn push(m: &mut Mesh, p: Vec3, n: Vec3, color: [f32; 3]) {
    m.vertices.push(MeshVertex { position: f32x3(p), normal: f32x3(n), color, uv: [0.0; 2] });
}

fn f32x3(v: Vec3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

/// Ear-clipping triangulation of a simple counter-clockwise polygon.
fn triangulate(poly: &[[f64; 2]]) -> Vec<[usize; 3]> {
    let mut idx: Vec<usize> = (0..poly.len()).collect();
    let mut out = Vec::new();
    let cross = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    let mut guard = 0;
    while idx.len() > 3 && guard < 10 * poly.len() * poly.len() {
        guard += 1;
        let n = idx.len();
        let mut clipped = false;
        for k in 0..n {
            let (i0, i1, i2) = (idx[(k + n - 1) % n], idx[k], idx[(k + 1) % n]);
            let (a, b, c) = (poly[i0], poly[i1], poly[i2]);
            if cross(a, b, c) <= 1e-12 {
                continue; // reflex or flat
            }
            let inside = idx.iter().any(|&j| {
                j != i0 && j != i1 && j != i2 && {
                    let p = poly[j];
                    cross(a, b, p) >= -1e-12 && cross(b, c, p) >= -1e-12 && cross(c, a, p) >= -1e-12
                }
            });
            if inside {
                continue;
            }
            out.push([i0, i1, i2]);
            idx.remove(k);
            clipped = true;
            break;
        }
        if !clipped {
            // Not simple (or all flat): fan the rest.
            break;
        }
    }
    for k in 1..idx.len().saturating_sub(1) {
        out.push([idx[0], idx[k], idx[k + 1]]);
    }
    out
}

/// A box posed in the track frame: centre, yaw about z, size (x along
/// the yaw's direction).
fn block(centre: Vec3, yaw: f64, size: Vec3, color: [f32; 3]) -> Mesh {
    cuboid(size).with_color(color).transformed(Quat::from_axis_angle(Vec3::Z, yaw), centre)
}

fn yaw_of(v: Vec3) -> f64 {
    v.y.atan2(v.x)
}

/// Random 0..1 from a seed and a salt.
fn rand(seed: u32, salt: u32) -> f64 {
    let mut h = u64::from(seed).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ u64::from(salt).wrapping_mul(0xC2B2_AE3D_27D4_EB4F);
    h ^= h >> 29;
    h = h.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    h ^= h >> 32;
    (h & 0xFFFFFF) as f64 / f64::from(0x1000000)
}

const CONCRETE: [f32; 3] = [0.36, 0.355, 0.33];
const TYRE: [f32; 3] = [0.018, 0.018, 0.02];
const WHITE: [f32; 3] = [0.62, 0.62, 0.6];
const DARK: [f32; 3] = [0.03, 0.03, 0.035];

// ---------------------------------------------------------------------------
// Barriers.

fn length_of(points: &[Vec3]) -> f64 {
    points.windows(2).map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y)).sum()
}

/// Points every `step` along a polyline (and its end), with the direction
/// there.
fn along(points: &[Vec3], step: f64, offset: f64) -> Vec<(Vec3, Vec3)> {
    let mut out = Vec::new();
    let mut next = offset;
    let mut walked = 0.0;
    for w in points.windows(2) {
        let d = Vec3::new(w[1].x - w[0].x, w[1].y - w[0].y, 0.0);
        let len = d.length();
        if len < 1e-9 {
            continue;
        }
        let dir = d * (1.0 / len);
        while next <= walked + len {
            let t = (next - walked) / len;
            out.push((w[0] + (w[1] - w[0]) * t, dir));
            next += step;
        }
        walked += len;
    }
    out
}

/// Lifted by `dz`.
fn raised(points: &[Vec3], dz: f64) -> Vec<Vec3> {
    points.iter().map(|p| *p + Vec3::Z * dz).collect()
}

fn add_barrier(b: &mut Batches, barrier: &Barrier) {
    let pts = &barrier.points;
    if pts.len() < 2 || length_of(pts) < 0.5 {
        return;
    }
    // Long barriers go in pieces, so each lands in its own patch.
    let mut start = 0;
    while start + 1 < pts.len() {
        let mut end = start + 1;
        let mut len = 0.0;
        while end + 1 < pts.len() && len < 0.5 * PATCH {
            len += (pts[end].x - pts[end - 1].x).hypot(pts[end].y - pts[end - 1].y);
            end += 1;
        }
        let piece = &pts[start..=end];
        add_barrier_piece(b, barrier.kind, piece, start == 0);
        start = end;
    }
}

fn add_barrier_piece(b: &mut Batches, kind: BarrierKind, pts: &[Vec3], first: bool) {
    let at = pts[pts.len() / 2];
    let skip_first = usize::from(!first);
    match kind {
        BarrierKind::GuardRail => {
            // Two W-section steel beams on posts every 2 m.
            let beam: Vec<[f64; 2]> = vec![
                [-0.03, 0.0], [0.0, 0.0], [0.035, 0.06], [0.035, 0.1], [0.0, 0.16], [0.035, 0.22], [0.035, 0.26], [0.0, 0.32],
                [-0.03, 0.32], [-0.03, 0.0],
            ];
            let beam: Vec<[f64; 2]> = beam[..beam.len() - 1].to_vec();
            let steel = |_: usize| [1.0f32; 3];
            for z in [0.3, 0.62] {
                b.add(Look::Steel, Range::All, at, &sweep(&raised(pts, z), &beam, &steel));
            }
            for (p, d) in along(pts, 2.0, 0.0).into_iter().skip(skip_first) {
                let post = block(p - Vec3::Z * 0.3 + Vec3::Z * 0.55, yaw_of(d), Vec3::new(0.1, 0.15, 1.1), [1.0; 3]);
                b.add(Look::Steel, Range::All, at, &post);
            }
        }
        BarrierKind::TyreWall => {
            // Stacks of four tyres in two rows, near; a dark band far.
            let mut profile = vec![[0.0, -0.05]];
            for k in 0..4 {
                let z = 0.24 * f64::from(k);
                profile.extend([[0.27, z], [0.3, z + 0.06], [0.3, z + 0.18], [0.27, z + 0.24]]);
            }
            profile.push([0.0, 0.96]);
            let stack = lathe(&profile, 9, false);
            for (k, (p, d)) in along(pts, 0.62, 0.0).into_iter().enumerate().skip(skip_first) {
                let left = Vec3::Z.cross(d);
                for row in [-0.31, 0.31] {
                    let shade = if (k + usize::from(row > 0.0)) % 7 == 0 { [0.03f32, 0.03, 0.032] } else { TYRE };
                    let s = stack.clone().with_color(shade).transformed(Quat::from_axis_angle(Vec3::Z, 0.37 * k as f64), p + left * row - Vec3::Z * 0.05);
                    b.add(Look::Matte, Range::TyreNear, at, &s);
                }
            }
            let band = [[-0.62, -0.05], [0.62, -0.05], [0.62, 0.9], [0.55, 0.96], [-0.55, 0.96], [-0.62, 0.9]];
            b.add(Look::Matte, Range::TyreFar, at, &sweep(pts, &band, &|_| TYRE));
        }
        BarrierKind::Wall | BarrierKind::PitWall => {
            let wall = [[-0.15, -0.3], [0.15, -0.3], [0.15, 1.0], [0.1, 1.1], [-0.1, 1.1], [-0.15, 1.0]];
            b.add(Look::Matte, Range::All, at, &sweep(pts, &wall, &|_| CONCRETE));
            if kind == BarrierKind::PitWall {
                add_fence(b, at, &raised(pts, 1.1), 2.0, first);
            }
        }
        BarrierKind::CatchFence => add_fence(b, at, pts, 3.5, first),
        BarrierKind::Fence => {
            for (p, d) in along(pts, 3.0, 0.0).into_iter().skip(skip_first) {
                b.add(Look::Matte, Range::All, at, &block(p + Vec3::Z * 0.7, yaw_of(d), Vec3::new(0.1, 0.1, 1.7), [0.2, 0.19, 0.17]));
            }
            add_fabric(b, at, pts, 0.05, 1.5);
        }
    }
}

/// A debris fence `height` tall on `pts`: posts every 4 m, a top rail and
/// the chain-link fabric.
fn add_fence(b: &mut Batches, at: Vec3, pts: &[Vec3], height: f64, first: bool) {
    for (p, _) in along(pts, 4.0, 0.0).into_iter().skip(usize::from(!first)) {
        b.add(Look::Steel, Range::All, at, &tube(p - Vec3::Z * 0.3, p + Vec3::Z * height, 0.045, 6));
    }
    let rail = [[-0.025, -0.025], [0.025, -0.025], [0.025, 0.025], [-0.025, 0.025]];
    b.add(Look::Steel, Range::All, at, &sweep(&raised(pts, height - 0.03), &rail, &|_| [1.0; 3]));
    add_fabric(b, at, pts, 0.0, height - 0.05);
}

/// Fence fabric from `z0` to `z1` above a polyline: one strip of quads,
/// uv = (distance along, height) [m] for the shader's diamond mesh.
fn add_fabric(b: &mut Batches, at: Vec3, pts: &[Vec3], z0: f64, z1: f64) {
    let mut m = Mesh::new();
    let mut s = 0.0;
    for (i, p) in pts.iter().enumerate() {
        if i > 0 {
            s += (p.x - pts[i - 1].x).hypot(p.y - pts[i - 1].y);
        }
        let a = pts[i.saturating_sub(1)];
        let c = pts[(i + 1).min(pts.len() - 1)];
        let d = Vec3::new(c.x - a.x, c.y - a.y, 0.0).try_normalize().unwrap_or(Vec3::X);
        let n = Vec3::Z.cross(d);
        for z in [z0, z1] {
            m.vertices.push(MeshVertex { position: f32x3(*p + Vec3::Z * z), normal: f32x3(n), color: [1.0; 3], uv: [s as f32, z as f32] });
        }
    }
    for i in 0..pts.len() as u32 - 1 {
        let (a0, a1, b0, b1) = (2 * i, 2 * i + 1, 2 * i + 2, 2 * i + 3);
        m.indices.extend([a0, b0, b1, a0, b1, a1]);
    }
    b.add(Look::Fence, Range::All, at, &m);
}

// ---------------------------------------------------------------------------
// Buildings.

/// A closed prism over a counter-clockwise footprint from `z0` to `z1`:
/// walls `wall`, the roof `roof`.
fn prism(footprint: &[[f64; 2]], z0: f64, z1: f64, wall: [f32; 3], roof: [f32; 3]) -> Mesh {
    let mut m = Mesh::new();
    let n = footprint.len();
    for k in 0..n {
        let (a, c) = (footprint[k], footprint[(k + 1) % n]);
        let (dx, dy) = (c[0] - a[0], c[1] - a[1]);
        let len = dx.hypot(dy);
        if len < 1e-6 {
            continue;
        }
        let normal = Vec3::new(dy / len, -dx / len, 0.0);
        let base = m.vertices.len() as u32;
        for (x, y, z) in [(a[0], a[1], z0), (c[0], c[1], z0), (c[0], c[1], z1), (a[0], a[1], z1)] {
            push(&mut m, Vec3::new(x, y, z), normal, wall);
        }
        m.indices.extend([0, 1, 2, 0, 2, 3].map(|i| base + i));
    }
    let tris = triangulate(footprint);
    for (z, up, col) in [(z1, true, roof), (z0, false, roof)] {
        let base = m.vertices.len() as u32;
        for p in footprint {
            push(&mut m, Vec3::new(p[0], p[1], z), if up { Vec3::Z } else { -Vec3::Z }, col);
        }
        for t in &tris {
            let t = t.map(|k| base + k as u32);
            m.indices.extend(if up { t } else { [t[0], t[2], t[1]] });
        }
    }
    m
}

fn add_building(b: &mut Batches, building: &Building) {
    let fp = &building.footprint;
    let area = apex_track::scenery::polygon_area(fp);
    let n = fp.len() as f64;
    let centre = fp.iter().fold(Vec3::ZERO, |a, p| a + Vec3::new(p[0] / n, p[1] / n, building.base));
    let seed = (centre.x.to_bits() ^ centre.y.to_bits().rotate_left(17)) as u32;
    let r = rand(seed, 1);
    // Big sheds: grey cladding; small ones: brick or render.
    let (wall, roof) = if area > 600.0 {
        ([0.28 + 0.06 * r as f32, 0.3 + 0.05 * r as f32, 0.31], [0.22, 0.23, 0.24])
    } else if r < 0.5 {
        ([0.24, 0.11, 0.07], [0.09, 0.075, 0.07])
    } else {
        ([0.55, 0.53, 0.48], [0.07, 0.07, 0.08])
    };
    b.add(Look::Matte, Range::All, centre, &prism(fp, building.base - 0.5, building.top, wall, roof));
    // A parapet line under the roof edge on the bigger ones.
    if area > 150.0 {
        let band = prism(&grown(fp, 0.08), building.top - 0.5, building.top - 0.3, [0.12, 0.12, 0.13], roof);
        b.add(Look::Matte, Range::All, centre, &band);
    }
}

/// A counter-clockwise polygon pushed out by `d` (vertex normals).
fn grown(fp: &[[f64; 2]], d: f64) -> Vec<[f64; 2]> {
    let n = fp.len();
    (0..n)
        .map(|k| {
            let (p, a, c) = (fp[k], fp[(k + n - 1) % n], fp[(k + 1) % n]);
            let e = |u: [f64; 2], v: [f64; 2]| {
                let (dx, dy) = (v[0] - u[0], v[1] - u[1]);
                let l = dx.hypot(dy).max(1e-9);
                [dy / l, -dx / l]
            };
            let (n1, n2) = (e(a, p), e(p, c));
            let m = [n1[0] + n2[0], n1[1] + n2[1]];
            let l = m[0].hypot(m[1]).max(1e-9);
            [p[0] + d * m[0] / l, p[1] + d * m[1] / l]
        })
        .collect()
}

/// The frame of a block: along (x), back (y, away from the track), up,
/// right-handed (along flipped if it was not).
fn frame(block: &Block) -> (Vec3, Vec3) {
    let along = if block.along.cross(block.back).z < 0.0 { -block.along } else { block.along };
    (along, block.back)
}

fn add_grandstand(b: &mut Batches, stand: &Block) {
    let (along, back) = frame(stand);
    let half = 0.5 * stand.length;
    let (a, z0) = (stand.front, stand.front.z);
    let path = [a - along * half, a + along * half];
    // Stepped seating in profile (back, up), counter-clockwise from ahead.
    let depth = stand.depth;
    let rows = ((depth - 1.6) / 0.85).floor().max(1.0) as usize;
    let d = |k: usize| 1.0 + (depth - 1.0) * k as f64 / rows as f64;
    let rise = ((stand.height - 3.2).max(1.5) / rows as f64).min(0.5);
    let z = |k: usize| 0.9 + rise * (k + 1) as f64;
    let mut profile = vec![[0.0, -0.5], [depth, -0.5]];
    for k in (0..rows).rev() {
        profile.push([d(k + 1), z(k)]);
        profile.push([d(k), z(k)]);
    }
    profile.push([d(0), 0.9]);
    profile.push([0.0, 0.9]);
    let seat_colours = [[0.02f32, 0.06, 0.22], [0.25, 0.03, 0.03], [0.5, 0.5, 0.48]];
    let seat = seat_colours[(stand.front.x.abs() as usize / 7) % seat_colours.len()];
    let seating = sweep(&path.map(|p| Vec3::new(p.x, p.y, z0)), &profile, &|e| {
        // Horizontal edges going left (from the back): the seat rows.
        let (p, q) = (profile[e], profile[(e + 1) % profile.len()]);
        if (p[1] - q[1]).abs() < 1e-9 && q[0] < p[0] && p[1] > 1.0 { seat } else { CONCRETE }
    });
    b.add(Look::Matte, Range::All, a, &seating);
    // Back wall above the top row, side walls, roof on columns.
    let top = z0 + stand.height;
    let wall_from = z0 + z(rows - 1);
    let back_wall = block(a + back * (depth - 0.15) + Vec3::Z * (0.5 * (wall_from + top) - z0), yaw_of(along), Vec3::new(stand.length, 0.3, top - wall_from), CONCRETE);
    b.add(Look::Matte, Range::All, a, &back_wall);
    for s in [-1.0, 1.0] {
        let side = block(a + along * (s * (half + 0.15)) + back * (0.5 * depth) + Vec3::Z * (0.5 * (top - z0) - 0.25), yaw_of(along), Vec3::new(0.3, depth, top - z0 + 0.5), CONCRETE);
        b.add(Look::Matte, Range::All, a, &side);
    }
    let roof = block(a + back * (0.5 * depth - 1.0) + Vec3::Z * (top - z0 + 0.15), yaw_of(along), Vec3::new(stand.length + 0.6, depth + 2.4, 0.3), [0.4, 0.41, 0.42]);
    b.add(Look::Steel, Range::All, a, &roof);
    let columns = (stand.length / 9.0).ceil() as usize;
    for k in 0..=columns {
        let x = -half + stand.length * k as f64 / columns as f64;
        let p = a + along * x + back * 0.4;
        b.add(Look::Steel, Range::All, a, &tube(p, p + Vec3::Z * (top - z0), 0.12, 8));
    }
}

fn add_pits(b: &mut Batches, pits: &Pits) {
    // The lane: asphalt cross-sections, a white line along the track side.
    let mut lane = Mesh::new();
    let mut line = Mesh::new();
    for (i, [a, c]) in pits.lane.iter().enumerate() {
        for p in [*a, *c] {
            lane.vertices.push(MeshVertex { position: f32x3(p), normal: [0.0, 0.0, 1.0], color: [0.045, 0.045, 0.05], uv: [1.0e4, i as f32 * 2.0] });
        }
        let w = (*c - *a).try_normalize().unwrap_or(Vec3::X) * 0.12;
        for p in [*a + w * 3.0, *a + w * 4.0] {
            line.vertices.push(MeshVertex { position: f32x3(p + Vec3::Z * 0.004), normal: [0.0, 0.0, 1.0], color: [0.7; 3], uv: [1.0e4, i as f32 * 2.0] });
        }
    }
    // Winding: counter-clockwise from above whichever side the pits are on.
    let flip = pits.side == apex_track::scenery::Side::Left;
    for i in 0..pits.lane.len() as u32 - 1 {
        let (a0, a1, b0, b1) = (2 * i, 2 * i + 1, 2 * i + 2, 2 * i + 3);
        let q = if flip { [a0, b0, b1, a0, b1, a1] } else { [a0, a1, b1, a0, b1, b0] };
        lane.indices.extend(q);
        line.indices.extend(q);
    }
    let mid = pits.lane[pits.lane.len() / 2][0];
    b.add(Look::Asphalt, Range::All, mid, &lane);
    b.add(Look::Matte, Range::All, mid, &line);
    if let Some(g) = &pits.garages {
        let (along, back) = frame(g);
        let yaw = yaw_of(along);
        let a = g.front;
        // The building, its roof, and a door per garage.
        b.add(Look::Matte, Range::All, a, &block(a + back * (0.5 * g.depth) + Vec3::Z * (0.5 * g.height - 0.25), yaw, Vec3::new(g.length, g.depth, g.height + 0.5), WHITE));
        b.add(Look::Matte, Range::All, a, &block(a + back * (0.5 * g.depth - 0.8) + Vec3::Z * (g.height + 0.15), yaw, Vec3::new(g.length + 0.8, g.depth + 1.6, 0.3), [0.2, 0.21, 0.22]));
        b.add(Look::Matte, Range::All, a, &block(a - back * 0.05 + Vec3::Z * (g.height - 0.6), yaw, Vec3::new(g.length, 0.1, 0.8), [0.03, 0.12, 0.35]));
        let doors = (g.length / 6.0).floor().max(1.0) as usize;
        for k in 0..doors {
            let x = -0.5 * g.length + (k as f64 + 0.5) * g.length / doors as f64;
            let door = block(a + along * x - back * 0.03 + Vec3::Z * 1.6, yaw, Vec3::new(4.2, 0.08, 3.2), [0.12, 0.125, 0.13]);
            b.add(Look::Matte, Range::All, a, &door);
        }
    }
}

/// The gantry's frame and light panel; returns the lamps.
fn add_gantry(b: &mut Batches, g: &Gantry, track: &Track) -> Vec<Lamp> {
    let yaw = yaw_of(g.forward);
    let top = g.clearance + 1.0;
    let mut feet = [0.0; 2];
    for (k, s) in [-1.0, 1.0].into_iter().enumerate() {
        let p = g.centre + g.left * (s * g.half_span);
        let ground = apex_track::scenery::ground_height(track, p.x, p.y);
        feet[k] = ground;
        let height = g.centre.z + top - ground + 0.5;
        b.add(Look::Steel, Range::All, p, &block(Vec3::new(p.x, p.y, ground - 0.5 + 0.5 * height), yaw, Vec3::new(0.45, 0.45, height), [1.0; 3]));
    }
    let beam_z = g.centre.z + g.clearance + 0.5;
    let span = 2.0 * g.half_span + 0.45;
    b.add(Look::Steel, Range::All, g.centre, &block(Vec3::new(g.centre.x, g.centre.y, beam_z), yaw, Vec3::new(0.6, span, 1.0), [1.0; 3]));
    // The panel hangs from the beam's grid side, the lamps on its face.
    let panel_c = g.centre - g.forward * 0.45 + Vec3::Z * (g.clearance + 0.05);
    b.add(Look::Matte, Range::All, g.centre, &block(panel_c, yaw, Vec3::new(0.3, 3.3, 1.05), DARK));
    let facing = -g.forward;
    let orientation = Quat::from_axis_angle(Vec3::Z, yaw_of(facing));
    let mut lamps = Vec::new();
    // Five red columns of two (left to right as the grid sees them: the
    // grid looks along `forward`, so its left is `left`), a green pair.
    for column in 0..6 {
        let x = 1.25 - 0.5 * column as f64;
        for row in [0.22, -0.22] {
            let position = panel_c + facing * 0.15 + g.left * x + Vec3::Z * row;
            lamps.push(Lamp { position, orientation, column, green: column == 5 });
        }
    }
    let _ = feet;
    lamps
}

fn add_marshal_post(b: &mut Batches, m: &Placement) {
    let yaw = yaw_of(m.facing);
    let p = m.position;
    b.add(Look::Matte, Range::All, p, &block(p + Vec3::Z * 0.05, yaw, Vec3::new(2.4, 3.0, 0.4), CONCRETE));
    let back = -m.facing;
    b.add(Look::Matte, Range::All, p, &block(p + back * 0.4 + Vec3::Z * 1.25, yaw, Vec3::new(1.4, 2.2, 2.2), WHITE));
    b.add(Look::Matte, Range::All, p, &block(p + back * 0.2 + Vec3::Z * 2.45, yaw, Vec3::new(2.0, 2.6, 0.18), [0.7, 0.18, 0.02]));
    b.add(Look::Steel, Range::All, p, &tube(p + m.facing * 0.9, p + m.facing * 0.9 + Vec3::Z * 3.0, 0.03, 6));
}

fn add_brake_board(b: &mut Batches, board: &BrakeBoard) {
    let f = board.at.facing;
    let yaw = yaw_of(f);
    let p = board.at.position;
    let left = Vec3::Z.cross(f);
    for s in [-0.4, 0.4] {
        b.add(Look::Matte, Range::All, p, &block(p + left * s + Vec3::Z * 0.6, yaw, Vec3::new(0.08, 0.08, 1.6), [0.25, 0.25, 0.25]));
    }
    let centre = p + Vec3::Z * 1.0 - f * 0.06;
    b.add(Look::Matte, Range::All, p, &block(centre, yaw, Vec3::new(0.05, 1.2, 1.0), WHITE));
    // Bars across the face, top down.
    let n = usize::from(board.bars);
    for k in 0..n {
        let z = 0.3 - 0.6 * (k as f64 + 0.5) / 3.0;
        b.add(Look::Matte, Range::All, p, &block(centre + f * 0.03 + Vec3::Z * z, yaw, Vec3::new(0.02, 1.0, 0.13), DARK));
    }
}

// ---------------------------------------------------------------------------
// Trees.

/// A lump: a sphere of radius 1 scaled to `radii`, its surface pushed in
/// and out by up to `wobble` (direction-based, so seams stay shut), its
/// normals bent by `bend` towards pointing out from the crown's centre
/// (soft, rounded light).
fn lump(segments: usize, centre: Vec3, radii: Vec3, wobble: f64, seed: u32, (crown_centre, bend): (Vec3, f64), color: [f32; 3]) -> Mesh {
    let mut m = sphere(1.0, segments);
    let lobes = lobes(seed);
    for v in &mut m.vertices {
        let d = Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2]));
        let w = 1.0 + wobble * (2.0 * dir_noise(d, &lobes) - 1.0);
        let p = centre + Vec3::new(d.x * radii.x, d.y * radii.y, d.z * radii.z) * w;
        let n = Vec3::new(d.x / radii.x, d.y / radii.y, d.z / radii.z).try_normalize().unwrap_or(Vec3::Z);
        let r = (p - crown_centre).try_normalize().unwrap_or(Vec3::Z);
        let n = (n * (1.0 - bend) + r * bend).try_normalize().unwrap_or(Vec3::Z);
        let shade = (0.8 + 0.25 * (0.5 + 0.5 * d.z)) as f32;
        v.position = f32x3(p);
        v.normal = f32x3(n);
        v.color = color.map(|c| c * shade);
    }
    m
}

/// Smooth-ish noise over directions (four random lobes), 0..1.
fn dir_noise(d: Vec3, lobes: &[Vec3; 4]) -> f64 {
    let s: f64 = lobes.iter().map(|a| (0.5 + 0.5 * d.dot(*a)).powi(3)).sum();
    (s / 2.0).min(1.0)
}

fn lobes(seed: u32) -> [Vec3; 4] {
    std::array::from_fn(|k| {
        let k = k as u32;
        Vec3::new(rand(seed, 10 + k) - 0.5, rand(seed, 20 + k) - 0.5, rand(seed, 30 + k) - 0.5).try_normalize().unwrap_or(Vec3::X)
    })
}

fn add_tree(b: &mut Batches, t: &Tree) {
    let r = |salt: u32| rand(t.seed, salt);
    let h = t.height;
    let base = t.base;
    // A green per tree: lighter and yellower for some, darker for conifers.
    let tone = if t.conifer { [0.026, 0.058, 0.028] } else { [0.05 + 0.035 * r(1), 0.095 + 0.045 * r(2), 0.024 + 0.016 * r(3)] };
    let color = tone.map(|c| c as f32);
    let bark = [0.05f32, 0.042, 0.035];
    if t.conifer {
        let crown_base = h * (0.15 + 0.1 * r(4));
        let rad = t.crown.min(0.35 * h);
        // Three stacked cones near; one cone mid; a coarse one far.
        let mut near = tube(base - Vec3::Z * 0.3, base + Vec3::Z * (crown_base + 0.5), (0.025 * h).clamp(0.1, 0.35), 6).with_color(bark);
        for k in 0..3 {
            let f = k as f64 / 3.0;
            let z0 = crown_base + (h - crown_base) * f * 0.8;
            let rr = rad * (1.0 - 0.55 * f);
            let cone = lathe(&[[0.0, 0.0], [rr, 0.0], [0.0, (h - z0) * 0.55 + 0.6 * (1.0 - f)]], 9, false);
            near.append(&cone.with_color(color.map(|c| c * (0.85 + 0.15 * f as f32))).transformed(Quat::from_axis_angle(Vec3::Z, r(5 + k) * TAU), base + Vec3::Z * z0));
        }
        b.add(Look::Foliage, Range::Near, base, &near);
        let one = lathe(&[[0.0, 0.0], [rad, 0.0], [0.0, h - crown_base]], 6, false).with_color(color).transformed(Quat::IDENTITY, base + Vec3::Z * crown_base);
        b.add(Look::Foliage, Range::Mid, base, &one);
        let far = lathe(&[[0.0, 0.0], [rad, 0.0], [0.0, h - crown_base]], 4, false).with_color(color).transformed(Quat::IDENTITY, base + Vec3::Z * crown_base);
        b.add(Look::Foliage, Range::Far, base, &far);
        return;
    }
    // Broadleaf: crown from a fifth or so of the height to the top.
    // The crown no taller than 1.4 times its width (in a wood the trunks
    // below it show).
    let rz = (0.5 * h * (0.84 - 0.12 * r(6))).min(1.4 * t.crown).max(0.6 * t.crown);
    let c = base + Vec3::Z * (h - rz);
    let rad = t.crown;
    let trunk_r = (0.03 * h).clamp(0.12, 0.45);
    let mut near = tube(base - Vec3::Z * 0.3, c, trunk_r, 7).with_color(bark);
    near.append(&lump(10, c, Vec3::new(0.78 * rad, 0.78 * rad, 0.82 * rz), 0.14, t.seed, (c, 0.5), color));
    let clumps = 3 + (r(7) * 3.0) as u32;
    for k in 0..clumps {
        let a = TAU * (f64::from(k) / f64::from(clumps) + 0.2 * r(8 + k));
        let up = (r(20 + k) - 0.35) * 0.9;
        let off = Vec3::new(a.cos() * 0.45 * rad, a.sin() * 0.45 * rad, up * rz);
        let s = 0.5 + 0.15 * r(30 + k);
        let col = color.map(|x| x * (0.9 + 0.2 * r(40 + k) as f32));
        near.append(&lump(8, c + off, Vec3::new(s * rad, s * rad, s * rz * 1.1), 0.18, t.seed.wrapping_add(k + 1), (c, 0.55), col));
    }
    b.add(Look::Foliage, Range::Near, base, &near);
    let mut mid = lump(7, c, Vec3::new(0.95 * rad, 0.95 * rad, rz), 0.12, t.seed, (c, 0.3), color);
    mid.append(&tube(base - Vec3::Z * 0.3, c - Vec3::Z * (0.5 * rz), trunk_r, 4).with_color(bark));
    b.add(Look::Foliage, Range::Mid, base, &mid);
    b.add(Look::Foliage, Range::Far, base, &lump(5, c, Vec3::new(0.95 * rad, 0.95 * rad, rz), 0.0, t.seed, (c, 0.0), color));
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn data() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    fn closed(m: &Mesh) {
        assert_eq!(m.open_edges(), 0, "closed");
        assert!(m.signed_volume() > 0.0, "outward");
        assert!(m.min_normal_agreement() > 0.0, "normals outward");
    }

    /// How long the scenery takes to place and build (run with
    /// --ignored --nocapture).
    #[test]
    #[ignore]
    fn build_timing() {
        for file in ["tracks/apex_park.toml", "tracks/brands_hatch_gp.toml"] {
            let track = Track::load(&data(), file).unwrap();
            let t0 = std::time::Instant::now();
            let sc = Scenery::load(&data(), file, &track).unwrap();
            let t1 = t0.elapsed();
            let built = SceneryMeshes::build(&track, sc);
            println!("{file}: placed in {:.0} ms, meshes in {:.0} ms, {} meshes, {:.2} M triangles", t1.as_secs_f64() * 1e3, (t0.elapsed() - t1).as_secs_f64() * 1e3, built.statics.len(), built.triangles as f64 / 1e6);
        }
    }

    /// The levels of detail of every patch share its origin and their
    /// ranges tile [0, inf) with no overlap (the renderer measures the
    /// range from the origin: APE-102).
    #[test]
    fn levels_of_detail_tile_each_patch() {
        let file = "tracks/brands_hatch_gp.toml";
        let track = Track::load(&data(), file).unwrap();
        let built = SceneryMeshes::build(&track, Scenery::load(&data(), file, &track).unwrap());
        let mut patches: HashMap<(u64, u64, String), Vec<[f64; 2]>> = HashMap::new();
        // Meshes drawn at every distance are not levels of anything.
        for m in built.statics.iter().filter(|m| m.draw_range != [0.0, f64::INFINITY]) {
            let key = (m.origin.x.to_bits(), m.origin.y.to_bits(), format!("{:?}", m.material));
            patches.entry(key).or_default().push(m.draw_range);
        }
        let mut layered = 0;
        for ranges in patches.values_mut() {
            ranges.sort_by(|a, b| a[0].total_cmp(&b[0]));
            assert_eq!(ranges[0][0], 0.0, "{ranges:?}");
            assert_eq!(ranges.last().unwrap()[1], f64::INFINITY, "{ranges:?}");
            for w in ranges.windows(2) {
                assert_eq!(w[0][1], w[1][0], "gap or overlap: {ranges:?}");
            }
            layered += usize::from(ranges.len() > 1);
        }
        assert!(layered > 50, "{layered} patches with levels of detail");
    }

    #[test]
    fn swept_and_extruded_shapes_are_closed_and_outward() {
        let path = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(5.0, 1.0, 0.2), Vec3::new(9.0, 4.0, 0.3)];
        let wall = [[-0.15, 0.0], [0.15, 0.0], [0.15, 1.0], [-0.15, 1.0]];
        closed(&sweep(&path, &wall, &|_| [1.0; 3]));
        // A concave (W) section and an L-shaped building.
        let w = [[-0.03, 0.0], [0.0, 0.0], [0.035, 0.06], [0.035, 0.1], [0.0, 0.16], [0.035, 0.22], [0.035, 0.26], [0.0, 0.32], [-0.03, 0.32]];
        closed(&sweep(&path, &w, &|_| [1.0; 3]));
        let l = [[0.0, 0.0], [10.0, 0.0], [10.0, 4.0], [4.0, 4.0], [4.0, 9.0], [0.0, 9.0]];
        let m = prism(&l, -0.5, 6.0, [1.0; 3], [1.0; 3]);
        closed(&m);
        assert!((m.signed_volume() - 60.0 * 6.5).abs() < 1e-3, "{}", m.signed_volume());
        assert_eq!(triangulate(&l).len(), 4);
    }

    /// Every piece of every library track's scenery builds into closed
    /// meshes where it should, and the start lights light up in order.
    #[test]
    fn scenery_meshes_for_apex_park() {
        let track = Track::load(&data(), "tracks/apex_park.toml").unwrap();
        let sc = Scenery::load(&data(), "tracks/apex_park.toml", &track).unwrap();
        let built = SceneryMeshes::build(&track, sc);
        assert!(!built.statics.is_empty());
        assert_eq!(built.lamps.len(), 12);
        for m in &built.statics {
            assert!(m.indices.iter().all(|&i| (i as usize) < m.vertices.len()));
            assert!(m.vertices.iter().all(|v| v.position.iter().all(|c| c.abs() < 2.0 * PATCH as f32 + 100.0)), "relative to the patch");
        }
        assert!(built.triangles > 50_000, "{}", built.triangles);
        let lit: Vec<&Lamp> = built.lamps.iter().filter(|l| l.lit(StartLights { reds: 3, green: false })).collect();
        assert_eq!(lit.len(), 6, "three columns of two");
        // The lit ones are the grid's left three: furthest to the left
        // of the direction of travel.
        let g = built.scenery.gantry.unwrap();
        let x = |l: &Lamp| (l.position - g.centre).dot(g.left);
        let lowest_lit = lit.iter().map(|l| x(l)).fold(f64::MAX, f64::min);
        assert!(built.lamps.iter().filter(|l| !l.lit(StartLights { reds: 3, green: false })).all(|l| x(l) < lowest_lit));
        assert!(built.lamps.iter().all(|l| (l.orientation.rotate(Vec3::X) + g.forward).length() < 1e-9), "facing the grid");
        assert_eq!(StartLights::sequence(0.5).reds, 1);
        assert_eq!(StartLights::sequence(4.2).reds, 5);
        assert_eq!(StartLights::sequence(6.0), StartLights::default());
    }
}
