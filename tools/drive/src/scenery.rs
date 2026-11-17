//! Circuit scenery for the renderer: meshes for what `apex_track::scenery`
//! places around a track (barriers, buildings, grandstands, the pits, the
//! start gantry, marshal posts, braking boards, trees), and the start
//! lights, which change from frame to frame.
//!
//! Everything that never moves is baked into static meshes, batched by
//! material and by 120 m square patches, so the renderer culls a patch at
//! a time (per view on triple screens) and draws each batch in one call.
//! Trees (APE-101) take their crown's shape from their kind ([`Species`]:
//! oak, beech, ash, spruce, pine, three shapes each, [`Crown`]) and their
//! colour from the season ([`Season`]: fresh in May, turned in October,
//! bare twigs in winter). They come in three levels of detail per patch:
//! up close the trunk and branches, a solid core of the crown's masses and
//! leaf cards round it ([`leaf_cards`], `Detail::Leaves`: cut to leaves in
//! the shader, so the sky shows between them and the silhouette breaks up);
//! further out a haze the size of the crown, solid through the middle,
//! ragged at the rim (APE-151: a lump showed six-sided against the sky),
//! coarser in the distance. A bare broadleaf in winter and a pine are a
//! see-through haze from mid range out (APE-147), a pine with a few cards
//! on top, where the crown meets the sky. Each patch
//! switches as a whole at its distance range (APE-102). Beyond the track's
//! own ground, the far land ([`crate::horizon`]).

use apex_core::math::{Quat, Vec3};
use apex_render::mesh::{Mesh, cuboid, lathe, sphere, tube};
use apex_render::{Camera, Detail, Material, MeshId, MeshInstance, MeshVertex, StaticMesh};
use apex_track::Track;
use apex_track::horizon::Horizon;
use apex_track::scenery::{Barrier, BarrierKind, Block, BrakeBoard, Building, Gantry, Pits, Placement, Scenery, Tree};
use std::collections::HashMap;
use std::f64::consts::TAU;

/// Side of the square patches static scenery is batched in [m].
const PATCH: f64 = 120.0;
/// Trees: the detailed level (lobes and leaf cards) up to this far from a
/// patch's centre, one lump with a few big cards up to the next, a coarse
/// lump beyond [m]. Past ~150 m a leaf is under a pixel and the cards draw
/// their mean cover, so the near level's detail no longer shows.
const TREE_NEAR: f64 = 160.0;
const TREE_FAR: f64 = 700.0;
/// A leaf's and a needle cluster's length on the cards [m].
const LEAF: f32 = 0.2;
const NEEDLE: f32 = 0.16;
/// A twig's length on a bare broadleaf's cards [m], and how few leaves
/// ([`Season::leaf`]) leave a broadleaf bare: its crown its limbs and twigs.
const TWIG: f32 = 0.2;
pub(crate) const BARE: f64 = 0.3;
/// Tyre walls as stacks up to this far, a plain band beyond [m].
const TYRE_NEAR: f64 = 260.0;

/// How a batch is shaded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Look {
    /// Vertex colours on a rough dielectric: concrete, buildings, tyres,
    /// boards, seats, bark.
    Matte,
    /// Galvanised steel: guard rails, posts, the gantry's frame.
    Steel,
    /// The trees: the solid masses of the crowns (inside the cards, up
    /// close), shaded as leaves in the cards' pattern (APE-129), the
    /// conifers' as needles, and the trunks and branches (each marked by
    /// its uv: [`needles`], [`bark`]). Up close (`Crown`) their rims are
    /// cut to leaves.
    Foliage,
    Crown,
    /// A bare broadleaf's or a pine's crown from mid range out: a haze of
    /// twigs or needles on a lump the size of the crown, thinning to
    /// nothing at its rim (APE-147: drawn solid, the lumps were dark six-
    /// sided lollipops on the skyline). No shadow: [`Look::CrownShadow`].
    Haze,
    /// The solid stand-in that casts a hazy crown's shadow (the lump the
    /// haze replaced), never seen.
    CrownShadow,
    /// A far tree's trunk and boughs (APE-153): as [`Look::Foliage`], but
    /// casting no shadow, as nothing in the far land does.
    FarBark,
    /// Leaf cards round the crowns (see-through between the leaves).
    Leaves,
    /// The conifers' cards: needles.
    Needles,
    /// Chain-link fabric (see-through, no shadow).
    Fence,
    /// The pit lane's asphalt.
    Asphalt,
    /// The far land's ground: grass (and crops) by vertex colour, no
    /// shadow (it lies beyond the shadow map).
    Land,
    /// The far land's hedgerows and woods: leaves, no shadow.
    Canopy,
    /// The far land's buildings (APE-154): vertex colours on a rough
    /// dielectric, as `Matte`, no shadow.
    Village,
    /// The far land's water (APE-355): the sea and lakes, vertex colours (the
    /// water's own, dark) on a smooth dielectric that mirrors the sky at a
    /// low angle, no shadow.
    Water,
}

/// The far land's water's roughness (APE-355).
const WATER_ROUGHNESS: f32 = 0.18;

impl Look {
    pub(crate) fn material(self, season: Season) -> Material {
        match self {
            Look::Matte => Material::glossy([1.0; 3], 0.85),
            Look::Steel => Material::metal([0.56, 0.57, 0.58], 0.45),
            Look::Foliage => Material { detail_params: [0.0, 0.0, LEAF], ..Look::Canopy.material(season) },
            Look::Crown => Material { detail_params: [1.0, 0.0, LEAF], ..Look::Canopy.material(season) },
            Look::Haze => Material { detail_params: [2.0, 0.0, LEAF], ..Look::Canopy.material(season) },
            Look::CrownShadow | Look::FarBark => Look::Foliage.material(season),
            // Bare in winter: twigs, joined up (APE-129); thinning leaves
            // either side of it.
            Look::Leaves if season.leaf() < BARE => Material::twigs(1.0, TWIG),
            Look::Leaves => Material::leaves((0.45 + 0.5 * season.leaf()) as f32, false, LEAF),
            Look::Needles => Material::leaves(0.95, true, NEEDLE),
            Look::Fence => Material::metal([0.5, 0.52, 0.54], 0.45).with_detail(Detail::Fence),
            Look::Asphalt => Material::glossy([1.0; 3], 0.8).with_detail(Detail::Asphalt),
            Look::Land => Material::glossy([1.0; 3], 0.95).with_detail(Detail::Grass),
            Look::Canopy => Material::glossy([1.0; 3], 0.8).with_detail(Detail::Foliage),
            Look::Village => Look::Matte.material(season),
            // Rippled: the sun's glitter spread, the sky's reflection
            // blurred a little.
            Look::Water => Material::glossy([1.0; 3], WATER_ROUGHNESS),
        }
    }

    fn casts_shadows(self) -> bool {
        !matches!(self, Look::Fence | Look::Asphalt | Look::Land | Look::Canopy | Look::Haze | Look::Village | Look::FarBark | Look::Water)
    }

    fn shadow_only(self) -> bool {
        self == Look::CrownShadow
    }
}

/// A level of detail: drawn over this range of camera distance [m].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Range {
    All,
    Near,
    Mid,
    Far,
    /// Tyre walls: stacks near, a band far.
    TyreNear,
    TyreFar,
    /// The far land's hedgerows: finely shaped near, coarse far.
    LandNear,
    LandFar,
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
            Range::LandNear => [0.0, crate::horizon::LAND_NEAR],
            Range::LandFar => [crate::horizon::LAND_NEAR, f64::INFINITY],
        }
    }
}

/// Geometry gathered per (look, patch, range), in the track frame.
pub(crate) struct Batches {
    map: HashMap<(Look, i64, i64, Range), Mesh>,
    /// The patches' side [m].
    patch: f64,
    season: Season,
}

impl Batches {
    /// Batches in square patches `patch` [m] across, shaded for `season`.
    pub(crate) fn new(patch: f64, season: Season) -> Self {
        Self { map: HashMap::new(), patch, season }
    }

    /// Adds `mesh` (track-frame coordinates) to the patch holding `at`.
    pub(crate) fn add(&mut self, look: Look, range: Range, at: Vec3, mesh: &Mesh) {
        let key = (look, (at.x / self.patch).floor() as i64, (at.y / self.patch).floor() as i64, range);
        self.map.entry(key).or_default().append(mesh);
    }

    pub(crate) fn into_static(self) -> Vec<StaticMesh> {
        let mut keys: Vec<_> = self.map.keys().copied().collect();
        keys.sort_by_key(|k| (k.1, k.2, k.0 as u8, k.3 as u8));
        let (mut map, season, patch) = (self.map, self.season, self.patch);
        keys.into_iter()
            .filter_map(|key| {
                let mesh = map.remove(&key)?;
                if mesh.indices.is_empty() {
                    return None;
                }
                let (look, px, py, range) = key;
                let origin = Vec3::new((px as f64 + 0.5) * patch, (py as f64 + 0.5) * patch, 0.0);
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
                    material: look.material(season),
                    draw_range: range.metres(),
                    cast_shadows: look.casts_shadows(),
                    shadow_only: look.shadow_only(),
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
    /// The far land round it (its meshes are in `statics`).
    pub horizon: Horizon,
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
    /// Builds the meshes for `scenery` around `track`, the trees as they
    /// are in `season`.
    pub fn build(track: &Track, mut scenery: Scenery, season: Season) -> Self {
        // The far land round it all, laid over the heightmap's faded rim:
        // what stands in the rim is lifted onto it.
        let horizon = Horizon::build(track, &scenery);
        for t in &mut scenery.trees {
            t.base.z = horizon.ground(t.base.z, t.base.x, t.base.y);
        }
        for building in &mut scenery.buildings {
            let lift = building.footprint.iter().map(|&[x, y]| horizon.ground(building.base, x, y) - building.base).fold(0.0, f64::max);
            building.base += lift;
            building.top += lift;
        }
        let mut b = Batches::new(PATCH, season);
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
        // The trees nearest the track first, each one's cards on its track
        // side first: the eye is on the track, so a patch's cards are
        // drawn roughly front to back and the depth test spares many of
        // those behind (APE-129).
        let st = track.stations();
        let mut trees: Vec<(&Tree, f64, Vec3)> = scenery
            .trees
            .iter()
            .map(|t| {
                let to = st[track.locate(t.base, None).index].centre - t.base;
                let flat = Vec3::new(to.x, to.y, 0.0);
                (t, flat.length(), flat.try_normalize().unwrap_or(Vec3::X))
            })
            .collect();
        trees.sort_by(|a, b| a.1.total_cmp(&b.1));
        for (tree, _, toward) in trees {
            add_tree(&mut b, tree, season, toward);
        }
        let mut statics = b.into_static();
        statics.extend(crate::horizon::far_land(&horizon, track.terrain(), season));
        let triangles = statics.iter().map(|m| m.indices.len() / 3).sum();
        statics.extend(crate::horizon::ground_caster(track, &horizon));
        Self { statics, lamps, scenery, horizon, triangles }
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

    /// Whether the line from `from` to `to` passes clear of every tree but
    /// tree `skip` (each a column as wide as its crown, a little more, up
    /// to its top) and of the buildings.
    fn clear_view(&self, from: Vec3, to: Vec3, skip: usize) -> bool {
        let d = to - from;
        let flat = d.x * d.x + d.y * d.y;
        if flat < 1.0 {
            return true;
        }
        // Where along the line (0 .. 1) a point comes closest, and how close.
        let near = |p: Vec3| {
            let s = (((p.x - from.x) * d.x + (p.y - from.y) * d.y) / flat).clamp(0.0, 1.0);
            (s, (from.x + s * d.x - p.x).hypot(from.y + s * d.y - p.y))
        };
        let trees = self.scenery.trees.iter().enumerate().all(|(k, t)| {
            if k == skip {
                return true;
            }
            let (s, gap) = near(t.base);
            !(0.02..0.98).contains(&s) || gap > t.crown + 0.5 || from.z + s * d.z > t.base.z + t.height
        });
        trees
            && self.scenery.buildings.iter().all(|b| {
                let c = b.footprint.iter().fold([0.0, 0.0], |a, p| [a[0] + p[0], a[1] + p[1]]).map(|v| v / b.footprint.len().max(1) as f64);
                let r = b.footprint.iter().map(|p| (p[0] - c[0]).hypot(p[1] - c[1])).fold(0.0, f64::max);
                let (s, gap) = near(Vec3::new(c[0], c[1], 0.0));
                !(0.02..0.98).contains(&s) || gap > r || from.z + s * d.z > b.top
            })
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
        // A tall tree up close from the track, its crown against the sky
        // (zoomed in: the leaves at the crown's edge, APE-101).
        let tall = self.scenery.trees.iter().filter_map(|t| {
            let loc = track.locate(t.base, None);
            let s = st[loc.index];
            let d = (t.base - s.centre).length();
            ((14.0..45.0).contains(&d) && t.height > 10.0).then_some((t, s, t.height / d))
        });
        if let Some((t, s, _)) = tall.max_by(|a, b| a.2.total_cmp(&b.2)) {
            let mut c = look(s.centre + Vec3::Z * 1.2, t.base + Vec3::Z * (0.8 * t.height));
            c.vertical_fov = 0.6 * fov;
            out.push(("preview_scenery_trees.png", c));
        }
        // A conifer up close (APE-134): a spruce if there is one, else a
        // pine, nearest and tallest with nothing in the way, its crown's
        // upper part filling the frame (the cone, the needles on it). Of
        // those, the one with the most of its frame clear (APE-138): lines
        // through the frame's edges and corners to a little beyond the
        // tree, so no neighbour's crown stands at the sides.
        let conifer = self.scenery.trees.iter().enumerate().filter_map(|(k, t)| {
            if !t.conifer || t.height < 8.0 {
                return None;
            }
            let loc = track.locate(t.base, None);
            let s = st[loc.index];
            let from = s.centre + Vec3::Z * 1.2;
            let d = (t.base - s.centre).length();
            let at = t.base + Vec3::Z * (0.72 * t.height);
            if !(12.0..40.0).contains(&d) || !self.clear_view(from, at, k) {
                return None;
            }
            let mut c = look(from, at);
            // From 0.4 of the height to over the top.
            let angle = |z: f64| (z - from.z).atan2((t.base.x - from.x).hypot(t.base.y - from.y));
            c.vertical_fov = (1.15 * (angle(t.base.z + 1.05 * t.height) - angle(t.base.z + 0.4 * t.height))).clamp(0.2 * fov, 0.8 * fov);
            let (ahead, left, up) = (c.orientation.rotate(Vec3::X), c.orientation.rotate(Vec3::Y), c.orientation.rotate(Vec3::Z));
            let tv = (0.5 * c.vertical_fov).tan();
            let th = tv * 16.0 / 9.0;
            let reach = 1.25 * (at - from).length();
            let clear = [-0.9, -0.45, 0.45, 0.9]
                .iter()
                .flat_map(|&x| [-0.8, 0.0, 0.8].map(move |y| (x, y)))
                .chain([(0.0, -0.8), (0.0, 0.8)])
                .filter(|&(x, y)| self.clear_view(from, from + (ahead + left * (x * th) + up * (y * tv)) * reach, k))
                .count();
            let spruce = Species::of(t) == Species::Spruce;
            Some((c, (spruce, clear, t.height / d)))
        });
        let best = conifer.max_by(|a, b| (a.1.0, a.1.1).cmp(&(b.1.0, b.1.1)).then(a.1.2.total_cmp(&b.1.2)));
        if let Some((c, _)) = best {
            out.push(("preview_scenery_conifer.png", c));
        }
        // Out over the far land from the part of the lap nearest the edge of
        // the track's own ground, from 40 m over the track (above the trees
        // at the ground's edge).
        let core = self.horizon.core;
        let margin = |s: &&apex_track::Station| (s.centre.x - core[0]).min(core[2] - s.centre.x).min(s.centre.y - core[1]).min(core[3] - s.centre.y);
        if let Some(s) = st.iter().min_by(|a, b| margin(a).total_cmp(&margin(b))) {
            let c = s.centre;
            let out_dir = [(c.x - core[0], -Vec3::X), (core[2] - c.x, Vec3::X), (c.y - core[1], -Vec3::Y), (core[3] - c.y, Vec3::Y)]
                .into_iter()
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .map_or(Vec3::X, |o| o.1);
            let from = c + Vec3::Z * 40.0;
            out.push(("preview_scenery_horizon.png", look(from, from + out_dir * 3000.0 - Vec3::Z * 60.0)));
        }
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

pub(crate) fn push(m: &mut Mesh, p: Vec3, n: Vec3, color: [f32; 3]) {
    m.vertices.push(MeshVertex { position: f32x3(p), normal: f32x3(n), color, uv: [0.0; 2] });
}

pub(crate) fn f32x3(v: Vec3) -> [f32; 3] {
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
pub(crate) fn rand(seed: u32, salt: u32) -> f64 {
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
    if !building.garages.is_empty() {
        add_pit_building(b, building, centre);
        return;
    }
    // Big sheds: grey cladding; small ones: brick or render; one traced
    // on the photo (APE-359): its roof's colour there, its walls a little
    // darker.
    let (wall, roof) = if let Some(c) = building.colour {
        let roof = photo_albedo(c);
        (roof.map(|v| v * 0.85), roof)
    } else if area > 600.0 {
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

/// Pit building (APE-359): white walls under a pale roof, its fronts on
/// the pit lane ([`Building::garages`]) a row of garage doors under a
/// dark band, the glazed floor above them.
fn add_pit_building(b: &mut Batches, building: &Building, centre: Vec3) {
    let fp = &building.footprint;
    let (z0, z1) = (building.base, building.top);
    b.add(Look::Matte, Range::All, centre, &prism(fp, z0 - 0.5, z1, PIT_WHITE, [0.3, 0.31, 0.32]));
    b.add(Look::Matte, Range::All, centre, &prism(&grown(fp, 0.1), z1 - 0.45, z1 - 0.15, [0.1, 0.1, 0.11], [0.3, 0.31, 0.32]));
    let n = fp.len();
    for &k in &building.garages {
        let (a, c) = (fp[k], fp[(k + 1) % n]);
        let along = Vec3::new(c[0] - a[0], c[1] - a[1], 0.0);
        let len = along.length();
        let Some(u) = along.try_normalize() else { continue };
        // Outward: right of the counter-clockwise edge.
        let out = Vec3::new(u.y, -u.x, 0.0);
        let yaw = yaw_of(u);
        let ground = |t: f64| Vec3::new(a[0], a[1], z0) + u * t + out * 0.04;
        let mid = ground(0.5 * len);
        // Doors 4.4 m wide, 3.4 m high, a 1.2 m pier between.
        let doors = ((len - 1.2) / 5.6).floor().max(0.0) as usize;
        let margin = 0.5 * (len - doors as f64 * 5.6 + 1.2);
        for d in 0..doors {
            let t = margin + 2.2 + 5.6 * d as f64;
            b.add(Look::Matte, Range::All, mid, &block(ground(t) + Vec3::Z * 1.7, yaw, Vec3::new(4.4, 0.06, 3.4), GARAGE_DOOR));
        }
        let height = z1 - z0;
        if height > 5.5 {
            // The band over the doors, and the glazing of the floor above.
            b.add(Look::Matte, Range::All, mid, &block(ground(0.5 * len) + Vec3::Z * 3.9, yaw, Vec3::new(len, 0.08, 0.7), [0.03, 0.09, 0.26]));
            let glass = (4.6, height - 0.9);
            if glass.1 > glass.0 + 0.8 {
                b.add(Look::Steel, Range::All, mid, &block(ground(0.5 * len) + Vec3::Z * (0.5 * (glass.0 + glass.1)), yaw, Vec3::new(len - 1.0, 0.07, glass.1 - glass.0), [0.05, 0.06, 0.07]));
            }
        }
    }
}

const PIT_WHITE: [f32; 3] = [0.6, 0.6, 0.58];
const GARAGE_DOOR: [f32; 3] = [0.1, 0.105, 0.11];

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
    if !stand.roof {
        add_open_stand(b, stand);
        return;
    }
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

/// An open stand, as those put up for a race (APE-359): rows of seats in
/// bays between light stair aisles, on a raking frame clad in dark sheeting
/// at the back and the ends, a fascia at the front; the seats in the colour
/// the aerial photo shows, else a dark blue.
fn add_open_stand(b: &mut Batches, stand: &Block) {
    let (along, _) = frame(stand);
    let a = stand.front;
    let z0 = a.z;
    let depth = stand.depth;
    let rows = ((depth - 1.0) / OPEN_ROW).floor().max(1.0) as usize;
    let d = |k: usize| 1.0 + (depth - 1.0) * k as f64 / rows as f64;
    // The front row over the fascia; the back rail on top of the last.
    let rail = 1.1;
    let front = (stand.height - rail - 0.4 * rows as f64).clamp(1.0, 2.5);
    let rise = ((stand.height - rail - front) / (rows - 1).max(1) as f64).clamp(0.15, 0.6);
    let z = |k: usize| front + rise * k as f64;
    let top = z(rows - 1) + rail;
    // (back, up), counter-clockwise from ahead: the base (edge 0, also the
    // ends' colour), the back up to the rail, the rows down to the front.
    let mut profile = vec![[0.0, -0.5], [depth, -0.5], [depth, top]];
    for k in (0..rows).rev() {
        profile.push([d(k + 1) - 0.15, z(k)]);
        profile.push([d(k), z(k)]);
    }
    profile.push([0.0, front]);
    let seat = stand.colour.map_or([0.02, 0.05, 0.18], photo_albedo);
    // Edges: 0 the base, 1 the back, 2 the rail's inner face, then each
    // row's tread and the riser below it, the front walkway, the fascia.
    let edge_kind = |e: usize| match e {
        0 | 1 => Part::Frame,
        _ if e == 2 * rows + 3 => Part::Fascia,
        _ if e == 2 * rows + 2 => Part::Walkway,
        _ if e >= 3 && (e - 3).is_multiple_of(2) => Part::Tread,
        _ => Part::Riser,
    };
    let half = 0.5 * stand.length;
    let bays = (stand.length / OPEN_BAY).round().max(1.0) as usize;
    let bay = (stand.length - OPEN_AISLE * (bays - 1) as f64) / bays as f64;
    let ground = |t: f64| Vec3::new(a.x, a.y, z0) + along * t;
    for k in 0..(2 * bays - 1) {
        let aisle = k % 2 == 1;
        let t0 = -half + (k / 2) as f64 * (bay + OPEN_AISLE) + if aisle { bay } else { 0.0 };
        let t1 = t0 + if aisle { OPEN_AISLE } else { bay };
        let colour = |e: usize| match (edge_kind(e), aisle) {
            (Part::Frame, _) => OPEN_FRAME,
            (Part::Fascia, _) => OPEN_FASCIA,
            (Part::Tread, false) => seat,
            (Part::Riser, false) => seat.map(|c| c * 0.6),
            _ => OPEN_AISLE_COLOUR,
        };
        b.add(Look::Matte, Range::All, a, &sweep(&[ground(t0), ground(t1)], &profile, &colour));
    }
}

/// The parts of an open stand's profile.
#[derive(Clone, Copy)]
enum Part {
    Frame,
    Tread,
    Riser,
    Walkway,
    Fascia,
}

/// An open stand's rows [m], its bays between aisles [m] and the aisles'
/// width [m]; its frame's cladding, front fascia and aisles' colours.
const OPEN_ROW: f64 = 0.8;
const OPEN_BAY: f64 = 16.0;
const OPEN_AISLE: f64 = 1.4;
const OPEN_FRAME: [f32; 3] = [0.045, 0.048, 0.052];
const OPEN_FASCIA: [f32; 3] = [0.035, 0.045, 0.085];
const OPEN_AISLE_COLOUR: [f32; 3] = [0.42, 0.42, 0.4];

/// An albedo from the aerial photo's colour of it (sRGB): linear, scaled as
/// the photo's lawn (about (101, 122, 81)) is to the sim's grass (APE-359:
/// the photo is hazy and bright).
fn photo_albedo(c: [u8; 3]) -> [f32; 3] {
    c.map(|v| (srgb_to_linear(v) * PHOTO_TO_ALBEDO).clamp(0.015, 0.6))
}

const PHOTO_TO_ALBEDO: f32 = 0.55;

fn srgb_to_linear(v: u8) -> f32 {
    let c = f32::from(v) / 255.0;
    if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) }
}

fn add_pits(b: &mut Batches, pits: &Pits) {
    if !pits.in_track {
        add_pit_lane(b, pits);
    }
    add_garages(b, pits);
}

/// The scenery's own pit lane (a track without one of its own): asphalt
/// cross-sections, a white line along the track side. A track's pit lane
/// is drawn with its surface (`scene::track_meshes`).
fn add_pit_lane(b: &mut Batches, pits: &Pits) {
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
}

fn add_garages(b: &mut Batches, pits: &Pits) {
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
pub(crate) fn lump(segments: usize, centre: Vec3, radii: Vec3, wobble: f64, seed: u32, (crown_centre, bend): (Vec3, f64), color: [f32; 3]) -> Mesh {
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

/// The time of year as the trees and fields show it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Season {
    /// Days since 1 January as the northern hemisphere has it (south of
    /// the equator, half a year on), 0 .. 365.
    pub day: f64,
}

impl Default for Season {
    /// Midsummer.
    fn default() -> Self {
        Self { day: 171.0 }
    }
}

impl Season {
    /// The season on `month`-`day` at `latitude_deg` (south: the other
    /// half of the year).
    pub fn new(month: u32, day: u32, latitude_deg: f64) -> Self {
        const BEFORE: [u32; 12] = [0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334];
        let d = f64::from(BEFORE[(month.clamp(1, 12) - 1) as usize] + day.clamp(1, 31) - 1);
        let d = if latitude_deg < 0.0 { (d + 182.5) % 365.0 } else { d };
        Self { day: d }
    }

    /// Leaves on the broadleaves, 0 (bare) .. 1: out from mid April to
    /// late May, falling from late October to the end of November (an
    /// English year).
    pub fn leaf(&self) -> f64 {
        let d = self.day;
        smooth(105.0, 145.0, d) * (1.0 - smooth(298.0, 332.0, d))
    }

    /// How fresh (light, yellow-green) the new leaves are, 0 .. 1: May.
    pub fn fresh(&self) -> f64 {
        let d = self.day;
        smooth(110.0, 132.0, d) * (1.0 - smooth(140.0, 168.0, d))
    }

    /// How far the leaves have turned, 0 (green) .. 1 (brown): from late
    /// September through October.
    pub fn turn(&self) -> f64 {
        smooth(262.0, 312.0, self.day)
    }

    /// What the arable fields show: how green their crop is, 0 (bare
    /// soil, ploughed) .. 1, and how ripe, 0 .. 1 (gold in July and
    /// August; stubble, then the plough, after the harvest).
    pub fn crop(&self) -> (f64, f64) {
        let d = self.day;
        let green = smooth(60.0, 120.0, d) * (1.0 - smooth(185.0, 215.0, d)) + 0.35 * smooth(300.0, 345.0, d) + 0.35 * (1.0 - smooth(20.0, 60.0, d));
        let ripe = smooth(170.0, 205.0, d) * (1.0 - smooth(250.0, 280.0, d));
        (green.min(1.0), ripe)
    }
}

/// 0 at `a`, 1 at `b`, smooth between.
pub fn smooth(a: f64, b: f64, x: f64) -> f64 {
    let t = ((x - a) / (b - a)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Kinds of tree, by the shape of their crown (APE-101).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Species {
    /// Broad and spreading, the crown low and wide, in big flattish
    /// masses: oak (and sweet chestnut, field maple).
    Oak,
    /// Dense, a smooth dome or egg: beech (lime, sycamore, hornbeam).
    Beech,
    /// Open and airy, branches sweeping up into loose clumps: ash
    /// (birch, alder).
    Ash,
    /// A cone to the top: spruce, fir.
    Spruce,
    /// A tall bare trunk and an irregular flat-topped crown: Scots pine.
    Pine,
}

impl Species {
    /// The tree's kind: a conifer is a spruce or a pine; a broadleaf an oak
    /// the likelier the wider its crown for its height, else a beech or an
    /// ash.
    pub fn of(t: &Tree) -> Self {
        let r = rand(t.seed, 101);
        if t.conifer {
            return if r < 0.6 { Species::Spruce } else { Species::Pine };
        }
        let wide = smooth(0.22, 0.42, t.crown / t.height.max(1.0));
        if r < 0.15 + 0.6 * wide {
            Species::Oak
        } else if rand(t.seed, 102) < 0.55 {
            Species::Beech
        } else {
            Species::Ash
        }
    }

    pub fn conifer(self) -> bool {
        matches!(self, Species::Spruce | Species::Pine)
    }
}

/// One mass of leaves in a crown: an ellipsoid [m], from the tree's base.
/// A spruce's is a cone instead: from `centre` up `radii.z`, `radii.x`
/// across at its foot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lobe {
    pub centre: Vec3,
    pub radii: Vec3,
}

impl Lobe {
    /// How far into this ellipsoid `p` is: < 1 inside, 1 on its surface.
    fn depth(&self, p: Vec3) -> f64 {
        let d = p - self.centre;
        Vec3::new(d.x / self.radii.x, d.y / self.radii.y, d.z / self.radii.z).length()
    }
}

/// A tree's crown: its masses of leaves and how its trunk reaches them.
#[derive(Debug, Clone, PartialEq)]
pub struct Crown {
    pub species: Species,
    /// Which of the species' shapes, 0 .. 3.
    pub variant: u32,
    pub lobes: Vec<Lobe>,
    /// The trunk, up to [m] above the base, and its radius [m].
    pub trunk_top: f64,
    pub trunk_radius: f64,
    /// The whole crown as one ellipsoid (from the base).
    pub hull: Lobe,
}

impl Crown {
    /// The crown of tree `t`: one of three shapes per species, picked by
    /// its seed, sized to its measured height and crown radius.
    pub fn of(t: &Tree) -> Self {
        let species = Species::of(t);
        let r = |salt: u32| rand(t.seed, salt);
        let variant = (r(103) * 3.0) as u32 % 3;
        let h = t.height.max(2.0);
        let big = t.crown.max(0.8);
        let trunk_radius = (0.03 * h).clamp(0.12, 0.45);
        let mut lobes = Vec::new();
        // `n` lobes round `c`, `out` of the crown's radius `rad` from its
        // axis, each `size` of it across and `flat` as tall, up to `rise`
        // of the crown's half height `rz` up or down, shifted by `lean`.
        let ring = |lobes: &mut Vec<Lobe>, c: Vec3, (rad, rz): (f64, f64), n: u32, (out, size, flat, rise): (f64, f64, f64, f64), lean: Vec3| {
            for k in 0..n {
                let a = TAU * (f64::from(k) / f64::from(n) + 0.25 * r(110 + k));
                let up = (r(130 + k) - 0.4) * rise * rz;
                let s = size * (0.85 + 0.3 * r(150 + k));
                let off = Vec3::new(a.cos() * out * rad, a.sin() * out * rad, up) + lean;
                lobes.push(Lobe { centre: c + off, radii: Vec3::new(s * rad, s * rad, s * rad * flat) });
            }
        };
        let (trunk_top, hull) = match species {
            Species::Oak | Species::Beech | Species::Ash => {
                let base_share = match species {
                    Species::Oak => 0.22 + 0.1 * r(6),
                    Species::Beech => 0.18 + 0.1 * r(6),
                    _ => 0.32 + 0.1 * r(6),
                };
                // The crown no taller than 1.4 times its width (in a wood
                // the trunks below it show), no flatter than 0.6.
                let rz = (0.5 * h * (1.0 - base_share)).min(1.4 * big).max(0.6 * big);
                let c = Vec3::Z * (h - rz);
                let size = (big, rz);
                let lean = Vec3::new(r(7) - 0.5, r(8) - 0.5, 0.0) * (0.25 * big);
                match (species, variant) {
                    // Oaks: a broad dome of flattish masses; lopsided, in
                    // two big ones; open, the masses apart with sky
                    // between.
                    (Species::Oak, 0) => {
                        lobes.push(Lobe { centre: c, radii: Vec3::new(0.7 * big, 0.7 * big, 0.75 * rz) });
                        ring(&mut lobes, c, size, 6, (0.48, 0.5, 0.8, 0.7), Vec3::ZERO);
                    }
                    (Species::Oak, 1) => {
                        lobes.push(Lobe { centre: c + lean, radii: Vec3::new(0.62 * big, 0.62 * big, 0.7 * rz) });
                        ring(&mut lobes, c, size, 2, (0.4, 0.6, 0.8, 0.5), lean);
                        ring(&mut lobes, c, size, 3, (0.55, 0.42, 0.75, 0.9), -lean);
                    }
                    (Species::Oak, _) => {
                        lobes.push(Lobe { centre: c - Vec3::Z * (0.2 * rz), radii: Vec3::new(0.45 * big, 0.45 * big, 0.5 * rz) });
                        ring(&mut lobes, c, size, 5, (0.6, 0.42, 0.8, 0.9), Vec3::ZERO);
                    }
                    // Beeches: an egg; a taller one, a dome on top.
                    (Species::Beech, 0) => {
                        lobes.push(Lobe { centre: c, radii: Vec3::new(0.82 * big, 0.82 * big, 0.85 * rz) });
                        ring(&mut lobes, c, size, 4, (0.35, 0.52, 1.1, 0.6), Vec3::ZERO);
                    }
                    (Species::Beech, _) => {
                        lobes.push(Lobe { centre: c - Vec3::Z * (0.15 * rz), radii: Vec3::new(0.8 * big, 0.8 * big, 0.75 * rz) });
                        lobes.push(Lobe { centre: c + Vec3::Z * (0.45 * rz) + lean * 0.5, radii: Vec3::new(0.55 * big, 0.55 * big, 0.5 * rz) });
                        ring(&mut lobes, c, size, 3, (0.4, 0.5, 1.1, 0.5), Vec3::ZERO);
                    }
                    // Ash: loose clumps on upswept branches, a vase.
                    (_, v) => {
                        lobes.push(Lobe { centre: c + Vec3::Z * (0.25 * rz), radii: Vec3::new(0.4 * big, 0.4 * big, 0.45 * rz) });
                        ring(&mut lobes, c + Vec3::Z * (0.1 * rz), size, if v == 0 { 5 } else { 4 }, (0.6, 0.4, 1.1, 0.8), lean);
                    }
                }
                (h - rz, Lobe { centre: c, radii: Vec3::new(0.95 * big, 0.95 * big, rz) })
            }
            Species::Spruce => {
                // A cone from low on the trunk to the top: narrow, broad,
                // or in two tiers.
                let rad = big.min(0.35 * h);
                let base = h * (0.08 + 0.1 * r(4));
                let across = if variant == 0 { 0.75 } else { 1.0 };
                lobes.push(Lobe { centre: Vec3::Z * base, radii: Vec3::new(rad * across, rad * across, h - base) });
                if variant == 2 {
                    let z = base + 0.35 * (h - base);
                    lobes.push(Lobe { centre: Vec3::Z * z, radii: Vec3::new(0.8 * rad, 0.8 * rad, h - z) });
                }
                (base + 0.5, Lobe { centre: Vec3::Z * (0.5 * (base + h)), radii: Vec3::new(0.7 * rad * across, 0.7 * rad * across, 0.5 * (h - base)) })
            }
            Species::Pine => {
                // Bare up to 0.55 .. 0.7 of the height, then a few flat
                // masses, the top flattened.
                let base = h * (0.55 + 0.15 * r(4));
                let rz = 0.5 * (h - base);
                let c = Vec3::Z * (base + rz);
                let rad = big.min(0.35 * h);
                lobes.push(Lobe { centre: c, radii: Vec3::new(0.55 * rad, 0.55 * rad, 0.7 * rz) });
                ring(&mut lobes, c, (rad, rz), 3 + variant, (0.45, 0.5, 0.55, 0.6), Vec3::ZERO);
                (c.z - 0.3 * rz, Lobe { centre: c, radii: Vec3::new(0.9 * rad, 0.9 * rad, rz) })
            }
        };
        Self { species, variant, lobes, trunk_top, trunk_radius, hull }
    }

    /// Whether `p` (from the base) is deep inside a lobe other than
    /// `skip`: a leaf card there would never be seen.
    fn buried(&self, p: Vec3, skip: usize) -> bool {
        self.species != Species::Spruce && self.lobes.iter().enumerate().any(|(k, l)| k != skip && l.depth(p) < 0.7)
    }
}

/// How a crown's leaf cards are laid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cards {
    /// About this many.
    pub count: usize,
    /// About this half size [m].
    pub half: f64,
    /// This share of the way from a lobe's centre to its surface (and up
    /// to a quarter more).
    pub out: f64,
    /// Only on the upper half of the lobes: where a crown meets the sky.
    pub upper: bool,
}

/// Leaf cards round a crown standing at `base`: spread over the lobes by
/// their surface, each facing the eye in the shader (`Detail::Leaves`) and
/// turned at random, lit by the crown's outward normal there (bent towards
/// the lobe's own), darker deeper in the crown and lower down.
pub fn leaf_cards(crown: &Crown, base: Vec3, seed: u32, cards: Cards, color: [f32; 3]) -> Mesh {
    let Cards { count, half, out, upper } = cards;
    let mut m = Mesh::new();
    let cone = crown.species == Species::Spruce;
    let areas: Vec<f64> = crown.lobes.iter().map(|l| (l.radii.x * l.radii.y + l.radii.x * l.radii.z + l.radii.y * l.radii.z) / 3.0).collect();
    let total: f64 = areas.iter().sum::<f64>().max(1e-9);
    let hull = crown.hull;
    let mut salt = 1000u32;
    for (k, lobe) in crown.lobes.iter().enumerate() {
        let n = ((count as f64 * areas[k] / total).round() as usize).max(1);
        for _ in 0..n {
            salt += 7;
            let r = |i: u32| rand(seed, salt + i);
            let (p, normal) = if cone {
                // On the cone: some way up it, the radius there.
                let f = r(0).powf(0.8);
                let a = TAU * r(1);
                let rad = lobe.radii.x * (1.0 - f) * (out + 0.2 * r(2));
                let p = lobe.centre + Vec3::new(a.cos() * rad, a.sin() * rad, f * lobe.radii.z * 0.95);
                (p, Vec3::new(a.cos(), a.sin(), lobe.radii.x / lobe.radii.z).try_normalize().unwrap_or(Vec3::Z))
            } else {
                // A direction on the sphere, more up than down (the
                // underside is in shade and seen less).
                let z = if upper { r(0).sqrt() } else { 2.0 * r(0).powf(0.85) - 1.0 };
                let a = TAU * r(1);
                let ring = (1.0 - z * z).max(0.0).sqrt();
                let d = Vec3::new(ring * a.cos(), ring * a.sin(), z);
                let p = lobe.centre + Vec3::new(d.x * lobe.radii.x, d.y * lobe.radii.y, d.z * lobe.radii.z) * (out + 0.25 * r(2));
                let own = Vec3::new(d.x / lobe.radii.x, d.y / lobe.radii.y, d.z / lobe.radii.z).try_normalize().unwrap_or(Vec3::Z);
                let q = p - hull.centre;
                let whole = Vec3::new(q.x / hull.radii.x, q.y / hull.radii.y, q.z / hull.radii.z).try_normalize().unwrap_or(Vec3::Z);
                (p, (own * 0.4 + whole * 0.6).try_normalize().unwrap_or(Vec3::Z))
            };
            if crown.buried(p, k) {
                continue;
            }
            let q = p - hull.centre;
            let outward = Vec3::new(q.x / hull.radii.x, q.y / hull.radii.y, q.z / hull.radii.z).length().min(1.2);
            let height = (q.z / hull.radii.z).clamp(-1.0, 1.0);
            let shade = (0.62 + 0.3 * outward + 0.12 * height) * (0.88 + 0.24 * r(3));
            let s = half * (0.75 + 0.5 * r(4));
            let (sn, cs) = (TAU * r(5)).sin_cos();
            let first = m.vertices.len() as u32;
            for (cx, cy) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                let uv = [(s * (cs * cx - sn * cy)) as f32, (s * (sn * cx + cs * cy)) as f32];
                m.vertices.push(MeshVertex { position: f32x3(base + p), normal: f32x3(normal), color: color.map(|c| c * shade as f32), uv });
            }
            m.indices.extend([0, 1, 2, 0, 2, 3].map(|i| first + i));
        }
    }
    m
}

/// A tree's leaves in a season: their colour, and how fully they clothe
/// the crown, 0 .. 1 (a broadleaf in winter is bare twigs: little).
pub fn foliage_tone(t: &Tree, species: Species, season: Season) -> ([f32; 3], f64) {
    let r = |salt: u32| rand(t.seed, salt);
    let mix = |c: &mut [f64; 3], to: [f64; 3], w: f64| {
        for (a, b) in c.iter_mut().zip(to) {
            *a += (b - *a) * w;
        }
    };
    if species.conifer() {
        let mut g = [0.024 + 0.008 * r(1), 0.052 + 0.012 * r(2), 0.026 + 0.006 * r(3)];
        // A little duller and browner in winter.
        mix(&mut g, [0.03, 0.04, 0.024], 0.5 * (1.0 - season.leaf()));
        return (g.map(|c| c as f32), 1.0);
    }
    let mut c = match species {
        Species::Oak => [0.045 + 0.02 * r(1), 0.08 + 0.03 * r(2), 0.022 + 0.01 * r(3)],
        Species::Beech => [0.055 + 0.03 * r(1), 0.105 + 0.04 * r(2), 0.026 + 0.012 * r(3)],
        _ => [0.06 + 0.03 * r(1), 0.11 + 0.04 * r(2), 0.03 + 0.015 * r(3)],
    };
    mix(&mut c, [0.1, 0.16, 0.035], 0.7 * season.fresh());
    // Autumn: each tree at its own pace, each kind its own colour.
    let turn = (season.turn() * (0.7 + 0.6 * r(4))).min(1.0);
    let autumn = match species {
        Species::Beech => [0.2, 0.075, 0.018],
        Species::Oak => [0.13, 0.09, 0.025],
        _ => [0.16, 0.14, 0.03],
    };
    mix(&mut c, autumn, turn);
    let leaf = season.leaf();
    mix(&mut c, TWIGS.map(f64::from), 1.0 - leaf);
    let open = if species == Species::Ash { 0.85 } else { 1.0 };
    (c.map(|c| c as f32), open * (0.3 + 0.7 * leaf))
}

/// Bare twigs and branches, seen together.
const TWIGS: [f32; 3] = [0.05, 0.043, 0.036];
const BARK: [f32; 3] = [0.05, 0.042, 0.035];

fn add_tree(b: &mut Batches, t: &Tree, season: Season, toward: Vec3) {
    let crown = Crown::of(t);
    let species = crown.species;
    let (color, density) = foliage_tone(t, species, season);
    let base = t.base;
    let leaves = if species.conifer() { Look::Needles } else { Look::Leaves };
    let leafy = |m: Mesh| if species.conifer() { needles(m) } else { m };
    let trunk = |top: f64, segments: usize| bark(tube(base - Vec3::Z * 0.3, base + Vec3::Z * top, crown.trunk_radius, segments));
    // The core is leaves too, seen deeper in: a little darker.
    let core_color = color.map(|c| c * 0.8);
    if species == Species::Spruce {
        // Near: the trunk, the tiered cores inside the needles, cards on
        // them; mid: one cone and a few big cards; far: a coarse cone.
        let lobe = crown.lobes[0];
        let mut near = trunk(crown.trunk_top, 6);
        for l in &crown.lobes {
            let core = spruce_core(l.radii.x, l.radii.z).with_color(core_color);
            near.append(&leafy(core.transformed(Quat::from_axis_angle(Vec3::Z, rand(t.seed, 5) * TAU), base + l.centre)));
        }
        b.add(Look::Crown, Range::Near, base, &near);
        let n = (2.2 * lobe.radii.z).clamp(16.0, 48.0) as usize;
        b.add(leaves, Range::Near, base, &front_first(leaf_cards(&crown, base, t.seed, Cards { count: n, half: (0.32 * lobe.radii.x).clamp(0.45, 1.3), out: 1.0, upper: false }, color), toward));
        let one = leafy(lathe(&[[0.0, 0.0], [lobe.radii.x * 0.8, 0.0], [0.0, lobe.radii.z]], 6, false).with_color(core_color).transformed(Quat::IDENTITY, base + lobe.centre));
        b.add(Look::Foliage, Range::Mid, base, &one);
        b.add(leaves, Range::Mid, base, &leaf_cards(&crown, base, t.seed ^ 0x55, Cards { count: 4, half: (0.35 * lobe.radii.x).clamp(0.6, 1.8), out: 1.0, upper: false }, color));
        let far = leafy(lathe(&[[0.0, 0.0], [lobe.radii.x * 0.9, 0.0], [0.0, lobe.radii.z]], 4, false).with_color(color.map(|c| c * 0.8)).transformed(Quat::IDENTITY, base + lobe.centre));
        b.add(Look::Foliage, Range::Far, base, &far);
        return;
    }
    // Broadleaves and pines: near, the trunk and branches, a solid core of
    // the lobes shrunk inside cards of leaves; from mid range out a haze of
    // leaves the size of the crown (APE-151). Bare in winter (APE-129): no
    // core, the limbs out into the crown and cards of twigs through it, the
    // sky between; from mid range out a haze of twigs (APE-147), as a
    // pine's needles.
    let hull = crown.hull;
    let bare = !species.conifer() && season.leaf() < BARE;
    let core = 0.55 + 0.17 * density;
    let mut near = if bare { limbs(&crown, base, t.seed, true) } else { trunk(crown.trunk_top, 7) };
    if !bare {
        for (k, l) in crown.lobes.iter().enumerate().take(4) {
            let from = base + Vec3::Z * (crown.trunk_top - 0.3 * hull.radii.z * k as f64 / 4.0);
            let to = base + l.centre;
            if (to - from).length() > 1.0 {
                near.append(&bark(tube(from, to, crown.trunk_radius * 0.45, 5)));
            }
        }
        for (k, l) in crown.lobes.iter().enumerate() {
            near.append(&leafy(lump(8, base + l.centre, l.radii * core, 0.12, t.seed.wrapping_add(k as u32), (base + hull.centre, 0.15), core_color)));
        }
    }
    b.add(Look::Crown, Range::Near, base, &near);
    let mean_lobe = crown.lobes.iter().map(|l| 0.5 * (l.radii.x + l.radii.z)).sum::<f64>() / crown.lobes.len() as f64;
    let cards = if bare {
        // Through the crown, not on it: nothing solid fills it. As
        // big as the leaves' (APE-142: at half a lobe the twigs hung
        // well past the limbs, and nearly every pixel of a near winter
        // crown is several cards deep, none of them hiding the next).
        Cards { count: (5.0 * crown.lobes.len() as f64).clamp(14.0, 36.0) as usize, half: (0.4 * mean_lobe).clamp(0.6, 1.6), out: 0.55, upper: false }
    } else {
        Cards { count: (8.0 * crown.lobes.len() as f64 * density).clamp(14.0, 48.0) as usize, half: (0.4 * mean_lobe).clamp(0.5, 1.6), out: 0.8, upper: false }
    };
    b.add(leaves, Range::Near, base, &front_first(leaf_cards(&crown, base, t.seed, cards, color), toward));
    let mid_core = if bare { 0.45 } else { core + 0.05 };
    let mid_trunk = trunk(hull.centre.z - 0.4 * hull.radii.z, 4);
    let mid = leafy(lump(7, base + hull.centre, hull.radii * mid_core, 0.1, t.seed, (base + hull.centre, 0.3), core_color));
    // A haze of twigs, needles or leaves the size of the crown (APE-147: a
    // bare broadleaf and a pine; APE-151: a broadleaf in leaf too, its
    // haze dense, solid in the middle and ragged at the rim, where the
    // lump showed six-sided against the sky), the lump it replaced casting
    // its shadow (the shadow map has no see-through crowns). A bare crown's boughs show through its haze; drawn as the
    // trunks are (lit per pixel, they are few pixels; in the haze's mesh,
    // lit at its vertices, they were most of its vertices). In leaf, the
    // haze is the crown's leaves and its core further in together: between
    // their colours.
    let haze = |segments: usize| {
        if bare || species.conifer() {
            leafy(haze_lump(segments, base, &crown, t.seed, color))
        } else {
            in_leaf(haze_lump(segments, base, &crown, t.seed, color.map(|c| c * 0.85)))
        }
    };
    b.add(Look::Haze, Range::Mid, base, &haze(8));
    b.add(Look::CrownShadow, Range::Mid, base, &mid);
    b.add(Look::Foliage, Range::Mid, base, &if bare { limbs(&crown, base, t.seed, false) } else { mid_trunk });
    // A pine's few big cards on top, where the crown meets the sky. A
    // broadleaf, none: its haze is the twigs (APE-147; its six twig cards
    // were two thirds of a January scene's leaf pixels before APE-142
    // shrank them) or the leaves, ragged at the rim (APE-151: its four
    // cards stood out above it, paler, as puffs on the skyline).
    if species.conifer() {
        let whole = Crown { lobes: vec![Lobe { centre: hull.centre, radii: hull.radii * 0.9 }], ..crown.clone() };
        let cards = Cards { count: 4, half: (0.3 * hull.radii.x).clamp(0.6, 2.0), out: 0.92, upper: true };
        b.add(leaves, Range::Mid, base, &leaf_cards(&whole, base, t.seed, cards, color));
    }
    // Far off a coarser haze (APE-151: in leaf a solid five-sided lump,
    // pointed diamonds in rows along the far woods).
    b.add(Look::Haze, Range::Far, base, &haze(6));
}

/// A tree of the measured far land (APE-153) as a circuit tree is from mid
/// range out ([`add_tree`]): over `near` its crown a haze of twigs, needles
/// or leaves on eight sides, and its trunk (bare, its trunk and boughs);
/// over `far` the haze on six. None of it casts a shadow, as nothing in the
/// far land does.
pub(crate) fn add_far_tree(b: &mut Batches, t: &Tree, season: Season, near: Range, far: Range) {
    let crown = Crown::of(t);
    let species = crown.species;
    let (color, _) = foliage_tone(t, species, season);
    let base = t.base;
    let hull = crown.hull;
    let bare = !species.conifer() && season.leaf() < BARE;
    let haze = |segments: usize| {
        if species.conifer() {
            needles(haze_lump(segments, base, &crown, t.seed, color))
        } else if bare {
            haze_lump(segments, base, &crown, t.seed, color)
        } else {
            in_leaf(haze_lump(segments, base, &crown, t.seed, color.map(|c| c * 0.85)))
        }
    };
    b.add(Look::Haze, near, base, &haze(8));
    let trunk = if bare { limbs(&crown, base, t.seed, false) } else { bark(tube(base - Vec3::Z * 0.3, base + Vec3::Z * (hull.centre.z - 0.4 * hull.radii.z), crown.trunk_radius, 4)) };
    b.add(Look::FarBark, near, base, &trunk);
    b.add(Look::Haze, far, base, &haze(6));
}

/// The lump a hazy crown is drawn on (`Look::Haze`), `segments` round: the
/// crown's hull, a little smaller (its rim is all but clear, and every
/// pixel of it is shaded) and a little uneven, its normals the hull's own
/// (the shader takes n.v for the chord through it, nothing at the rim).
fn haze_lump(segments: usize, base: Vec3, crown: &Crown, seed: u32, color: [f32; 3]) -> Mesh {
    let hull = crown.hull;
    lump(segments, base + hull.centre, hull.radii * HAZE_SIZE, 0.1, seed, (base + hull.centre, 0.0), color)
}

/// A hazy crown's lump, of the hull.
const HAZE_SIZE: f64 = 0.88;

/// A spruce's solid core up close (APE-138), inside a cone of needle cards
/// `radius` wide at its foot and `height` tall: a cone out to 0.75 of the
/// cards' radius all the way up (APE-129 had 0.6 at the foot, less higher
/// up, and it hardly showed), its underside a shallow cone (no flat disc
/// under an upper tier). Its sides lit as facing out and a little down,
/// as the needles hang on a spruce's drooping branches, not up the cone's
/// slope: the crown's shading cuts a mass to needles where it faces away
/// from the eye (its rim, `ps_crown`), and from under the crown, looking
/// up it from the track, a slope facing up was all rim and the core all
/// but vanished. Open at the tip (a ring, not a point whose normal, up,
/// would turn the whole side's). 10 sides, 30 triangles.
fn spruce_core(radius: f64, height: f64) -> Mesh {
    const REACH: f64 = 0.75;
    const DOWN: f64 = 0.25;
    let at = |z: f64| [REACH * radius * (1.0 - z), z * height];
    let mut m = lathe(&[[0.0, 0.0], at(0.1), at(0.92)], 10, false);
    for v in &mut m.vertices {
        let out = Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), 0.0);
        if v.normal[2] > 0.0 && out.length() > 1e-6 {
            v.normal = f32x3(out * (DOWN.cos() / out.length()) - Vec3::Z * DOWN.sin());
        }
    }
    m
}

/// A bare crown's limbs (APE-134), three levels of them, each tapering to
/// a point and bent: from the trunk's top a bough out through each lobe
/// (rising, then arching), from along it branches out to the lobe's
/// surface, more up than down, and from along each of those three twigs
/// on out of it, either side by turns, about half the branch's length
/// (APE-138: two of a third, they hardly showed; the branches three
/// sided to pay for the third). The trunk with them,
/// tapering on up into the crown instead of stopping blunt where the
/// boughs leave it: beeches and ashes carry it up near the top, an oak a
/// short way. About as many triangles as the straight, blunt tubes they
/// replace (APE-129). Without `branches`, only the trunk and the boughs,
/// fewer sided: a hazy crown's from mid range (APE-147).
fn limbs(crown: &Crown, base: Vec3, seed: u32, branches: bool) -> Mesh {
    let mut m = Mesh::new();
    let hull = crown.hull;
    let r0 = crown.trunk_radius;
    // A quadratic Bézier from `a` to `b` through `c`, and its point at `t`.
    let bezier = |a: Vec3, c: Vec3, b: Vec3, t: f64| a * ((1.0 - t) * (1.0 - t)) + c * (2.0 * t * (1.0 - t)) + b * (t * t);
    let top = base + Vec3::Z * crown.trunk_top;
    let lead = if matches!(crown.species, Species::Beech | Species::Ash) { Vec3::new(0.0, 0.0, 1.4) } else { Vec3::new(0.0, 0.0, 0.5) };
    let end = base + hull.centre + (lead + Vec3::new(rand(seed, 390) - 0.5, rand(seed, 391) - 0.5, 0.0)) * (0.6 * hull.radii.z);
    let bend = 0.5 * (top + end) + Vec3::new(rand(seed, 392) - 0.5, rand(seed, 393) - 0.5, 0.0) * (0.3 * hull.radii.x);
    let mut trunk = vec![base - Vec3::Z * 0.3, base + Vec3::Z * (0.5 * crown.trunk_top)];
    trunk.extend([0.0, 0.5, 1.0].iter().map(|&t| bezier(top, bend, end, t)));
    m.append(&limb(&trunk, 1.1 * r0, 0.7, if branches { 7 } else { 4 }));
    for (k, l) in crown.lobes.iter().enumerate() {
        let k = k as u32;
        let r = |salt: u32| rand(seed, 400 + 32 * k + salt);
        let from = base + Vec3::Z * (crown.trunk_top - 0.3 * hull.radii.z * r(0));
        // The bough runs out into its lobe, rising off the trunk and
        // arching over, a little to one side.
        let to = base + l.centre + Vec3::new(r(1) - 0.5, r(2) - 0.5, 0.2) * l.radii.x * 0.6;
        let reach = to - from;
        let len = reach.length();
        if len < 0.5 {
            continue;
        }
        let side = Vec3::Z.cross(reach).try_normalize().unwrap_or(Vec3::X);
        let bend = 0.5 * (from + to) + Vec3::Z * (len * (0.08 + 0.17 * r(3))) + side * (len * 0.25 * (r(4) - 0.5));
        let bough: Vec<Vec3> = [0.0, 0.4, 0.75, 1.0].iter().map(|&t| bezier(from, bend, to, t)).collect();
        let rb = r0 * (0.4 + 0.15 * r(5));
        m.append(&limb(&bough, rb, 0.85, if branches { 5 } else { 3 }));
        for j in 0..if branches { 3 } else { 0 } {
            // From along the bough, out to the lobe's surface.
            let t = 0.35 + 0.18 * f64::from(j) + 0.1 * r(6 + j);
            let root = bezier(from, bend, to, t);
            let a = TAU * (f64::from(j) / 3.0 + 0.3 * r(9 + j));
            let up = 0.15 + 0.7 * r(12 + j);
            let d = Vec3::new(a.cos() * (1.0 - up * up).sqrt(), a.sin() * (1.0 - up * up).sqrt(), up);
            let tip = base + l.centre + Vec3::new(d.x * l.radii.x, d.y * l.radii.y, d.z * l.radii.z) * (0.85 + 0.15 * r(15 + j));
            let span = tip - root;
            let sl = span.length();
            if sl < 0.3 {
                continue;
            }
            // Sagging under their weight, the tips turned up again.
            let kink = root + span * 0.5 - Vec3::Z * (sl * 0.1 * r(18 + j)) + Vec3::Z.cross(span).try_normalize().unwrap_or(Vec3::X) * (sl * 0.15 * (r(21 + j) - 0.5));
            let rr = rb * (1.0 - 0.85 * t) * 0.85;
            m.append(&limb(&[root, kink, tip], rr, 0.85, 3));
            for i in 0..3u32 {
                // Twigs off the branch, splaying out of it and up.
                let along = 0.3 + 0.2 * f64::from(i) + 0.08 * r(24 + i);
                let (p, dir) = if along < 0.5 {
                    (root + (kink - root) * (2.0 * along), kink - root)
                } else {
                    (kink + (tip - kink) * (2.0 * along - 1.0), tip - kink)
                };
                let dir = dir.try_normalize().unwrap_or(Vec3::Z);
                let out = Vec3::Z.cross(dir).try_normalize().unwrap_or(Vec3::X) * if i % 2 == 0 { 1.0 } else { -1.0 };
                let twig = (dir + out * 0.8 + Vec3::Z * 0.4).try_normalize().unwrap_or(Vec3::Z) * (sl * (0.45 + 0.2 * r(27 + i)));
                m.append(&limb(&[p, p + twig], rr * (1.0 - 0.85 * along) * 0.9, 0.85, 3));
            }
        }
    }
    bark(m)
}

/// A limb along `path`: round, `sides` about, `radius` at its root,
/// tapering to a point at its tip. Open at the root (inside the limb it
/// grows from); the rings turned along the path without twisting.
fn limb(path: &[Vec3], radius: f64, taper: f64, sides: usize) -> Mesh {
    let mut m = Mesh::new();
    let n = path.len();
    if n < 2 {
        return m;
    }
    let tangent = |i: usize| (path[(i + 1).min(n - 1)] - path[i.saturating_sub(1)]).try_normalize().unwrap_or(Vec3::Z);
    let total: f64 = path.windows(2).map(|w| (w[1] - w[0]).length()).sum::<f64>().max(1e-9);
    let mut t = tangent(0);
    let mut u = (if t.z.abs() < 0.9 { Vec3::Z } else { Vec3::X }).cross(t).try_normalize().unwrap_or(Vec3::X);
    let mut s = 0.0;
    let mut rings: Vec<Vec<u32>> = Vec::new();
    for i in 0..n - 1 {
        if i > 0 {
            s += (path[i] - path[i - 1]).length();
            t = tangent(i);
            u = (u - t * u.dot(t)).try_normalize().unwrap_or(u);
        }
        let v = t.cross(u);
        let r = radius * (1.0 - taper * s / total);
        rings.push(
            (0..sides)
                .map(|k| {
                    let (sn, cs) = (TAU * k as f64 / sides as f64).sin_cos();
                    let out = u * cs + v * sn;
                    push(&mut m, path[i] + out * r, out, BARK);
                    (m.vertices.len() - 1) as u32
                })
                .collect(),
        );
    }
    for w in rings.windows(2) {
        for j in 0..sides {
            let k = (j + 1) % sides;
            let (a, b, c, d) = (w[0][j], w[0][k], w[1][k], w[1][j]);
            m.indices.extend([a, b, d, b, c, d]);
        }
    }
    let tip = m.vertices.len() as u32;
    push(&mut m, path[n - 1], tangent(n - 1), BARK);
    let last = &rings[rings.len() - 1];
    for j in 0..sides {
        m.indices.extend([last[j], last[(j + 1) % sides], tip]);
    }
    m
}

/// Leaf cards (four vertices, two triangles each) reordered so those
/// furthest `toward` (horizontal, unit) come first.
fn front_first(m: Mesh, toward: Vec3) -> Mesh {
    let quads = m.vertices.len() / 4;
    let ahead = |q: usize| {
        let p = m.vertices[4 * q].position;
        -(f64::from(p[0]) * toward.x + f64::from(p[1]) * toward.y)
    };
    let mut order: Vec<usize> = (0..quads).collect();
    order.sort_by(|&a, &b| ahead(a).total_cmp(&ahead(b)));
    let mut out = Mesh::new();
    for q in order {
        let first = out.vertices.len() as u32;
        out.vertices.extend_from_slice(&m.vertices[4 * q..4 * q + 4]);
        out.indices.extend([0, 1, 2, 0, 2, 3].map(|i| first + i));
    }
    out
}

/// A conifer's crown: its uv marks it needles for the foliage it is
/// batched with (`Detail::Foliage` maps needles on it, not leaves).
pub(crate) fn needles(mut m: Mesh) -> Mesh {
    for v in &mut m.vertices {
        v.uv = [0.0, 1.0];
    }
    m
}

/// A tree's trunk or branch: bark coloured, its uv marking it bark for the
/// foliage it is batched with (`Detail::Foliage` shades it plain).
/// A broadleaf's crown in leaf as a haze (`Look::Haze`), its uv.y 2: dense
/// leaves, not twigs (APE-151).
pub(crate) fn in_leaf(mut m: Mesh) -> Mesh {
    for v in &mut m.vertices {
        v.uv = [0.0, 2.0];
    }
    m
}

fn bark(m: Mesh) -> Mesh {
    let mut m = m.with_color(BARK);
    for v in &mut m.vertices {
        v.uv = [1.0, 0.0];
    }
    m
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

    /// How long the scenery takes to place and build, in summer and in
    /// winter (bare limbs, APE-134) (run with --ignored --nocapture).
    #[test]
    #[ignore]
    fn build_timing() {
        let file = "tracks/zandvoort.toml";
        for (name, season) in [("summer", Season::default()), ("winter", Season::new(1, 15, 51.0))] {
            let track = Track::load(&data(), file).unwrap();
            let t0 = std::time::Instant::now();
            let sc = Scenery::load(&data(), file, &track).unwrap();
            let t1 = t0.elapsed();
            let built = SceneryMeshes::build(&track, sc, season);
            println!("{file} ({name}): placed in {:.0} ms, meshes in {:.0} ms, {} meshes, {:.3} M triangles", t1.as_secs_f64() * 1e3, (t0.elapsed() - t1).as_secs_f64() * 1e3, built.statics.len(), built.triangles as f64 / 1e6);
        }
    }

    /// The levels of detail of every patch share its origin and their
    /// ranges tile [0, inf) with no overlap (the renderer measures the
    /// range from the origin: APE-102).
    #[test]
    fn levels_of_detail_tile_each_patch() {
        let file = "tracks/zandvoort.toml";
        let track = Track::load(&data(), file).unwrap();
        let built = SceneryMeshes::build(&track, Scenery::load(&data(), file, &track).unwrap(), Season::default());
        let mut patches: HashMap<(u64, u64, String), Vec<[f64; 2]>> = HashMap::new();
        // Meshes drawn at every distance are not levels of anything, nor
        // are the shadows' stand-ins (never seen).
        for m in built.statics.iter().filter(|m| m.draw_range != [0.0, f64::INFINITY] && !m.shadow_only) {
            // A crown up close is the same foliage as further out, only
            // its rim cut to leaves; a haze is too, only see-through.
            let mut material = m.material;
            if material.detail == Detail::Foliage {
                material.detail_params[0] = 0.0;
            }
            let village = m.material == Look::Village.material(Season::default()) && !m.cast_shadows;
            let key = (m.origin.x.to_bits(), m.origin.y.to_bits(), format!("{}{material:?}", if village { "village " } else { "" }));
            patches.entry(key).or_default().push(m.draw_range);
        }
        let mut layered = 0;
        for (key, ranges) in patches.iter_mut() {
            // A level may be drawn in two looks (a pine's haze beside a
            // broadleaf's lump).
            ranges.sort_by(|a, b| a[0].total_cmp(&b[0]));
            ranges.dedup();
            assert_eq!(ranges[0][0], 0.0, "{ranges:?}");
            // Leaf cards stop where the far level's plain lump takes over;
            // the far land's smallest buildings (APE-154) far out, and its
            // ponds under the far level's 80 m cells (APE-355: ground
            // there).
            // So are the far land's sparse woods (crowns under a quarter of
            // the far level's 80 m blocks, APE-153): a patch of scattered
            // dune scrub has only near ones (APE-355).
            let water = format!("{:?}", Look::Water.material(Season::default()));
            let sparse = ranges.as_slice() == [[0.0, crate::horizon::LAND_NEAR]] && key.2.contains("Foliage");
            if !key.2.contains("Leaves") && !key.2.starts_with("village") && !key.2.ends_with(&water) && !sparse {
                assert_eq!(ranges.last().unwrap()[1], f64::INFINITY, "{ranges:?} {} at ({}, {})", key.2, f64::from_bits(key.0), f64::from_bits(key.1));
            }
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

    /// An open stand (APE-359): closed bays rising row by row from the
    /// fascia to its back rail at the stand's height, with no roof; the
    /// seats in the photo's colour (linear, dimmed), the aisles light.
    #[test]
    fn an_open_stand_rakes_up_to_its_height() {
        let stand = Block {
            front: Vec3::new(10.0, 5.0, 2.0),
            along: Vec3::X,
            back: Vec3::Y,
            length: 50.0,
            depth: 24.0,
            height: 14.0,
            roof: false,
            colour: Some([60, 80, 150]),
        };
        let mut b = Batches::new(PATCH, Season::default());
        add_open_stand(&mut b, &stand);
        let meshes: Vec<&Mesh> = b.map.values().collect();
        assert!(b.map.keys().all(|k| k.0 == Look::Matte), "no steel: no roof or columns");
        let all: Vec<[f32; 3]> = meshes.iter().flat_map(|m| m.vertices.iter().map(|v| v.position)).collect();
        let top = all.iter().map(|p| p[2]).fold(f32::MIN, f32::max);
        assert!((f64::from(top) - (stand.front.z + stand.height)).abs() < 0.05, "top {top}");
        let bays = (stand.length / OPEN_BAY).round() as usize;
        let seat = photo_albedo([60, 80, 150]);
        let (seats, aisles) = meshes.iter().flat_map(|m| m.vertices.iter()).fold((0, 0), |(s, a), v| (s + usize::from(v.color == seat), a + usize::from(v.color == OPEN_AISLE_COLOUR)));
        assert!(seats > 0 && aisles > 0 && bays == 3);
        let mut whole = Mesh::new();
        for m in meshes {
            whole.append(m);
        }
        assert!(whole.signed_volume() > 0.0);
    }

    /// Every piece of every library track's scenery builds into closed
    /// meshes where it should, and the start lights light up in order.
    #[test]
    fn scenery_meshes_for_zandvoort() {
        let track = Track::load(&data(), "tracks/zandvoort.toml").unwrap();
        let sc = Scenery::load(&data(), "tracks/zandvoort.toml", &track).unwrap();
        let built = SceneryMeshes::build(&track, sc, Season::default());
        assert!(!built.statics.is_empty());
        assert_eq!(built.lamps.len(), 12);
        for m in &built.statics {
            assert!(m.indices.iter().all(|&i| (i as usize) < m.vertices.len()));
            // The far land's patches are bigger; the sea beyond its grid
            // (APE-355) runs on 40 km, level (a few mm in f32 there).
            let patch = if m.cast_shadows { PATCH } else { 1000.0 } as f32;
            let reach = if m.material == Look::Water.material(Season::default()) { (apex_track::horizon::SEA_REACH + 15_000.0) as f32 } else { 2.0 * patch + 100.0 };
            assert!(m.vertices.iter().all(|v| v.position[..2].iter().all(|c| c.abs() < reach)), "relative to the patch");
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

    fn tree(seed: u32, height: f64, crown: f64, conifer: bool) -> Tree {
        Tree { base: Vec3::new(10.0, -20.0, 3.0), height, crown, conifer, seed }
    }

    /// Every species comes in all three shapes; each crown stays within
    /// the measured tree (its top at the tree's height, as wide as the
    /// measured crown, give or take its lobes' bulge), its lobes above the
    /// ground and inside its hull's reach; wide trees are mostly oaks.
    #[test]
    fn crowns_come_in_a_few_shapes_per_species() {
        let mut seen = HashMap::new();
        let mut oaks_wide = 0;
        for seed in 0..3000u32 {
            let (h, r) = (8.0 + 20.0 * rand(seed, 900), 0.8 + 6.0 * rand(seed, 901));
            let t = tree(seed.wrapping_mul(2_654_435_761), h, r.min(0.45 * h + 1.0), rand(seed, 902) < 0.15);
            let c = Crown::of(&t);
            *seen.entry((c.species, c.variant)).or_insert(0) += 1;
            assert_eq!(c.species.conifer(), t.conifer);
            assert!(!c.lobes.is_empty() && c.trunk_radius > 0.0 && c.trunk_top > 0.0 && c.trunk_top < h);
            // An ellipsoid's top and a cone's tip alike.
            let top = c.lobes.iter().map(|l| l.centre.z + l.radii.z).fold(0.0, f64::max);
            assert!(top > 0.75 * h && top < 1.2 * h, "{c:?}: top {top:.1} of {h:.1}");
            let wide = c.lobes.iter().map(|l| l.centre.x.hypot(l.centre.y) + l.radii.x).fold(0.0, f64::max);
            assert!(wide > 0.5 * t.crown.min(0.35 * h) && wide < 1.6 * t.crown.max(0.8) + 0.5, "{c:?}: {wide:.1} wide for a {:.1} crown", t.crown);
            assert!(c.lobes.iter().all(|l| l.centre.z - l.radii.z > -0.5 || c.species == Species::Spruce), "{c:?}");
            if t.crown / h > 0.42 && !t.conifer {
                oaks_wide += usize::from(c.species == Species::Oak);
            }
        }
        for species in [Species::Oak, Species::Beech, Species::Ash, Species::Spruce, Species::Pine] {
            for variant in 0..3 {
                // Beeches have two shapes (an egg, a taller egg).
                let expected = !(species == Species::Beech && variant == 2) || seen.contains_key(&(species, variant));
                assert!(!expected || seen.get(&(species, variant)).is_some_and(|&n| n > 10), "{species:?} {variant}: {seen:?}");
            }
        }
        assert!(oaks_wide > 100, "{oaks_wide} wide oaks");
    }

    /// A bare broadleaf's limbs (APE-134): each tapers to a point (a limb
    /// is thinnest at its tip), all of them inside the crown's reach, at
    /// no more than ~100 triangles a lobe; a limb faces out.
    #[test]
    fn bare_limbs_taper_and_stay_cheap() {
        let path = [Vec3::ZERO, Vec3::new(1.0, 0.2, 1.0), Vec3::new(3.0, 0.0, 1.5)];
        let l = limb(&path, 0.2, 0.85, 5);
        assert_eq!(l.indices.len() / 3, 2 * 5 + 5);
        let tip = l.vertices.last().unwrap().position;
        assert_eq!(tip, f32x3(path[2]), "a point at the tip");
        for v in &l.vertices[..10] {
            let p = Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2]));
            let n = Vec3::new(f64::from(v.normal[0]), f64::from(v.normal[1]), f64::from(v.normal[2]));
            let axis = if v.position[0] < 0.5 { path[0] } else { path[1] };
            assert!(n.dot(p - axis) > 0.0, "normals out");
        }
        let radius = |ring: usize| {
            let v = l.vertices[5 * ring].position;
            let c = path[ring];
            Vec3::new(f64::from(v[0]) - c.x, f64::from(v[1]) - c.y, f64::from(v[2]) - c.z).length()
        };
        assert!((radius(0) - 0.2).abs() < 1e-6 && radius(1) < 0.15, "{} {}", radius(0), radius(1));
        for seed in [7u32, 99, 31337, 424_242] {
            let t = tree(seed, 16.0, 5.0, false);
            let crown = Crown::of(&t);
            let m = limbs(&crown, t.base, t.seed, true);
            let tris = m.indices.len() / 3;
            assert!(tris > 40 * crown.lobes.len() && tris <= 100 * crown.lobes.len(), "{tris} for {} lobes", crown.lobes.len());
            // The trunk and boughs alone, a hazy crown's from mid range.
            let boughs = limbs(&crown, t.base, t.seed, false).indices.len() / 3;
            assert!(boughs <= 16 * crown.lobes.len() + 30, "{boughs} for {} lobes", crown.lobes.len());
            let h = crown.hull;
            for v in &m.vertices {
                assert_eq!(v.uv, [1.0, 0.0], "bark");
                let p = Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2])) - t.base;
                // The trunk below the boughs aside.
                if p.z < crown.trunk_top - 0.3 * h.radii.z - 0.01 {
                    assert!(p.x.hypot(p.y) < 1.2 * crown.trunk_radius, "{p:?}");
                    continue;
                }
                let q = p - h.centre;
                assert!(Vec3::new(q.x / h.radii.x, q.y / h.radii.y, q.z / h.radii.z).length() < 1.6, "{q:?} outside {h:?}");
            }
        }
    }

    /// A spruce's core (APE-138): 30 triangles, out to 0.75 of the cards'
    /// cone and no further, and from under the crown (12 m out, a metre
    /// below its foot, looking up at 0.4 .. 0.9 of its height) the side
    /// facing the eye faces it well enough that the crown's shading keeps
    /// it solid (its rim cut starts at 0.7), where a plain cone's did not.
    #[test]
    fn a_spruce_core_stays_solid_from_under_the_crown() {
        let (radius, height) = (2.4, 16.0);
        let m = spruce_core(radius, height);
        assert_eq!(m.indices.len() / 3, 30);
        for v in &m.vertices {
            let p = Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2]));
            assert!(p.x.hypot(p.y) <= 0.75 * radius * (1.0 - p.z / height) + 1e-3 && p.z >= -1e-6 && p.z < height, "{p:?}");
        }
        let eye = Vec3::new(12.0, 0.0, -1.0);
        let facing = |m: &Mesh| {
            // The side's normal nearest the eye (the bottom's faces down),
            // against the way to the eye from 0.4 .. 0.9 of the height.
            let side = m.vertices.iter().filter(|v| v.position[0] > 0.0 && v.position[1].abs() < 1e-3).max_by(|a, b| a.normal[2].total_cmp(&b.normal[2])).unwrap();
            let n = Vec3::new(f64::from(side.normal[0]), f64::from(side.normal[1]), f64::from(side.normal[2]));
            (4..=9)
                .map(|k| {
                    let z = 0.1 * f64::from(k) * height;
                    let p = Vec3::new(0.75 * radius * (1.0 - z / height), 0.0, z);
                    n.dot((eye - p).try_normalize().unwrap())
                })
                .fold(f64::INFINITY, f64::min)
        };
        let plain = lathe(&[[0.0, 0.0], [0.75 * radius, 0.0], [0.0, 0.92 * height]], 10, false);
        assert!(facing(&m) > 0.75, "core {:.2}", facing(&m));
        assert!(facing(&plain) < 0.7, "plain cone {:.2}", facing(&plain));
    }

    /// Leaf cards: four vertices a card sharing its centre, their uv the
    /// corners of a square about it (turned), about as many as asked for,
    /// on the crown's surface (not buried in another lobe), lit from
    /// outward, and darker deeper in.
    #[test]
    fn leaf_cards_wrap_the_crown() {
        for (seed, conifer) in [(7u32, false), (99, false), (1234, true), (31337, false)] {
            let t = tree(seed, 16.0, 5.0, conifer);
            let crown = Crown::of(&t);
            let cards = leaf_cards(&crown, t.base, seed, Cards { count: 48, half: 1.0, out: 0.8, upper: false }, [0.05, 0.1, 0.03]);
            let n = cards.vertices.len() / 4;
            assert_eq!(cards.vertices.len(), 4 * n);
            assert_eq!(cards.indices.len(), 6 * n);
            assert!((24..=60).contains(&n), "{:?}: {n} cards", crown.species);
            for card in cards.vertices.chunks(4) {
                assert!(card.iter().all(|v| v.position == card[0].position && v.normal == card[0].normal));
                let s = (card[0].uv[0].hypot(card[0].uv[1])) / 2f32.sqrt();
                assert!((0.7..=1.3).contains(&s), "half size {s}");
                for k in 0..4 {
                    let (a, b) = (card[k].uv, card[(k + 1) % 4].uv);
                    assert!(((a[0] - b[0]).hypot(a[1] - b[1]) - 2.0 * s).abs() < 1e-4, "a square");
                    assert!((a[0] + card[(k + 2) % 4].uv[0]).abs() < 1e-5, "about the centre");
                }
                let p = Vec3::new(f64::from(card[0].position[0]), f64::from(card[0].position[1]), f64::from(card[0].position[2])) - t.base;
                let nrm = Vec3::new(f64::from(card[0].normal[0]), f64::from(card[0].normal[1]), f64::from(card[0].normal[2]));
                assert!((nrm.length() - 1.0).abs() < 1e-4);
                let out = p - crown.hull.centre;
                assert!(nrm.dot(out.try_normalize().unwrap_or(Vec3::Z)) > -0.3, "{:?}: lit from inside at {p:?}", crown.species);
                if crown.species != Species::Spruce {
                    assert!(crown.lobes.iter().all(|l| l.depth(p) > 0.69) || crown.lobes.len() == 1, "buried card");
                    assert!(crown.lobes.iter().any(|l| l.depth(p) < 1.15), "a card off the crown at {p:?}");
                }
            }
        }
    }

    /// The year: bare broadleaves in winter, fresh leaves in May, full in
    /// summer, turned in late October; ripe crops in August; the southern
    /// hemisphere half a year on. A winter broadleaf is twigs (brown-grey,
    /// sparse), a winter conifer still green.
    #[test]
    fn far_crowns_are_a_haze() {
        // APE-147: from mid range out a bare broadleaf's crown and a
        // pine's are a see-through haze as big as the crown, never a solid
        // lump (dark six-sided lollipops on the skyline); the lump they
        // replace still casts their shadow, never seen. APE-151: a
        // broadleaf in leaf too, a haze of leaves (uv.y 2); twigs' and
        // needles' are 0 and 1.
        let meshes = |t: &Tree, season: Season| {
            let mut b = Batches::new(PATCH, season);
            add_tree(&mut b, t, season, Vec3::X);
            b.into_static()
        };
        let (winter, summer) = (Season::new(1, 15, 51.4), Season::new(6, 20, 51.4));
        let oak = (0..).map(|s| tree(s, 15.0, 6.0, false)).find(|t| Species::of(t) == Species::Oak).unwrap();
        let pine = (0..).map(|s| tree(s, 15.0, 4.0, true)).find(|t| Species::of(t) == Species::Pine).unwrap();
        let far_off = |m: &&StaticMesh| m.draw_range[0] > 0.0 && m.material.detail == Detail::Foliage && !m.shadow_only;
        let hazy = |m: &&StaticMesh| m.material.detail_params[0] > 1.5;
        // Crown, not only trunk (bark's uv x is 1).
        let crown = |m: &&StaticMesh| m.vertices.iter().any(|v| v.uv[0] < 0.5);
        for (t, season, kind) in [(&oak, winter, 0.0), (&pine, winter, 1.0), (&pine, summer, 1.0), (&oak, summer, 2.0)] {
            let all = meshes(t, season);
            assert!(!all.iter().filter(far_off).any(|m| !hazy(&m) && crown(&m)), "a solid crown far off");
            let haze: Vec<&StaticMesh> = all.iter().filter(far_off).filter(hazy).collect();
            assert_eq!(haze.iter().map(|m| m.draw_range).collect::<Vec<_>>(), [Range::Mid.metres(), Range::Far.metres()]);
            assert!(haze.iter().all(|m| !m.cast_shadows));
            assert!(haze.iter().all(|m| m.vertices.iter().all(|v| v.uv == [0.0, kind])), "twigs, needles or leaves");
            // As wide as the crown.
            let xs = haze[0].vertices.iter().map(|v| f64::from(v.position[0]));
            let (lo, hi) = xs.fold((f64::MAX, f64::MIN), |(lo, hi), x| (lo.min(x), hi.max(x)));
            let hull = Crown::of(t).hull;
            assert!(hi - lo > 1.7 * HAZE_SIZE * hull.radii.x, "{} across, the hull {:?}", hi - lo, hull.radii);
            assert!(all.iter().any(|m| m.shadow_only && m.cast_shadows && m.draw_range == Range::Mid.metres()), "its shadow");
        }
    }

    #[test]
    fn the_seasons_turn_the_leaves() {
        let at = |m: u32, d: u32| Season::new(m, d, 51.4);
        assert_eq!(Season::new(1, 1, 51.0).day, 0.0);
        assert_eq!(Season::new(12, 31, 51.0).day, 364.0);
        assert!(at(1, 15).leaf() < 0.01 && at(3, 1).leaf() < 0.01 && at(12, 20).leaf() < 0.01);
        assert!(at(6, 20).leaf() > 0.99 && at(8, 10).leaf() > 0.99 && at(6, 20).fresh() < 0.1 && at(6, 20).turn() < 0.01);
        assert!(at(5, 10).fresh() > 0.8 && at(5, 10).leaf() > 0.5);
        assert!(at(10, 25).turn() > 0.6 && at(10, 25).leaf() > 0.5);
        assert!(at(8, 10).crop().1 > 0.9 && at(5, 1).crop().0 > 0.9 && at(10, 15).crop().0 < 0.3);
        assert!((Season::new(12, 20, -34.0).leaf() - at(6, 20).leaf()).abs() < 0.05, "south: summer at Christmas");
        let oak = tree(5, 15.0, 6.0, false);
        let pine = tree(5, 15.0, 4.0, true);
        let (summer, full) = foliage_tone(&oak, Species::Oak, at(7, 1));
        let (winter, bare) = foliage_tone(&oak, Species::Oak, at(1, 15));
        assert!(summer[1] > 1.5 * summer[0] && full > 0.95 && bare < 0.35, "{summer:?} {full} {bare}");
        assert!((winter[1] / winter[0]) < 1.0, "twigs are not green: {winter:?}");
        let (fir, _) = foliage_tone(&pine, Species::Spruce, at(1, 15));
        assert!(fir[1] > fir[0], "{fir:?}");
        let (beech, _) = foliage_tone(&tree(9, 15.0, 6.0, false), Species::Beech, at(11, 1));
        assert!(beech[0] > beech[1], "copper in autumn: {beech:?}");
    }

    /// The far land comes with the scenery: its ground and hedgerows cast
    /// no shadow, lie on or above the plane beyond (z = 0 for Zandvoort's
    /// made-up far land; a measured one's lies under all of it, APE-130;
    /// its patches' skirts hang a little under), and the trees in the
    /// heightmap's faded rim stand on it (not buried under it).
    #[test]
    fn far_land_comes_with_the_scenery() {
        let file = "tracks/zandvoort.toml";
        let track = Track::load(&data(), file).unwrap();
        let built = SceneryMeshes::build(&track, Scenery::load(&data(), file, &track).unwrap(), Season::default());
        let land: Vec<&StaticMesh> = built.statics.iter().filter(|m| m.material.detail == Detail::Grass).collect();
        assert!(land.len() > 50, "{} land meshes", land.len());
        let mut lifted = 0;
        let lowest = (built.horizon.plane_level() - crate::horizon::SKIRT - 0.6) as f32;
        assert!(built.horizon.plane_level() <= 0.0);
        for m in &land {
            assert!(!m.cast_shadows);
            for v in &m.vertices {
                assert!(v.position[2] > lowest && v.normal[2] > 0.2, "ground on or above the plane, facing up: {v:?}");
            }
        }
        let h = &built.horizon;
        for t in &built.scenery.trees {
            if h.covers(t.base.x, t.base.y) {
                assert!(t.base.z >= h.height(t.base.x, t.base.y) - 1e-9);
                lifted += 1;
            }
        }
        assert!(lifted > 100, "{lifted} trees in the rim");
    }
}
