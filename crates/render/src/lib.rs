#![allow(unsafe_code)]
#![cfg_attr(not(windows), allow(dead_code))]

#[cfg(windows)]
mod d3d12;
#[cfg(windows)]
pub use d3d12::{DrawStats, FrameWaits, MAX_DECALS, PackedGroundMap, PackedTrackMap, PreparedSky, PresentTiming, RenderOptions, Renderer, Resources, Screenshot};
#[cfg(windows)]
pub use upload::{MeshPacker, PackedMeshes, PackedSkin, PackedStatics, STAGING_BYTES, UploadedMeshTextures};
pub mod effects;
pub mod font;
pub mod mesh;
pub mod particles;
mod overlay;
pub mod atmosphere;
pub mod blackbody;
pub mod exposure;
mod gpu_stats;
pub use gpu_stats::{GpuTimes, SCENE_GROUPS, SceneProfile};
pub mod shadow;
pub mod sun;
pub mod sky;
mod png;
mod json;
pub mod gltf;
pub mod skin;
pub mod bc;
mod jpeg;
#[cfg(windows)]
mod upload;
#[cfg(windows)]
mod skin_gpu;
#[cfg(windows)]
mod dxil;
#[cfg(windows)]
mod pipeline_cache;
pub mod texture;
pub mod mesh_textures;
pub use mesh_textures::{MeshTextures, PackedMeshTextures, TextureLayers};
pub use effects::{Effects, Mirror, Weather};
pub use mesh::Mesh;
pub use particles::{Particle, ParticleKind, ParticleSystem};
pub use overlay::{Overlay, OverlayQuad, OverlayRect, ShapeKind};
pub use jpeg::{decode_jpeg, encode_jpeg};
pub use png::{Image, decode_png, encode_png};

use apex_core::math::{Quat, Vec3};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Camera {
    pub position: Vec3,
    pub orientation: Quat,
    pub vertical_fov: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
pub enum Diagnostic {
    #[default]
    Beauty,
    Depth,
    Normals,
    Albedo,
    Material,
    Shadow,
    Occlusion,
    Object,
}

impl Diagnostic {
    pub const ALL: [Diagnostic; 8] =
        [Diagnostic::Beauty, Diagnostic::Depth, Diagnostic::Normals, Diagnostic::Albedo, Diagnostic::Material, Diagnostic::Shadow, Diagnostic::Occlusion, Diagnostic::Object];

    pub const UNAVAILABLE: [(&'static str, &'static str); 1] = [("motion", "no motion vectors: the renderer keeps no velocity buffer (it has no temporal passes)")];

    pub fn index(self) -> u32 {
        self as u32
    }

    pub fn name(self) -> &'static str {
        match self {
            Diagnostic::Beauty => "beauty",
            Diagnostic::Depth => "depth",
            Diagnostic::Normals => "normals",
            Diagnostic::Albedo => "albedo",
            Diagnostic::Material => "material",
            Diagnostic::Shadow => "shadow",
            Diagnostic::Occlusion => "occlusion",
            Diagnostic::Object => "object",
        }
    }

    pub fn what(self) -> &'static str {
        match self {
            Diagnostic::Beauty => "the finished picture: lit, tone mapped and graded",
            Diagnostic::Depth => "distance from the eye, log scale from 5 cm (black) to 20 km (white), the sky white",
            Diagnostic::Normals => "the shading normal in world axes, x y z as red green blue (0.5 is zero)",
            Diagnostic::Albedo => "the surface's base colour before lighting",
            Diagnostic::Material => "roughness, metallic and clearcoat as red, green and blue",
            Diagnostic::Shadow => "sunlight reaching the surface: the shadow map and the clouds' shadow (white is full sun)",
            Diagnostic::Occlusion => "ambient occlusion: the material's own times the screen-space pass",
            Diagnostic::Object => "a colour per draw, from its material and placement",
        }
    }

    pub fn parse(name: &str) -> Option<Diagnostic> {
        Diagnostic::ALL.into_iter().find(|d| d.name() == name)
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AdapterInfo {
    pub name: String,
    pub vendor_id: u32,
    pub device_id: u32,
    pub driver: Option<String>,
}

pub fn driver_version(umd: i64) -> String {
    let v = umd as u64;
    format!("{}.{}.{}.{}", v >> 48, (v >> 32) & 0xffff, (v >> 16) & 0xffff, v & 0xffff)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Grade {
    pub contrast: f32,
    pub saturation: f32,
}

impl Grade {
    pub const NONE: Grade = Grade { contrast: 0.0, saturation: 1.0 };
}

impl Default for Grade {
    fn default() -> Self {
        Grade::NONE
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoxInstance {
    pub center: Vec3,
    pub orientation: Quat,
    pub size: Vec3,
    pub color: [f32; 3],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Material {
    pub base_color: [f32; 3],
    pub roughness: f32,
    pub metallic: f32,
    pub clearcoat: f32,
    pub emissive: [f32; 3],
    pub detail: Detail,
    pub detail_params: [f32; 3],
    pub alpha: Alpha,
    pub two_sided: bool,
    pub glow_layer: Option<u16>,
    pub wear: Option<Wear>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wear {
    pub layer: u16,
    pub amount: [f32; 4],
}

impl Wear {
    pub const MAX_LAYER: u16 = 126;
    pub const STEPS: f32 = 63.0;
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum Alpha {
    #[default]
    Opaque,
    CutBelow(f32),
    Blend(f32),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Detail {
    #[default]
    None,
    Asphalt,
    Line,
    Kerb,
    Grass,
    Terrain,
    Foliage,
    Fence,
    Spokes,
    Mirror,
    Carbon,
    Glass,
    Brushed,
    Turned,
    Leaves,
    Textured,
    Gravel,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GrainAxis {
    Z = 0,
    X = 1,
    Y = 2,
}

impl Material {
    pub const fn matte(base_color: [f32; 3]) -> Self {
        Self::glossy(base_color, 1.0)
    }

    pub const fn glossy(base_color: [f32; 3], roughness: f32) -> Self {
        Self {
            base_color,
            roughness,
            metallic: 0.0,
            clearcoat: 0.0,
            emissive: [0.0; 3],
            detail: Detail::None,
            detail_params: [0.0; 3],
            alpha: Alpha::Opaque,
            two_sided: false,
            glow_layer: None,
            wear: None,
        }
    }

    pub const fn with_detail(self, detail: Detail) -> Self {
        Self { detail, ..self }
    }

    pub const fn paint(base_color: [f32; 3], roughness: f32) -> Self {
        Self { clearcoat: 1.0, ..Self::glossy(base_color, roughness) }
    }

    pub const fn metal(base_color: [f32; 3], roughness: f32) -> Self {
        Self { metallic: 1.0, ..Self::glossy(base_color, roughness) }
    }

    pub const fn emissive(color: [f32; 3]) -> Self {
        Self { emissive: color, ..Self::glossy([0.02; 3], 0.4) }
    }

    pub const fn spokes(self, swept: f32, count: u32, half_width: f32) -> Self {
        Self { detail: Detail::Spokes, detail_params: [swept, count as f32, half_width], ..self }
    }

    pub const fn carbon(base_color: [f32; 3], roughness: f32) -> Self {
        Self { clearcoat: 1.0, detail: Detail::Carbon, ..Self::glossy(base_color, roughness) }
    }

    pub const fn glass(roughness: f32) -> Self {
        Self { detail: Detail::Glass, ..Self::glossy([1.0; 3], roughness) }
    }

    pub const fn brushed(base_color: [f32; 3], roughness: f32) -> Self {
        Self { detail: Detail::Brushed, detail_params: [BRUSHED_ANISOTROPY, 0.0, 0.0], ..Self::metal(base_color, roughness) }
    }

    pub const fn turned(base_color: [f32; 3], roughness: f32) -> Self {
        Self { detail: Detail::Turned, ..Self::brushed(base_color, roughness) }
    }

    pub const fn grain_about(self, axis: GrainAxis) -> Self {
        Self { detail_params: [self.detail_params[0], axis as u8 as f32, self.detail_params[2]], ..self }
    }

    pub const fn textured(self, layers: TextureLayers) -> Self {
        Self { detail: Detail::Textured, detail_params: layers.as_params(), glow_layer: layers.glow, ..self }
    }

    pub const fn with_alpha(self, alpha: Alpha) -> Self {
        Self { alpha, ..self }
    }

    pub const fn worn(self, wear: Wear) -> Self {
        Self { wear: Some(wear), ..self }
    }

    pub const fn two_sided(self) -> Self {
        Self { two_sided: true, ..self }
    }

    pub const fn cut_out(&self) -> bool {
        matches!(self.alpha, Alpha::CutBelow(_)) || self.two_sided
    }

    pub const fn see_through(&self) -> bool {
        matches!(self.detail, Detail::Spokes | Detail::Glass) || matches!(self.alpha, Alpha::Blend(_))
    }

    pub const fn mirror(index: u32) -> Self {
        Self { detail: Detail::Mirror, detail_params: [index as f32, 0.0, 0.0], ..Self::glossy([1.0; 3], 0.05) }
    }

    pub const fn leaves(density: f32, needles: bool, leaf: f32) -> Self {
        Self { detail: Detail::Leaves, detail_params: [density, if needles { 1.0 } else { 0.0 }, leaf], ..Self::glossy([1.0; 3], 0.9) }
    }

    pub const fn twigs(density: f32, twig: f32) -> Self {
        Self { detail: Detail::Leaves, detail_params: [density, 2.0, twig], ..Self::glossy([1.0; 3], 0.9) }
    }
}

pub const BRUSHED_ANISOTROPY: f32 = 0.7;

impl Default for Material {
    fn default() -> Self {
        Self::matte([1.0; 3])
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MeshId(pub(crate) u32);

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MeshInstance {
    pub mesh: MeshId,
    pub position: Vec3,
    pub orientation: Quat,
    pub scale: Vec3,
    pub material: Material,
}

impl MeshInstance {
    pub fn new(mesh: MeshId, position: Vec3, orientation: Quat, material: Material) -> Self {
        Self { mesh, position, orientation, scale: Vec3::new(1.0, 1.0, 1.0), material }
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MeshVertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub color: [f32; 3],
    pub uv: [f32; 2],
}

#[derive(Debug, Clone, PartialEq)]
pub struct TrackMap {
    pub length: f64,
    pub half_width: f64,
    pub columns: usize,
    pub rows: usize,
    pub rubber: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct GroundMap {
    pub origin: [f64; 2],
    pub cell: f64,
    pub columns: usize,
    pub rows: usize,
    pub texels: Vec<[u8; 4]>,
    pub cover: Vec<[u8; 4]>,
    pub cover_tones: [[f32; 3]; 3],
}

pub const DEFAULT_COVER_TONES: [[f32; 3]; 3] = [[0.26, 0.235, 0.175], [0.095, 0.095, 0.05], [0.03, 0.04, 0.016]];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Decal {
    pub corners: [Vec3; 4],
    pub opacity: [f32; 2],
    pub distance: [f32; 2],
}

#[derive(Debug, Clone)]
pub struct StaticMesh {
    pub origin: Vec3,
    pub vertices: Vec<MeshVertex>,
    pub indices: Vec<u32>,
    pub material: Material,
    pub draw_range: [f64; 2],
    pub cast_shadows: bool,
    pub shadow_only: bool,
}

impl Default for StaticMesh {
    fn default() -> Self {
        Self {
            origin: Vec3::ZERO,
            vertices: Vec::new(),
            indices: Vec::new(),
            material: Material::default(),
            draw_range: [0.0, f64::INFINITY],
            cast_shadows: true,
            shadow_only: false,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Scene<'a> {
    pub camera: Camera,
    pub boxes: &'a [BoxInstance],
    pub meshes: &'a [MeshInstance],
    pub skins: &'a [skin::SkinPose<'a>],
    pub paved_ground: bool,
    pub screens: &'a [ScreenRect],
    pub overlay: &'a Overlay,
    pub shadow_focus: Option<Vec3>,
    pub effects: Effects<'a>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScreenRect {
    pub center: Vec3,
    pub right: Vec3,
    pub up: Vec3,
    pub half_width: f64,
    pub half_height: f64,
}

impl ScreenRect {
    pub fn normal(&self) -> Vec3 {
        self.right.cross(self.up)
    }

    pub fn eye_distance(&self) -> f64 {
        -self.normal().dot(self.center)
    }

    pub fn ndc(&self, p: Vec3) -> Option<(f64, f64)> {
        let depth = -self.normal().dot(p);
        if depth <= 0.0 {
            return None;
        }
        let hit = p * (self.eye_distance() / depth) - self.center;
        Some((hit.dot(self.right) / self.half_width, hit.dot(self.up) / self.half_height))
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TripleScreen {
    pub screen_width: f64,
    pub bezel: f64,
    pub distance: f64,
    pub side_angle: f64,
    pub eye_height: f64,
}

impl TripleScreen {
    pub fn screens(&self, aspect: f64) -> [ScreenRect; 3] {
        let hw = 0.5 * self.screen_width;
        let centre = ScreenRect {
            center: Vec3::new(self.distance, 0.0, -self.eye_height),
            right: -Vec3::Y,
            up: Vec3::Z,
            half_width: hw,
            half_height: hw / aspect,
        };
        let (s, c) = self.side_angle.sin_cos();
        let hinge = hw + 0.5 * self.bezel;
        let along = 0.5 * self.bezel + hw;
        let right_dir = Vec3::new(-s, -c, 0.0);
        let left_dir = Vec3::new(-s, c, 0.0);
        let right = ScreenRect { center: Vec3::new(self.distance, -hinge, -self.eye_height) + right_dir * along, right: right_dir, ..centre };
        let left = ScreenRect { center: Vec3::new(self.distance, hinge, -self.eye_height) + left_dir * along, right: -left_dir, ..centre };
        [left, centre, right]
    }

    pub fn horizontal_fov(&self, aspect: f64) -> f64 {
        let [left, _, _] = self.screens(aspect);
        let edge = left.center - left.right * left.half_width;
        2.0 * edge.y.atan2(edge.x)
    }
}

fn in_draw_range(origin: Vec3, range: [f64; 2], camera: Vec3) -> bool {
    let d = (origin - camera).length();
    d >= range[0] && d < range[1]
}

type Mat4 = [f32; 16];

#[repr(C)]
#[derive(Debug, Clone, Copy)]
struct Vertex {
    pos: [f32; 3],
    nrm: [f32; 3],
}

fn geometry() -> (Vec<Vertex>, Vec<u16>) {
    let faces: [([f32; 3], [f32; 3], [f32; 3]); 6] = [
        ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
        ([-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]),
        ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
        ([0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
        ([0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
        ([0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]),
    ];
    let mut vertices = Vec::with_capacity(28);
    let mut indices = Vec::with_capacity(42);
    for (n, u, v) in faces {
        let base = vertices.len() as u16;
        for (su, sv) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            let pos = [0, 1, 2].map(|k| 0.5 * (n[k] + su * u[k] + sv * v[k]));
            vertices.push(Vertex { pos, nrm: n });
        }
        indices.extend([0, 1, 2, 0, 2, 3].map(|i| base + i));
    }
    for (x, y) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        vertices.push(Vertex { pos: [x, y, 0.0], nrm: [0.0, 0.0, 1.0] });
    }
    indices.extend([0u16, 1, 2, 0, 2, 3]);
    (vertices, indices)
}

const CUBE_INDICES: u32 = 36;
const CUBE_VERTICES: i32 = 24;
const QUAD_INDICES: u32 = 6;

fn box_world(b: &BoxInstance, camera: Vec3) -> Mat4 {
    instance_world(b.center, b.orientation, b.size, camera)
}

fn instance_world(position: Vec3, orientation: Quat, scale: Vec3, camera: Vec3) -> Mat4 {
    let r = orientation.to_mat3();
    let t = position - camera;
    let s = [scale.x, scale.y, scale.z];
    let mut m = [0.0f32; 16];
    for (i, row) in r.rows.iter().enumerate() {
        let row = [row.x, row.y, row.z];
        for j in 0..3 {
            m[i * 4 + j] = (row[j] * s[j]) as f32;
        }
    }
    m[3] = t.x as f32;
    m[7] = t.y as f32;
    m[11] = t.z as f32;
    m[15] = 1.0;
    m
}

fn normal_scale(scale: Vec3) -> [f32; 4] {
    let inv = |s: f64| if s.abs() > 1e-12 { (1.0 / (s * s)) as f32 } else { 0.0 };
    [inv(scale.x), inv(scale.y), inv(scale.z), 0.0]
}

fn mesh_world(origin: Vec3, camera: Vec3) -> Mat4 {
    let t = origin - camera;
    let mut m = [0.0f32; 16];
    m[0] = 1.0;
    m[5] = 1.0;
    m[10] = 1.0;
    m[15] = 1.0;
    m[3] = t.x as f32;
    m[7] = t.y as f32;
    m[11] = t.z as f32;
    m
}

const NEAR: f64 = 0.05;

fn view_projection(cam: &Camera, aspect: f64) -> Mat4 {
    let f = 1.0 / (0.5 * cam.vertical_fov).tan();
    let fwd = cam.orientation.rotate(Vec3::X);
    let left = cam.orientation.rotate(Vec3::Y);
    let up = cam.orientation.rotate(Vec3::Z);
    let right = -left;
    let fa = f / aspect;
    [
        (fa * right.x) as f32, (fa * right.y) as f32, (fa * right.z) as f32, 0.0,
        (f * up.x) as f32, (f * up.y) as f32, (f * up.z) as f32, 0.0,
        0.0, 0.0, 0.0, NEAR as f32,
        fwd.x as f32, fwd.y as f32, fwd.z as f32, 0.0,
    ]
}

fn screen_projection(cam: &Camera, screen: &ScreenRect) -> Mat4 {
    screen_projection_near(cam, screen, NEAR)
}

pub(crate) fn screen_projection_near(cam: &Camera, screen: &ScreenRect, near: f64) -> Mat4 {
    let q = cam.orientation;
    let d = screen.eye_distance();
    let (cr, cu) = (screen.right.dot(screen.center), screen.up.dot(screen.center));
    let r = q.rotate(screen.right);
    let u = q.rotate(screen.up);
    let f = -q.rotate(screen.normal());
    let x = (r * d - f * cr) / screen.half_width;
    let y = (u * d - f * cu) / screen.half_height;
    [
        x.x as f32, x.y as f32, x.z as f32, 0.0,
        y.x as f32, y.y as f32, y.z as f32, 0.0,
        0.0, 0.0, 0.0, near as f32,
        f.x as f32, f.y as f32, f.z as f32, 0.0,
    ]
}

#[cfg(test)]
pub(crate) fn apply_matrix(m: &Mat4, p: [f64; 3]) -> [f64; 4] {
    let v = [p[0], p[1], p[2], 1.0];
    let mut o = [0.0; 4];
    for (i, oi) in o.iter_mut().enumerate() {
        *oi = (0..4).map(|j| f64::from(m[i * 4 + j]) * v[j]).sum();
    }
    o
}

fn invert(m: &Mat4) -> Mat4 {
    let mut a = [[0.0f64; 8]; 4];
    for (i, row) in a.iter_mut().enumerate() {
        for j in 0..4 {
            row[j] = f64::from(m[i * 4 + j]);
        }
        row[4 + i] = 1.0;
    }
    for col in 0..4 {
        let pivot = (col..4).max_by(|&x, &y| a[x][col].abs().total_cmp(&a[y][col].abs())).unwrap_or(col);
        if a[pivot][col].abs() < 1e-300 {
            let mut id = [0.0f32; 16];
            for k in 0..4 {
                id[k * 5] = 1.0;
            }
            return id;
        }
        a.swap(col, pivot);
        let p = a[col][col];
        for v in a[col].iter_mut() {
            *v /= p;
        }
        for r in 0..4 {
            if r != col {
                let f = a[r][col];
                if f != 0.0 {
                    let src = a[col];
                    for (v, s) in a[r].iter_mut().zip(src) {
                        *v -= f * s;
                    }
                }
            }
        }
    }
    let mut out = [0.0f32; 16];
    for i in 0..4 {
        for j in 0..4 {
            out[i * 4 + j] = a[i][4 + j] as f32;
        }
    }
    out
}

fn frustum_planes(vp: &Mat4) -> [[f64; 4]; 5] {
    let row = |i: usize| [0, 1, 2, 3].map(|j| f64::from(vp[i * 4 + j]));
    let (r0, r1, r2, r3) = (row(0), row(1), row(2), row(3));
    let comb = |a: [f64; 4], b: [f64; 4], s: f64| {
        let p = [0, 1, 2, 3].map(|k| a[k] + s * b[k]);
        let n = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt().max(1e-12);
        p.map(|v| v / n)
    };
    [comb(r3, r0, 1.0), comb(r3, r0, -1.0), comb(r3, r1, 1.0), comb(r3, r1, -1.0), comb(r3, r2, -1.0)]
}

fn sphere_in_frustum(planes: &[[f64; 4]; 5], c: Vec3, radius: f64) -> bool {
    planes.iter().all(|p| p[0] * c.x + p[1] * c.y + p[2] * c.z + p[3] >= -radius)
}

fn views(scene: &Scene, width: u32, height: u32, out: &mut Vec<(u32, u32, Mat4)>) {
    out.clear();
    if scene.screens.is_empty() {
        out.push((0, width, view_projection(&scene.camera, f64::from(width) / f64::from(height))));
        return;
    }
    let n = scene.screens.len() as u32;
    out.extend((0..n).zip(scene.screens).map(|(i, s)| {
        let (x0, x1) = (width * i / n, width * (i + 1) / n);
        (x0, x1 - x0, screen_projection(&scene.camera, s))
    }));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn diagnostics_have_distinct_names_and_indices_in_order() {
        for (k, d) in Diagnostic::ALL.into_iter().enumerate() {
            assert_eq!(d.index() as usize, k);
            assert_eq!(Diagnostic::parse(d.name()), Some(d));
        }
        assert_eq!(Diagnostic::default(), Diagnostic::Beauty);
        assert_eq!(Diagnostic::parse("motion"), None);
    }

    #[test]
    fn the_driver_version_reads_as_four_words() {
        let umd = (32i64 << 48) | (1i64 << 32) | (15i64 << 16) | 6094;
        assert_eq!(driver_version(umd), "32.1.15.6094");
        assert_eq!(driver_version(-1), "65535.65535.65535.65535");
    }

    fn front_facing(vp: &Mat4, tri: [[f64; 3]; 3]) -> bool {
        let ndc = tri.map(|p| {
            let c = apply(vp, p);
            [c[0] / c[3], c[1] / c[3]]
        });
        let area = (ndc[1][0] - ndc[0][0]) * (ndc[2][1] - ndc[0][1]) - (ndc[2][0] - ndc[0][0]) * (ndc[1][1] - ndc[0][1]);
        area > 0.0
    }

    fn apply(m: &Mat4, p: [f64; 3]) -> [f64; 4] {
        let v = [p[0], p[1], p[2], 1.0];
        let mut o = [0.0; 4];
        for (i, oi) in o.iter_mut().enumerate() {
            *oi = (0..4).map(|j| f64::from(m[i * 4 + j]) * v[j]).sum();
        }
        o
    }

    #[test]
    fn projection_maps_view_direction_to_centre_with_reverse_z() {
        let cam = Camera { position: Vec3::ZERO, orientation: Quat::IDENTITY, vertical_fov: 1.0 };
        let vp = view_projection(&cam, 16.0 / 9.0);
        let near = apply(&vp, [0.05, 0.0, 0.0]);
        let far = apply(&vp, [1000.0, 0.0, 0.0]);
        assert!((near[2] / near[3] - 1.0).abs() < 1e-6, "near plane depth 1");
        assert!(far[2] / far[3] < 1e-3, "far away depth -> 0");
        assert!(near[0].abs() < 1e-9 && near[1].abs() < 1e-9, "straight ahead is centre");
        let left = apply(&vp, [10.0, 1.0, 0.0]);
        let up = apply(&vp, [10.0, 0.0, 1.0]);
        assert!(left[0] < 0.0 && up[1] > 0.0);
    }

    #[test]
    fn box_world_scales_rotates_and_translates() {
        let b = BoxInstance {
            center: Vec3::new(10.0, 5.0, 1.0),
            orientation: Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2),
            size: Vec3::new(2.0, 1.0, 1.0),
            color: [1.0; 3],
        };
        let m = box_world(&b, Vec3::new(10.0, 0.0, 0.0));
        let p = apply(&m, [0.5, 0.0, 0.0]);
        assert!((p[0] - 0.0).abs() < 1e-6 && (p[1] - 6.0).abs() < 1e-6 && (p[2] - 1.0).abs() < 1e-6, "{p:?}");
    }

    #[test]
    fn instance_world_is_camera_relative_and_keeps_normals_perpendicular() {
        let far = Vec3::new(4_000_000.0, -3_000_000.0, 12.0);
        let q = Quat::from_axis_angle(Vec3::X, 0.5);
        let scale = Vec3::new(3.0, 1.0, 0.25);
        let m = instance_world(far + Vec3::new(0.001, 0.0, 0.0), q, scale, far);
        let p = apply(&m, [0.0, 0.0, 0.0]);
        assert!((p[0] - 0.001).abs() < 1e-9 && p[1].abs() < 1e-9, "{p:?}: millimetres survive 4000 km out");
        let ns = normal_scale(scale);
        let (t, n) = ([1.0, -1.0, 0.0], [1.0, 1.0, 0.0]);
        let tw = apply(&m, t);
        let tw = [tw[0] - p[0], tw[1] - p[1], tw[2] - p[2]];
        let nw = apply(&m, [n[0] * f64::from(ns[0]), n[1] * f64::from(ns[1]), n[2] * f64::from(ns[2])]);
        let nw = [nw[0] - p[0], nw[1] - p[1], nw[2] - p[2]];
        let dot: f64 = (0..3).map(|k| tw[k] * nw[k]).sum();
        assert!(dot.abs() < 1e-6, "{dot}");
    }

    #[test]
    fn box_faces_towards_the_eye_are_front_facing() {
        let (vertices, indices) = geometry();
        let b = BoxInstance {
            center: Vec3::new(8.0, -1.0, 0.5),
            orientation: Quat::from_axis_angle(Vec3::new(0.3, 0.2, 1.0).try_normalize().unwrap(), 0.7),
            size: Vec3::new(2.0, 1.0, 1.5),
            color: [1.0; 3],
        };
        let side = TripleScreen { screen_width: 0.6, bezel: 0.02, distance: 0.7, side_angle: 1.0, eye_height: 0.0 }.screens(16.0 / 9.0)[2];
        let mut checked = (0, 0);
        for (eye, yaw, pitch) in [
            (Vec3::ZERO, -0.1, 0.0),
            (Vec3::new(4.0, 3.0, 3.0), -0.5, 0.4),
            (Vec3::new(14.0, 2.0, 1.0), 2.8, 0.0),
            (Vec3::new(8.0, -1.0, 6.0), 0.0, 1.4),
        ] {
            let orientation = Quat::from_axis_angle(Vec3::Z, yaw) * Quat::from_axis_angle(Vec3::Y, pitch);
            let cam = Camera { position: eye, orientation, vertical_fov: 1.0 };
            let world = box_world(&b, eye);
            for vp in [view_projection(&cam, 16.0 / 9.0), screen_projection(&cam, &side)] {
                for tri in indices[..CUBE_INDICES as usize].chunks(3) {
                    let p = [0, 1, 2].map(|k| {
                        let w = apply(&world, vertices[tri[k] as usize].pos.map(f64::from));
                        [w[0], w[1], w[2]]
                    });
                    if p.iter().any(|&q| apply(&vp, q)[3] <= 0.0) {
                        continue;
                    }
                    let n = vertices[tri[0] as usize].nrm.map(f64::from);
                    let n = b.orientation.rotate(Vec3::new(n[0], n[1], n[2]));
                    let to_eye = -Vec3::new(p[0][0], p[0][1], p[0][2]);
                    let facing = n.dot(to_eye) > 0.0;
                    assert_eq!(front_facing(&vp, p), facing, "eye {eye:?}");
                    if facing {
                        checked.0 += 1;
                    } else {
                        checked.1 += 1;
                    }
                }
            }
        }
        assert!(checked.0 > 10 && checked.1 > 10, "{checked:?}");
    }

    #[test]
    fn ground_quad_is_front_facing_from_above() {
        let (vertices, indices) = geometry();
        let cam = Camera { position: Vec3::ZERO, orientation: Quat::from_axis_angle(Vec3::Y, 0.3), vertical_fov: 1.0 };
        let vp = view_projection(&cam, 1.5);
        let tri = &indices[CUBE_INDICES as usize..][..3];
        let p = [0, 1, 2].map(|k| {
            let v = vertices[CUBE_VERTICES as usize + tri[k] as usize].pos;
            [f64::from(v[0]) * 3.0 + 10.0, f64::from(v[1]) * 3.0, -1.5]
        });
        assert!(front_facing(&vp, p));
    }

    #[test]
    fn centred_screen_matches_the_symmetric_projection() {
        let cam = Camera {
            position: Vec3::new(5.0, 1.0, 2.0),
            orientation: Quat::from_axis_angle(Vec3::new(0.1, 0.3, 1.0).try_normalize().unwrap(), 0.9),
            vertical_fov: 0.8,
        };
        let aspect = 16.0 / 9.0;
        let d = 0.7;
        let hh = d * (0.5 * cam.vertical_fov).tan();
        let screen = ScreenRect { center: Vec3::new(d, 0.0, 0.0), right: -Vec3::Y, up: Vec3::Z, half_width: hh * aspect, half_height: hh };
        let (a, b) = (view_projection(&cam, aspect), screen_projection(&cam, &screen));
        for (x, y) in a.iter().zip(b) {
            assert!((x - y).abs() < 1e-5, "{a:?}\n{b:?}");
        }
    }

    fn rig() -> TripleScreen {
        TripleScreen { screen_width: 0.598, bezel: 0.018, distance: 0.65, side_angle: 60f64.to_radians(), eye_height: 0.0 }
    }

    #[test]
    fn screens_below_the_eye_look_further_down() {
        let aspect = 16.0 / 9.0;
        let low = TripleScreen { eye_height: 0.08, ..rig() };
        let [l0, c0, r0] = rig().screens(aspect);
        let [l, c, r] = low.screens(aspect);
        let ahead = Vec3::new(50.0, 0.0, 0.0);
        let (_, y) = c.ndc(ahead).unwrap();
        assert!((y - 0.08 / c.half_height).abs() < 1e-3, "{y}");
        let down = |s: &ScreenRect| ((s.center.z - s.half_height) / s.center.x).atan().to_degrees();
        assert!((down(&c0) + 14.5).abs() < 0.1 && (down(&c) + 20.9).abs() < 0.1, "{} {}", down(&c0), down(&c));
        for (a, b) in [(l0, l), (r0, r)] {
            assert!((a.center - b.center - Vec3::new(0.0, 0.0, 0.08)).length() < 1e-12 && a.right == b.right);
        }
        assert!((low.horizontal_fov(aspect) - rig().horizontal_fov(aspect)).abs() < 1e-12);
    }

    #[test]
    fn triple_screen_edges_land_on_viewport_edges() {
        let aspect = 16.0 / 9.0;
        let [left, centre, right] = rig().screens(aspect);
        let close = |a: Option<(f64, f64)>, b: (f64, f64)| {
            let tol = if b.0.abs() == 1.0 { 1e-9 } else { 1e-6 };
            let a = a.expect("in front");
            assert!((a.0 - b.0).abs() < tol && (a.1 - b.1).abs() < tol, "{a:?} vs {b:?}");
        };
        for s in [left, centre, right] {
            assert!((s.normal().length() - 1.0).abs() < 1e-12);
            assert!(s.eye_distance() > 0.0, "every screen faces the eye");
            close(s.ndc(s.center + s.right * s.half_width + s.up * s.half_height), (1.0, 1.0));
            close(s.ndc(s.center - s.right * s.half_width - s.up * s.half_height), (-1.0, -1.0));
            let cam = Camera { position: Vec3::ZERO, orientation: Quat::IDENTITY, vertical_fov: 1.0 };
            let vp = screen_projection(&cam, &s);
            let p = s.center * 3.0 + s.right * 0.4 + s.up * 0.1;
            let c = apply(&vp, [p.x, p.y, p.z]);
            close(s.ndc(p), (c[0] / c[3], c[1] / c[3]));
        }
        let inner = right.center - right.right * right.half_width;
        let centre_edge = centre.center + centre.right * centre.half_width;
        let gap = (inner + centre_edge) * 0.5;
        let hinge = Vec3::new(0.65, -(0.5 * 0.598 + 0.009), 0.0);
        assert!(((inner - hinge).length() - 0.009).abs() < 1e-12);
        assert!(((centre_edge - hinge).length() - 0.009).abs() < 1e-12);
        assert!(((inner - centre_edge).length() - 0.018 * 30f64.to_radians().cos()).abs() < 1e-12);
        assert!(centre.ndc(gap).unwrap().0 > 1.0);
        assert!(right.ndc(gap).unwrap().0 < -1.0);
        assert!((left.center.y + right.center.y).abs() < 1e-12 && (left.center.x - right.center.x).abs() < 1e-12);
        assert!(centre.ndc(Vec3::new(50.0, 0.0, 0.0)).unwrap().0.abs() < 1e-12);
    }

    #[test]
    fn triple_screen_field_of_view_follows_the_rig() {
        let aspect = 16.0 / 9.0;
        let flat = TripleScreen { side_angle: 0.0, ..rig() };
        let expected = 2.0 * ((1.5 * 0.598 + 0.018) / 0.65f64).atan();
        assert!((flat.horizontal_fov(aspect) - expected).abs() < 1e-12);
        assert!((flat.horizontal_fov(aspect).to_degrees() - 109.2).abs() < 0.1);
        let fov = rig().horizontal_fov(aspect).to_degrees();
        assert!((fov - 157.0).abs() < 0.5, "{fov}");
        let centre = rig().screens(aspect)[1];
        let vfov = 2.0 * (centre.half_height / 0.65f64).atan();
        assert!((vfov.to_degrees() - 29.0).abs() < 0.1, "{}", vfov.to_degrees());
    }

    #[test]
    fn inverse_projection_recovers_camera_relative_points() {
        let cam = Camera { position: Vec3::ZERO, orientation: Quat::from_axis_angle(Vec3::Z, 0.4), vertical_fov: 0.9 };
        let side = rig().screens(16.0 / 9.0)[2];
        for vp in [view_projection(&cam, 16.0 / 9.0), screen_projection(&cam, &side)] {
            let inv = invert(&vp);
            for p in [[3.0, 0.5, -1.2], [40.0, -20.0, 2.0], [900.0, 150.0, -1.5], [0.3, 0.1, 0.05]] {
                let c = apply(&vp, p);
                if c[3] <= 0.0 {
                    continue;
                }
                let ndc = [c[0] / c[3], c[1] / c[3], c[2] / c[3], 1.0];
                let q = apply(&inv, [ndc[0], ndc[1], ndc[2]]);
                let back = [q[0] / q[3], q[1] / q[3], q[2] / q[3]];
                let dist = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
                for k in 0..3 {
                    assert!((back[k] - p[k]).abs() < 1e-4 * dist.max(1.0), "{p:?} -> {back:?}");
                }
            }
        }
    }

    #[test]
    fn frustum_culling_keeps_what_is_in_view() {
        let cam = Camera { position: Vec3::ZERO, orientation: Quat::from_axis_angle(Vec3::Z, 0.3), vertical_fov: 0.9 };
        let fwd = cam.orientation.rotate(Vec3::X);
        let left = cam.orientation.rotate(Vec3::Y);
        let vp = view_projection(&cam, 16.0 / 9.0);
        let planes = frustum_planes(&vp);
        assert!(sphere_in_frustum(&planes, fwd * 50.0, 1.0), "ahead");
        assert!(sphere_in_frustum(&planes, fwd * 5000.0, 1.0), "far ahead: no far plane");
        assert!(!sphere_in_frustum(&planes, -fwd * 20.0, 5.0), "behind");
        assert!(!sphere_in_frustum(&planes, fwd * 10.0 + left * 40.0, 2.0), "beside");
        assert!(sphere_in_frustum(&planes, fwd * 10.0 + left * 40.0, 40.0), "a big one reaching in");
        assert!(!sphere_in_frustum(&planes, fwd * 10.0 + Vec3::Z * 30.0, 2.0), "above");
        let inv = invert(&vp);
        for (x, y) in [(-0.98, -0.98), (0.98, 0.97), (0.0, 0.98), (-0.98, 0.0)] {
            let q = apply(&inv, [x, y, 0.001]);
            let p = Vec3::new(q[0] / q[3], q[1] / q[3], q[2] / q[3]);
            assert!(sphere_in_frustum(&planes, p, 1e-3), "{x} {y}");
            let q = apply(&inv, [x * 1.05, y * 1.05, 0.001]);
            let p = Vec3::new(q[0] / q[3], q[1] / q[3], q[2] / q[3]);
            assert!(!sphere_in_frustum(&planes, p, 1e-3), "{x} {y} outside");
        }
        let side = rig().screens(16.0 / 9.0)[2];
        let sp = frustum_planes(&screen_projection(&cam, &side));
        let right = -left;
        assert!(sphere_in_frustum(&sp, right * 30.0 + fwd * 15.0, 1.0), "the right screen sees the right");
        assert!(!sphere_in_frustum(&sp, left * 30.0, 1.0));
    }

    #[test]
    fn exactly_one_level_of_detail_is_drawn() {
        let origin = Vec3::new(1260.0, -540.0, 0.0);
        let levels = [[0.0, 230.0], [230.0, 700.0], [700.0, f64::INFINITY]];
        let mut cameras = Vec::new();
        for k in 0..2000 {
            let a = f64::from(k) * 0.37;
            let r = f64::from(k) * 0.5;
            cameras.push(origin + Vec3::new(r * a.cos(), r * a.sin(), 2.0 + f64::from(k % 7)));
        }
        for d in [230.0, 700.0] {
            cameras.push(origin + Vec3::new(d, 0.0, 0.0));
            cameras.push(origin + Vec3::new(0.0, d.next_down(), 0.0));
        }
        for c in cameras {
            let drawn = levels.iter().filter(|&&r| in_draw_range(origin, r, c)).count();
            assert_eq!(drawn, 1, "camera {c:?}");
        }
    }

    #[test]
    fn views_split_the_window_into_columns() {
        let overlay = Overlay::default();
        let screens = rig().screens(1.0);
        let cam = Camera { position: Vec3::ZERO, orientation: Quat::IDENTITY, vertical_fov: 1.0 };
        let scene = Scene {
            camera: cam,
            boxes: &[],
            meshes: &[],
            skins: &[],
            paved_ground: false,
            screens: &screens,
            overlay: &overlay,
            shadow_focus: None,
            effects: Effects::default(),
        };
        let mut v = Vec::new();
        views(&scene, 5761, 1080, &mut v);
        assert_eq!(v.iter().map(|v| (v.0, v.1)).collect::<Vec<_>>(), vec![(0, 1920), (1920, 1920), (3840, 1921)]);
        let single = Scene { screens: &[], ..scene };
        views(&single, 1600, 900, &mut v);
        assert_eq!(v.len(), 1);
    }
}
