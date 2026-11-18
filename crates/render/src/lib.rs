//! Direct3D 12 renderer.
//!
//! Lit boxes, a procedural ground grid, static meshes (the track) and
//! dynamic meshes (uploaded once, drawn any number of times per frame, each
//! with its own pose and PBR [`Material`]), lit by a sun that casts shadows
//! ([`shadow`]) and by the sky ([`sky`]: a physically based atmosphere
//! from [`atmosphere`] with a cloud layer, image-based lighting), seen
//! through the haze (aerial perspective), rendered in HDR with screen-space
//! ambient occlusion and tone mapped before the HUD goes on top. [`mesh`] builds meshes procedurally. Track surfaces
//! get procedural detail ([`texture`], picked by [`Material::detail`]), the
//! rubber a track map lays along them ([`TrackMap`]), the shape of the
//! ground from a ground map ([`GroundMap`]) and skid marks ([`Decal`]).
//! [`effects`] adds the weather (a wet track, rain, drops on the visor),
//! [`particles`] (spray, mist, dust, grass, tire smoke), rear-view mirrors
//! and the blur of turning spokes.
//!
//! Design choices that matter for a sim:
//! - **Low latency:** flip-model swapchain with a frame-latency waitable
//!   object and maximum latency 1, so a frame shows the newest physics state.
//! - **Precision:** the CPU subtracts the camera position in f64; the GPU only
//!   sees camera-relative f32. Kilometre-scale worlds don't jitter.
//! - **Depth:** reverse-Z with an infinite far plane: even precision from the
//!   cockpit to the horizon.
//!
//! Like `apex-platform`, this crate is FFI by nature and allowed `unsafe`;
//! everything public is safe.

#![allow(unsafe_code)]

#[cfg(windows)]
mod d3d12;
#[cfg(windows)]
pub use d3d12::{DrawStats, MAX_DECALS, PackedGroundMap, PackedTrackMap, PreparedSky, PresentTiming, RenderOptions, Renderer, Resources, Screenshot};
#[cfg(windows)]
pub use upload::{MeshPacker, PackedMeshes, PackedStatics, STAGING_BYTES, UploadedMeshTextures};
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
pub mod bc;
mod jpeg;
#[cfg(windows)]
mod upload;
#[cfg(windows)]
mod shader_cache;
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

/// Camera pose in world space.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Camera {
    pub position: Vec3,
    /// Camera axes: x = view direction, y = left, z = up (ISO, like the car).
    pub orientation: Quat,
    /// Vertical field of view [rad].
    pub vertical_fov: f64,
}

/// The image's grade after the tone curve (APE-193): applied to the
/// displayed (sRGB-encoded) image, not the light, so it never changes
/// what a surface reflects, only how the picture reads. The HUD is drawn
/// after it, untouched.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Grade {
    /// How far the luma bends towards an S-curve about its middle: 0
    /// none, 1 a full smoothstep (shadows deeper, lights brighter; black
    /// and white stay put, and every channel moves alike, so hues hold).
    pub contrast: f32,
    /// The colour about the luma: 1 as it is, 0 grey, above 1 stronger.
    pub saturation: f32,
}

impl Grade {
    /// No grade: the tone curve's image as it is (the default: a program
    /// chooses its look, `drive`'s `[display] contrast` and `saturation`).
    pub const NONE: Grade = Grade { contrast: 0.0, saturation: 1.0 };
}

impl Default for Grade {
    fn default() -> Self {
        Grade::NONE
    }
}

/// An oriented, coloured box: the one primitive of the first renderer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoxInstance {
    pub center: Vec3,
    pub orientation: Quat,
    /// Full edge lengths [m].
    pub size: Vec3,
    /// Linear RGB.
    pub color: [f32; 3],
}

/// How a surface reflects light, shared by boxes, static and dynamic
/// meshes: metallic-roughness PBR (GGX specular, Lambert diffuse taking what
/// the specular does not reflect), lit by the sun and the sky, with an
/// optional clearcoat and a self-lit term.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Material {
    /// Linear RGB, multiplied by the vertex colour: the diffuse albedo of a
    /// dielectric, the specular colour (F0) of a metal.
    pub base_color: [f32; 3],
    /// Perceptual roughness, 0 (mirror) .. 1 (chalk): how wide the
    /// highlight and how blurred the reflection.
    pub roughness: f32,
    /// 0 = dielectric (paint, plastic, rubber, asphalt: F0 0.04 with a
    /// coloured diffuse), 1 = bare metal (tinted reflection, no diffuse).
    pub metallic: f32,
    /// Strength of a smooth lacquer over the base (car paint), 0 .. 1.
    pub clearcoat: f32,
    /// Emitted radiance, linear RGB (1 = as bright as a sunlit white
    /// card), added regardless of light: shift lights, tail light.
    pub emissive: [f32; 3],
    /// Procedural surface detail, mapped from above in world space.
    pub detail: Detail,
    /// What some kinds of detail need (see each [`Detail`]); zero else.
    pub detail_params: [f32; 3],
}

/// Procedural detail a surface is shaded with ([`texture`]): albedo,
/// roughness and normals from the surface textures, mapped from above in
/// world coordinates. Where the albedo comes from the vertex colour, the
/// texture varies it about that colour.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Detail {
    /// Plain: the material and vertex colour as they are.
    #[default]
    None,
    /// Asphalt aggregate about the vertex colour, darkened by the track
    /// map's rubber.
    Asphalt,
    /// A painted line: the vertex colour is the paint, worn through to the
    /// asphalt under it.
    Line,
    /// A painted kerb: the vertex colour is the paint, chipped and scuffed
    /// through to its concrete.
    Kerb,
    /// Grass about the vertex colour, varied over tens of metres.
    Grass,
    /// The ground around the track: grass about the vertex colour, bare
    /// soil on steep banks, lit with the ground map's normals and sky
    /// visibility (see [`GroundMap`]).
    Terrain,
    /// Leaves: the vertex colour varied leaf by leaf (3D noise in world
    /// space), lit through as well as on (the sun shines through a crown's
    /// far side). A tree's crown sets `detail_params` = [1 to cut its rim
    /// to leaves (up close; drawn in a pipeline of its own), 2 to draw it
    /// as a see-through haze of twigs, or of needles where the vertex uv.y
    /// is 1, or of leaves (solid through the middle) where it is 2,
    /// thinning to nothing at its rim (a bare broadleaf's or a pine's
    /// crown from mid range out, APE-147, and a broadleaf's in leaf at mid
    /// range, APE-151; lit per vertex in a pipeline of its own, after the
    /// solid scene), else 0; 0; a leaf's length [m]]:
    /// shaded as leaves in the pattern of its
    /// [`Detail::Leaves`] cards instead (what shows through their gaps),
    /// as needles 0.8 as long where the vertex uv.y is 1 (a conifer),
    /// plain where uv.x is 1 (trunk, branches).
    Foliage,
    /// Chain-link fence fabric: a diamond mesh of wire in the vertex uv
    /// (along, up [m]), drawn see-through after the opaque scene (its
    /// coverage filtered to the pixel, denser at a grazing angle). Static
    /// meshes only; they cast no shadow.
    Fence,
    /// A turning wheel's spokes as a blur: a disc in the spokes' plane
    /// whose vertex uv are its own coordinates [m] (x, z of the wheel,
    /// turning with it), covered as much as the spokes cover each point
    /// while they turn through `detail_params` = [the angle swept in a
    /// frame (rad), spoke count, spoke half width (m)]
    /// ([`effects::spoke_coverage`]); blended after the opaque scene,
    /// casting no shadow. Dynamic meshes only.
    Spokes,
    /// Mirror glass: shows the image of [`Effects::mirrors`] entry
    /// `detail_params[0]`, by the vertex uv (0..1 left to right and bottom
    /// to top as the driver sees the glass).
    Mirror,
    /// Carbon fibre: a 2x2 twill weave of tows in the vertex uv [m] (any
    /// flat mapping of the surface), each tow's sheen turned across its
    /// fibres, under the material's clearcoat; it fades to the weave's
    /// average where a tow is under a couple of pixels.
    Carbon,
    /// Clear glass (a gauge's cover): only its reflection shows, as much as
    /// Fresnel gives (4 % square on), blended over what is behind it after
    /// the opaque scene; it casts no shadow. Dynamic meshes only.
    Glass,
    /// Brushed metal: a fine grain along one of the mesh's own axes, z
    /// unless `detail_params[1]` says otherwise ([`GrainAxis`]) (a drawn
    /// tube, a plate brushed one way), its highlight drawn out across the
    /// grain (anisotropic GGX, `detail_params[0]` the anisotropy, 0..1),
    /// and the grain itself faded out where it is under a pixel.
    Brushed,
    /// Turned metal: like [`Detail::Brushed`] with the grain in circles
    /// round that axis through the mesh's origin, as a lathe leaves it (a
    /// boss, a hub, a wheel's rim: rings on its faces, a highlight across
    /// them).
    Turned,
    /// Leaf cards round a tree's crown: each card is four vertices with
    /// the same `position` (the card's centre), `uv` its corner in the
    /// card's plane [m] (turned as the card should be), `normal` the
    /// crown's outward normal there (how it is lit) and `color` the
    /// leaves'. The card is turned to face the eye (the sun, in the shadow
    /// map) and cut to a pattern of leaves in clumps, each sample of the
    /// pixel covered or not (the sky shows between the leaves; with MSAA
    /// the edges are smooth). `detail_params` = [how densely the leaves
    /// fill the card, 0..1; the pattern, 0 broad leaves, 1 needles or 2
    /// bare twigs (joined into a network up the card); a leaf's length
    /// [m]]. Static meshes only.
    Leaves,
    /// Images from [`MeshTextures`] in glTF's metallic-roughness layout,
    /// mapped by the vertex uv (glTF's: u right, v down the image): the
    /// base colour multiplies the material's and the vertex colour, the
    /// orm image's roughness and metalness multiply the material's and its
    /// occlusion darkens the sky's light, and the normal image tilts the
    /// shading normal in the frame the uv draw on the surface; the
    /// clearcoat stays the material's. `detail_params` = the layer of
    /// each slot ([`TextureLayers`]), -1 for none. See
    /// [`Material::textured`].
    Textured,
    /// A gravel trap's loose stones about the vertex colour, varied over
    /// metres.
    Gravel,
}

/// Which of the mesh's own axes brushed metal's grain runs along, or
/// turned metal's circles go round ([`Material::grain_about`]); stored in
/// `detail_params[1]` as the number of steps from z round the cycle
/// z -> x -> y, so z (0) is the default.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GrainAxis {
    Z = 0,
    X = 1,
    Y = 2,
}

impl Material {
    /// Rough and dull: grass, chalk, unfinished surfaces.
    pub const fn matte(base_color: [f32; 3]) -> Self {
        Self::glossy(base_color, 1.0)
    }

    /// A dielectric of the given roughness: plastic, rubber, satin paint.
    pub const fn glossy(base_color: [f32; 3], roughness: f32) -> Self {
        Self { base_color, roughness, metallic: 0.0, clearcoat: 0.0, emissive: [0.0; 3], detail: Detail::None, detail_params: [0.0; 3] }
    }

    /// The same with procedural surface detail.
    pub const fn with_detail(self, detail: Detail) -> Self {
        Self { detail, ..self }
    }

    /// Lacquered car paint: a coloured base under a smooth clearcoat.
    pub const fn paint(base_color: [f32; 3], roughness: f32) -> Self {
        Self { clearcoat: 1.0, ..Self::glossy(base_color, roughness) }
    }

    /// Bare metal: tinted reflection, no diffuse.
    pub const fn metal(base_color: [f32; 3], roughness: f32) -> Self {
        Self { metallic: 1.0, ..Self::glossy(base_color, roughness) }
    }

    /// Self-lit (a lamp): `color` is emitted from a dark glossy body.
    pub const fn emissive(color: [f32; 3]) -> Self {
        Self { emissive: color, ..Self::glossy([0.02; 3], 0.4) }
    }

    /// This material's spokes blurred over `swept` [rad] (see
    /// [`Detail::Spokes`]).
    pub const fn spokes(self, swept: f32, count: u32, half_width: f32) -> Self {
        Self { detail: Detail::Spokes, detail_params: [swept, count as f32, half_width], ..self }
    }

    /// Carbon fibre of `base_color` (the resin-soaked fibres' albedo) and
    /// `roughness` under a clearcoat (see [`Detail::Carbon`]).
    pub const fn carbon(base_color: [f32; 3], roughness: f32) -> Self {
        Self { clearcoat: 1.0, detail: Detail::Carbon, ..Self::glossy(base_color, roughness) }
    }

    /// Clear glass of `roughness` (see [`Detail::Glass`]).
    pub const fn glass(roughness: f32) -> Self {
        Self { detail: Detail::Glass, ..Self::glossy([1.0; 3], roughness) }
    }

    /// Brushed metal of `base_color` and `roughness`, the grain along the
    /// mesh's z (see [`Detail::Brushed`]).
    pub const fn brushed(base_color: [f32; 3], roughness: f32) -> Self {
        Self { detail: Detail::Brushed, detail_params: [BRUSHED_ANISOTROPY, 0.0, 0.0], ..Self::metal(base_color, roughness) }
    }

    /// Turned metal of `base_color` and `roughness`, the grain in circles
    /// round the mesh's z (see [`Detail::Turned`]).
    pub const fn turned(base_color: [f32; 3], roughness: f32) -> Self {
        Self { detail: Detail::Turned, ..Self::brushed(base_color, roughness) }
    }

    /// This brushed or turned metal with its grain along, or round, the
    /// mesh's `axis` instead of its z (a wheel turning about its y).
    pub const fn grain_about(self, axis: GrainAxis) -> Self {
        Self { detail_params: [self.detail_params[0], axis as u8 as f32, self.detail_params[2]], ..self }
    }

    /// This material with images (see [`Detail::Textured`]): its base
    /// colour, roughness and metalness become the factors the images'
    /// values are multiplied by, as glTF's are. Replaces any other detail.
    pub const fn textured(self, layers: TextureLayers) -> Self {
        Self { detail: Detail::Textured, detail_params: layers.as_params(), ..self }
    }

    /// Glass showing mirror image `index` (see [`Detail::Mirror`]).
    pub const fn mirror(index: u32) -> Self {
        Self { detail: Detail::Mirror, detail_params: [index as f32, 0.0, 0.0], ..Self::glossy([1.0; 3], 0.05) }
    }

    /// Leaf cards (see [`Detail::Leaves`]): leaves filling `density` of a
    /// card, needles or broad leaves, each `leaf` [m] long.
    pub const fn leaves(density: f32, needles: bool, leaf: f32) -> Self {
        Self { detail: Detail::Leaves, detail_params: [density, if needles { 1.0 } else { 0.0 }, leaf], ..Self::glossy([1.0; 3], 0.9) }
    }

    /// Cards of bare twigs (see [`Detail::Leaves`]) filling `density` of a
    /// card, each `twig` [m] long.
    pub const fn twigs(density: f32, twig: f32) -> Self {
        Self { detail: Detail::Leaves, detail_params: [density, 2.0, twig], ..Self::glossy([1.0; 3], 0.9) }
    }
}

/// How much brushing draws a highlight out across the grain: the
/// roughness along the grain is `1 - k` of the material's, across it
/// `1 + k`.
pub const BRUSHED_ANISOTROPY: f32 = 0.7;

impl Default for Material {
    fn default() -> Self {
        Self::matte([1.0; 3])
    }
}

/// A mesh uploaded with [`Renderer::add_mesh`](crate::Renderer::add_mesh).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MeshId(pub(crate) u32);

/// One draw of an uploaded mesh. The pose is f64 world space; the renderer
/// subtracts the camera position in f64 and only then goes to f32.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MeshInstance {
    pub mesh: MeshId,
    pub position: Vec3,
    pub orientation: Quat,
    /// Per-axis stretch in the mesh's frame (positive); normals are
    /// corrected for it.
    pub scale: Vec3,
    pub material: Material,
}

impl MeshInstance {
    pub fn new(mesh: MeshId, position: Vec3, orientation: Quat, material: Material) -> Self {
        Self { mesh, position, orientation, scale: Vec3::new(1.0, 1.0, 1.0), material }
    }
}

/// A vertex of a static or dynamic mesh, relative to the mesh origin.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MeshVertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    /// Linear RGB.
    pub color: [f32; 3],
    /// Texture coordinates. Track surfaces carry their track coordinates
    /// here: lateral offset from the centreline [m] (positive left) and
    /// distance from the start line [m], which the [`TrackMap`] is looked
    /// up by.
    pub uv: [f32; 2],
}

/// What has been laid along a track, in track coordinates: the rubber of
/// the racing line. Surfaces with [`Detail::Asphalt`], [`Detail::Line`] or
/// [`Detail::Kerb`] look it up by their vertex uv (offset, distance).
#[derive(Debug, Clone, PartialEq)]
pub struct TrackMap {
    /// Lap length [m]: the map wraps round it.
    pub length: f64,
    /// The map covers lateral offsets -half_width .. half_width [m].
    pub half_width: f64,
    /// Texels along the lap (columns) and across it (rows).
    pub columns: usize,
    pub rows: usize,
    /// Rubber laid down, 0 (clean) .. 255 (fully rubbered in), row by row
    /// from offset -half_width; column k covers distance
    /// `k * length / columns` onwards.
    pub rubber: Vec<u8>,
}

/// The shape of the ground around a track, finer than its mesh (measured
/// at the heightmap's resolution), for [`Detail::Terrain`].
#[derive(Debug, Clone, PartialEq)]
pub struct GroundMap {
    /// World x, y of the corner of texel (0, 0) [m].
    pub origin: [f64; 2],
    /// Texel size [m].
    pub cell: f64,
    pub columns: usize,
    pub rows: usize,
    /// Row by row from `origin` (x east, then y north): the ground's unit
    /// normal x and y (as `0.5 + 0.5 v`), how exposed it is (0 in a hollow,
    /// 0.5 level, 1 on a crest) and how much of the sky it sees (1: all).
    pub texels: Vec<[u8; 4]>,
    /// What covers the ground there (APE-359), on the same texels: the
    /// share of bare sand, marram grass, low scrub and paving (mown lawn
    /// the rest). Empty: lawn all over.
    pub cover: Vec<[u8; 4]>,
}

/// A mark on a surface (a skid mark): a quad laid on it, drawn over it
/// blended by its opacity, shaded as rubber. Corners in world space, the
/// first two across the start (left, right), the last two across the end
/// (right, left).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Decal {
    pub corners: [Vec3; 4],
    /// Opacity at the start and at the end, 0 .. 1.
    pub opacity: [f32; 2],
    /// Distance along the mark at the start and at the end [m] (the
    /// streaks along it vary with it).
    pub distance: [f32; 2],
}

/// Geometry that never moves (a track, scenery), uploaded once to GPU
/// memory. Positions are f32 relative to `origin`, which keeps millimetre
/// precision across a few kilometres; the camera offset is applied in f64.
#[derive(Debug, Clone)]
pub struct StaticMesh {
    pub origin: Vec3,
    pub vertices: Vec<MeshVertex>,
    pub indices: Vec<u32>,
    pub material: Material,
    /// Drawn while the camera is at least `draw_range[0]` and less than
    /// `draw_range[1]` from `origin` [m]: one level of detail of a patch of
    /// scenery. The levels of a patch share its origin, so the next takes
    /// over exactly where this one stops (measured from each mesh's own
    /// bounding sphere, they overlapped or left gaps: flicker, APE-102).
    pub draw_range: [f64; 2],
    /// Drawn into the sun's shadow map.
    pub cast_shadows: bool,
    /// Drawn only into the sun's shadow map, never seen: a coarse stand-in
    /// for the ground, in the cascades past the car's
    /// ([`shadow::GROUND_CASCADES`]; APE-144).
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
    /// Uploaded meshes to draw this frame (the same mesh any number of
    /// times).
    pub meshes: &'a [MeshInstance],
    /// Ground beyond any static mesh: grey paving (proving ground) or grass.
    pub paved_ground: bool,
    /// Physical screens the window is split into, left to right, in equal
    /// columns, each with its own off-axis frustum. Empty: one symmetric
    /// view over the whole window with `camera.vertical_fov`.
    pub screens: &'a [ScreenRect],
    /// 2D overlay (HUD) drawn last, in window pixels.
    pub overlay: &'a Overlay,
    /// What the sun's shadow map is fitted around (the car): its finest
    /// cascade covers [`shadow::CASCADE_RADII`]`[0]` around it. None: the
    /// camera position.
    pub shadow_focus: Option<Vec3>,
    /// Weather, particles, mirrors ([`Effects::default`]: none).
    pub effects: Effects<'a>,
}

/// The lit area of a physical screen, in the camera frame (x forward, y
/// left, z up) with the eye at the origin [m].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScreenRect {
    pub center: Vec3,
    /// Unit vector towards the screen's right-hand edge, as the viewer sees it.
    pub right: Vec3,
    /// Unit vector towards the screen's top edge.
    pub up: Vec3,
    pub half_width: f64,
    pub half_height: f64,
}

impl ScreenRect {
    /// Unit normal pointing from the screen towards the eye.
    pub fn normal(&self) -> Vec3 {
        self.right.cross(self.up)
    }

    /// Distance from the eye to the screen's plane [m].
    pub fn eye_distance(&self) -> f64 {
        -self.normal().dot(self.center)
    }

    /// Where the ray from the eye through `p` (camera frame) meets this
    /// screen, in normalised device coordinates: -1..1 across the lit area,
    /// +y up. None when `p` is not in front of the screen's plane.
    pub fn ndc(&self, p: Vec3) -> Option<(f64, f64)> {
        let depth = -self.normal().dot(p);
        if depth <= 0.0 {
            return None;
        }
        let hit = p * (self.eye_distance() / depth) - self.center;
        Some((hit.dot(self.right) / self.half_width, hit.dot(self.up) / self.half_height))
    }
}

/// Three monitors around the driver: the centre one square to the line of
/// sight, the side ones hinged at the middle of the bezel gap and turned
/// towards the driver. Distances are measured on the real rig.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TripleScreen {
    /// Width of each screen's lit area [m].
    pub screen_width: f64,
    /// Gap between the lit areas of neighbouring screens (both bezels) [m].
    pub bezel: f64,
    /// Eye to the centre screen, along the line of sight [m].
    pub distance: f64,
    /// Angle of each side screen to the centre screen's plane: 0 = flat
    /// (all three in one plane), larger = wrapped around the driver [rad].
    pub side_angle: f64,
    /// Height of the eye above the screens' centres [m]. Monitors set lower
    /// than the eye show more of what is below the line of sight (the
    /// dash and the steering wheel) and less sky; 0 = centred on it.
    pub eye_height: f64,
}

impl TripleScreen {
    /// The three screens, left to right as the driver sees them. `aspect`
    /// is one screen's width over height (from its pixels: square pixels).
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
        // From each hinge, away from the centre screen and back towards the
        // driver; the lit area starts half a bezel gap past the hinge, so
        // the picture skips what the bezels hide.
        let along = 0.5 * self.bezel + hw;
        let right_dir = Vec3::new(-s, -c, 0.0);
        let left_dir = Vec3::new(-s, c, 0.0);
        let right = ScreenRect { center: Vec3::new(self.distance, -hinge, -self.eye_height) + right_dir * along, right: right_dir, ..centre };
        let left = ScreenRect { center: Vec3::new(self.distance, hinge, -self.eye_height) + left_dir * along, right: -left_dir, ..centre };
        [left, centre, right]
    }

    /// Horizontal angle the three lit areas span, edge to edge [rad].
    pub fn horizontal_fov(&self, aspect: f64) -> f64 {
        let [left, _, _] = self.screens(aspect);
        let edge = left.center - left.right * left.half_width;
        2.0 * edge.y.atan2(edge.x)
    }
}

/// Whether a static mesh with origin `origin` and `draw_range` is drawn
/// from `camera` (see [`StaticMesh::draw_range`]).
fn in_draw_range(origin: Vec3, range: [f64; 2], camera: Vec3) -> bool {
    let d = (origin - camera).length();
    d >= range[0] && d < range[1]
}

/// Row-major 4x4 matrix for the GPU, column-vector convention (p' = M p).
type Mat4 = [f32; 16];

/// Vertex of the shared box/quad geometry.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
struct Vertex {
    pos: [f32; 3],
    nrm: [f32; 3],
}

/// Unit cube (24 vertices, flat normals) followed by a unit quad in the
/// z = 0 plane (4 vertices, +z normal). Every triangle runs counter-clockwise
/// seen from outside (from the side its normal points to); the projections
/// do not mirror, so it stays counter-clockwise on screen, which the
/// pipelines declare as the front face (`FrontCounterClockwise`).
fn geometry() -> (Vec<Vertex>, Vec<u16>) {
    // (normal, u, v) with u x v = normal, so corners run counter-clockwise
    // seen from outside.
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

/// Index ranges inside the shared index buffer.
const CUBE_INDICES: u32 = 36;
const CUBE_VERTICES: i32 = 24;
const QUAD_INDICES: u32 = 6;

/// Object-to-camera-relative-world matrix for a box.
fn box_world(b: &BoxInstance, camera: Vec3) -> Mat4 {
    instance_world(b.center, b.orientation, b.size, camera)
}

/// Object-to-camera-relative-world matrix: scale along the object axes,
/// rotate, then translate by the position minus the camera, in f64 until
/// the result is camera-relative.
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

/// What the shaders multiply object-space normals by before the world
/// matrix: world = R S, so R S (S^-2 n) = R S^-1 n, the inverse transpose,
/// which keeps normals perpendicular under a non-uniform scale.
fn normal_scale(scale: Vec3) -> [f32; 4] {
    let inv = |s: f64| if s.abs() > 1e-12 { (1.0 / (s * s)) as f32 } else { 0.0 };
    [inv(scale.x), inv(scale.y), inv(scale.z), 0.0]
}

/// Object-to-camera-relative-world matrix for a static mesh: a translation.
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

/// Near plane distance [m]: reverse-Z, so the far plane is at infinity.
const NEAR: f64 = 0.05;

/// Camera-relative world to clip space: reverse-Z, infinite far plane,
/// D3D's left-handed view space (x right, y up, z into the screen).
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

/// Camera-relative world to clip space for one physical screen: the off-axis
/// ("generalised perspective") frustum from the eye through the screen's lit
/// area, reverse-Z with an infinite far plane. Depth is measured along the
/// screen's normal, so each screen's near plane is parallel to it.
fn screen_projection(cam: &Camera, screen: &ScreenRect) -> Mat4 {
    screen_projection_near(cam, screen, NEAR)
}

/// The same with the near plane `near` [m] from the eye along the
/// screen's normal (a mirror's image starts at its glass).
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

/// `m` times the point `p` (w = 1).
#[cfg(test)]
pub(crate) fn apply_matrix(m: &Mat4, p: [f64; 3]) -> [f64; 4] {
    let v = [p[0], p[1], p[2], 1.0];
    let mut o = [0.0; 4];
    for (i, oi) in o.iter_mut().enumerate() {
        *oi = (0..4).map(|j| f64::from(m[i * 4 + j]) * v[j]).sum();
    }
    o
}

/// Inverse of a matrix (Gauss-Jordan in f64); the identity if it is
/// singular. The full-screen passes use the inverse of a view's projection
/// to turn pixels and depths back into camera-relative positions.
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

/// A view frustum's side and near planes, from its (camera-relative)
/// view-projection: each [a, b, c, d] with a unit normal, a point p inside
/// where a p.x + b p.y + c p.z + d >= 0. Reverse-Z with the far plane at
/// infinity: there is no far plane.
fn frustum_planes(vp: &Mat4) -> [[f64; 4]; 5] {
    let row = |i: usize| [0, 1, 2, 3].map(|j| f64::from(vp[i * 4 + j]));
    let (r0, r1, r2, r3) = (row(0), row(1), row(2), row(3));
    let comb = |a: [f64; 4], b: [f64; 4], s: f64| {
        let p = [0, 1, 2, 3].map(|k| a[k] + s * b[k]);
        let n = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt().max(1e-12);
        p.map(|v| v / n)
    };
    // -w <= x <= w, -w <= y <= w, z <= w (reverse-Z: the near plane).
    [comb(r3, r0, 1.0), comb(r3, r0, -1.0), comb(r3, r1, 1.0), comb(r3, r1, -1.0), comb(r3, r2, -1.0)]
}

/// Whether a sphere (camera-relative centre) can be seen in the frustum.
fn sphere_in_frustum(planes: &[[f64; 4]; 5], c: Vec3, radius: f64) -> bool {
    planes.iter().all(|p| p[0] * c.x + p[1] * c.y + p[2] * c.z + p[3] >= -radius)
}

/// The views of a scene in a `width` x `height` pixel window, left to right,
/// into `out` (refilled): (viewport x, viewport width, view-projection).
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

    /// True if triangle `tri` (camera-relative world) is front-facing under
    /// `vp` with the pipelines' `FrontCounterClockwise = true`: counter-
    /// clockwise as seen on screen (the sense D3D means: what the viewer
    /// sees, not the sign in y-down pixel coordinates).
    fn front_facing(vp: &Mat4, tri: [[f64; 3]; 3]) -> bool {
        let ndc = tri.map(|p| {
            let c = apply(vp, p);
            [c[0] / c[3], c[1] / c[3]]
        });
        // Signed area with NDC y up (as on screen): positive is
        // counter-clockwise.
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
        // Left (+y) is screen-left (-x), up (+z) is screen-up (+y).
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
        // Local +x half-extent (1 m after scaling) rotates onto world +y.
        let p = apply(&m, [0.5, 0.0, 0.0]);
        assert!((p[0] - 0.0).abs() < 1e-6 && (p[1] - 6.0).abs() < 1e-6 && (p[2] - 1.0).abs() < 1e-6, "{p:?}");
    }

    /// A far-away instance seen from close by: f64 subtraction first keeps
    /// it exact in f32, and normals survive a non-uniform scale.
    #[test]
    fn instance_world_is_camera_relative_and_keeps_normals_perpendicular() {
        let far = Vec3::new(4_000_000.0, -3_000_000.0, 12.0);
        let q = Quat::from_axis_angle(Vec3::X, 0.5);
        let scale = Vec3::new(3.0, 1.0, 0.25);
        let m = instance_world(far + Vec3::new(0.001, 0.0, 0.0), q, scale, far);
        let p = apply(&m, [0.0, 0.0, 0.0]);
        assert!((p[0] - 0.001).abs() < 1e-9 && p[1].abs() < 1e-9, "{p:?}: millimetres survive 4000 km out");
        // Surface tangent t and normal n (perpendicular in object space)
        // stay perpendicular after the shader's world * (normal_scale * n).
        let ns = normal_scale(scale);
        let (t, n) = ([1.0, -1.0, 0.0], [1.0, 1.0, 0.0]);
        let tw = apply(&m, t);
        let tw = [tw[0] - p[0], tw[1] - p[1], tw[2] - p[2]];
        let nw = apply(&m, [n[0] * f64::from(ns[0]), n[1] * f64::from(ns[1]), n[2] * f64::from(ns[2])]);
        let nw = [nw[0] - p[0], nw[1] - p[1], nw[2] - p[2]];
        let dot: f64 = (0..3).map(|k| tw[k] * nw[k]).sum();
        assert!(dot.abs() < 1e-6, "{dot}");
    }

    /// Back-face culling is only safe if every triangle facing the eye is
    /// front-facing and every one facing away is not, for any camera pose and
    /// both kinds of projection (symmetric, off-axis side screen).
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
                        continue; // behind the eye: clipped anyway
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
        // The quad scaled to 20 m, 1.5 m below the eye, ahead of it.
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
        // 27 in 16:9 monitors (0.598 m lit width), 18 mm gap, 0.65 m away,
        // side screens turned in 60 deg.
        TripleScreen { screen_width: 0.598, bezel: 0.018, distance: 0.65, side_angle: 60f64.to_radians(), eye_height: 0.0 }
    }

    /// Screens set below the eye: the line of sight meets them above their
    /// centres, by the eye's height over the distance, and they show that
    /// much further down; their width and wrap are unchanged.
    #[test]
    fn screens_below_the_eye_look_further_down() {
        let aspect = 16.0 / 9.0;
        let low = TripleScreen { eye_height: 0.08, ..rig() };
        let [l0, c0, r0] = rig().screens(aspect);
        let [l, c, r] = low.screens(aspect);
        let ahead = Vec3::new(50.0, 0.0, 0.0);
        let (_, y) = c.ndc(ahead).unwrap();
        assert!((y - 0.08 / c.half_height).abs() < 1e-3, "{y}");
        // The bottom edge of the centre screen, seen from the eye.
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
            let tol = if b.0.abs() == 1.0 { 1e-9 } else { 1e-6 }; // matrix in f32
            let a = a.expect("in front");
            assert!((a.0 - b.0).abs() < tol && (a.1 - b.1).abs() < tol, "{a:?} vs {b:?}");
        };
        for s in [left, centre, right] {
            assert!((s.normal().length() - 1.0).abs() < 1e-12);
            assert!(s.eye_distance() > 0.0, "every screen faces the eye");
            // Corners of each lit area map to the corners of its viewport.
            close(s.ndc(s.center + s.right * s.half_width + s.up * s.half_height), (1.0, 1.0));
            close(s.ndc(s.center - s.right * s.half_width - s.up * s.half_height), (-1.0, -1.0));
            // And the projection matrix agrees with the geometric ray cast.
            let cam = Camera { position: Vec3::ZERO, orientation: Quat::IDENTITY, vertical_fov: 1.0 };
            let vp = screen_projection(&cam, &s);
            let p = s.center * 3.0 + s.right * 0.4 + s.up * 0.1;
            let c = apply(&vp, [p.x, p.y, p.z]);
            close(s.ndc(p), (c[0] / c[3], c[1] / c[3]));
        }
        // Inner edge of the right screen and right edge of the centre one sit
        // either side of the bezel gap, which is hidden from both.
        let inner = right.center - right.right * right.half_width;
        let centre_edge = centre.center + centre.right * centre.half_width;
        let gap = (inner + centre_edge) * 0.5;
        // The gap is measured along the bezels, half each side of the hinge
        // (the straight chord across the fold is shorter: 0.866 x at 60 deg).
        let hinge = Vec3::new(0.65, -(0.5 * 0.598 + 0.009), 0.0);
        assert!(((inner - hinge).length() - 0.009).abs() < 1e-12);
        assert!(((centre_edge - hinge).length() - 0.009).abs() < 1e-12);
        assert!(((inner - centre_edge).length() - 0.018 * 30f64.to_radians().cos()).abs() < 1e-12);
        assert!(centre.ndc(gap).unwrap().0 > 1.0);
        assert!(right.ndc(gap).unwrap().0 < -1.0);
        // The left screen mirrors the right one.
        assert!((left.center.y + right.center.y).abs() < 1e-12 && (left.center.x - right.center.x).abs() < 1e-12);
        // A point straight ahead is in the centre screen only.
        assert!(centre.ndc(Vec3::new(50.0, 0.0, 0.0)).unwrap().0.abs() < 1e-12);
    }

    #[test]
    fn triple_screen_field_of_view_follows_the_rig() {
        let aspect = 16.0 / 9.0;
        // Flat (side angle 0): all three in one plane, edge at 1.5 W + gap.
        let flat = TripleScreen { side_angle: 0.0, ..rig() };
        let expected = 2.0 * ((1.5 * 0.598 + 0.018) / 0.65f64).atan();
        assert!((flat.horizontal_fov(aspect) - expected).abs() < 1e-12);
        // Wrapping the side screens in widens the view: 109 deg flat, 157
        // deg at 60 deg (outer edge 0.12 m ahead of the eye, 0.61 m aside).
        assert!((flat.horizontal_fov(aspect).to_degrees() - 109.2).abs() < 0.1);
        let fov = rig().horizontal_fov(aspect).to_degrees();
        assert!((fov - 157.0).abs() < 0.5, "{fov}");
        // Vertical field of view of the centre screen: 2 atan(h / 2d).
        let centre = rig().screens(aspect)[1];
        let vfov = 2.0 * (centre.half_height / 0.65f64).atan();
        assert!((vfov.to_degrees() - 29.0).abs() < 0.1, "{}", vfov.to_degrees());
    }

    /// The full-screen passes unproject pixels with the inverse of each
    /// view's projection: depth and direction come back, also for the
    /// off-axis side screens and far away (reverse-Z, infinite far plane).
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

    /// Culling keeps what any part of the view can show and drops what
    /// is behind, beside or above it, for the symmetric and off-axis views.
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
        // Every corner of the screen just inside; just outside each edge
        // culled (a tiny sphere).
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

    /// Levels of detail with ranges that tile [0, inf) and one origin:
    /// exactly one is drawn wherever the camera is, including right at the
    /// switch distances.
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
        // Exactly on the boundaries too.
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
            paved_ground: false,
            screens: &screens,
            overlay: &overlay,
            shadow_focus: None,
            effects: Effects::default(),
        };
        let mut v = Vec::new();
        views(&scene, 5761, 1080, &mut v);
        assert_eq!(v.iter().map(|v| (v.0, v.1)).collect::<Vec<_>>(), vec![(0, 1920), (1920, 1920), (3840, 1921)]);
        // Refilled, not added to.
        let single = Scene { screens: &[], ..scene };
        views(&single, 1600, 900, &mut v);
        assert_eq!(v.len(), 1);
    }
}
