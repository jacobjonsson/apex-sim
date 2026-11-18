//! Direct3D 12 backend.
//!
//! Frame:
//! 1. the sun's shadow map: one depth-only pass per cascade (`shadow.rs`);
//! 2. the rear-view mirrors' images (`effects.rs`), each the scene drawn
//!    from the camera's reflection in its glass, into one HDR texture;
//! 3. the 3D views (one, or one per physical screen), lit in HDR into a
//!    multisampled RGBA16F target (alpha: each sample's share of sky light)
//!    and seen through the haze (aerial perspective): the opaque geometry,
//!    then the decals (skid marks) blended over it, then the sky and its
//!    clouds behind them;
//! 4. with the depth read-only from here on, the see-through effects over
//!    every view: fence fabric, spoke blur, particles, rain;
//! 5. screen-space ambient occlusion from the depth buffer, per view;
//! 6. on a wet track, screen-space reflections on the wet ground, per view
//!    (`ps_ssr`, APE-110), at half the half resolution's height, then
//!    drawn out into vertical streaks as far as the surface is rough
//!    (`ps_ssr_streak`, APE-122) and blended with the last frame's
//!    (APE-140: each frame marches the other of a texel's two rows);
//! 7. composite into the back buffer: AO, reflections, exposure and tone
//!    mapping per sample, averaged (the MSAA resolve), sRGB encoded with
//!    dither, then the drops on the visor over it, a quad each (worked out
//!    on the CPU, `effects::visor_drops`); and the scene's luminance on a small grid,
//!    read back a frame or two later for the auto exposure (`exposure.rs`);
//! 8. the 2D overlay on top, and the frame is presented.

use crate::effects::{Effects, MAX_MIRRORS, MAX_RAIN_DROPS, MAX_VISOR_CELLS, MIRROR_SIZE, RAIN_BOX, rain_offset, visor_drops};
use crate::exposure::{AutoExposure, BASE_EXPOSURE, GRID};
use crate::gpu_stats::{FrameStats, GpuTimes, SCENE_GROUPS, SPANS, SceneProfile, SceneStats};
use crate::particles::MAX_PARTICLES;
use crate::shadow::{CASCADES, Cascade, GROUND_BELOW, GROUND_CASCADES, SHADOW_MAP_SIZE, SHARP_LEAVES};
use crate::atmosphere::{AERIAL_RANGE, AERIAL_SIZE, SKY_VIEW_SIZE};
use crate::sky::{
    CLOUD_ALTITUDE, CLOUD_DETAIL, CLOUD_DETAIL_AMOUNT, CLOUD_FADE, CLOUD_MAP_SIZE, CLOUD_MAX_SLANT, CLOUD_PERIOD, CLOUD_SOFTNESS,
    CLOUD_SUN_PROBE, CLOUD_TAU, CloudMap, ENV_MIPS, ENV_SIZE, EnvMap, Rgb, SUN_ANGULAR_RADIUS, Sky, SkySettings, f16_bits,
};
use crate::texture::{Layer, MACRO_TILE, SurfaceTextures};
use crate::pipeline_cache::{self, Pipelines};
use crate::shader_cache;
use crate::upload::{MeshPacker, PackedMeshes, PackedStatics, Part, UploadedMeshTextures};
use crate::{
    CUBE_INDICES, CUBE_VERTICES, Camera, Decal, Detail, Grade, GroundMap, Mat4, Material, Mesh, MeshId, MeshTextures, MeshVertex, QUAD_INDICES, Scene, StaticMesh,
    TrackMap, Vertex, box_world, frustum_planes, geometry, instance_world, in_draw_range, invert, mesh_world, normal_scale, sphere_in_frustum, views,
};
use apex_core::math::Vec3;
use std::cell::Cell;
use std::collections::HashMap;
use std::ffi::{CStr, c_void};
use std::mem::{ManuallyDrop, size_of, transmute_copy};
use windows::Win32::Foundation::{CloseHandle, HANDLE, HWND, RECT};
use windows::Win32::Graphics::Direct3D::Fxc::{
    D3DCOMPILE_DEBUG, D3DCOMPILE_OPTIMIZATION_LEVEL3, D3DCOMPILE_SKIP_OPTIMIZATION, D3DCompile,
};
use windows::Win32::Graphics::Direct3D::{D3D_FEATURE_LEVEL_11_0, D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST, D3D_SHADER_MACRO, ID3DBlob};
use windows::Win32::Graphics::Direct3D12::*;
use windows::Win32::Graphics::Dxgi::Common::*;
use windows::Win32::Graphics::Dxgi::*;
use windows::Win32::System::Performance::{QueryPerformanceCounter, QueryPerformanceFrequency};
use windows::Win32::System::Threading::{CreateEventW, INFINITE, WaitForSingleObject, WaitForSingleObjectEx};
use windows::Win32::System::LibraryLoader::{GetModuleFileNameW, GetModuleHandleW};
use windows::core::{Error, HRESULT, Interface, PCSTR, Result, s, w};

const FRAME_COUNT: usize = 2;
const BACKBUFFER_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R8G8B8A8_UNORM;
/// The flip model forbids sRGB swapchain formats but allows sRGB views:
/// the overlay outputs linear colour and the hardware encodes it.
const RTV_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R8G8B8A8_UNORM_SRGB;
/// The composite pass writes the back buffer through a plain UNORM view:
/// it encodes sRGB itself, so it can dither the encoded values.
const OUTPUT_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R8G8B8A8_UNORM;
/// The scene: radiance in RGB, share of sky light in alpha.
const HDR_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R16G16B16A16_FLOAT;
/// Ambient occlusion and view depth, at half resolution.
const AO_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R16G16_FLOAT;
/// The half-resolution copy of the depth the AO and the reflections sample.
const AO_DEPTH_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R32_FLOAT;
/// Its mips: a quarter, an eighth and a sixteenth of the window, for the
/// AO's far taps (`AO_DEPTH_MIPS` in shaders.hlsl; a tiny window has fewer,
/// see `ao_depth_mips`, and a tap in a missing one reads as sky).
const AO_DEPTH_MIPS: u16 = 4;
/// The reflections (`ssr_size`): the change they make (signed) and the view
/// depth; as marched, then streaked and blended with the last frame's
/// (`ps_ssr_streak`).
const SSR_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R16G16B16A16_FLOAT;
/// The auto exposure's grid: log2 luminance and weight per cell.
const LUMINANCE_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R32G32_FLOAT;
/// Bytes of one frame slot's luminance readback (rows of 512 bytes, a
/// multiple of the 512-byte placement alignment).
const LUMINANCE_BYTES: u64 = (GRID * GRID * 8) as u64;
/// The sky's prefiltered cubemap, and the atmosphere's tables (clear sky,
/// aerial perspective).
const ENV_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R16G16B16A16_FLOAT;
/// The cloud map's noise.
const CLOUD_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R16_UNORM;
const DEPTH_FORMAT: DXGI_FORMAT = DXGI_FORMAT_D32_FLOAT;
/// Surface textures: sRGB albedo (roughness in alpha) block-compressed
/// (`SurfaceTextures::albedo_bc`), and the linear detail (normal xy,
/// paint, cavity).
const ALBEDO_FORMAT: DXGI_FORMAT = DXGI_FORMAT_BC3_UNORM_SRGB;
const DETAIL_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R8G8B8A8_UNORM;
/// The track map's rubber.
const TRACK_MAP_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R8_UNORM;
/// The ground map: normal xy, exposure, sky visibility.
const GROUND_MAP_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R8G8B8A8_UNORM;
/// Largest 2D texture side Direct3D 12 guarantees.
const MAX_TEXTURE_SIZE: usize = 16_384;
/// Decals (skid marks) kept: the oldest are replaced beyond this. 4
/// vertices each, so u16 indices reach them all.
pub const MAX_DECALS: usize = 16_384;
/// The scene's depth is typeless so the AO pass can read it as a float.
const DEPTH_TYPELESS: DXGI_FORMAT = DXGI_FORMAT_R32_TYPELESS;
const DEPTH_SRV_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R32_FLOAT;
/// Shadow map: written as depth, read as a float texture.
const SHADOW_TYPELESS: DXGI_FORMAT = DXGI_FORMAT_R32_TYPELESS;
const SHADOW_SRV_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R32_FLOAT;
/// Timestamps per frame: start, after the shadow pass, after the mirrors,
/// after the views' opaque scene, after the effects over it, after the
/// half-resolution depth, after the AO, after the reflections, end: one
/// more than the spans; then after each shadow cascade but the last (the
/// pass split by cascade).
const TIMESTAMPS: u32 = SPANS as u32 + CASCADES as u32;
/// Constant buffers are placed at 256-byte boundaries.
const FRAME_CONSTANTS_STRIDE: u64 = 1024;
const SWAPCHAIN_FLAGS: DXGI_SWAP_CHAIN_FLAG = DXGI_SWAP_CHAIN_FLAG_FRAME_LATENCY_WAITABLE_OBJECT;
/// What the scene's HDR target is cleared to (the sky pass covers it).
const BLACK: [f32; 4] = [0.0; 4];
/// Fixed exposure (auto exposure off, and until the first measurement):
/// scene radiance is multiplied by this before the tone curve. Sunlit
/// white (radiance ~1) lands near the top of the curve's straight part,
/// mid grey in its middle.
/// Shader-visible descriptors: shadow map, environment, HDR target, depth,
/// AO, surface albedo and detail, track map, ground map, clear sky table,
/// aerial perspective table, cloud map, mirror images, the AO's depth,
/// the reflections, the reflections as marched, the other frames'
/// reflections, the textured meshes' colour, orm and normal arrays
/// (t0 .. t19).
const SRV_COUNT: u32 = 20;
/// Copies of the SRV table in the shader-visible heap (`publish_srvs`):
/// one per frame in flight and one to write the next into.
const SRV_VERSIONS: usize = FRAME_COUNT + 1;
const SRV_SHADOW: usize = 0;
const SRV_ENV: usize = 1;
const SRV_HDR: usize = 2;
const SRV_DEPTH: usize = 3;
const SRV_AO: usize = 4;
const SRV_ALBEDO: usize = 5;
const SRV_DETAIL: usize = 6;
const SRV_TRACK_MAP: usize = 7;
const SRV_GROUND_MAP: usize = 8;
const SRV_SKY_VIEW: usize = 9;
const SRV_AERIAL: usize = 10;
const SRV_CLOUDS: usize = 11;
const SRV_MIRROR: usize = 12;
const SRV_AO_DEPTH: usize = 13;
const SRV_SSR: usize = 14;
const SRV_SSR_RAW: usize = 15;
const SRV_SSR_B: usize = 16;
const SRV_MESH_COLOR: usize = 17;
const SRV_MESH_ORM: usize = 18;
const SRV_MESH_NORMAL: usize = 19;
/// RTV heap slots after the back buffers' two views each.
const HDR_RTV: usize = 2 * FRAME_COUNT;
const AO_RTV: usize = 2 * FRAME_COUNT + 1;
const LUMINANCE_RTV: usize = 2 * FRAME_COUNT + 2;
const MIRROR_RTV: usize = 2 * FRAME_COUNT + 3;
const AO_DEPTH_RTV: usize = 2 * FRAME_COUNT + 4;
const SSR_RTV: usize = 2 * FRAME_COUNT + 5;
/// The AO depth's mips 1 .. (mip 0 is `AO_DEPTH_RTV`).
const AO_DEPTH_MIP_RTV: usize = 2 * FRAME_COUNT + 6;
const SSR_RAW_RTV: usize = 2 * FRAME_COUNT + 5 + AO_DEPTH_MIPS as usize;
const SSR_B_RTV: usize = SSR_RAW_RTV + 1;
const RTV_COUNT: usize = SSR_B_RTV + 1;
/// DSV heap slots: the scene's depth (0), the shadow cascades (1 ..), the
/// mirrors' depth, the scene's depth read-only (tested and read at once by
/// the effects).
const DSV_MIRROR: usize = 1 + CASCADES;
const DSV_SCENE_READ: usize = 2 + CASCADES;
const DSV_COUNT: usize = 3 + CASCADES;
/// The scene's depth while the effects test and read it.
const DEPTH_READ_STATE: D3D12_RESOURCE_STATES =
    D3D12_RESOURCE_STATES(D3D12_RESOURCE_STATE_DEPTH_READ.0 | D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE.0);
/// Overlay rectangles and shaped quads drawn per frame; any beyond are
/// dropped. A front-end screen in the vector font takes a few thousand.
const MAX_OVERLAY_RECTS: usize = 16_384;

const SHADERS: &str = include_str!("shaders.hlsl");

/// Renderer settings fixed at creation (the quality presets set them).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RenderOptions {
    /// MSAA samples per pixel (1 = off). The largest count the GPU supports
    /// at or below this is used.
    pub msaa_samples: u32,
    /// Sun shadows (a shadow map with three cascades around
    /// `Scene::shadow_focus`).
    pub shadows: bool,
    /// Screen-space ambient occlusion (contact darkening of sky light).
    pub ambient_occlusion: bool,
    /// Screen-space reflections on wet ground (what stands on it, not only
    /// the sky); drawn only while the track is wet.
    pub reflections: bool,
    /// Exposure follows the scene's light (`exposure.rs`); off: the fixed
    /// midday exposure.
    pub auto_exposure: bool,
    /// Each shadow cascade's size [texels], 256 .. 4096 (a power of two
    /// is not needed). The car's own cascade has 3.4 mm texels at 2048.
    pub shadow_map_size: u32,
    /// Anisotropic filtering of the track's surface textures, 1
    /// (trilinear) .. 16; the grass and soil's at most 8x.
    pub anisotropy: u32,
    /// Scales the distances static meshes switch level of detail at
    /// ([`crate::StaticMesh::draw_range`]): 0.5 swaps the trees for their
    /// simpler levels at half the distance. Every level's range scales
    /// alike, so they still tile.
    pub detail_distance: f64,
    /// Count the pixels each of the scene pass's draw groups shades
    /// ([`Renderer::scene_profile`], APE-135): pipeline statistics around
    /// every group of every view. They stall the GPU between the groups
    /// (0.2 ms more in the scene pass on triple screens), so the groups'
    /// times are only fair without (they are timed either way).
    pub count_scene_pixels: bool,
    /// A directory to keep compiled shaders in between runs
    /// (`shader_cache.rs`): read when they are there, written when not.
    /// None: compiled every time.
    pub shader_cache: Option<&'static str>,
    /// The image's grade after the tone curve ([`Grade`]); changed later
    /// with [`Renderer::set_grade`].
    pub grade: Grade,
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            msaa_samples: 4,
            shadows: true,
            ambient_occlusion: true,
            reflections: true,
            auto_exposure: true,
            shadow_map_size: SHADOW_MAP_SIZE,
            anisotropy: 16,
            detail_distance: 1.0,
            count_scene_pixels: false,
            shader_cache: None,
            grade: Grade::default(),
        }
    }
}

/// Bounds of [`RenderOptions::shadow_map_size`].
const SHADOW_MAP_SIZES: (u32, u32) = (256, 4096);

/// What the CPU asked the GPU to draw, per frame on average since the
/// renderer was made: what levels of detail and culling save.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct DrawStats {
    pub frames: u64,
    /// Draw calls per frame, all passes.
    pub draws: f64,
    /// Of which into the shadow map.
    pub shadow_draws: f64,
    /// Triangles submitted per frame (indexed draws), all passes.
    pub triangles: f64,
    pub shadow_triangles: f64,
    /// Into each shadow cascade, finest first.
    pub cascade_draws: [f64; CASCADES],
    pub cascade_triangles: [f64; CASCADES],
    /// Bytes the CPU wrote into upload buffers per frame: the frame
    /// constants, overlay, particles, visor drops and new skid marks
    /// (APE-320). Root constants, set per draw in the command list, are
    /// not in it, nor textures streamed in.
    pub upload_bytes: f64,
}

/// When the most recently displayed frame reached the screen, from DXGI's
/// frame statistics.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PresentTiming {
    /// Present count of the frame being shown (compare with
    /// [`Renderer::last_present_id`] after each `render`).
    pub present_count: u32,
    /// Vblank counter at which it was shown.
    pub sync_refresh_count: u32,
    /// How long ago that vblank was (scanout of the frame began then).
    pub displayed_ago: std::time::Duration,
}

/// A captured frame: sRGB-encoded RGBA, top row first.
#[derive(Debug, Clone)]
pub struct Screenshot {
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
}

/// A sky made ready for `Renderer::set_prepared_sky`: the atmosphere's
/// tables and the prefiltered environment, a few hundred ms of CPU work
/// that can run on any thread; and, once `upload` has run, its textures in
/// GPU memory.
#[derive(Debug)]
pub struct PreparedSky {
    sky: Sky,
    env: EnvMap,
    gpu: Option<SkyTextures>,
}

impl PreparedSky {
    pub fn new(settings: &SkySettings) -> Self {
        let sky = Sky::new(settings);
        let env = EnvMap::build(&sky, ENV_SIZE, ENV_MIPS);
        Self { sky, env, gpu: None }
    }

    /// Upload its textures through `packer` (half floats, ~10 ms), on this
    /// thread: on a worker, that leaves `Renderer::set_prepared_sky` only
    /// descriptors to write.
    pub fn upload(&mut self, packer: &MeshPacker) -> Result<()> {
        if self.gpu.is_none() {
            self.gpu = Some(SkyTextures::upload(packer, &self.sky, &self.env)?);
        }
        Ok(())
    }
}

/// What the shaders read of a sky: the prefiltered environment (a cubemap
/// with its mips), the clear sky's table and the aerial perspective table,
/// as half floats.
#[derive(Debug)]
struct SkyTextures {

    env: ID3D12Resource,
    view: ID3D12Resource,
    aerial: ID3D12Resource,
}

impl SkyTextures {
    fn upload(packer: &MeshPacker, sky: &Sky, env: &EnvMap) -> Result<Self> {
        let half = |c: [f32; 3]| [f16_bits(c[0]), f16_bits(c[1]), f16_bits(c[2]), f16_bits(1.0)];
        let pack = |texels: &mut dyn Iterator<Item = [f32; 3]>| -> Vec<u8> { texels.flat_map(half).flat_map(u16::to_le_bytes).collect() };
        let desc = D3D12_RESOURCE_DESC {
            Dimension: D3D12_RESOURCE_DIMENSION_TEXTURE2D,
            Width: u64::from(env.size),
            Height: env.size,
            DepthOrArraySize: 6,
            MipLevels: env.mips as u16,
            Format: ENV_FORMAT,
            SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
            ..Default::default()
        };
        let faces: Vec<Vec<u8>> = env.texels.iter().map(|t| pack(&mut t.iter().copied())).collect();
        let env_texture = packer.upload_texture(&desc, &faces.iter().map(Vec::as_slice).collect::<Vec<_>>(), 8)?;
        let table = &sky.view.table;
        let desc = D3D12_RESOURCE_DESC { Width: table.width as u64, Height: table.height as u32, DepthOrArraySize: 1, MipLevels: 1, ..desc };
        let rgb = |c: &Rgb| [c[0] as f32, c[1] as f32, c[2] as f32];
        let view = packer.upload_texture(&desc, &[&pack(&mut table.texels.iter().map(rgb))], 8)?;
        let [nu, nv, nw] = sky.aerial.size;
        let desc = D3D12_RESOURCE_DESC { Dimension: D3D12_RESOURCE_DIMENSION_TEXTURE3D, Width: nu as u64, Height: nv as u32, DepthOrArraySize: nw as u16, ..desc };
        let aerial = packer.upload_texture(&desc, &[&pack(&mut sky.aerial.texels.iter().map(rgb))], 8)?;
        Ok(Self { env: env_texture, view, aerial })
    }
}

/// A track map in GPU memory (`MeshPacker::pack_track_map`, on any
/// thread), for `Renderer::set_packed_track_map`.
#[derive(Debug)]
pub struct PackedTrackMap {
    texture: ID3D12Resource,
    length: f64,
    half_width: f64,
}

/// A ground map in GPU memory (`MeshPacker::pack_ground_map`), for
/// `Renderer::set_packed_ground_map`.
#[derive(Debug)]
pub struct PackedGroundMap {
    texture: ID3D12Resource,
    origin: [f64; 2],
    /// Its size [m].
    extent: [f64; 2],
}

impl MeshPacker {
    /// Upload a track map (see `Renderer::set_track_map`).
    pub fn pack_track_map(&self, map: &TrackMap) -> Result<PackedTrackMap> {
        if map.rubber.len() != map.columns * map.rows || map.length <= 0.0 || map.half_width <= 0.0 {
            return Err(Error::new(HRESULT(-1), "track map: rubber must hold columns x rows texels over a positive length and width"));
        }
        let texture = upload_map(self, TRACK_MAP_FORMAT, map.columns, map.rows, &map.rubber)?;
        Ok(PackedTrackMap { texture, length: map.length, half_width: map.half_width })
    }

    /// Upload a ground map (see `Renderer::set_ground_map`).
    pub fn pack_ground_map(&self, map: &GroundMap) -> Result<PackedGroundMap> {
        let n = map.columns * map.rows;
        if map.texels.len() != n || !(map.cover.is_empty() || map.cover.len() == n) || map.cell <= 0.0 {
            return Err(Error::new(HRESULT(-1), "ground map: texels (and cover, if any) must hold columns x rows, cell > 0"));
        }
        // The shape in the lower half of the texture, the cover in the
        // upper (the shader samples each half).
        let mut texels = map.texels.clone();
        if map.cover.is_empty() {
            texels.resize(2 * n, [0; 4]);
        } else {
            texels.extend_from_slice(&map.cover);
        }
        let texture = upload_map(self, GROUND_MAP_FORMAT, map.columns, 2 * map.rows, as_bytes(&texels))?;
        Ok(PackedGroundMap { texture, origin: map.origin, extent: [map.columns as f64 * map.cell, map.rows as f64 * map.cell] })
    }
}

/// A single-mip 2D texture's description.
fn map_desc(format: DXGI_FORMAT, columns: usize, rows: usize) -> D3D12_RESOURCE_DESC {
    D3D12_RESOURCE_DESC {
        Dimension: D3D12_RESOURCE_DIMENSION_TEXTURE2D,
        Width: columns as u64,
        Height: rows as u32,
        DepthOrArraySize: 1,
        MipLevels: 1,
        Format: format,
        SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
        ..Default::default()
    }
}

/// A map: a single-mip 2D texture of `columns` x `rows` texels, row by
/// row, uploaded through `packer`.
fn upload_map(packer: &MeshPacker, format: DXGI_FORMAT, columns: usize, rows: usize, bytes: &[u8]) -> Result<ID3D12Resource> {
    if columns == 0 || rows == 0 || columns > MAX_TEXTURE_SIZE || rows > MAX_TEXTURE_SIZE {
        return Err(Error::new(HRESULT(-1), format!("map of {columns} x {rows} texels: each side must be 1 .. {MAX_TEXTURE_SIZE}")));
    }
    let texel_bytes = bytes.len() / (columns * rows);
    if texel_bytes == 0 || bytes.len() != texel_bytes * columns * rows {
        return Err(Error::new(HRESULT(-1), "map data does not match its size"));
    }
    packer.upload_texture(&map_desc(format, columns, rows), &[bytes], texel_bytes)
}

/// What the renderer holds for the scene (`Renderer::resources`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Resources {
    pub static_meshes: usize,
    /// GPU buffers behind the static meshes, and their size [bytes].
    pub static_buffers: usize,
    pub static_bytes: u64,
    /// Meshes from `add_mesh` still held, the slots for them (held and
    /// free), and their buffers' size [bytes].
    pub meshes: usize,
    pub mesh_slots: usize,
    pub mesh_bytes: u64,
    /// Texels of the track map and the ground map.
    pub map_texels: u64,
    pub decals: usize,
}

/// Root constants; layout matches `cbuffer Draw` in the shaders.
#[repr(C)]
#[derive(Clone, Copy)]
struct DrawConstants {
    view_proj: Mat4,
    world: Mat4,
    /// Material: base colour, roughness. Full-screen passes: viewport.
    base: [f32; 4],
    /// Material: emissive colour, metallic.
    emissive: [f32; 4],
    /// 1 / scale^2 per object axis, for normals; w: clearcoat.
    normal_scale: [f32; 4],
    camera: [f32; 4],
    /// x: the material's `Detail`.
    surface: [f32; 4],
}
const ROOT_CONSTANT_COUNT: u32 = (size_of::<DrawConstants>() / 4) as u32;
// Root constants, a root CBV (2 DWORDs), a descriptor table (1 DWORD) and
// a root SRV (2 DWORDs).
const _: () = assert!(ROOT_CONSTANT_COUNT + 5 <= 64, "root signatures hold at most 64 DWORDs");

/// Per-frame constants; layout matches `cbuffer Frame` in the shaders.
#[repr(C)]
#[derive(Clone, Copy)]
struct FrameConstants {
    shadow_proj: [Mat4; CASCADES],
    /// Texel size [m], depth per metre, 1 / map size, unused.
    shadow_params: [[f32; 4]; CASCADES],
    /// Shadows on, AO on, the environment's last mip, exposure.
    flags: [f32; 4],
    lighting: Lighting,
    surfaces: SurfaceConstants,
    atmosphere: AtmosphereConstants,
    effects: EffectConstants,
}

/// The weather and the camera's motion (`cbuffer Frame` from `weather` on).
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
struct EffectConstants {
    /// Wetness, rain, time [s] modulo 1000, 1 = through a visor.
    weather: [f32; 4],
    /// The camera's velocity [m/s], its speed.
    motion: [f32; 4],
    /// The rain's offset in its box [m], the box's side.
    rain_box: [f32; 4],
    /// The visor's drops this frame (`visor_drops`): how many.
    visor: [f32; 4],
    /// The image's grade: contrast, saturation (`Grade`).
    grade: [f32; 4],
}

impl EffectConstants {
    fn new(e: &Effects, camera: Vec3, visor_drops: u32, grade: Grade) -> Self {
        let v = e.camera_velocity;
        let o = rain_offset(camera, e.time);
        let w = e.weather;
        Self {
            weather: [w.wetness.clamp(0.0, 1.0), w.rain.clamp(0.0, 1.0), e.time.rem_euclid(1000.0) as f32, if e.visor { 1.0 } else { 0.0 }],
            motion: [v.x as f32, v.y as f32, v.z as f32, v.length() as f32],
            rain_box: [o[0], o[1], o[2], RAIN_BOX as f32],
            visor: [visor_drops as f32, 0.0, 0.0, 0.0],
            grade: [grade.contrast.clamp(0.0, 1.0), grade.saturation.clamp(0.0, 2.0), 0.0, 0.0],
        }
    }
}

/// The atmosphere and the clouds as the shaders see them (`cbuffer Frame`
/// from `ap_rayleigh` on); fixed while the sky is, but for where the camera
/// is over the cloud map.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
struct AtmosphereConstants {
    /// Air's extinction at the eye, 1 / its scale height.
    ap_rayleigh: [f32; 4],
    /// The haze's extinction at the eye, 1 / its scale height.
    ap_mie: [f32; 4],
    /// The sun's horizontal direction, clouds on, the aerial table's range.
    sun_flat: [f32; 4],
    /// The tables' sizes and the cloud map's [texels].
    lut_sizes: [f32; 4],
    /// Altitude, 1 / period, threshold, softness.
    cloud_params: [f32; 4],
    /// Optical depth, steepest slant, detail scale, detail amount.
    cloud_shape: [f32; 4],
    /// Camera xy from the map's corner modulo its period, camera z (per
    /// frame), distance where clouds start to fade.
    cloud_where: [f32; 4],
    /// Sun irradiance at the layer, distance where clouds are gone.
    cloud_sun: [f32; 4],
    /// Clear sky irradiance / pi at the layer, how far towards the sun a
    /// cloud looks for shade.
    cloud_ambient: [f32; 4],
}
const _: () = assert!(AERIAL_SIZE[0] == AERIAL_SIZE[1] && AERIAL_SIZE[1] == AERIAL_SIZE[2], "the shaders take one size");

impl AtmosphereConstants {
    fn new(sky: &Sky) -> Self {
        let f = |c: Rgb, w: f64| [c[0] as f32, c[1] as f32, c[2] as f32, w as f32];
        let (a, c) = (&sky.atmosphere, &sky.clouds);
        let flat = Vec3::new(sky.sun.x, sky.sun.y, 0.0).try_normalize().unwrap_or(Vec3::X);
        let on = if c.cover > 0.0 { 1.0 } else { 0.0 };
        Self {
            ap_rayleigh: f(a.rayleigh, 1.0 / a.rayleigh_height),
            ap_mie: f([a.mie_extinction; 3], 1.0 / a.mie_height),
            sun_flat: [flat.x as f32, flat.y as f32, on, AERIAL_RANGE as f32],
            lut_sizes: [SKY_VIEW_SIZE[0] as f32, SKY_VIEW_SIZE[1] as f32, AERIAL_SIZE[0] as f32, CLOUD_MAP_SIZE as f32],
            cloud_params: [CLOUD_ALTITUDE as f32, (1.0 / CLOUD_PERIOD) as f32, c.threshold as f32, CLOUD_SOFTNESS as f32],
            cloud_shape: [CLOUD_TAU as f32, CLOUD_MAX_SLANT as f32, CLOUD_DETAIL as f32, CLOUD_DETAIL_AMOUNT as f32],
            cloud_where: [0.0, 0.0, 0.0, CLOUD_FADE[0] as f32],
            cloud_sun: f(c.sun_light, CLOUD_FADE[1]),
            cloud_ambient: f(c.ambient, CLOUD_SUN_PROBE),
        }
    }

    /// The same with the camera at world `camera` over cloud map whose
    /// corner is at `offset` (world xy).
    fn at(&self, camera: Vec3, offset: [f64; 2]) -> Self {
        let w = self.cloud_where[3];
        let x = (camera.x - offset[0]).rem_euclid(CLOUD_PERIOD) as f32;
        let y = (camera.y - offset[1]).rem_euclid(CLOUD_PERIOD) as f32;
        Self { cloud_where: [x, y, camera.z as f32, w], ..*self }
    }
}

/// What the shaders need to shade surface detail (`cbuffer Frame` from
/// `tiles` on).
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
struct SurfaceConstants {
    /// 1 / tile size per layer [1/m], four to a vector (the rest 0).
    tiles: [[f32; 4]; 2],
    /// 1 / macro tile [1/m], ground map present, track map present, the
    /// ground layers' gradient scale.
    detail_params: [f32; 4],
    /// Mean linear albedo and roughness per layer.
    layer_mean: [[f32; 4]; crate::texture::LAYERS],
    /// 1 / lap length, 1 / map width, map half width.
    track_params: [f32; 4],
    /// Camera xy minus the ground map's origin, 1 / its extent (per frame).
    ground_params: [f32; 4],
}

/// 1 / each layer's tile [1/m], as `SurfaceConstants::tiles` packs them.
fn tile_constants(tiles: &[f64; crate::texture::LAYERS]) -> [[f32; 4]; 2] {
    let mut out = [[0.0; 4]; 2];
    for (k, t) in tiles.iter().enumerate() {
        out[k / 4][k % 4] = (1.0 / t) as f32;
    }
    out
}

/// The sun and sky as the shaders see them (fixed while the sky is).
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
struct Lighting {
    /// Unit vector towards the sun.
    sun_dir: [f32; 4],
    /// Irradiance at normal incidence.
    sun_light: [f32; 4],
    /// Disc radiance, cos of the angular radius.
    sun_disc: [f32; 4],
    /// Sky irradiance / pi (SH9).
    sh: [[f32; 4]; 9],
}

impl Lighting {
    fn new(sky: &Sky, env: &EnvMap) -> Self {
        let f = |c: [f64; 3], w: f64| [c[0] as f32, c[1] as f32, c[2] as f32, w as f32];
        let d = sky.sun;
        Self {
            sun_dir: f([d.x, d.y, d.z], 0.0),
            sun_light: f(sky.sun_irradiance, 0.0),
            sun_disc: f(sky.sun_radiance(), SUN_ANGULAR_RADIUS.cos()),
            sh: env.sh.map(|c| [c[0], c[1], c[2], 0.0]),
        }
    }
}
const _: () = assert!(size_of::<FrameConstants>() as u64 <= FRAME_CONSTANTS_STRIDE);

/// Per-draw object constants: world matrix, then material and normal
/// scale.
#[derive(Clone, Copy)]
struct ObjectConstants {
    world: Mat4,
    material: MaterialConstants,
}

/// An object's constants but its world matrix: its material and normal
/// scale (`DrawConstants` from `base` on), fixed for a static mesh and
/// worked out once, when it is added.
#[derive(Debug, Clone, Copy)]
struct MaterialConstants {
    base: [f32; 4],
    emissive: [f32; 4],
    normal_scale: [f32; 4],
    surface: [f32; 4],
}

impl MaterialConstants {
    fn new(material: &Material, normal_scale: [f32; 4]) -> Self {
        let (b, e, n) = (material.base_color, material.emissive, normal_scale);
        Self {
            base: [b[0], b[1], b[2], material.roughness],
            emissive: [e[0], e[1], e[2], material.metallic],
            normal_scale: [n[0], n[1], n[2], material.clearcoat],
            surface: [detail_id(material.detail), material.detail_params[0], material.detail_params[1], material.detail_params[2]],
        }
    }
}

/// The shaders' number for a detail kind (`DETAIL_*` in shaders.hlsl).
fn detail_id(detail: Detail) -> f32 {
    match detail {
        Detail::None => 0.0,
        Detail::Asphalt => 1.0,
        Detail::Line => 2.0,
        Detail::Kerb => 3.0,
        Detail::Grass => 4.0,
        Detail::Terrain => 5.0,
        Detail::Foliage => 6.0,
        Detail::Fence => 7.0,
        Detail::Spokes => 8.0,
        Detail::Mirror => 9.0,
        Detail::Carbon => 10.0,
        Detail::Glass => 11.0,
        Detail::Brushed => 12.0,
        Detail::Turned => 13.0,
        Detail::Leaves => 14.0,
        Detail::Textured => 15.0,
        Detail::Gravel => 16.0,
    }
}

impl ObjectConstants {
    fn new(world: Mat4, material: &Material, normal_scale: [f32; 4]) -> Self {
        Self { world, material: MaterialConstants::new(material, normal_scale) }
    }

    fn with(&self, view_proj: Mat4, camera: [f32; 4]) -> DrawConstants {
        let m = &self.material;
        DrawConstants {
            view_proj,
            world: self.world,
            base: m.base,
            emissive: m.emissive,
            normal_scale: m.normal_scale,
            camera,
            surface: m.surface,
        }
    }
}

/// A decal vertex: position relative to the decals' origin, across (0..1)
/// and along [m], opacity. Layout matches `VSDecalIn`.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct DecalVertex {
    pos: [f32; 3],
    uv: [f32; 2],
    opacity: f32,
}

/// Decals (skid marks): a ring of quads on the CPU, copied into each frame
/// slot's upload buffer as far as that slot has not seen them yet (so a
/// frame in flight never has its vertices changed under it).
#[derive(Debug)]
struct Decals {
    /// World position the vertices are relative to: the first decal's,
    /// since the last clear.
    origin: Option<Vec3>,
    /// Up to `MAX_DECALS` quads; decal k lives at `k % MAX_DECALS`.
    ring: Vec<[DecalVertex; 4]>,
    /// Decals added since the last clear.
    written: u64,
    /// Per frame slot: how many of them its buffer holds.
    synced: [u64; FRAME_COUNT],
    buffers: Vec<ID3D12Resource>,
    _indices: ID3D12Resource,
    ibv: D3D12_INDEX_BUFFER_VIEW,
}

impl Decals {
    fn push(&mut self, decal: &Decal) {
        let origin = *self.origin.get_or_insert(decal.corners[0]);
        let p = |k: usize| {
            let r = decal.corners[k] - origin;
            [r.x as f32, r.y as f32, r.z as f32]
        };
        let (o, d) = (decal.opacity, decal.distance);
        let quad = [
            DecalVertex { pos: p(0), uv: [0.0, d[0]], opacity: o[0] },
            DecalVertex { pos: p(1), uv: [1.0, d[0]], opacity: o[0] },
            DecalVertex { pos: p(2), uv: [1.0, d[1]], opacity: o[1] },
            DecalVertex { pos: p(3), uv: [0.0, d[1]], opacity: o[1] },
        ];
        let slot = (self.written % MAX_DECALS as u64) as usize;
        if slot < self.ring.len() {
            self.ring[slot] = quad;
        } else {
            self.ring.push(quad);
        }
        self.written += 1;
    }

    /// Decals there are to draw.
    fn count(&self) -> u32 {
        self.ring.len() as u32
    }

    /// Bring frame slot `idx`'s buffer up to date (its frame is done);
    /// the quads written into it.
    fn sync(&mut self, idx: usize) -> Result<u64> {
        let total = self.written;
        let from = self.synced[idx].max(total.saturating_sub(MAX_DECALS as u64));
        if from < total {
            // SAFETY: the buffer holds MAX_DECALS quads and every slot
            // written is below that; the GPU finished with this frame
            // slot's buffer (its fence was waited on before this call).
            unsafe {
                let buffer = &self.buffers[idx];
                let mut ptr: *mut c_void = std::ptr::null_mut();
                buffer.Map(0, Some(&D3D12_RANGE::default()), Some(&mut ptr))?;
                if ptr.is_null() {
                    return Err(Error::new(HRESULT(-1), "Map returned null"));
                }
                let quads = ptr as *mut [DecalVertex; 4];
                for k in from..total {
                    let slot = (k % MAX_DECALS as u64) as usize;
                    *quads.add(slot) = self.ring[slot];
                }
                buffer.Unmap(0, None);
            }
        }
        self.synced[idx] = total;
        Ok(total.saturating_sub(from))
    }

    fn vbv(&self, idx: usize) -> D3D12_VERTEX_BUFFER_VIEW {
        D3D12_VERTEX_BUFFER_VIEW {
            // SAFETY: querying the address of a buffer we own.
            BufferLocation: unsafe { self.buffers[idx].GetGPUVirtualAddress() },
            SizeInBytes: (MAX_DECALS * 4 * size_of::<DecalVertex>()) as u32,
            StrideInBytes: size_of::<DecalVertex>() as u32,
        }
    }
}

/// A particle as the GPU takes it, per instance (`VSParticleIn`).
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
struct ParticleInstance {
    /// Camera-relative centre [m], radius [m].
    pos_radius: [f32; 4],
    /// Opacity, kind, seed, unused.
    params: [f32; 4],
    /// Velocity, world [m/s] (a spark's streak), unused.
    velocity: [f32; 4],
    /// Emitted light (a spark's glow), unused.
    glow: [f32; 4],
}

/// The draw groups of lit meshes, each with an entry point of its own
/// (`ps_lit_*`) that shades only the detail kinds the group draws
/// (`LIT_*` in shaders.hlsl). FXC inlines every call, so one entry point
/// for every kind held a copy of the lighting per kind and took 1.75 s to
/// compile, most of a cold start (APE-146); split, the longest takes
/// under one, and each stays as specialised as before (APE-156).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Lit {
    /// The cars: plain, mirror glass, carbon, brushed and turned metal.
    Car,
    /// The scenery: plain, and foliage (leaves, a crown's leaves and bark).
    Scenery,
    /// Asphalt, painted lines, kerbs.
    Track,
    /// The ground around the track.
    Terrain,
    /// Grass (the far land), and the kinds with no lit shading of their
    /// own (shaded as grass, as the one entry point did).
    Grass,
}

impl Lit {
    const ALL: [Lit; 5] = [Lit::Car, Lit::Scenery, Lit::Track, Lit::Terrain, Lit::Grass];

    /// Its entry point in shaders.hlsl.
    fn entry(self) -> &'static str {
        match self {
            Lit::Car => "ps_lit_car",
            Lit::Scenery => "ps_lit_scenery",
            Lit::Track => "ps_lit_track",
            Lit::Terrain => "ps_lit_terrain",
            Lit::Grass => "ps_lit_grass",
        }
    }

    /// The group whose entry point shades `detail` (plain: the cars').
    fn of(detail: Detail) -> Lit {
        match detail {
            Detail::None | Detail::Mirror | Detail::Carbon | Detail::Brushed | Detail::Turned | Detail::Textured => Lit::Car,
            Detail::Foliage => Lit::Scenery,
            Detail::Asphalt | Detail::Line | Detail::Kerb | Detail::Gravel => Lit::Track,
            Detail::Terrain => Lit::Terrain,
            Detail::Grass | Detail::Fence | Detail::Spokes | Detail::Glass | Detail::Leaves => Lit::Grass,
        }
    }

    /// Whether its entry point shades `detail` (`LIT_*`).
    fn shades(self, detail: Detail) -> bool {
        Lit::of(detail) == self || (self == Lit::Scenery && detail == Detail::None)
    }

    /// The group whose pipeline draws a mesh of `detail` in this group:
    /// this one, unless its entry point does not shade that kind.
    fn for_detail(self, detail: Detail) -> Lit {
        if self.shades(detail) { self } else { Lit::of(detail) }
    }
}

/// The pipelines that draw a view's scene, for one sample count (the
/// views', or the mirrors' single sample).
#[derive(Debug)]
struct ScenePipelines {
    /// Boxes (the shared cube).
    boxes: ID3D12PipelineState,
    ground: ID3D12PipelineState,
    /// Static and dynamic meshes, a pipeline per draw group (by `Lit`).
    lit: [ID3D12PipelineState; Lit::ALL.len()],
    /// Leaf cards, after the meshes (whose depth hides most of them).
    leaves: ID3D12PipelineState,
    /// The crowns' solid masses up close, their rims cut to leaves.
    crowns: ID3D12PipelineState,
    /// Hazy crowns further out (APE-147), lit per vertex, after what is
    /// solid.
    hazes: ID3D12PipelineState,
    /// See-through fence fabric, after the opaque scene.
    fence: ID3D12PipelineState,
    sky: ID3D12PipelineState,
    decals: ID3D12PipelineState,
}

impl ScenePipelines {
    /// The pipeline of lit draw group `group`.
    fn lit_pso(&self, group: Lit) -> &ID3D12PipelineState {
        &self.lit[group as usize]
    }
}

/// The mirrors' images, one above the other, and their depth. Between
/// frames the image is readable by the pixel shaders (the glass).
#[derive(Debug)]
struct MirrorTargets {
    image: ID3D12Resource,
    _depth: ID3D12Resource,
}

/// Overlay vertex: clip-space position, linear RGBA, and the shape's own
/// frame [px], parameters and kind (`OverlayQuad`; a rectangle is a solid
/// quad).
#[repr(C)]
#[derive(Debug, Clone, Copy)]
struct OverlayVertex {
    pos: [f32; 2],
    color: [f32; 4],
    local: [f32; 2],
    shape: [f32; 4],
    kind: u32,
}

/// Mesh vertices and indices in GPU memory: a part of a buffer packed by
/// a `MeshPacker`, which the meshes packed with it share.
#[derive(Debug, Clone)]
struct GpuMesh {
    _buffer: ID3D12Resource,
    vbv: D3D12_VERTEX_BUFFER_VIEW,
    ibv: D3D12_INDEX_BUFFER_VIEW,
    index_count: u32,
    /// Bounding sphere in mesh coordinates, for culling shadow casters.
    center: Vec3,
    radius: f64,
}

impl GpuMesh {
    /// The mesh `part` of a packed `buffer`.
    fn new(buffer: &ID3D12Resource, part: &Part) -> Self {
        // SAFETY: querying the address of a buffer we own.
        let base = unsafe { buffer.GetGPUVirtualAddress() };
        Self {
            vbv: D3D12_VERTEX_BUFFER_VIEW {
                BufferLocation: base + part.vertex_offset,
                SizeInBytes: part.vertex_bytes,
                StrideInBytes: size_of::<MeshVertex>() as u32,
            },
            ibv: D3D12_INDEX_BUFFER_VIEW { BufferLocation: base + part.index_offset, SizeInBytes: part.index_bytes, Format: DXGI_FORMAT_R32_UINT },
            index_count: part.index_count,
            center: part.center,
            radius: part.radius,
            _buffer: buffer.clone(),
        }
    }
}

/// Which of a frame's lists a static mesh goes in, fixed when it is
/// added (from its material and flags).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StaticRole {
    /// Only into the shadow map's [`GROUND_CASCADES`], never seen.
    ShadowOnly,
    /// Lit, in `draw_order` (the scenery, the track, the terrain, the far
    /// land).
    Opaque,
    /// A tree's crown up close, its rim cut to leaves in its own pipeline
    /// (APE-129).
    Crown,
    /// A hazy crown further out (APE-147), drawn after what is solid.
    Haze,
    /// Leaf cards, after what is solid, nearest first.
    Leaves,
    /// See-through fence fabric, after the opaque scene and the sky.
    Fence,
}

impl StaticRole {
    fn of(material: &Material, shadow_only: bool) -> Self {
        // The crown's kind as the shaders read it (`surface.y`).
        let crown = material.detail_params[0];
        match material.detail {
            _ if shadow_only => StaticRole::ShadowOnly,
            Detail::Fence => StaticRole::Fence,
            Detail::Leaves => StaticRole::Leaves,
            Detail::Foliage if crown > 1.5 => StaticRole::Haze,
            Detail::Foliage if crown > 0.5 => StaticRole::Crown,
            _ => StaticRole::Opaque,
        }
    }
}

/// The static meshes, drawn every frame where they were put: a column
/// per field (docs/ARCHITECTURE.md rule 1), in the order the views draw
/// them (`draw_order`). The frame's culling reads the origins, ranges,
/// bounding spheres and roles; a draw reads its buffers and constants.
/// Their material constants are worked out once, here: a frame adds only
/// each one's camera-relative translation (APE-326).
#[derive(Debug, Default)]
struct StaticMeshes {
    gpu: Vec<GpuMesh>,
    origin: Vec<Vec3>,
    /// Camera distance from `origin` it is drawn at [m], before the
    /// renderer's `detail_distance`.
    draw_range: Vec<[f64; 2]>,
    /// The world bounding sphere's centre and radius [m].
    centre: Vec<Vec3>,
    radius: Vec<f64>,
    role: Vec<StaticRole>,
    cast_shadows: Vec<bool>,
    detail: Vec<Detail>,
    /// `draw_order` of its detail.
    order: Vec<u8>,
    material: Vec<MaterialConstants>,
}

impl StaticMeshes {
    fn len(&self) -> usize {
        self.gpu.len()
    }

    fn push(&mut self, gpu: GpuMesh, origin: Vec3, material: &Material, draw_range: [f64; 2], cast_shadows: bool, shadow_only: bool) {
        self.centre.push(origin + gpu.center);
        self.radius.push(gpu.radius);
        self.gpu.push(gpu);
        self.origin.push(origin);
        self.draw_range.push(draw_range);
        self.role.push(StaticRole::of(material, shadow_only));
        self.cast_shadows.push(cast_shadows);
        self.detail.push(material.detail);
        self.order.push(draw_order(material.detail));
        self.material.push(MaterialConstants::new(material, [1.0; 4]));
    }

    /// In the order the views draw them: whatever stands on the ground
    /// first, then the track's surfaces, then the terrain (see
    /// [`draw_order`]). Stable, so meshes sharing a buffer stay together.
    fn sort(&mut self) {
        let mut by: Vec<usize> = (0..self.len()).collect();
        by.sort_by_key(|&i| self.order[i]);
        if by.iter().enumerate().all(|(k, &i)| k == i) {
            return;
        }
        fn permute<T: Clone>(v: &mut Vec<T>, by: &[usize]) {
            *v = by.iter().map(|&i| v[i].clone()).collect();
        }
        permute(&mut self.gpu, &by);
        permute(&mut self.origin, &by);
        permute(&mut self.draw_range, &by);
        permute(&mut self.centre, &by);
        permute(&mut self.radius, &by);
        permute(&mut self.role, &by);
        permute(&mut self.cast_shadows, &by);
        permute(&mut self.detail, &by);
        permute(&mut self.order, &by);
        permute(&mut self.material, &by);
    }

    /// Mesh `i`'s constants with the camera at `camera`.
    fn constants(&self, i: usize, camera: Vec3) -> ObjectConstants {
        ObjectConstants { world: mesh_world(self.origin[i], camera), material: self.material[i] }
    }
}

/// A mesh a frame draws: a static mesh (an index into `StaticMeshes`) or
/// an instance of an uploaded mesh (into `FrameLists::instances`).
#[derive(Debug, Clone, Copy)]
enum Drawn {
    Static(u32),
    Instance(u32),
}

/// An instance of an uploaded mesh this frame: the mesh (its `MeshId`),
/// constants, world bounding sphere, detail.
#[derive(Clone, Copy)]
struct InstanceDraw {
    mesh: u32,
    constants: ObjectConstants,
    centre: Vec3,
    radius: f64,
    detail: Detail,
}

/// A box this frame: constants, world bounding sphere.
#[derive(Clone, Copy)]
struct BoxDraw {
    constants: ObjectConstants,
    centre: Vec3,
    radius: f64,
}

/// The lists a frame draws from, kept by the renderer and refilled every
/// frame and view (cleared, then pushed to: their capacity stays, so a
/// steady frame allocates nothing; APE-326). They hold indices, not
/// references (docs/ARCHITECTURE.md rule 5), so they live in the renderer
/// between frames.
#[derive(Default)]
struct FrameLists {
    /// The frame's boxes, and its instances of uploaded meshes: opaque
    /// (with their detail), and the spoke blur discs and glass (drawn
    /// see-through), as indices into `instances`.
    boxes: Vec<BoxDraw>,
    instances: Vec<InstanceDraw>,
    opaque: Vec<u32>,
    see_through: Vec<u32>,
    /// Static meshes in their distance range: the ones seen, and the
    /// ground's shadow casters apart.
    in_range: Vec<u32>,
    ground_casters: Vec<u32>,
    /// The mirrors that face the camera: (mirror, view-projection, the
    /// sky's).
    mirrors: Vec<(u32, Mat4, Mat4)>,
    /// The views (`views`).
    views: Vec<(u32, u32, Mat4)>,
    /// One view's, refilled for each.
    view: ViewLists,
}

impl std::fmt::Debug for FrameLists {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("FrameLists").field("instances", &self.instances.len()).field("in_range", &self.in_range.len()).finish_non_exhaustive()
    }
}

impl FrameLists {
    /// Room for `statics` static meshes in every list (when they are
    /// added), so none grows in a frame.
    fn reserve(&mut self, statics: usize) {
        let v = &mut self.view;
        for list in [&mut self.in_range, &mut self.ground_casters] {
            room(list, statics);
        }
        for list in [&mut v.crowns, &mut v.rest, &mut v.hazes, &mut v.leaves, &mut v.fences] {
            room(list, statics);
        }
        for list in [&mut v.haze_order, &mut v.leaf_order] {
            room(list, statics);
        }
    }

    /// Room for `meshes` instances of uploaded meshes in every list (each
    /// frame: they grow only when a scene has more than ever before).
    fn reserve_instances(&mut self, meshes: usize) {
        room(&mut self.instances, meshes);
        for list in [&mut self.opaque, &mut self.see_through] {
            room(list, meshes);
        }
        for list in [&mut self.view.cars, &mut self.view.blurred] {
            room(list, meshes);
        }
    }
}

/// `v` with room for `n` items in all.
fn room<T>(v: &mut Vec<T>, n: usize) {
    v.reserve(n.saturating_sub(v.len()));
}

/// What one view draws of the frame's lists (`FrameLists`).
#[derive(Debug, Default)]
struct ViewLists {
    cars: Vec<Drawn>,
    crowns: Vec<Drawn>,
    /// The rest of the opaque statics, in `draw_order`.
    rest: Vec<Drawn>,
    /// Nearest first.
    hazes: Vec<Drawn>,
    leaves: Vec<Drawn>,
    fences: Vec<Drawn>,
    /// The spoke blur discs and glass.
    blurred: Vec<Drawn>,
    /// The hazes' and leaf cards' distances [m] and static indices, sorted
    /// in place.
    haze_order: Vec<(f64, u32)>,
    leaf_order: Vec<(f64, u32)>,
}

/// Nearest first, ties in the order they were listed: the order a stable
/// sort gives, from a sort that needs no buffer.
fn sort_nearest_first(by: &mut [(f64, u32)]) {
    by.sort_unstable_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
}

/// What a frame's draws read: the static meshes, the uploaded meshes and
/// the frame's instances of them, and the camera's position.
#[derive(Clone, Copy)]
struct Objects<'a> {
    statics: &'a StaticMeshes,
    meshes: &'a [Option<GpuMesh>],
    instances: &'a [InstanceDraw],
    camera: Vec3,
}

impl<'a> Objects<'a> {
    /// A drawn mesh's buffers, constants and detail (None for an uploaded
    /// mesh since removed: never listed).
    fn get(&self, d: Drawn) -> Option<(&'a GpuMesh, ObjectConstants, Detail)> {
        match d {
            Drawn::Static(i) => {
                let i = i as usize;
                Some((&self.statics.gpu[i], self.statics.constants(i, self.camera), self.statics.detail[i]))
            }
            Drawn::Instance(k) => {
                let v = &self.instances[k as usize];
                Some((self.meshes.get(v.mesh as usize)?.as_ref()?, v.constants, v.detail))
            }
        }
    }

    /// Its world bounding sphere: centre and radius [m].
    fn sphere(&self, d: Drawn) -> (Vec3, f64) {
        match d {
            Drawn::Static(i) => (self.statics.centre[i as usize], self.statics.radius[i as usize]),
            Drawn::Instance(k) => {
                let v = &self.instances[k as usize];
                (v.centre, v.radius)
            }
        }
    }
}

/// The window-sized targets. Between frames (and while the views draw)
/// `hdr`, `ao` and `ao_depth` are render targets and `depth` is
/// depth-write; the AO and composite passes read them as shader resources.
#[derive(Debug)]
struct Targets {
    /// Scene radiance, multisampled (unless MSAA is off).
    hdr: ID3D12Resource,
    depth: ID3D12Resource,
    ao: ID3D12Resource,
    /// Each 2x2 block's depth (its top-left pixel's first sample) at half
    /// resolution, single-sampled: what the AO's taps read (APE-111), and
    /// the reflections' rays. Its mips hold each 4x4, 8x8 and 16x16
    /// block's top-left pixel's, for the AO's far taps (APE-117).
    ao_depth: ID3D12Resource,
    /// The reflections (`SSR_FORMAT`, `ssr_size`), streaked and blended
    /// with the last frame's: the frames take turns writing the one and
    /// reading the other (`SsrHistory`).
    ssr: ID3D12Resource,
    ssr_b: ID3D12Resource,
    /// The reflections as marched, before the streaks.
    ssr_raw: ID3D12Resource,
}

impl Targets {
    /// The reflections `ssr` or `ssr_b`.
    fn ssr(&self, b: bool) -> &ID3D12Resource {
        if b { &self.ssr_b } else { &self.ssr }
    }
}

/// What the reflections need of the last frame to blend it in (APE-140).
#[derive(Debug, Default)]
struct SsrHistory {
    /// The last frame drew reflections into `Targets::ssr(in_b)`, from
    /// `camera` through `views`, and they can be used (none after a
    /// resize, a frame without reflections, or at first).
    valid: bool,
    in_b: bool,
    camera: Option<Camera>,
    views: Vec<(u32, u32, Mat4)>,
    /// Frames drawn with reflections, for the march's jitter.
    frames: u32,
}

impl SsrHistory {
    /// Whether the last frame's reflections can be blended into one drawn
    /// from `camera` through `views`: not across a cut (another camera,
    /// such as a screenshot's or the chase view after the cockpit, or
    /// other views, such as one screen after three), which moves the
    /// camera further or turns it more than a frame of driving does. A
    /// cut these miss is mostly caught by the depths, which then disagree
    /// (`ps_ssr_streak`).
    fn continues(&self, camera: &Camera, views: &[(u32, u32, Mat4)]) -> bool {
        let Some(last) = &self.camera else { return false };
        let turned = |axis: Vec3| camera.orientation.rotate(axis).dot(last.orientation.rotate(axis)) < SSR_CUT_ANGLE.cos();
        self.valid
            && self.views.len() == views.len()
            && self.views.iter().zip(views).all(|(a, b)| (a.0, a.1) == (b.0, b.1))
            && (camera.position - last.position).length() < SSR_CUT_DISTANCE
            && !turned(Vec3::X)
            && !turned(Vec3::Z)
            && (camera.vertical_fov - last.vertical_fov).abs() < 1e-6
    }
}

/// A camera that moves further than this [m] or turns more than this
/// [rad] in a frame has cut to another view (`SsrHistory::continues`): 90
/// m/s at 40 frames a second moves 2.25 m, a car spinning at 3 rad/s
/// turns 0.05 rad a frame at 60; the chase camera is 6.5 m behind the car.
const SSR_CUT_DISTANCE: f64 = 2.5;
const SSR_CUT_ANGLE: f64 = 0.15;

/// `m` (camera-relative world -> clip, for a camera at `from`) for points
/// relative to a camera at `to`: a point `p` relative to `to` is
/// `p + (to - from)` relative to `from` (the move in f64, then f32, as
/// docs/CONVENTIONS.md has it).
fn moved_by(m: &Mat4, from: Vec3, to: Vec3) -> Mat4 {
    let d = to - from;
    let mut o = *m;
    for i in 0..4 {
        let r = |j: usize| f64::from(m[i * 4 + j]);
        o[i * 4 + 3] = (r(3) + r(0) * d.x + r(1) * d.y + r(2) * d.z) as f32;
    }
    o
}

/// Readback of one frame for a screenshot.
#[derive(Debug)]
struct Readback {
    buffer: ID3D12Resource,
    layout: D3D12_PLACED_SUBRESOURCE_FOOTPRINT,
    fence: u64,
}

/// The auto exposure's measurement: the luminance grid, copied to a
/// readback buffer per frame slot.
#[derive(Debug)]
struct Metering {
    target: ID3D12Resource,
    pso: ID3D12PipelineState,
    readback: ID3D12Resource,
    /// Whether slot i has a grid waiting.
    pending: [bool; FRAME_COUNT],
    /// The grid read back, and its cells sorted by key
    /// (`AutoExposure::update_in`), reused frame to frame.
    cells: Vec<[f32; 2]>,
    sorted: Vec<(f64, f64, u32)>,
    exposure: AutoExposure,
    /// When the last grid was taken in.
    last: Option<std::time::Instant>,
    /// Time between grids [s] by fiat instead of by the clock
    /// (`Renderer::set_fixed_frame_time`).
    frame_time: Option<f64>,
}

/// The sun's shadow map: one depth slice per cascade.
#[derive(Debug)]
struct ShadowMap {
    texture: ID3D12Resource,
    /// Depth-only pass: back faces, slope-scaled bias, no depth clip.
    pso: ID3D12PipelineState,
    /// Leaf cards facing the sun, cut to their leaves.
    leaves_pso: ID3D12PipelineState,
}

/// GPU timestamps, resolved into a readback buffer per frame slot.
#[derive(Debug)]
struct GpuTimer {
    heap: ID3D12QueryHeap,
    readback: ID3D12Resource,
    /// Ticks per second.
    frequency: u64,
    /// Whether slot i has results waiting.
    pending: [bool; FRAME_COUNT],
    /// Shadow pass included in slot i (else its time is not counted).
    with_shadows: [bool; FRAME_COUNT],
    /// Slot i's frame was a screenshot's (counted apart). A slot's results
    /// are read when it comes round again, frames later, so its tags are
    /// kept with it: a screenshot frame is not presented, and the next
    /// frame reuses its slot (and reads its timestamps) straight away.
    screenshot: [bool; FRAME_COUNT],
    stats: FrameStats,
    /// The scene pass per draw group.
    scene: SceneProfiler,
}

/// Views of the scene pass profiled (the triple screens'; more go untimed).
const PROFILED_VIEWS: usize = 3;
/// Timestamps per profiled view: one before each group, one after the last.
const GROUP_STAMPS: usize = SCENE_GROUPS.len() + 1;

/// Timestamps around the scene pass's draw groups (`SCENE_GROUPS`) in each
/// view, per frame slot: one between two groups costs nothing measurable
/// (the scene pass's total was the same to 0.003 ms on triple screens).
/// With `RenderOptions::count_scene_pixels`, pipeline statistics too.
#[derive(Debug)]
struct SceneProfiler {
    stamps: ID3D12QueryHeap,
    stamp_readback: ID3D12Resource,
    /// The pipeline statistics' queries and their readback buffer.
    statistics: Option<(ID3D12QueryHeap, ID3D12Resource)>,
    /// Views profiled in slot i's frame.
    views: [usize; FRAME_COUNT],
    stats: SceneStats,
}

impl SceneProfiler {
    /// Query indices of view `view`'s timestamps and statistics in frame slot `idx`.
    fn stamp(idx: usize, view: usize, k: usize) -> u32 {
        ((idx * PROFILED_VIEWS + view) * GROUP_STAMPS + k) as u32
    }

    fn statistic(idx: usize, view: usize, k: usize) -> u32 {
        ((idx * PROFILED_VIEWS + view) * SCENE_GROUPS.len() + k) as u32
    }

    /// The boundary before group `k` of `view` (after the last group at
    /// `SCENE_GROUPS.len()`): ends the last group's statistics, stamps the
    /// time, starts the next group's.
    fn mark(&self, list: &ID3D12GraphicsCommandList, idx: usize, view: usize, k: usize) {
        // SAFETY: indices within the heaps (`create_scene_profiler`); a
        // query is begun once and ended once per frame.
        unsafe {
            let statistics = self.statistics.as_ref().map(|s| &s.0);
            if let Some(heap) = statistics
                && k > 0
            {
                list.EndQuery(heap, D3D12_QUERY_TYPE_PIPELINE_STATISTICS, Self::statistic(idx, view, k - 1));
            }
            list.EndQuery(&self.stamps, D3D12_QUERY_TYPE_TIMESTAMP, Self::stamp(idx, view, k));
            if let Some(heap) = statistics
                && k < SCENE_GROUPS.len()
            {
                list.BeginQuery(heap, D3D12_QUERY_TYPE_PIPELINE_STATISTICS, Self::statistic(idx, view, k));
            }
        }
    }
}

/// Draws and triangles counted while recording, summed over frames.
#[derive(Debug, Default)]
struct DrawCounts {
    frames: u64,
    draws: u64,
    shadow_draws: u64,
    triangles: u64,
    shadow_triangles: u64,
    cascade_draws: [u64; CASCADES],
    cascade_triangles: [u64; CASCADES],
    upload_bytes: u64,
}

#[derive(Debug)]
pub struct Renderer {
    /// The debug layer's messages, when `APEX_D3D12_DEBUG` asked for it.
    info_queue: Option<ID3D12InfoQueue>,
    device: ID3D12Device,
    queue: ID3D12CommandQueue,
    swap_chain: IDXGISwapChain3,
    latency_waitable: HANDLE,
    /// The waitable has been waited on for the next frame already.
    frame_ready: bool,
    /// Back buffer RTVs (sRGB, for the overlay), the same as UNORM (for the
    /// composite), then the HDR and AO targets' RTVs.
    rtv_heap: ID3D12DescriptorHeap,
    rtv_size: usize,
    dsv_heap: ID3D12DescriptorHeap,
    back_buffers: Vec<ID3D12Resource>,
    targets: Option<Targets>,
    samples: u32,
    allocators: Vec<ID3D12CommandAllocator>,
    list: ID3D12GraphicsCommandList,
    root_signature: ID3D12RootSignature,
    /// The views' scene (multisampled) and the mirrors' (one sample).
    view_psos: ScenePipelines,
    mirror_psos: ScenePipelines,
    /// Spoke blur discs, particles and rain, blended over the views.
    spokes_pso: ID3D12PipelineState,
    particle_pso: ID3D12PipelineState,
    rain_pso: ID3D12PipelineState,
    mirrors: MirrorTargets,
    /// Per-frame upload buffers for the particles, sorted far to near, and
    /// the CPU's lists as it sorts them (`write_particles`).
    particle_buffers: Vec<ID3D12Resource>,
    particle_order: Vec<(f64, ParticleInstance)>,
    particle_instances: Vec<ParticleInstance>,
    /// Drops on the visor, blended over the composited image.
    visor_pso: ID3D12PipelineState,
    /// Per-frame upload buffers for the visor's drops (root SRV t17), and
    /// the CPU's copy as it works them out.
    visor_buffers: Vec<ID3D12Resource>,
    visor_drops: Vec<[f32; 4]>,
    ao_pso: ID3D12PipelineState,
    ao_depth_pso: ID3D12PipelineState,
    ao_depth_mip_pso: ID3D12PipelineState,
    ssr_pso: ID3D12PipelineState,
    ssr_streak_pso: ID3D12PipelineState,
    composite_pso: ID3D12PipelineState,
    overlay_pso: ID3D12PipelineState,
    /// None: shadows off.
    shadow: Option<ShadowMap>,
    /// Each cascade's size [texels].
    shadow_size: u32,
    /// Scales static meshes' draw ranges.
    detail_distance: f64,
    draw_counts: DrawCounts,
    /// None: auto exposure off.
    metering: Option<Metering>,
    /// The sky (sun, atmosphere, clouds) everything is lit by.
    sky: Sky,
    atmosphere: AtmosphereConstants,
    /// The clear sky's table, the aerial perspective table and the cloud
    /// map.
    _sky_view: Option<ID3D12Resource>,
    _aerial: Option<ID3D12Resource>,
    _clouds: Option<ID3D12Resource>,
    ambient_occlusion: bool,
    reflections: bool,
    /// The image's grade (`set_grade`).
    grade: Grade,
    ssr_history: SsrHistory,
    /// The SRV table (`SRV_*`): the shadow map (a 1-texel stand-in when
    /// shadows are off, so the table is always valid), the environment,
    /// the window-sized targets and the rest. Written here, in a heap the
    /// shaders do not see (`srv`), and copied into one of
    /// `SRV_VERSIONS` copies of the table in `srv_heap` before the next
    /// frame (`publish_srvs`): a frame in flight keeps reading its own
    /// copy, so changing a texture (a new track's maps, the sky) waits for
    /// no frame (APE-137).
    srv_cpu_heap: ID3D12DescriptorHeap,
    /// Shader-visible: `SRV_VERSIONS` copies of the table, one after
    /// another.
    srv_heap: ID3D12DescriptorHeap,
    srv_size: usize,
    /// The copy of the table frames are drawn with, whether `srv_cpu_heap`
    /// has changed since it was copied, and the fence value of the last
    /// frame to use each copy.
    srv_version: usize,
    srvs_changed: Cell<bool>,
    srv_version_fence: [u64; SRV_VERSIONS],
    /// The track's and the ground's 1-texel maps (no rubber, level open
    /// ground), in place until a track sets its own.
    stand_in_maps: [ID3D12Resource; 2],
    /// Textures from the copy queue (in the common state) not yet drawn
    /// with: the next frame moves them to the pixel shader resource state
    /// first, where they stay (`MeshPacker::upload_texture`).
    fresh_textures: Vec<ID3D12Resource>,
    _shadow_stand_in: Option<ID3D12Resource>,
    /// The sky's prefiltered cubemap (`sky.rs`), and the sun and sky
    /// constants that go with it.
    _env: Option<ID3D12Resource>,
    lighting: Lighting,
    /// Surface textures (albedo and detail arrays), the track map and the
    /// ground map (1-texel stand-ins until they are set).
    _surface_textures: Vec<ID3D12Resource>,
    /// The textured meshes' arrays (`set_mesh_textures`; 4 x 4 stand-ins
    /// until then).
    _mesh_textures: Option<UploadedMeshTextures>,
    _track_map: Option<ID3D12Resource>,
    _ground_map: Option<ID3D12Resource>,
    surfaces: SurfaceConstants,
    /// The ground map's origin and extent [m], for its per-frame constants.
    ground_map: Option<([f64; 2], [f64; 2])>,
    /// Height of the ground plane beyond every mesh [m] (`set_ground_level`).
    ground_level: f64,
    decals: Decals,
    /// Per-frame constants, one 256-byte slot per frame in flight.
    frame_constants: ID3D12Resource,
    timer: Option<GpuTimer>,
    statics: StaticMeshes,
    /// The lists a frame draws from, refilled every frame (`render`).
    lists: FrameLists,
    /// Uploaded with `add_mesh`, indexed by `MeshId`; `None` for an empty
    /// mesh (nothing to draw) or a removed one.
    meshes: Vec<Option<GpuMesh>>,
    /// Slots of `meshes` freed by `remove_meshes`, reused by `add_mesh`.
    free_meshes: Vec<u32>,
    /// Packs meshes into GPU memory through a copy queue (`upload.rs`).
    packer: MeshPacker,
    /// Meshes dropped from the scene while frames that draw them may still
    /// be in flight, with the fence value after those frames: freed once
    /// the fence passes it (`release_retired`), instead of waiting.
    retired: Vec<(u64, GpuMesh)>,
    /// Textures replaced (the sky's, a track's maps) the same way.
    retired_textures: Vec<(u64, ID3D12Resource)>,
    /// For the video memory in use (`video_memory`); None before DXGI 1.4.
    adapter: Option<IDXGIAdapter3>,
    _vertex_buffer: ID3D12Resource,
    _index_buffer: ID3D12Resource,
    vbv: D3D12_VERTEX_BUFFER_VIEW,
    ibv: D3D12_INDEX_BUFFER_VIEW,
    /// Per-frame upload buffers for overlay vertices, and the CPU's list as
    /// it builds them (`write_overlay`).
    overlay_buffers: Vec<ID3D12Resource>,
    overlay_vertices: Vec<OverlayVertex>,
    screenshot_requested: bool,
    /// The capture asked for is a video frame (`request_capture`): shown
    /// like any other frame, not drawn apart.
    capture_shown: bool,
    readback: Option<Readback>,
    /// The readback buffer of the last screenshot taken, for the next one
    /// (25 MB on triple screens: not made again for every shot).
    spare_readback: Option<ID3D12Resource>,
    fence: ID3D12Fence,
    fence_event: HANDLE,
    fence_value: u64,
    frame_fence: [u64; FRAME_COUNT],
    width: u32,
    height: u32,
    frames: u64,
    /// Where `new` spent its time (`startup_steps`).
    startup: String,
}

/// Times the steps of `Renderer::new`.
#[derive(Debug)]
struct Steps {
    start: std::time::Instant,
    last: std::time::Instant,
    done: Vec<String>,
}

impl Default for Steps {
    fn default() -> Self {
        let now = std::time::Instant::now();
        Self { start: now, last: now, done: Vec::new() }
    }
}

impl Steps {
    fn step(&mut self, name: &str) {
        let now = std::time::Instant::now();
        self.done.push(format!("{name} {:.0}", (now - self.last).as_secs_f64() * 1e3));
        self.last = now;
    }

    fn done(self) -> String {
        format!("{} ms ({:.0} ms in all)", self.done.join(", "), self.start.elapsed().as_secs_f64() * 1e3)
    }
}

impl Renderer {
    /// A renderer drawing into `hwnd`, lit by the default sky.
    pub fn new(hwnd: HWND, width: u32, height: u32, options: &RenderOptions) -> Result<Self> {
        Self::with_sky(hwnd, width, height, options, &SkySettings::default())
    }

    /// `new`, lit by `sky` from the first frame: it is worked out and
    /// uploaded while the renderer starts, instead of the default sky that
    /// `set_sky` would replace at once.
    pub fn with_sky(hwnd: HWND, width: u32, height: u32, options: &RenderOptions, sky: &SkySettings) -> Result<Self> {
        let (width, height) = (width.max(1), height.max(1));
        let mut steps = Steps::default();
        // The CPU's share, alongside the device and the shaders: the sky
        // (its tables and the prefiltered environment, ~0.2 s, then its
        // textures uploaded as soon as there is a device to take them, ~20
        // ms) and the procedural surface textures and cloud map (~0.2 s).
        let spawn_error = |e: std::io::Error| Error::new(HRESULT(-1), format!("no thread: {e}"));
        let (packer_to_sky, packer_rx) = std::sync::mpsc::channel::<MeshPacker>();
        let settings = *sky;
        let sky_thread = std::thread::Builder::new()
            .name("sky".into())
            .spawn(move || {
                let mut sky = PreparedSky::new(&settings);
                // Without a packer (`new` failed first) or if the upload
                // fails, `set_prepared_sky` uploads it.
                if let Ok(packer) = packer_rx.recv() {
                    let _ = sky.upload(&packer);
                }
                sky
            })
            .map_err(spawn_error)?;
        let textures_thread = std::thread::Builder::new()
            .name("surface textures".into())
            .spawn(|| {
                CloudMap::shared();
                SurfaceTextures::shared()
            })
            .map_err(spawn_error)?;
        let joined = |what: &str| Error::new(HRESULT(-1), format!("the {what} thread panicked"));
        // SAFETY: standard D3D12 initialisation. Every pointer passed below
        // references a local that outlives the call.
        unsafe {
            let layer = DebugLayer::from_env();
            if layer != DebugLayer::Off {
                let mut debug: Option<ID3D12Debug> = None;
                if D3D12GetDebugInterface(&mut debug).is_ok()
                    && let Some(d) = debug
                {
                    d.EnableDebugLayer();
                    if layer == DebugLayer::Gpu
                        && let Ok(d1) = d.cast::<ID3D12Debug1>()
                    {
                        d1.SetEnableGPUBasedValidation(true);
                    }
                }
            }
            let factory_flags = if layer != DebugLayer::Off { DXGI_CREATE_FACTORY_DEBUG } else { DXGI_CREATE_FACTORY_FLAGS(0) };
            let factory: IDXGIFactory6 = CreateDXGIFactory2(factory_flags)?;
            let adapter: IDXGIAdapter1 = factory.EnumAdapterByGpuPreference(0, DXGI_GPU_PREFERENCE_HIGH_PERFORMANCE)?;
            let mut device: Option<ID3D12Device> = None;
            D3D12CreateDevice(&adapter, D3D_FEATURE_LEVEL_11_0, &mut device)?;
            let device = device.ok_or_else(Error::empty)?;
            let info_queue = if layer != DebugLayer::Off { device.cast::<ID3D12InfoQueue>().ok() } else { None };

            let queue: ID3D12CommandQueue = device.CreateCommandQueue(&D3D12_COMMAND_QUEUE_DESC {
                Type: D3D12_COMMAND_LIST_TYPE_DIRECT,
                ..Default::default()
            })?;

            let desc = DXGI_SWAP_CHAIN_DESC1 {
                Width: width,
                Height: height,
                Format: BACKBUFFER_FORMAT,
                SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
                BufferUsage: DXGI_USAGE_RENDER_TARGET_OUTPUT,
                BufferCount: FRAME_COUNT as u32,
                SwapEffect: DXGI_SWAP_EFFECT_FLIP_DISCARD,
                Flags: SWAPCHAIN_FLAGS.0 as u32,
                ..Default::default()
            };
            let swap_chain: IDXGISwapChain3 = factory.CreateSwapChainForHwnd(&queue, hwnd, &desc, None, None)?.cast()?;
            factory.MakeWindowAssociation(hwnd, DXGI_MWA_NO_ALT_ENTER)?;
            swap_chain.SetMaximumFrameLatency(1)?;
            let latency_waitable = swap_chain.GetFrameLatencyWaitableObject();
            steps.step("device");

            let rtv_heap: ID3D12DescriptorHeap = device.CreateDescriptorHeap(&D3D12_DESCRIPTOR_HEAP_DESC {
                Type: D3D12_DESCRIPTOR_HEAP_TYPE_RTV,
                NumDescriptors: RTV_COUNT as u32,
                ..Default::default()
            })?;
            let rtv_size = device.GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_RTV) as usize;
            let dsv_heap: ID3D12DescriptorHeap = device.CreateDescriptorHeap(&D3D12_DESCRIPTOR_HEAP_DESC {
                Type: D3D12_DESCRIPTOR_HEAP_TYPE_DSV,
                // `DSV_*`: the scene's, the shadow cascades', the mirrors',
                // the scene's read-only.
                NumDescriptors: DSV_COUNT as u32,
                ..Default::default()
            })?;

            let allocators = (0..FRAME_COUNT)
                .map(|_| device.CreateCommandAllocator::<ID3D12CommandAllocator>(D3D12_COMMAND_LIST_TYPE_DIRECT))
                .collect::<Result<Vec<_>>>()?;
            let list: ID3D12GraphicsCommandList =
                device.CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, &allocators[0], None)?;
            list.Close()?;

            let samples = supported_samples(&device, options.msaa_samples);
            let (root_signature, root_bytes) = create_root_signature(&device, options.anisotropy.clamp(1, 16))?;
            // The sky's textures go up on its own thread, through this.
            let packer = MeshPacker::new(&device)?;
            let _ = packer_to_sky.send(packer.clone());
            steps.step("root signature");
            let cache = options.shader_cache.map(std::path::Path::new);
            let flags = compile_flags();
            let (shaders, how) = load_or_compile(&ENTRY_POINTS, samples, flags, cache)?;
            steps.step(&how);
            let shader = |name: &str| -> Result<&[u8]> {
                shaders.get(name).map(Vec::as_slice).ok_or_else(|| Error::new(HRESULT(-1), format!("shader {name} not compiled")))
            };
            let pipeline_key = pipeline_cache::adapter_id(&adapter).map(|id| pipeline_cache::key(&id, &root_bytes, samples, flags));
            let pipelines = Pipelines::open(&device, cache.zip(pipeline_key).map(|(dir, _)| dir), pipeline_key.unwrap_or_default());
            // Every pipeline, made side by side (APE-143): a driver that
            // has not seen them compiles each (tens of ms apiece), unless
            // `pipelines` has its blob from an earlier run.
            let mut jobs: Vec<PipelineJob> = Vec::new();
            {
                let (pipelines, root) = (&pipelines, &root_signature);
                let mut pso = |label: String, vs: &str, ps: &str, layout: fn() -> Vec<D3D12_INPUT_ELEMENT_DESC>, kind: Pso| -> Result<()> {
                    let (vs, ps) = (shader(vs)?, shader(ps)?);
                    jobs.push((label.clone(), Box::new(move || create_pso(pipelines, &label, root, vs, ps, &layout(), kind))));
                    Ok(())
                };
                let full = |rtv, samples, depth| Pso { rtv, samples, depth, blend: Blend::Opaque, cull: false };
                // The scene's pipelines at a sample count: the views' and the
                // mirrors' (one sample; the shaders are the same).
                for (set, samples) in [("view", samples), ("mirror", 1)] {
                    let opaque = Pso { rtv: HDR_FORMAT, samples, depth: DepthMode::Write, blend: Blend::Opaque, cull: true };
                    let blended = Pso { depth: DepthMode::Test, blend: Blend::Decal, cull: false, ..opaque };
                    let label = |name: &str| format!("{set} {name}");
                    pso(label("boxes"), "vs_main", "ps_lit_plain", || input_layout(false), opaque)?;
                    pso(label("ground"), "vs_main", "ps_ground", || input_layout(false), opaque)?;
                    for lit in Lit::ALL {
                        pso(label(lit.entry()), "vs_colored", lit.entry(), || input_layout(true), opaque)?;
                    }
                    pso(label("leaves"), "vs_leaves", "ps_leaves", || input_layout(true), Pso { cull: false, ..opaque })?;
                    pso(label("crowns"), "vs_colored", "ps_crown", || input_layout(true), opaque)?;
                    pso(label("hazes"), "vs_haze", "ps_haze", || input_layout(true), opaque)?;
                    pso(label("fence"), "vs_colored", "ps_fence", || input_layout(true), blended)?;
                    pso(label("sky"), "vs_fullscreen", "ps_sky", Vec::new, full(HDR_FORMAT, samples, DepthMode::Behind))?;
                    pso(label("decals"), "vs_decal", "ps_decal", decal_layout, blended)?;
                }
                let effect = Pso { rtv: HDR_FORMAT, samples, depth: DepthMode::Test, blend: Blend::Decal, cull: false };
                pso("spokes".into(), "vs_colored", "ps_spokes", || input_layout(true), effect)?;
                pso("particles".into(), "vs_particle", "ps_particle", particle_layout, effect)?;
                pso("rain".into(), "vs_rain", "ps_rain", Vec::new, effect)?;
                for (label, ps, format) in [
                    ("ao", "ps_ao", AO_FORMAT),
                    ("ao depth", "ps_ao_depth", AO_DEPTH_FORMAT),
                    ("ao depth mip", "ps_ao_depth_mip", AO_DEPTH_FORMAT),
                    ("ssr", "ps_ssr", SSR_FORMAT),
                    ("ssr streak", "ps_ssr_streak", SSR_FORMAT),
                    ("luminance", "ps_luminance", LUMINANCE_FORMAT),
                    ("composite", "ps_composite", OUTPUT_FORMAT),
                ] {
                    pso(label.into(), "vs_fullscreen", ps, Vec::new, full(format, 1, DepthMode::None))?;
                }
                let overlay = Pso { blend: Blend::Overlay, ..full(RTV_FORMAT, 1, DepthMode::None) };
                pso("overlay".into(), "vs_overlay", "ps_overlay", overlay_layout, overlay)?;
                // Into the back buffer's sRGB view: each drop blends with the
                // image behind it in linear light, as the composite's lerp did.
                pso("visor".into(), "vs_visor_drop", "ps_visor_drop", Vec::new, overlay)?;
                if options.shadows {
                    let vs = shader("vs_shadow")?;
                    jobs.push((
                        "shadow".into(),
                        Box::new(move || {
                            let layout = [element(s!("POSITION"), DXGI_FORMAT_R32G32B32_FLOAT, 0)];
                            create_shadow_pso(pipelines, "shadow", root, vs, None, &layout)
                        }),
                    ));
                    let (vs, ps) = (shader("vs_leaves_shadow")?, shader("ps_leaves_shadow")?);
                    jobs.push((
                        "leaves shadow".into(),
                        Box::new(move || create_shadow_pso(pipelines, "leaves shadow", root, vs, Some(ps), &input_layout(true))),
                    ));
                }
            }
            let mut made = make_pipelines(jobs)?;
            let mut take = |label: &str| made.remove(label).ok_or_else(|| Error::new(HRESULT(-1), format!("pipeline {label} not made")));
            let mut scene_psos = |set: &str| -> Result<ScenePipelines> {
                let mut take = |name: &str| take(&format!("{set} {name}"));
                Ok(ScenePipelines {
                    boxes: take("boxes")?,
                    ground: take("ground")?,
                    lit: [take(Lit::Car.entry())?, take(Lit::Scenery.entry())?, take(Lit::Track.entry())?, take(Lit::Terrain.entry())?, take(Lit::Grass.entry())?],
                    leaves: take("leaves")?,
                    crowns: take("crowns")?,
                    hazes: take("hazes")?,
                    fence: take("fence")?,
                    sky: take("sky")?,
                    decals: take("decals")?,
                })
            };
            let (view_psos, mirror_psos) = (scene_psos("view")?, scene_psos("mirror")?);
            let spokes_pso = take("spokes")?;
            let particle_pso = take("particles")?;
            let rain_pso = take("rain")?;
            let ao_pso = take("ao")?;
            let ao_depth_pso = take("ao depth")?;
            let ao_depth_mip_pso = take("ao depth mip")?;
            let ssr_pso = take("ssr")?;
            let ssr_streak_pso = take("ssr streak")?;
            let luminance_pso = take("luminance")?;
            let composite_pso = take("composite")?;
            let overlay_pso = take("overlay")?;
            let visor_pso = take("visor")?;
            let shadow_psos = if options.shadows { Some((take("shadow")?, take("leaves shadow")?)) } else { None };
            steps.step(&pipelines.finish());

            let (vertices, indices) = geometry();
            let vertex_buffer = upload_buffer(&device, as_bytes(&vertices))?;
            let index_buffer = upload_buffer(&device, as_bytes(&indices))?;
            let vbv = D3D12_VERTEX_BUFFER_VIEW {
                BufferLocation: vertex_buffer.GetGPUVirtualAddress(),
                SizeInBytes: (vertices.len() * size_of::<Vertex>()) as u32,
                StrideInBytes: size_of::<Vertex>() as u32,
            };
            let ibv = D3D12_INDEX_BUFFER_VIEW {
                BufferLocation: index_buffer.GetGPUVirtualAddress(),
                SizeInBytes: (indices.len() * size_of::<u16>()) as u32,
                Format: DXGI_FORMAT_R16_UINT,
            };
            let overlay_bytes = vec![0u8; MAX_OVERLAY_RECTS * 6 * size_of::<OverlayVertex>()];
            let overlay_buffers =
                (0..FRAME_COUNT).map(|_| upload_buffer(&device, &overlay_bytes)).collect::<Result<Vec<_>>>()?;
            let decal_bytes = vec![0u8; MAX_DECALS * 4 * size_of::<DecalVertex>()];
            let decal_buffers = (0..FRAME_COUNT).map(|_| upload_buffer(&device, &decal_bytes)).collect::<Result<Vec<_>>>()?;
            let decal_indices: Vec<u16> =
                (0..MAX_DECALS as u16).flat_map(|q| [0, 1, 2, 0, 2, 3].map(|k| q * 4 + k)).collect();
            let decal_index_buffer = upload_buffer(&device, as_bytes(&decal_indices))?;
            let decals = Decals {
                origin: None,
                // Its whole size now: a ring that grew allocated in the
                // frames the skid marks were laid in.
                ring: Vec::with_capacity(MAX_DECALS),
                written: 0,
                synced: [0; FRAME_COUNT],
                buffers: decal_buffers,
                ibv: D3D12_INDEX_BUFFER_VIEW {
                    BufferLocation: decal_index_buffer.GetGPUVirtualAddress(),
                    SizeInBytes: (decal_indices.len() * size_of::<u16>()) as u32,
                    Format: DXGI_FORMAT_R16_UINT,
                },
                _indices: decal_index_buffer,
            };
            let particle_bytes = vec![0u8; MAX_PARTICLES * size_of::<ParticleInstance>()];
            let particle_buffers = (0..FRAME_COUNT).map(|_| upload_buffer(&device, &particle_bytes)).collect::<Result<Vec<_>>>()?;
            let visor_bytes = vec![0u8; MAX_VISOR_CELLS * size_of::<[f32; 4]>()];
            let visor_buffers = (0..FRAME_COUNT).map(|_| upload_buffer(&device, &visor_bytes)).collect::<Result<Vec<_>>>()?;

            let fence: ID3D12Fence = device.CreateFence(0, D3D12_FENCE_FLAG_NONE)?;
            let fence_event = CreateEventW(None, false, false, None)?;
            steps.step("buffers");

            // Shadow map (or a 1-texel stand-in), its DSVs and its SRV.
            let shadow_map_size = options.shadow_map_size.clamp(SHADOW_MAP_SIZES.0, SHADOW_MAP_SIZES.1);
            let shadow_texture = create_shadow_texture(&device, if options.shadows { shadow_map_size } else { 1 })?;
            let dsv_size = device.GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_DSV) as usize;
            let dsv_start = dsv_heap.GetCPUDescriptorHandleForHeapStart();
            for k in 0..CASCADES {
                let desc = D3D12_DEPTH_STENCIL_VIEW_DESC {
                    Format: DEPTH_FORMAT,
                    ViewDimension: D3D12_DSV_DIMENSION_TEXTURE2DARRAY,
                    Anonymous: D3D12_DEPTH_STENCIL_VIEW_DESC_0 {
                        Texture2DArray: D3D12_TEX2D_ARRAY_DSV { MipSlice: 0, FirstArraySlice: k as u32, ArraySize: 1 },
                    },
                    ..Default::default()
                };
                let handle = D3D12_CPU_DESCRIPTOR_HANDLE { ptr: dsv_start.ptr + (1 + k) * dsv_size };
                device.CreateDepthStencilView(&shadow_texture, Some(&desc), handle);
            }
            let srv_heap: ID3D12DescriptorHeap = device.CreateDescriptorHeap(&D3D12_DESCRIPTOR_HEAP_DESC {
                Type: D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV,
                NumDescriptors: SRV_COUNT * SRV_VERSIONS as u32,
                Flags: D3D12_DESCRIPTOR_HEAP_FLAG_SHADER_VISIBLE,
                ..Default::default()
            })?;
            let srv_cpu_heap: ID3D12DescriptorHeap = device.CreateDescriptorHeap(&D3D12_DESCRIPTOR_HEAP_DESC {
                Type: D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV,
                NumDescriptors: SRV_COUNT,
                ..Default::default()
            })?;
            let srv_size = device.GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV) as usize;
            let srv_start = srv_cpu_heap.GetCPUDescriptorHandleForHeapStart();
            let srv = D3D12_SHADER_RESOURCE_VIEW_DESC {
                Format: SHADOW_SRV_FORMAT,
                ViewDimension: D3D12_SRV_DIMENSION_TEXTURE2DARRAY,
                Shader4ComponentMapping: D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
                Anonymous: D3D12_SHADER_RESOURCE_VIEW_DESC_0 {
                    Texture2DArray: D3D12_TEX2D_ARRAY_SRV { MipLevels: 1, ArraySize: CASCADES as u32, ..Default::default() },
                },
            };
            let shadow_handle = D3D12_CPU_DESCRIPTOR_HANDLE { ptr: srv_start.ptr + SRV_SHADOW * srv_size };
            device.CreateShaderResourceView(&shadow_texture, Some(&srv), shadow_handle);
            // The mirrors' images and depth, their views.
            let mirrors = {
                let (w, h) = (MIRROR_SIZE[0], MIRROR_SIZE[1] * MAX_MIRRORS as u32);
                let heap = D3D12_HEAP_PROPERTIES { Type: D3D12_HEAP_TYPE_DEFAULT, ..Default::default() };
                let desc = |format, flags| D3D12_RESOURCE_DESC {
                    Dimension: D3D12_RESOURCE_DIMENSION_TEXTURE2D,
                    Width: u64::from(w),
                    Height: h,
                    DepthOrArraySize: 1,
                    MipLevels: 1,
                    Format: format,
                    SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
                    Flags: flags,
                    ..Default::default()
                };
                let mut image: Option<ID3D12Resource> = None;
                let clear = D3D12_CLEAR_VALUE { Format: HDR_FORMAT, Anonymous: D3D12_CLEAR_VALUE_0 { Color: BLACK } };
                device.CreateCommittedResource(
                    &heap,
                    D3D12_HEAP_FLAG_NONE,
                    &desc(HDR_FORMAT, D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET),
                    D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE,
                    Some(&clear),
                    &mut image,
                )?;
                let image = image.ok_or_else(Error::empty)?;
                let mut depth: Option<ID3D12Resource> = None;
                let depth_clear = D3D12_CLEAR_VALUE {
                    Format: DEPTH_FORMAT,
                    Anonymous: D3D12_CLEAR_VALUE_0 { DepthStencil: D3D12_DEPTH_STENCIL_VALUE { Depth: 0.0, Stencil: 0 } },
                };
                device.CreateCommittedResource(
                    &heap,
                    D3D12_HEAP_FLAG_NONE,
                    &desc(DEPTH_FORMAT, D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL),
                    D3D12_RESOURCE_STATE_DEPTH_WRITE,
                    Some(&depth_clear),
                    &mut depth,
                )?;
                let depth = depth.ok_or_else(Error::empty)?;
                let rtv_handle = D3D12_CPU_DESCRIPTOR_HANDLE {
                    ptr: rtv_heap.GetCPUDescriptorHandleForHeapStart().ptr + MIRROR_RTV * rtv_size,
                };
                let rtv = D3D12_RENDER_TARGET_VIEW_DESC { Format: HDR_FORMAT, ViewDimension: D3D12_RTV_DIMENSION_TEXTURE2D, ..Default::default() };
                device.CreateRenderTargetView(&image, Some(&rtv), rtv_handle);
                let dsv = D3D12_DEPTH_STENCIL_VIEW_DESC { Format: DEPTH_FORMAT, ViewDimension: D3D12_DSV_DIMENSION_TEXTURE2D, ..Default::default() };
                device.CreateDepthStencilView(&depth, Some(&dsv), D3D12_CPU_DESCRIPTOR_HANDLE { ptr: dsv_start.ptr + DSV_MIRROR * dsv_size });
                let srv = D3D12_SHADER_RESOURCE_VIEW_DESC {
                    Format: HDR_FORMAT,
                    ViewDimension: D3D12_SRV_DIMENSION_TEXTURE2D,
                    Shader4ComponentMapping: D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
                    Anonymous: D3D12_SHADER_RESOURCE_VIEW_DESC_0 { Texture2D: D3D12_TEX2D_SRV { MipLevels: 1, ..Default::default() } },
                };
                device.CreateShaderResourceView(&image, Some(&srv), D3D12_CPU_DESCRIPTOR_HANDLE { ptr: srv_start.ptr + SRV_MIRROR * srv_size });
                MirrorTargets { image, _depth: depth }
            };
            let (shadow, shadow_stand_in) = if let Some((pso, leaves_pso)) = shadow_psos {
                (Some(ShadowMap { texture: shadow_texture, pso, leaves_pso }), None)
            } else {
                (None, Some(shadow_texture))
            };
            let frame_constants = upload_buffer(&device, &vec![0u8; FRAME_COUNT * FRAME_CONSTANTS_STRIDE as usize])?;
            let timer = create_timer(&device, &queue, options.count_scene_pixels).ok();
            steps.step("shadow, mirrors");
            let prepared_sky = sky_thread.join().map_err(|_| joined("sky"))?;
            steps.step("sky (wait)");
            let textures = textures_thread.join().map_err(|_| joined("surface textures"))?;
            steps.step("surface textures (wait)");
            let surfaces = SurfaceConstants {
                tiles: tile_constants(&textures.tiles),
                detail_params: [(1.0 / MACRO_TILE) as f32, 0.0, 0.0, textures.ground_gradient_scale()],
                layer_mean: textures.means,
                ..Default::default()
            };

            let stand_in_maps = [
                packer.upload_texture(&map_desc(TRACK_MAP_FORMAT, 1, 1), &[&[0]], 1)?,
                packer.upload_texture(&map_desc(GROUND_MAP_FORMAT, 1, 2), &[&[128, 128, 128, 255, 0, 0, 0, 0]], 4)?,
            ];
            let mut r = Self {
                info_queue,
                device,
                queue,
                swap_chain,
                latency_waitable,
                frame_ready: false,
                rtv_heap,
                rtv_size,
                dsv_heap,
                back_buffers: Vec::new(),
                targets: None,
                samples,
                allocators,
                list,
                root_signature,
                view_psos,
                mirror_psos,
                spokes_pso,
                particle_pso,
                rain_pso,
                mirrors,
                particle_buffers,
                particle_order: Vec::with_capacity(MAX_PARTICLES),
                particle_instances: Vec::with_capacity(MAX_PARTICLES),
                visor_pso,
                visor_buffers,
                visor_drops: Vec::with_capacity(MAX_VISOR_CELLS),
                ao_pso,
                ao_depth_pso,
                ao_depth_mip_pso,
                ssr_pso,
                ssr_streak_pso,
                composite_pso,
                overlay_pso,
                shadow,
                shadow_size: shadow_map_size,
                detail_distance: if options.detail_distance > 0.0 { options.detail_distance } else { 1.0 },
                draw_counts: DrawCounts::default(),
                metering: None,
                atmosphere: AtmosphereConstants::new(&prepared_sky.sky),
                sky: prepared_sky.sky.clone(),
                _sky_view: None,
                _aerial: None,
                _clouds: None,
                ambient_occlusion: options.ambient_occlusion,
                reflections: options.reflections,
                grade: options.grade,
                ssr_history: SsrHistory::default(),
                srv_cpu_heap,

                srv_heap,
                srv_size,
                srv_version: 0,
                srvs_changed: Cell::new(true),
                srv_version_fence: [0; SRV_VERSIONS],
                fresh_textures: stand_in_maps.to_vec(),
                stand_in_maps,
                _shadow_stand_in: shadow_stand_in,
                _env: None,
                lighting: Lighting::default(),
                _surface_textures: Vec::new(),
                _mesh_textures: None,
                _track_map: None,
                _ground_map: None,
                surfaces,
                ground_map: None,
                ground_level: 0.0,
                decals,
                frame_constants,
                timer,
                statics: StaticMeshes::default(),
                lists: FrameLists::default(),
                meshes: Vec::new(),
                free_meshes: Vec::new(),
                packer,
                retired: Vec::new(),
                retired_textures: Vec::new(),
                adapter: adapter.cast().ok(),
                _vertex_buffer: vertex_buffer,
                _index_buffer: index_buffer,
                vbv,
                ibv,
                overlay_buffers,
                overlay_vertices: Vec::with_capacity(MAX_OVERLAY_RECTS * 6),
                screenshot_requested: false,
                capture_shown: false,
                readback: None,
                spare_readback: None,
                fence,
                fence_event,
                fence_value: 0,
                frame_fence: [0; FRAME_COUNT],
                width,
                height,
                frames: 0,
                startup: String::new(),
            };
            steps.step("packer");
            // Uploaded on the sky's thread already, unless that failed.
            r.set_prepared_sky(prepared_sky)?;
            steps.step("sky");
            r.upload_clouds()?;
            steps.step("clouds upload");
            if options.auto_exposure {
                r.metering = Some(r.create_metering(luminance_pso)?);
            }
            r.upload_surface_textures(textures)?;
            r.set_mesh_textures(&MeshTextures { size: 4, ..Default::default() })?;
            steps.step("surface upload");
            // Until a track map and a ground map are set: no rubber, level
            // open ground.
            r.stand_in_track_maps();

            r.create_size_dependent()?;
            r.report_debug_messages("startup");
            steps.step("targets");
            r.startup = steps.done();
            Ok(r)
        }
    }

    /// Where `new` spent its time, step by step [ms].
    pub fn startup_steps(&self) -> &str {
        &self.startup
    }

    /// MSAA samples per pixel in use (1 = off).
    pub fn msaa_samples(&self) -> u32 {
        self.samples
    }

    /// Whether sun shadows are drawn.
    pub fn shadows(&self) -> bool {
        self.shadow.is_some()
    }

    /// Mean GPU time per frame so far over the frames shown, screenshot
    /// frames apart; None without timestamp support or before the first
    /// frame shown has come back.
    pub fn gpu_times(&self) -> Option<GpuTimes> {
        self.timer.as_ref()?.stats.times()
    }

    /// [`Self::gpu_times`] without the frame's percentiles (0): cheap
    /// enough to take every frame. The means times the frames are running
    /// sums, whose differences time a stretch of a run (`bench --lap`).
    pub fn gpu_means(&self) -> Option<GpuTimes> {
        self.timer.as_ref()?.stats.means()
    }

    /// The scene pass per draw group so far, over the frames shown (the
    /// pixels only with `RenderOptions::count_scene_pixels`); None without
    /// timestamp support or before the first frame shown has come back.
    pub fn scene_profile(&self) -> Option<SceneProfile> {
        self.timer.as_ref()?.scene.stats.profile()
    }

    /// Draw calls and triangles per frame so far.
    pub fn draw_stats(&self) -> DrawStats {
        let c = &self.draw_counts;
        let per = |v: u64| if c.frames > 0 { v as f64 / c.frames as f64 } else { 0.0 };
        DrawStats {
            frames: c.frames,
            draws: per(c.draws),
            shadow_draws: per(c.shadow_draws),
            triangles: per(c.triangles),
            shadow_triangles: per(c.shadow_triangles),
            cascade_draws: c.cascade_draws.map(per),
            cascade_triangles: c.cascade_triangles.map(per),
            upload_bytes: per(c.upload_bytes),
        }
    }

    /// Each shadow cascade's size [texels] (whether or not shadows are on).
    pub fn shadow_map_size(&self) -> u32 {
        self.shadow_size
    }

    /// Whether screen-space ambient occlusion is drawn.
    pub fn ambient_occlusion(&self) -> bool {
        self.ambient_occlusion
    }

    /// Grade the image with `grade` from the next frame.
    pub fn set_grade(&mut self, grade: Grade) {
        self.grade = grade;
    }

    /// The image's grade.
    pub fn grade(&self) -> Grade {
        self.grade
    }

    /// Whether screen-space reflections are drawn (while the track is wet).
    pub fn reflections(&self) -> bool {
        self.reflections
    }

    /// The exposure scene radiance is drawn with now.
    pub fn exposure(&self) -> f64 {
        self.metering.as_ref().map_or(BASE_EXPOSURE, |m| m.exposure.exposure())
    }

    /// The auto exposure's state (None: off).
    pub fn auto_exposure(&self) -> Option<&AutoExposure> {
        self.metering.as_ref().map(|m| &m.exposure)
    }

    /// Let the auto exposure adapt by `dt` [s] for each frame it meters
    /// instead of by the time the clock says passed (None: the clock).
    /// With it, the exposure is a function of the frames drawn alone, so
    /// the same frames give the same pixels (`drive preview --repeatable`,
    /// APE-148).
    pub fn set_fixed_frame_time(&mut self, dt: Option<f64>) {
        if let Some(m) = &mut self.metering {
            m.frame_time = dt;
        }
    }

    /// The luminance grid's target and readback buffer, and its RTV.
    fn create_metering(&self, pso: ID3D12PipelineState) -> Result<Metering> {
        let heap = D3D12_HEAP_PROPERTIES { Type: D3D12_HEAP_TYPE_DEFAULT, ..Default::default() };
        let desc = D3D12_RESOURCE_DESC {
            Dimension: D3D12_RESOURCE_DIMENSION_TEXTURE2D,
            Width: GRID as u64,
            Height: GRID as u32,
            DepthOrArraySize: 1,
            MipLevels: 1,
            Format: LUMINANCE_FORMAT,
            SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
            Flags: D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET,
            ..Default::default()
        };
        let readback_heap = D3D12_HEAP_PROPERTIES { Type: D3D12_HEAP_TYPE_READBACK, ..Default::default() };
        // SAFETY: descriptors are locals that outlive the calls; the RTV
        // goes into a heap we own.
        unsafe {
            let mut target: Option<ID3D12Resource> = None;
            self.device.CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &desc, D3D12_RESOURCE_STATE_RENDER_TARGET, None, &mut target)?;
            let target = target.ok_or_else(Error::empty)?;
            let rtv = D3D12_RENDER_TARGET_VIEW_DESC {
                Format: LUMINANCE_FORMAT,
                ViewDimension: D3D12_RTV_DIMENSION_TEXTURE2D,
                ..Default::default()
            };
            self.device.CreateRenderTargetView(&target, Some(&rtv), self.rtv(LUMINANCE_RTV));
            let mut readback: Option<ID3D12Resource> = None;
            self.device.CreateCommittedResource(
                &readback_heap,
                D3D12_HEAP_FLAG_NONE,
                &buffer_desc(LUMINANCE_BYTES * FRAME_COUNT as u64),
                D3D12_RESOURCE_STATE_COPY_DEST,
                None,
                &mut readback,
            )?;
            Ok(Metering {
                target,
                pso,
                readback: readback.ok_or_else(Error::empty)?,
                pending: [false; FRAME_COUNT],
                cells: vec![[0.0; 2]; GRID * GRID],
                sorted: Vec::with_capacity(GRID * GRID),
                exposure: AutoExposure::default(),
                last: None,
                frame_time: None,
            })
        }
    }

    /// Feed the auto exposure the grid this frame slot's previous frame
    /// measured (its fence has been waited on).
    fn collect_luminance(&mut self, idx: usize) -> Result<()> {
        let Some(m) = &mut self.metering else { return Ok(()) };
        if !std::mem::take(&mut m.pending[idx]) {
            return Ok(());
        }
        let first = idx * LUMINANCE_BYTES as usize;
        let range = D3D12_RANGE { Begin: first, End: first + LUMINANCE_BYTES as usize };
        // SAFETY: the readback buffer holds FRAME_COUNT grids of
        // LUMINANCE_BYTES, tightly packed (rows of 512 bytes are already
        // aligned); this slot's was copied by a frame whose fence has
        // completed. `cells` holds GRID * GRID cells, LUMINANCE_BYTES.
        unsafe {
            let mut ptr: *mut c_void = std::ptr::null_mut();
            m.readback.Map(0, Some(&range), Some(&mut ptr))?;
            if ptr.is_null() {
                return Err(Error::new(HRESULT(-1), "Map returned null"));
            }
            std::ptr::copy_nonoverlapping((ptr as *const u8).add(first), m.cells.as_mut_ptr() as *mut u8, LUMINANCE_BYTES as usize);
            m.readback.Unmap(0, Some(&D3D12_RANGE::default()));
        }
        let now = std::time::Instant::now();
        let dt = m.frame_time.unwrap_or_else(|| m.last.map_or(0.0, |t| now.duration_since(t).as_secs_f64()));
        m.last = Some(now);
        m.exposure.update_in(&m.cells, &mut m.sorted, dt);
        Ok(())
    }

    /// CPU handle of descriptor `slot` (`SRV_*`) in the table frames are
    /// drawn with from the next one on (`publish_srvs` copies it there).
    fn srv(&self, slot: usize) -> D3D12_CPU_DESCRIPTOR_HANDLE {
        self.srvs_changed.set(true);
        // SAFETY: reading the start handle of a heap we own.
        let start = unsafe { self.srv_cpu_heap.GetCPUDescriptorHandleForHeapStart() };
        D3D12_CPU_DESCRIPTOR_HANDLE { ptr: start.ptr + slot * self.srv_size }
    }

    /// If the table has changed, copy it into the next of its
    /// shader-visible copies and draw with that from now on. That copy was
    /// last used `SRV_VERSIONS - 1` changes ago, so its frames are done
    /// unless the table changes every frame (then this waits for them).
    fn publish_srvs(&mut self) -> Result<()> {
        if !self.srvs_changed.get() {
            return Ok(());
        }
        let next = (self.srv_version + 1) % SRV_VERSIONS;
        self.wait_for(self.srv_version_fence[next])?;
        // SAFETY: a copy between heaps we own, from the CPU-only one into a
        // part of the shader-visible one no frame in flight reads (fence
        // above); both ranges hold SRV_COUNT descriptors.
        unsafe {
            let start = self.srv_heap.GetCPUDescriptorHandleForHeapStart();
            let dst = D3D12_CPU_DESCRIPTOR_HANDLE { ptr: start.ptr + next * SRV_COUNT as usize * self.srv_size };
            self.device.CopyDescriptorsSimple(SRV_COUNT, dst, self.srv_cpu_heap.GetCPUDescriptorHandleForHeapStart(), D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV);
        }
        self.srv_version = next;
        self.srvs_changed.set(false);
        Ok(())
    }

    /// The shader-visible table frames are drawn with.
    fn srv_table(&self) -> D3D12_GPU_DESCRIPTOR_HANDLE {
        // SAFETY: reading the start handle of a heap we own.
        let start = unsafe { self.srv_heap.GetGPUDescriptorHandleForHeapStart() };
        D3D12_GPU_DESCRIPTOR_HANDLE { ptr: start.ptr + (self.srv_version * SRV_COUNT as usize * self.srv_size) as u64 }
    }

    /// Keep `texture` (replaced) until the frames submitted so far are done
    /// with it.
    fn retire_texture(&mut self, texture: Option<ID3D12Resource>) {
        if let Some(t) = texture {
            self.retired_textures.push((self.fence_value, t));
        }
    }

    /// A texture in GPU memory, through the copy queue
    /// (`MeshPacker::upload_texture`): waits for its copy, not for the
    /// frames in flight.
    fn upload_texture(&self, desc: &D3D12_RESOURCE_DESC, subresources: &[&[u8]], texel_bytes: usize) -> Result<ID3D12Resource> {
        self.packer.upload_texture(desc, subresources, texel_bytes)
    }

    /// Make the sky from `settings` and light everything with it from the
    /// next frame: the environment, the atmosphere's tables and the
    /// clouds, the sun's direction for the shadows. A few hundred ms (the
    /// prefiltering and the tables run on the CPU), so a load time call.
    pub fn set_sky(&mut self, settings: &SkySettings) -> Result<()> {
        self.set_prepared_sky(PreparedSky::new(settings))
    }

    /// `set_sky` with the CPU work done beforehand (`PreparedSky::new`, on
    /// another thread): only the upload is left, and not even that if it
    /// was uploaded there too (`PreparedSky::upload`). Waits for no frame:
    /// the frames in flight finish with the old sky.
    pub fn set_prepared_sky(&mut self, sky: PreparedSky) -> Result<()> {
        let gpu = match sky.gpu {
            Some(gpu) => gpu,
            None => SkyTextures::upload(&self.packer, &sky.sky, &sky.env)?,
        };
        self.set_sky_textures(sky.sky, &sky.env, gpu);
        Ok(())
    }

    /// The sky everything is lit by.
    pub fn sky(&self) -> &Sky {
        &self.sky
    }

    /// Unit vector towards the sun (world, z up).
    pub fn sun(&self) -> Vec3 {
        self.sky.sun
    }

    /// Point the descriptors at the sky's textures (the old ones kept until
    /// the frames in flight are done) and set the constants that go with
    /// them.
    fn set_sky_textures(&mut self, sky: Sky, env: &EnvMap, gpu: SkyTextures) {
        let srv = D3D12_SHADER_RESOURCE_VIEW_DESC {
            Format: ENV_FORMAT,
            ViewDimension: D3D12_SRV_DIMENSION_TEXTURECUBE,
            Shader4ComponentMapping: D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
            Anonymous: D3D12_SHADER_RESOURCE_VIEW_DESC_0 {
                TextureCube: D3D12_TEXCUBE_SRV { MostDetailedMip: 0, MipLevels: env.mips, ResourceMinLODClamp: 0.0 },
            },
        };
        let view = D3D12_SHADER_RESOURCE_VIEW_DESC {
            ViewDimension: D3D12_SRV_DIMENSION_TEXTURE2D,
            Anonymous: D3D12_SHADER_RESOURCE_VIEW_DESC_0 { Texture2D: D3D12_TEX2D_SRV { MipLevels: 1, ..Default::default() } },
            ..srv
        };
        let aerial = D3D12_SHADER_RESOURCE_VIEW_DESC {
            ViewDimension: D3D12_SRV_DIMENSION_TEXTURE3D,
            Anonymous: D3D12_SHADER_RESOURCE_VIEW_DESC_0 { Texture3D: D3D12_TEX3D_SRV { MipLevels: 1, ..Default::default() } },
            ..srv
        };
        // SAFETY: descriptor writes into the CPU-only table (`srv`), which
        // no frame reads; textures we hold.
        unsafe {
            self.device.CreateShaderResourceView(&gpu.env, Some(&srv), self.srv(SRV_ENV));
            self.device.CreateShaderResourceView(&gpu.view, Some(&view), self.srv(SRV_SKY_VIEW));
            self.device.CreateShaderResourceView(&gpu.aerial, Some(&aerial), self.srv(SRV_AERIAL));
        }
        self.fresh_textures.extend([gpu.env.clone(), gpu.view.clone(), gpu.aerial.clone()]);
        let old = [self._env.replace(gpu.env), self._sky_view.replace(gpu.view), self._aerial.replace(gpu.aerial)];
        for t in old {
            self.retire_texture(t);
        }
        self.lighting = Lighting::new(&sky, env);
        self.atmosphere = AtmosphereConstants::new(&sky);
        self.sky = sky;
    }

    /// Upload the cloud map (`sky.rs`) with its mips to `SRV_CLOUDS`: the
    /// same noise whatever the sky.
    fn upload_clouds(&mut self) -> Result<()> {
        let map = CloudMap::shared();
        let mips = map.mips();
        let desc = D3D12_RESOURCE_DESC {
            Dimension: D3D12_RESOURCE_DIMENSION_TEXTURE2D,
            Width: map.size as u64,
            Height: map.size as u32,
            DepthOrArraySize: 1,
            MipLevels: mips.len() as u16,
            Format: CLOUD_FORMAT,
            SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
            ..Default::default()
        };
        let bytes: Vec<Vec<u8>> = mips.iter().map(|m| m.iter().flat_map(|v| v.to_le_bytes()).collect()).collect();
        let subresources: Vec<&[u8]> = bytes.iter().map(Vec::as_slice).collect();
        let texture = self.upload_texture(&desc, &subresources, 2)?;
        let srv = D3D12_SHADER_RESOURCE_VIEW_DESC {
            Format: CLOUD_FORMAT,
            ViewDimension: D3D12_SRV_DIMENSION_TEXTURE2D,
            Shader4ComponentMapping: D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
            Anonymous: D3D12_SHADER_RESOURCE_VIEW_DESC_0 {
                Texture2D: D3D12_TEX2D_SRV { MipLevels: mips.len() as u32, ..Default::default() },
            },
        };
        // SAFETY: a descriptor write into the CPU-only table (`srv`).
        unsafe { self.device.CreateShaderResourceView(&texture, Some(&srv), self.srv(SRV_CLOUDS)) };
        self.fresh_textures.push(texture.clone());
        self._clouds = Some(texture);
        Ok(())
    }

    /// Upload the surface textures (`texture.rs`) as two texture arrays with
    /// their mips: albedo (`SRV_ALBEDO`, BC3) and detail (`SRV_DETAIL`).
    fn upload_surface_textures(&mut self, textures: &SurfaceTextures) -> Result<()> {
        let (albedo, detail) = (&textures.albedo_bc, &textures.detail);
        let arrays = [
            (albedo.size, albedo.layers.len(), albedo.mips(), albedo.layers.iter().flatten().map(Vec::as_slice).collect::<Vec<_>>(), 16, ALBEDO_FORMAT, SRV_ALBEDO),
            (detail.size, detail.layers.len(), detail.mips(), detail.layers.iter().flatten().map(|mip| as_bytes(mip)).collect(), 4, DETAIL_FORMAT, SRV_DETAIL),
        ];
        for (size, layers, mips, subresources, texel_bytes, format, slot) in arrays {
            let texture = self.upload_array(size, layers, mips, &subresources, texel_bytes, format)?;
            let srv = D3D12_SHADER_RESOURCE_VIEW_DESC {
                Format: format,
                ViewDimension: D3D12_SRV_DIMENSION_TEXTURE2DARRAY,
                Shader4ComponentMapping: D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
                Anonymous: D3D12_SHADER_RESOURCE_VIEW_DESC_0 {
                    Texture2DArray: D3D12_TEX2D_ARRAY_SRV {
                        MipLevels: mips as u32,
                        ArraySize: layers as u32,
                        ..Default::default()
                    },
                },
            };
            // SAFETY: a descriptor write into the CPU-only table (`srv`).
            unsafe { self.device.CreateShaderResourceView(&texture, Some(&srv), self.srv(slot)) };
            self.fresh_textures.push(texture.clone());
            self._surface_textures.push(texture);
        }
        Ok(())
    }

    /// A square texture array: `layers` of `mips` each, subresources of
    /// `texel_bytes` a texel (a block, block-compressed).
    fn upload_array(&mut self, size: usize, layers: usize, mips: usize, subresources: &[&[u8]], texel_bytes: usize, format: DXGI_FORMAT) -> Result<ID3D12Resource> {
        let desc = D3D12_RESOURCE_DESC {
            Dimension: D3D12_RESOURCE_DIMENSION_TEXTURE2D,
            Width: size as u64,
            Height: size as u32,
            DepthOrArraySize: layers as u16,
            MipLevels: mips as u16,
            Format: format,
            SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
            ..Default::default()
        };
        self.upload_texture(&desc, subresources, texel_bytes)
    }

    /// Point descriptor `slot` at a single-mip 2D texture (a map).
    fn map_srv(&self, texture: &ID3D12Resource, slot: usize) {
        // SAFETY: reading the description of a texture we hold, and a
        // descriptor write into the CPU-only table (`srv`).
        unsafe {
            let srv = D3D12_SHADER_RESOURCE_VIEW_DESC {
                Format: texture.GetDesc().Format,
                ViewDimension: D3D12_SRV_DIMENSION_TEXTURE2D,
                Shader4ComponentMapping: D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
                Anonymous: D3D12_SHADER_RESOURCE_VIEW_DESC_0 { Texture2D: D3D12_TEX2D_SRV { MipLevels: 1, ..Default::default() } },
            };
            self.device.CreateShaderResourceView(texture, Some(&srv), self.srv(slot));
        }
    }

    /// Back to the 1-texel track and ground maps: no rubber, level open
    /// ground. Nothing to upload; the maps replaced are kept until the
    /// frames in flight are done with them.
    fn stand_in_track_maps(&mut self) {
        let [track, ground] = self.stand_in_maps.clone();
        self.map_srv(&track, SRV_TRACK_MAP);
        self.map_srv(&ground, SRV_GROUND_MAP);
        let old = [self._track_map.replace(track), self._ground_map.replace(ground)];
        for t in old {
            self.retire_texture(t);
        }
    }

    /// Shade the track's surfaces and the ground with `textures` instead
    /// of the procedural ones it starts with (photo-scanned sets in place
    /// of some layers: [`SurfaceTextures::with_sets`]): their arrays, tile
    /// sizes and means. Blocks until the upload is done.
    pub fn set_surface_textures(&mut self, textures: &SurfaceTextures) -> Result<()> {
        if textures.albedo_bc.layers.len() != Layer::ALL.len() || textures.detail.layers.len() != Layer::ALL.len() + 1 {
            return Err(Error::new(HRESULT(-1), "surface textures: one albedo layer per surface, and the macro noise after the detail layers"));
        }
        self.wait_idle()?;
        self._surface_textures.clear();
        self.upload_surface_textures(textures)?;
        self.surfaces.tiles = tile_constants(&textures.tiles);
        self.surfaces.layer_mean = textures.means;
        self.surfaces.detail_params[3] = textures.ground_gradient_scale();
        Ok(())
    }

    /// Shade textured materials ([`Material::textured`]) with `textures`
    /// from the next frame, in place of any set before (kept until the
    /// frames in flight are done with them). Packs them here (mips and
    /// block compression on as many threads as layers) and waits for the
    /// upload; `MeshTextures::pack` and `MeshPacker::upload_mesh_textures`
    /// do both on another thread for `set_uploaded_mesh_textures`.
    pub fn set_mesh_textures(&mut self, textures: &MeshTextures) -> Result<()> {
        let packed = textures.pack().map_err(|e| Error::new(HRESULT(-1), e.as_str()))?;
        let uploaded = self.packer.upload_mesh_textures(&packed)?;
        self.set_uploaded_mesh_textures(uploaded);
        Ok(())
    }

    /// The same with the textures uploaded already: no upload and no wait.
    pub fn set_uploaded_mesh_textures(&mut self, textures: UploadedMeshTextures) {
        for ((texture, format, layers, mips), slot) in textures.arrays.iter().zip([SRV_MESH_COLOR, SRV_MESH_ORM, SRV_MESH_NORMAL]) {
            let srv = D3D12_SHADER_RESOURCE_VIEW_DESC {
                Format: *format,
                ViewDimension: D3D12_SRV_DIMENSION_TEXTURE2DARRAY,
                Shader4ComponentMapping: D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
                Anonymous: D3D12_SHADER_RESOURCE_VIEW_DESC_0 {
                    Texture2DArray: D3D12_TEX2D_ARRAY_SRV { MipLevels: *mips, ArraySize: *layers, ..Default::default() },
                },
            };
            // SAFETY: a descriptor write into the CPU-only table (`srv`).
            unsafe { self.device.CreateShaderResourceView(texture, Some(&srv), self.srv(slot)) };
            self.fresh_textures.push(texture.clone());
        }
        if let Some(old) = self._mesh_textures.replace(textures) {
            for (texture, ..) in old.arrays {
                self.retire_texture(Some(texture));
            }
        }
    }

    /// Lay a track map along the track: surfaces with asphalt, line or kerb
    /// detail show its rubber at their track coordinates (vertex uv).
    /// Replaces any earlier one. Uploads it here (through the copy queue,
    /// waiting for that copy only); `MeshPacker::pack_track_map` does it on
    /// another thread for `set_packed_track_map`.
    pub fn set_track_map(&mut self, map: &TrackMap) -> Result<()> {
        let packed = self.packer.pack_track_map(map)?;
        self.set_packed_track_map(packed);
        Ok(())
    }

    /// Lay a track map uploaded already: no upload and no wait.
    pub fn set_packed_track_map(&mut self, map: PackedTrackMap) {
        self.map_srv(&map.texture, SRV_TRACK_MAP);
        self.fresh_textures.push(map.texture.clone());
        let old = self._track_map.replace(map.texture);
        self.retire_texture(old);
        self.surfaces.detail_params[2] = 1.0;
        self.surfaces.track_params = [(1.0 / map.length) as f32, (0.5 / map.half_width) as f32, map.half_width as f32, 0.0];
    }

    /// Set the ground map the terrain (`Detail::Terrain`) is shaded with.
    /// Replaces any earlier one. Uploads it here, as `set_track_map`.
    pub fn set_ground_map(&mut self, map: &GroundMap) -> Result<()> {
        let packed = self.packer.pack_ground_map(map)?;
        self.set_packed_ground_map(packed);
        Ok(())
    }

    /// Set a ground map uploaded already (`MeshPacker::pack_ground_map`):
    /// no upload and no wait.
    pub fn set_packed_ground_map(&mut self, map: PackedGroundMap) {
        self.map_srv(&map.texture, SRV_GROUND_MAP);
        self.fresh_textures.push(map.texture.clone());
        let old = self._ground_map.replace(map.texture);
        self.retire_texture(old);
        self.surfaces.detail_params[1] = 1.0;
        self.ground_map = Some((map.origin, map.extent));
    }

    /// Add decals (skid marks); they are drawn every frame from the next
    /// one on. Beyond [`MAX_DECALS`] the oldest give way.
    pub fn add_decals(&mut self, decals: &[Decal]) {
        for d in decals {
            self.decals.push(d);
        }
    }

    /// Remove every decal (a new session).
    pub fn clear_decals(&mut self) {
        self.decals.ring.clear();
        self.decals.written = 0;
        self.decals.synced = [0; FRAME_COUNT];
        self.decals.origin = None;
    }

    /// Decals drawn each frame.
    pub fn decal_count(&self) -> usize {
        self.decals.ring.len()
    }

    /// A packer for meshes, to use on any thread: what it packs is in GPU
    /// memory when it returns, for `add_packed_statics` and
    /// `add_packed_meshes` to add without uploading or waiting (a front end
    /// packs the next track on its worker).
    pub fn packer(&self) -> MeshPacker {
        self.packer.clone()
    }

    /// Upload a static mesh to GPU memory; it is drawn every frame from now on.
    pub fn add_static_mesh(&mut self, mesh: &StaticMesh) -> Result<()> {
        self.add_static_meshes(std::slice::from_ref(mesh))
    }

    /// Upload many static meshes at once: one buffer for all their
    /// vertices and indices, copied in bounded chunks on the copy queue
    /// (`MeshPacker::pack_statics`); waits for that copy, never for the
    /// frames in flight.
    pub fn add_static_meshes(&mut self, meshes: &[StaticMesh]) -> Result<()> {
        let packed = self.packer.pack_statics(meshes)?;
        self.add_packed_statics(packed);
        Ok(())
    }

    /// Draw static meshes packed by a `MeshPacker` every frame from now on.
    /// No upload and no wait: they are in GPU memory already.
    pub fn add_packed_statics(&mut self, packed: PackedStatics) {
        let PackedStatics { meshes, info } = packed;
        let Some(buffer) = meshes.buffer else { return };
        for (part, info) in meshes.parts.iter().zip(info) {
            let Some(part) = part else { continue };
            let mut gpu = GpuMesh::new(&buffer, part);
            gpu.radius += f64::from(info.reach);
            let cast_shadows = info.cast_shadows && info.material.detail != Detail::Fence;
            self.statics.push(gpu, info.origin, &info.material, info.draw_range, cast_shadows, info.shadow_only);
        }
        self.statics.sort();
        // Room in the frame's lists for every one of them.
        self.lists.reserve(self.statics.len());
    }

    /// Upload a mesh to GPU memory once; draw it any number of times per
    /// frame through `Scene::meshes`. Waits for its copy (a load time
    /// call); many at once go faster through `add_meshes`.
    pub fn add_mesh(&mut self, mesh: &Mesh) -> Result<MeshId> {
        Ok(self.add_meshes(&[mesh])?[0])
    }

    /// Upload meshes in one buffer (`MeshPacker::pack_meshes`) and give
    /// each its id, in order.
    pub fn add_meshes(&mut self, meshes: &[&Mesh]) -> Result<Vec<MeshId>> {
        let packed = self.packer.pack_meshes(meshes)?;
        Ok(self.add_packed_meshes(packed))
    }

    /// Give meshes packed by a `MeshPacker` their ids, in the order they
    /// were packed: no upload and no wait, they are in GPU memory already.
    pub fn add_packed_meshes(&mut self, packed: PackedMeshes) -> Vec<MeshId> {
        let PackedMeshes { buffer, parts } = packed;
        parts
            .iter()
            .map(|part| {
                let gpu = part.as_ref().zip(buffer.as_ref()).map(|(part, buffer)| GpuMesh::new(buffer, part));
                if let Some(slot) = self.free_meshes.pop() {
                    self.meshes[slot as usize] = gpu;
                    return MeshId(slot);
                }
                self.meshes.push(gpu);
                MeshId((self.meshes.len() - 1) as u32)
            })
            .collect()
    }

    /// Release meshes uploaded with `add_mesh` (a car no longer shown): they
    /// must not be drawn any more, and `add_mesh` hands their ids out
    /// again. Their GPU memory is freed once the frames in flight are done
    /// with it (no wait here). Ids already removed are skipped.
    pub fn remove_meshes(&mut self, ids: &[MeshId]) -> Result<()> {
        for id in ids {
            if (id.0 as usize) < self.meshes.len() && !self.free_meshes.contains(&id.0) {
                if let Some(gpu) = self.meshes[id.0 as usize].take() {
                    self.retire(gpu);
                }
                self.free_meshes.push(id.0);
            }
        }
        self.release_retired();
        Ok(())
    }

    /// Keep `gpu` until the frames submitted so far are done with it.
    fn retire(&mut self, gpu: GpuMesh) {
        self.retired.push((self.fence_value, gpu));
    }

    /// Free the retired meshes and textures no frame in flight uses any
    /// more.
    fn release_retired(&mut self) {
        if self.retired.is_empty() && self.retired_textures.is_empty() {
            return;
        }
        // SAFETY: reading our own fence.
        let done = unsafe { self.fence.GetCompletedValue() };
        self.retired.retain(|(after, _)| *after > done);
        self.retired_textures.retain(|(after, _)| *after > done);
    }

    /// Drop everything that belongs to a track, for the next one: the
    /// static meshes, the decals, and the track and ground maps (back to
    /// their stand-ins: no rubber, level open ground). The sky, the surface
    /// textures and the meshes from `add_mesh` stay. Waits for nothing:
    /// the meshes' and the maps' GPU memory is freed once the frames in
    /// flight are done with it, and those frames keep their own copy of the
    /// descriptors (`publish_srvs`).
    pub fn clear_track(&mut self) -> Result<()> {
        for gpu in std::mem::take(&mut self.statics).gpu {
            self.retire(gpu);
        }
        self.clear_decals();
        self.stand_in_track_maps();
        self.surfaces.detail_params[1] = 0.0;
        self.surfaces.detail_params[2] = 0.0;
        self.ground_map = None;
        self.ground_level = 0.0;
        self.release_retired();
        Ok(())
    }

    /// Puts the ground plane beyond every mesh (grass to the haze) at `z`
    /// [m] instead of z = 0: under a track's measured far land, whose
    /// valleys lie below the track's own frame (APE-130). `clear_track`
    /// puts it back.
    pub fn set_ground_level(&mut self, z: f64) {
        self.ground_level = z;
    }

    /// What the renderer holds for the scene, to check that replacing a
    /// track or a car leaves nothing behind.
    pub fn resources(&self) -> Resources {
        // Each buffer once: the meshes packed together share one.
        let buffers = |meshes: &mut dyn Iterator<Item = &GpuMesh>| -> (usize, u64) {
            let mut seen = std::collections::HashSet::new();
            let bytes = meshes
                .filter(|m| seen.insert(m._buffer.as_raw() as usize))
                // SAFETY: reading the description of a buffer we own.
                .map(|m| unsafe { m._buffer.GetDesc() }.Width)
                .sum();
            (seen.len(), bytes)
        };
        let (static_buffers, static_bytes) = buffers(&mut self.statics.gpu.iter());
        let (_, mesh_bytes) = buffers(&mut self.meshes.iter().flatten());
        let map_texels = [&self._track_map, &self._ground_map]
            .into_iter()
            .flatten()
            .map(|t| {
                // SAFETY: as above.
                let d = unsafe { t.GetDesc() };
                d.Width * u64::from(d.Height)
            })
            .sum();
        Resources {
            static_meshes: self.statics.len(),
            static_buffers,
            static_bytes,
            meshes: self.meshes.len() - self.free_meshes.len(),
            mesh_slots: self.meshes.len(),
            mesh_bytes,
            map_texels,
            decals: self.decals.ring.len(),
        }
    }

    /// Video memory this process uses on the GPU's own (local) memory
    /// [bytes], as the driver counts it; None where DXGI cannot tell.
    pub fn video_memory(&self) -> Option<u64> {
        let adapter = self.adapter.as_ref()?;
        let mut info = DXGI_QUERY_VIDEO_MEMORY_INFO::default();
        // SAFETY: an out-parameter on the stack.
        unsafe { adapter.QueryVideoMemoryInfo(0, DXGI_MEMORY_SEGMENT_GROUP_LOCAL, &mut info) }.ok()?;
        Some(info.CurrentUsage)
    }

    /// The GPU's name as DXGI describes it (e.g. "NVIDIA GeForce RTX
    /// 4080"); None where DXGI cannot tell.
    pub fn adapter_name(&self) -> Option<String> {
        let adapter = self.adapter.as_ref()?;
        // SAFETY: a plain query on an adapter we hold, into a local.
        let desc = unsafe { adapter.GetDesc1() }.ok()?;
        Some(String::from_utf16_lossy(&desc.Description).trim_end_matches('\0').trim().to_string())
    }

    /// Frames presented so far.
    pub fn frames(&self) -> u64 {
        self.frames
    }

    /// Back buffer size in pixels.
    pub fn size(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    /// Capture the next rendered frame; collect it with `take_screenshot`.
    /// That frame is copied but not presented: a screenshot is often drawn
    /// from another camera (`drive preview --shots` orbits the car), and
    /// shown for a refresh it made the car jump on screen (APE-95). The
    /// window keeps the last frame shown until the next `render`.
    pub fn request_screenshot(&mut self) {
        self.screenshot_requested = true;
    }

    /// Capture the next rendered frame as a video frame (`drive preview
    /// --video`, APE-352); collect it with `take_screenshot`. Unlike a
    /// screenshot the frame is presented and the next one goes on from
    /// it (the reflections' history), so a run of captures is the view
    /// as shown. Its GPU time is counted apart, with the copy.
    pub fn request_capture(&mut self) {
        self.screenshot_requested = true;
        self.capture_shown = true;
    }

    /// The frame captured after `request_screenshot`, once it has been
    /// rendered (waits for the GPU to finish it).
    pub fn take_screenshot(&mut self) -> Result<Option<Screenshot>> {
        let Some(rb) = self.readback.take() else { return Ok(None) };
        self.wait_for(rb.fence)?;
        let fp = rb.layout.Footprint;
        let (w, h, pitch) = (fp.Width as usize, fp.Height as usize, fp.RowPitch as usize);
        let mut rgba = vec![0u8; w * h * 4];
        // SAFETY: the buffer is a readback buffer of at least
        // offset + pitch * h bytes (from GetCopyableFootprints), and the GPU
        // has finished writing it (fence above).
        unsafe {
            let mut ptr: *mut c_void = std::ptr::null_mut();
            rb.buffer.Map(0, None, Some(&mut ptr))?;
            if ptr.is_null() {
                return Err(Error::new(HRESULT(-1), "Map returned null"));
            }
            let base = (ptr as *const u8).add(rb.layout.Offset as usize);
            for y in 0..h {
                let src = std::slice::from_raw_parts(base.add(y * pitch), w * 4);
                rgba[y * w * 4..(y + 1) * w * 4].copy_from_slice(src);
            }
            rb.buffer.Unmap(0, None);
        }
        // Read: the next shot copies into it.
        self.spare_readback = Some(rb.buffer);
        for px in rgba.as_chunks_mut::<4>().0 {
            px[3] = 255;
        }
        Ok(Some(Screenshot { width: w as u32, height: h as u32, rgba }))
    }

    /// Adapt to a new client size. A zero size (minimised) is ignored.
    pub fn resize(&mut self, width: u32, height: u32) -> Result<()> {
        if width == 0 || height == 0 || (width, height) == (self.width, self.height) {
            return Ok(());
        }
        self.wait_idle()?;
        self.back_buffers.clear();
        self.targets = None;
        // A pending screenshot readback is kept: it is its own buffer, not
        // tied to the swapchain, and `wait_idle` above finished its copy.
        // Dropping it lost that shot and left the caller waiting for a
        // frame that never came (`drive preview --shots` skipped the rest).
        // SAFETY: no outstanding references to the old buffers remain.
        unsafe {
            self.swap_chain.ResizeBuffers(FRAME_COUNT as u32, width, height, BACKBUFFER_FORMAT, SWAPCHAIN_FLAGS)?;
        }
        self.width = width;
        self.height = height;
        self.create_size_dependent()
    }

    fn rtv(&self, slot: usize) -> D3D12_CPU_DESCRIPTOR_HANDLE {
        // SAFETY: reading the start handle of a heap we own.
        let start = unsafe { self.rtv_heap.GetCPUDescriptorHandleForHeapStart() };
        D3D12_CPU_DESCRIPTOR_HANDLE { ptr: start.ptr + slot * self.rtv_size }
    }

    /// Depth-stencil view `slot`: 0 is the scene's, 1.. the shadow cascades'.
    fn dsv(&self, slot: usize) -> D3D12_CPU_DESCRIPTOR_HANDLE {
        // SAFETY: reading the start handle and increment of a heap we own.
        let (start, size) = unsafe {
            (
                self.dsv_heap.GetCPUDescriptorHandleForHeapStart(),
                self.device.GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_DSV) as usize,
            )
        };
        D3D12_CPU_DESCRIPTOR_HANDLE { ptr: start.ptr + slot * size }
    }

    /// This frame slot's constants: the shadow cascades, the sun and sky,
    /// the surface detail (the ground map relative to the camera), the
    /// weather.
    fn write_frame_constants(&self, idx: usize, cascades: &[Cascade; CASCADES], camera: Vec3, effects: &Effects, visor_drops: u32) -> Result<()> {
        let on = |b: bool| if b { 1.0 } else { 0.0 };
        let mut surfaces = self.surfaces;
        if let Some((origin, extent)) = self.ground_map {
            surfaces.ground_params =
                [(camera.x - origin[0]) as f32, (camera.y - origin[1]) as f32, (1.0 / extent[0]) as f32, (1.0 / extent[1]) as f32];
        }
        let c = FrameConstants {
            shadow_proj: cascades.map(|c| c.view_proj),
            // w: the car's cascade's reach up the sun (beyond it its receivers
            // look in the next).
            shadow_params: cascades.map(|c| [c.texel as f32, c.depth_per_metre as f32, 1.0 / self.shadow_size as f32, if c.reach.is_finite() { c.reach as f32 } else { 0.0 }]),
            flags: [on(self.shadow.is_some()), on(self.ambient_occlusion), (ENV_MIPS - 1) as f32, self.exposure() as f32],
            lighting: self.lighting,
            surfaces,
            atmosphere: self.atmosphere.at(camera, self.sky.clouds.offset),
            effects: EffectConstants::new(effects, camera, visor_drops, self.grade),
        };
        let bytes = as_bytes(std::slice::from_ref(&c));
        let offset = idx * FRAME_CONSTANTS_STRIDE as usize;
        // SAFETY: the buffer holds FRAME_COUNT slots of FRAME_CONSTANTS_STRIDE
        // bytes and the constants fit in one (asserted at compile time); the GPU is done
        // with this slot (its frame fence was waited on before this call).
        unsafe {
            let mut ptr: *mut c_void = std::ptr::null_mut();
            self.frame_constants.Map(0, Some(&D3D12_RANGE::default()), Some(&mut ptr))?;
            if ptr.is_null() {
                return Err(Error::new(HRESULT(-1), "Map returned null"));
            }
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), (ptr as *mut u8).add(offset), bytes.len());
            self.frame_constants.Unmap(0, None);
        }
        Ok(())
    }

    /// Add up the timestamps this frame slot's previous frame left (its
    /// fence has been waited on).
    fn collect_gpu_times(&mut self, idx: usize) -> Result<()> {
        let Some(t) = &mut self.timer else { return Ok(()) };
        if !std::mem::take(&mut t.pending[idx]) {
            return Ok(());
        }
        let first = idx * TIMESTAMPS as usize;
        let range = D3D12_RANGE { Begin: first * 8, End: (first + TIMESTAMPS as usize) * 8 };
        let mut ticks = [0u64; TIMESTAMPS as usize];
        // SAFETY: the readback buffer holds FRAME_COUNT * TIMESTAMPS u64s;
        // this slot's were resolved by a frame whose fence has completed.
        unsafe {
            let mut ptr: *mut c_void = std::ptr::null_mut();
            t.readback.Map(0, Some(&range), Some(&mut ptr))?;
            if ptr.is_null() {
                return Err(Error::new(HRESULT(-1), "Map returned null"));
            }
            std::ptr::copy_nonoverlapping((ptr as *const u64).add(first), ticks.as_mut_ptr(), ticks.len());
            t.readback.Unmap(0, Some(&D3D12_RANGE::default()));
        }
        let f = t.frequency as f64;
        // The shadow pass's cascades: from the start, through the ticks
        // after each but the last, to the end of the pass.
        let mut cascade_ticks = [0u64; CASCADES + 1];
        cascade_ticks[0] = ticks[0];
        cascade_ticks[1..CASCADES].copy_from_slice(&ticks[SPANS + 1..]);
        cascade_ticks[CASCADES] = ticks[1];
        if f > 0.0 && ticks[..=SPANS].windows(2).all(|w| w[0] <= w[1]) {
            let spans: [f64; SPANS] = std::array::from_fn(|k| (ticks[k + 1] - ticks[k]) as f64 / f);
            let cascades = if t.with_shadows[idx] && cascade_ticks.windows(2).all(|w| w[0] <= w[1]) {
                Some(std::array::from_fn(|k| (cascade_ticks[k + 1] - cascade_ticks[k]) as f64 / f))
            } else {
                None
            };
            t.stats.add(t.screenshot[idx], spans, t.with_shadows[idx], cascades);
        }
        let p = &mut t.scene;
        if !t.screenshot[idx] && f > 0.0 {
            let views = std::mem::take(&mut p.views[idx]);
            let mut seconds = [0.0; SCENE_GROUPS.len()];
            let mut pixels = [0u64; SCENE_GROUPS.len()];
            let mut stamps = [0u64; PROFILED_VIEWS * GROUP_STAMPS];
            let mut statistics = [D3D12_QUERY_DATA_PIPELINE_STATISTICS::default(); PROFILED_VIEWS * SCENE_GROUPS.len()];
            let first_stamp = SceneProfiler::stamp(idx, 0, 0) as usize;
            let first_statistic = SceneProfiler::statistic(idx, 0, 0) as usize;
            // SAFETY: the readback buffers hold every slot's queries
            // (`create_scene_profiler`); this slot's were resolved by a
            // frame whose fence has completed.
            unsafe {
                let mut ptr: *mut c_void = std::ptr::null_mut();
                let range = D3D12_RANGE { Begin: first_stamp * 8, End: (first_stamp + stamps.len()) * 8 };
                p.stamp_readback.Map(0, Some(&range), Some(&mut ptr))?;
                if ptr.is_null() {
                    return Err(Error::new(HRESULT(-1), "Map returned null"));
                }
                std::ptr::copy_nonoverlapping((ptr as *const u64).add(first_stamp), stamps.as_mut_ptr(), stamps.len());
                p.stamp_readback.Unmap(0, Some(&D3D12_RANGE::default()));
                if let Some((_, readback)) = &p.statistics {
                    let size = size_of::<D3D12_QUERY_DATA_PIPELINE_STATISTICS>();
                    let range = D3D12_RANGE { Begin: first_statistic * size, End: (first_statistic + statistics.len()) * size };
                    readback.Map(0, Some(&range), Some(&mut ptr))?;
                    if ptr.is_null() {
                        return Err(Error::new(HRESULT(-1), "Map returned null"));
                    }
                    std::ptr::copy_nonoverlapping(
                        (ptr as *const D3D12_QUERY_DATA_PIPELINE_STATISTICS).add(first_statistic),
                        statistics.as_mut_ptr(),
                        statistics.len(),
                    );
                    readback.Unmap(0, Some(&D3D12_RANGE::default()));
                }
            }
            let mut ok = views > 0;
            for v in 0..views {
                let s = &stamps[v * GROUP_STAMPS..(v + 1) * GROUP_STAMPS];
                ok &= s.windows(2).all(|w| w[0] <= w[1]);
                for k in 0..SCENE_GROUPS.len() {
                    seconds[k] += s[k + 1].wrapping_sub(s[k]) as f64 / f;
                    pixels[k] += statistics[v * SCENE_GROUPS.len() + k].PSInvocations;
                }
            }
            if ok {
                p.stats.add(seconds, pixels);
            }
        }
        Ok(())
    }

    fn create_size_dependent(&mut self) -> Result<()> {
        let rtv_desc = |format| D3D12_RENDER_TARGET_VIEW_DESC { Format: format, ViewDimension: D3D12_RTV_DIMENSION_TEXTURE2D, ..Default::default() };
        // SAFETY: descriptor writes into heaps we own (the GPU is idle: at
        // creation, or after `resize` waited); resources created here.
        unsafe {
            for i in 0..FRAME_COUNT {
                let buffer: ID3D12Resource = self.swap_chain.GetBuffer(i as u32)?;
                self.device.CreateRenderTargetView(&buffer, Some(&rtv_desc(RTV_FORMAT)), self.rtv(i));
                self.device.CreateRenderTargetView(&buffer, Some(&rtv_desc(OUTPUT_FORMAT)), self.rtv(FRAME_COUNT + i));
                self.back_buffers.push(buffer);
            }

            let texture = |format, samples, flags, state, clear: &D3D12_CLEAR_VALUE| -> Result<ID3D12Resource> {
                let heap = D3D12_HEAP_PROPERTIES { Type: D3D12_HEAP_TYPE_DEFAULT, ..Default::default() };
                let desc = D3D12_RESOURCE_DESC {
                    Dimension: D3D12_RESOURCE_DIMENSION_TEXTURE2D,
                    Width: u64::from(self.width),
                    Height: self.height,
                    DepthOrArraySize: 1,
                    MipLevels: 1,
                    Format: format,
                    SampleDesc: DXGI_SAMPLE_DESC { Count: samples, Quality: 0 },
                    Flags: flags,
                    ..Default::default()
                };
                let mut r: Option<ID3D12Resource> = None;
                self.device.CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &desc, state, Some(clear), &mut r)?;
                r.ok_or_else(Error::empty)
            };

            let depth_clear = D3D12_CLEAR_VALUE {
                Format: DEPTH_FORMAT,
                Anonymous: D3D12_CLEAR_VALUE_0 { DepthStencil: D3D12_DEPTH_STENCIL_VALUE { Depth: 0.0, Stencil: 0 } },
            };
            let ms = self.samples > 1;
            let depth = texture(
                DEPTH_TYPELESS,
                self.samples,
                D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL,
                D3D12_RESOURCE_STATE_DEPTH_WRITE,
                &depth_clear,
            )?;
            let dsv_desc = D3D12_DEPTH_STENCIL_VIEW_DESC {
                Format: DEPTH_FORMAT,
                ViewDimension: if ms { D3D12_DSV_DIMENSION_TEXTURE2DMS } else { D3D12_DSV_DIMENSION_TEXTURE2D },
                ..Default::default()
            };
            self.device.CreateDepthStencilView(&depth, Some(&dsv_desc), self.dsv_heap.GetCPUDescriptorHandleForHeapStart());
            // Read-only: the effects test against it while reading it.
            let read_only = D3D12_DEPTH_STENCIL_VIEW_DESC { Flags: D3D12_DSV_FLAG_READ_ONLY_DEPTH, ..dsv_desc };
            self.device.CreateDepthStencilView(&depth, Some(&read_only), self.dsv(DSV_SCENE_READ));

            let clear = |format| D3D12_CLEAR_VALUE { Format: format, Anonymous: D3D12_CLEAR_VALUE_0 { Color: BLACK } };
            let rt = D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET;
            let hdr = texture(HDR_FORMAT, self.samples, rt, D3D12_RESOURCE_STATE_RENDER_TARGET, &clear(HDR_FORMAT))?;
            // The smaller render targets: the AO and its depth at half
            // resolution, the reflections (`ssr_size`).
            let target = |format: DXGI_FORMAT, mips: u16, (w, h): (u32, u32)| -> Result<ID3D12Resource> {
                let heap = D3D12_HEAP_PROPERTIES { Type: D3D12_HEAP_TYPE_DEFAULT, ..Default::default() };
                let desc = D3D12_RESOURCE_DESC {
                    Dimension: D3D12_RESOURCE_DIMENSION_TEXTURE2D,
                    Width: u64::from(w),
                    Height: h,
                    DepthOrArraySize: 1,
                    MipLevels: mips,
                    Format: format,
                    SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
                    Flags: rt,
                    ..Default::default()
                };
                let mut r: Option<ID3D12Resource> = None;
                self.device.CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &desc, D3D12_RESOURCE_STATE_RENDER_TARGET, Some(&clear(format)), &mut r)?;
                r.ok_or_else(Error::empty)
            };
            let half = ao_size(self.width, self.height);
            let half_target = |format: DXGI_FORMAT, mips: u16| target(format, mips, half);
            let ao = half_target(AO_FORMAT, 1)?;
            let mips = ao_depth_mips(self.width, self.height);
            let ao_depth = half_target(AO_DEPTH_FORMAT, mips)?;
            let ssr = target(SSR_FORMAT, 1, ssr_size(self.width, self.height))?;
            let ssr_b = target(SSR_FORMAT, 1, ssr_size(self.width, self.height))?;
            let ssr_raw = target(SSR_FORMAT, 1, ssr_size(self.width, self.height))?;
            let hdr_rtv = D3D12_RENDER_TARGET_VIEW_DESC {
                Format: HDR_FORMAT,
                ViewDimension: if ms { D3D12_RTV_DIMENSION_TEXTURE2DMS } else { D3D12_RTV_DIMENSION_TEXTURE2D },
                ..Default::default()
            };
            self.device.CreateRenderTargetView(&hdr, Some(&hdr_rtv), self.rtv(HDR_RTV));
            self.device.CreateRenderTargetView(&ao, Some(&rtv_desc(AO_FORMAT)), self.rtv(AO_RTV));
            self.device.CreateRenderTargetView(&ao_depth, Some(&rtv_desc(AO_DEPTH_FORMAT)), self.rtv(AO_DEPTH_RTV));
            for mip in 1..u32::from(mips) {
                let desc = D3D12_RENDER_TARGET_VIEW_DESC {
                    Anonymous: D3D12_RENDER_TARGET_VIEW_DESC_0 { Texture2D: D3D12_TEX2D_RTV { MipSlice: mip, PlaneSlice: 0 } },
                    ..rtv_desc(AO_DEPTH_FORMAT)
                };
                self.device.CreateRenderTargetView(&ao_depth, Some(&desc), self.rtv(AO_DEPTH_MIP_RTV + mip as usize - 1));
            }
            self.device.CreateRenderTargetView(&ssr, Some(&rtv_desc(SSR_FORMAT)), self.rtv(SSR_RTV));
            self.device.CreateRenderTargetView(&ssr_raw, Some(&rtv_desc(SSR_FORMAT)), self.rtv(SSR_RAW_RTV));
            self.device.CreateRenderTargetView(&ssr_b, Some(&rtv_desc(SSR_FORMAT)), self.rtv(SSR_B_RTV));

            let srv_mips = |format, ms: bool, mips: u16| D3D12_SHADER_RESOURCE_VIEW_DESC {
                Format: format,
                ViewDimension: if ms { D3D12_SRV_DIMENSION_TEXTURE2DMS } else { D3D12_SRV_DIMENSION_TEXTURE2D },
                Shader4ComponentMapping: D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
                Anonymous: D3D12_SHADER_RESOURCE_VIEW_DESC_0 { Texture2D: D3D12_TEX2D_SRV { MipLevels: u32::from(mips), ..Default::default() } },
            };
            let srv = |format, ms: bool| srv_mips(format, ms, 1);
            self.device.CreateShaderResourceView(&hdr, Some(&srv(HDR_FORMAT, ms)), self.srv(SRV_HDR));
            self.device.CreateShaderResourceView(&depth, Some(&srv(DEPTH_SRV_FORMAT, ms)), self.srv(SRV_DEPTH));
            self.device.CreateShaderResourceView(&ao, Some(&srv(AO_FORMAT, false)), self.srv(SRV_AO));
            self.device.CreateShaderResourceView(&ao_depth, Some(&srv_mips(AO_DEPTH_FORMAT, false, mips)), self.srv(SRV_AO_DEPTH));
            self.device.CreateShaderResourceView(&ssr, Some(&srv(SSR_FORMAT, false)), self.srv(SRV_SSR));
            self.device.CreateShaderResourceView(&ssr_raw, Some(&srv(SSR_FORMAT, false)), self.srv(SRV_SSR_RAW));
            self.device.CreateShaderResourceView(&ssr_b, Some(&srv(SSR_FORMAT, false)), self.srv(SRV_SSR_B));
            self.targets = Some(Targets { hdr, depth, ao, ao_depth, ssr, ssr_b, ssr_raw });
            // New targets hold no last frame.
            self.ssr_history.valid = false;
        }
        Ok(())
    }

    fn wait_for(&self, value: u64) -> Result<()> {
        // SAFETY: fence and event are owned by self.
        unsafe {
            if self.fence.GetCompletedValue() < value {
                self.fence.SetEventOnCompletion(value, self.fence_event)?;
                WaitForSingleObject(self.fence_event, INFINITE);
            }
        }
        Ok(())
    }

    fn wait_idle(&mut self) -> Result<()> {
        self.fence_value += 1;
        // SAFETY: signalling our own fence on our own queue.
        unsafe { self.queue.Signal(&self.fence, self.fence_value)? };
        self.wait_for(self.fence_value)
    }

    /// Write the scene's particles into this frame's upload buffer, relative
    /// to the camera and sorted far to near (they blend over each other).
    /// Returns how many.
    fn write_particles(&mut self, idx: usize, scene: &Scene) -> Result<u32> {
        let cam = scene.camera.position;
        // Into the lists kept for it: no allocation (APE-326).
        let v = &mut self.particle_order;
        v.clear();
        v.extend(scene.effects.particles.iter().filter(|p| p.opacity > 0.0 && p.radius > 0.0).take(MAX_PARTICLES).map(|p| {
            let r = p.position - cam;
            let i = ParticleInstance {
                pos_radius: [r.x as f32, r.y as f32, r.z as f32, p.radius],
                params: [p.opacity, p.kind.id() as f32, p.seed, 0.0],
                velocity: [p.velocity.x as f32, p.velocity.y as f32, p.velocity.z as f32, 0.0],
                glow: [p.glow[0], p.glow[1], p.glow[2], 0.0],
            };
            (r.length_squared(), i)
        }));
        if v.is_empty() {
            return Ok(0);
        }
        v.sort_unstable_by(|a, b| b.0.total_cmp(&a.0));
        let instances = &mut self.particle_instances;
        instances.clear();
        instances.extend(v.iter().map(|&(_, i)| i));
        let bytes = as_bytes(instances);
        // SAFETY: the buffer holds MAX_PARTICLES instances and `instances`
        // at most that many; the GPU finished with this frame slot's buffer
        // (its fence was waited on before this call).
        unsafe {
            let buffer = &self.particle_buffers[idx];
            let mut ptr: *mut c_void = std::ptr::null_mut();
            buffer.Map(0, Some(&D3D12_RANGE::default()), Some(&mut ptr))?;
            if ptr.is_null() {
                return Err(Error::new(HRESULT(-1), "Map returned null"));
            }
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), ptr as *mut u8, bytes.len());
            buffer.Unmap(0, None);
        }
        Ok(instances.len() as u32)
    }

    /// Work out the drops on the visor (`effects::visor_drops`) into this
    /// frame's upload buffer when the scene is seen through one in the
    /// rain. Returns how many.
    fn write_visor_drops(&mut self, idx: usize, scene: &Scene) -> Result<u32> {
        let e = &scene.effects;
        self.visor_drops.clear();
        if e.visor {
            let rain = f64::from(e.weather.rain.clamp(0.0, 1.0));
            visor_drops(self.width, self.height, e.time, rain, e.camera_velocity.length(), &mut self.visor_drops);
        }
        if self.visor_drops.is_empty() {
            return Ok(0);
        }
        let bytes = as_bytes(&self.visor_drops);
        // SAFETY: the buffer holds MAX_VISOR_CELLS drops and `visor_drops`
        // gives at most that many; the GPU finished with this frame slot's
        // buffer (its fence was waited on before this call).
        unsafe {
            let buffer = &self.visor_buffers[idx];
            let mut ptr: *mut c_void = std::ptr::null_mut();
            buffer.Map(0, Some(&D3D12_RANGE::default()), Some(&mut ptr))?;
            if ptr.is_null() {
                return Err(Error::new(HRESULT(-1), "Map returned null"));
            }
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), ptr as *mut u8, bytes.len());
            buffer.Unmap(0, None);
        }
        Ok(self.visor_drops.len() as u32)
    }

    /// Write the overlay's rectangles and shaped quads, in the order they
    /// were added, into this frame's upload buffer as clip-space triangles.
    /// Returns the vertex count.
    fn write_overlay(&mut self, idx: usize, scene: &Scene) -> Result<u32> {
        let (rects, quads) = (scene.overlay.rects(), scene.overlay.quads());
        if rects.is_empty() && quads.is_empty() {
            return Ok(0);
        }
        let (sx, sy) = (2.0 / self.width as f32, 2.0 / self.height as f32);
        let clip = |p: [f32; 2]| [p[0] * sx - 1.0, 1.0 - p[1] * sy];
        // Into the list kept for it: no allocation (APE-326).
        let v = &mut self.overlay_vertices;
        v.clear();
        let quad = |v: &mut Vec<OverlayVertex>, q: &crate::OverlayQuad| {
            let p = |i: usize| OverlayVertex { pos: clip(q.corners[i]), color: q.colors[i], local: q.local[i], shape: q.params, kind: q.kind as u32 };
            v.extend([p(0), p(1), p(2), p(0), p(2), p(3)]);
        };
        let mut next_quad = 0;
        for (i, r) in rects.iter().enumerate() {
            while next_quad < quads.len() && quads[next_quad].after <= i {
                quad(v, &quads[next_quad]);
                next_quad += 1;
            }
            let (x0, x1) = (r.x * sx - 1.0, (r.x + r.w) * sx - 1.0);
            let (y0, y1) = (1.0 - r.y * sy, 1.0 - (r.y + r.h) * sy);
            let c = r.color;
            let p = |x, y| OverlayVertex { pos: [x, y], color: c, local: [0.0; 2], shape: [0.0; 4], kind: crate::ShapeKind::Solid as u32 };
            v.extend([p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y0), p(x1, y1), p(x0, y1)]);
        }
        for q in &quads[next_quad..] {
            quad(v, q);
        }
        v.truncate(MAX_OVERLAY_RECTS * 6);
        let bytes = as_bytes(v);
        // SAFETY: the buffer holds MAX_OVERLAY_RECTS * 6 vertices and `v` at
        // most that many; the GPU finished with this frame's buffer (the
        // frame fence was waited on before this call).
        unsafe {
            let buffer = &self.overlay_buffers[idx];
            let mut ptr: *mut c_void = std::ptr::null_mut();
            buffer.Map(0, Some(&D3D12_RANGE::default()), Some(&mut ptr))?;
            if ptr.is_null() {
                return Err(Error::new(HRESULT(-1), "Map returned null"));
            }
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), ptr as *mut u8, bytes.len());
            buffer.Unmap(0, None);
        }
        Ok(v.len() as u32)
    }

    /// Block until the swapchain wants a new frame. Call this *before*
    /// sampling the state to draw, so the frame shows the newest state
    /// rather than one sampled a refresh earlier (`render` calls it itself
    /// if you have not). This is what keeps latency at one frame instead of
    /// a queue of stale ones.
    pub fn wait_for_frame(&mut self) {
        if !self.frame_ready {
            // SAFETY: waiting on a handle owned by self.
            unsafe { WaitForSingleObjectEx(self.latency_waitable, 1000, true) };
            self.frame_ready = true;
        }
    }

    /// The swapchain's present count after the last `render` (the id DXGI's
    /// frame statistics report for that frame).
    pub fn last_present_id(&self) -> Option<u32> {
        // SAFETY: plain query on a swapchain owned by self.
        unsafe { self.swap_chain.GetLastPresentCount() }.ok()
    }

    /// When the latest displayed frame hit the screen. None while DXGI has
    /// no statistics (some composed windowed modes, or right after a mode
    /// change).
    pub fn present_timing(&self) -> Option<PresentTiming> {
        let mut stats = DXGI_FRAME_STATISTICS::default();
        // SAFETY: out-parameters are locals.
        unsafe {
            self.swap_chain.GetFrameStatistics(&mut stats).ok()?;
            let (mut now, mut freq) = (0i64, 0i64);
            QueryPerformanceCounter(&mut now).ok()?;
            QueryPerformanceFrequency(&mut freq).ok()?;
            let ticks = now.checked_sub(stats.SyncQPCTime)?;
            if stats.SyncQPCTime == 0 || ticks < 0 || freq <= 0 {
                return None;
            }
            let ns = i128::from(ticks) * 1_000_000_000 / i128::from(freq);
            Some(PresentTiming {
                present_count: stats.PresentCount,
                sync_refresh_count: stats.SyncRefreshCount,
                displayed_ago: std::time::Duration::from_nanos(u64::try_from(ns).ok()?),
            })
        }
    }

    pub fn render(&mut self, scene: &Scene) -> Result<()> {
        self.wait_for_frame();
        self.frame_ready = false;
        // SAFETY: command recording and submission on objects owned by self;
        // root constants point at a local that outlives the call.
        unsafe {
            let idx = self.swap_chain.GetCurrentBackBufferIndex() as usize;
            {
                apex_core::profile_scope!("gpu frame fence");
                self.wait_for(self.frame_fence[idx])?;
            }
            apex_core::profile_scope!("record");
            self.release_retired();
            // The SRV table as changed since the last frame (a new sky, a
            // track's maps), into a copy no frame in flight reads.
            self.publish_srvs()?;
            self.collect_gpu_times(idx)?;
            self.collect_luminance(idx)?;
            let overlay_vertices = self.write_overlay(idx, scene)?;
            let particle_count = self.write_particles(idx, scene)?;
            let visor = self.write_visor_drops(idx, scene)?;
            let focus = scene.shadow_focus.unwrap_or(scene.camera.position);
            let cascades = Cascade::fit(focus, scene.camera.position, self.sky.sun, self.shadow_size);
            self.write_frame_constants(idx, &cascades, scene.camera.position, &scene.effects, visor)?;
            let decal_quads = self.decals.sync(idx)?;
            // What this frame wrote into upload buffers (APE-320).
            let uploaded = size_of::<FrameConstants>() as u64
                + u64::from(overlay_vertices) * size_of::<OverlayVertex>() as u64
                + u64::from(particle_count) * size_of::<ParticleInstance>() as u64
                + u64::from(visor) * size_of::<[f32; 4]>() as u64
                + decal_quads * size_of::<[DecalVertex; 4]>() as u64;

            let fresh = std::mem::take(&mut self.fresh_textures);
            let alloc = &self.allocators[idx];
            alloc.Reset()?;
            let list = &self.list;
            list.Reset(alloc, &self.view_psos.boxes)?;
            // New textures, out of the common state they were copied in
            // (once: they rest in this state from now on).
            if !fresh.is_empty() {
                let barriers: Vec<_> =
                    fresh.iter().map(|t| transition(t, D3D12_RESOURCE_STATE_COMMON, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE)).collect();
                list.ResourceBarrier(&barriers);
            }
            list.SetGraphicsRootSignature(&self.root_signature);
            list.SetDescriptorHeaps(&[Some(self.srv_heap.clone())]);
            let frame_slot = self.frame_constants.GetGPUVirtualAddress() + idx as u64 * FRAME_CONSTANTS_STRIDE;
            list.SetGraphicsRootConstantBufferView(1, frame_slot);
            list.SetGraphicsRootDescriptorTable(2, self.srv_table());
            list.SetGraphicsRootShaderResourceView(3, self.visor_buffers[idx].GetGPUVirtualAddress());
            let timestamp = |k: u32| {
                if let Some(t) = &self.timer {
                    list.EndQuery(&t.heap, D3D12_QUERY_TYPE_TIMESTAMP, idx as u32 * TIMESTAMPS + k);
                }
            };
            timestamp(0);

            let back = &self.back_buffers[idx];
            let targets = self.targets.as_ref().ok_or_else(Error::empty)?;
            let scene_rtv = self.rtv(HDR_RTV);
            let dsv = self.dsv(0);
            list.OMSetRenderTargets(1, Some(&scene_rtv), false, Some(&dsv));
            list.ClearRenderTargetView(scene_rtv, &BLACK, None);
            list.ClearDepthStencilView(dsv, D3D12_CLEAR_FLAG_DEPTH, 0.0, 0, None);
            list.IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);

            let cam = scene.camera;
            let paved = if scene.paved_ground { 1.0 } else { 0.0 };
            // Modulo 1000 m: every pattern the shaders draw from world
            // coordinates repeats over a divisor of 200 m, so nothing
            // jumps when this wraps.
            let camera = [cam.position.x.rem_euclid(1000.0) as f32, cam.position.y.rem_euclid(1000.0) as f32, cam.position.z as f32, paved];
            // Geometry draws and their triangles, counted for `draw_stats`.
            let (draws, triangles) = (Cell::new(0u64), Cell::new(0u64));
            let draw = |c: &DrawConstants, index_count: u32, first_index: u32, base_vertex: i32| {
                list.SetGraphicsRoot32BitConstants(0, ROOT_CONSTANT_COUNT, c as *const DrawConstants as *const c_void, 0);
                list.DrawIndexedInstanced(index_count, 1, first_index, base_vertex, 0);
                draws.set(draws.get() + 1);
                triangles.set(triangles.get() + u64::from(index_count / 3));
            };
            // Ground: an 80 km quad under the camera (out to where the haze
            // has all but hidden it), just below the z = 0 plane (or the
            // level set for the far land) so terrain-level track geometry
            // draws over it cleanly.
            let half = 40_000.0f32;
            let mut ground = [0.0f32; 16];
            ground[0] = half;
            ground[5] = half;
            ground[10] = 1.0;
            ground[11] = (self.ground_level - cam.position.z - 0.05) as f32;
            ground[15] = 1.0;
            let ground = ObjectConstants::new(ground, &Material::default(), [1.0; 4]);
            // The frame's lists, refilled in place (APE-326); back into
            // `self` at the end of the frame.
            let mut lists = std::mem::take(&mut self.lists);
            // Boxes' constants once per frame, shared by every view and the
            // shadow pass, with world bounding spheres (for culling shadow
            // casters per cascade).
            lists.boxes.clear();
            lists.boxes.extend(scene.boxes.iter().map(|b| BoxDraw {
                constants: ObjectConstants::new(box_world(b, cam.position), &Material::matte(b.color), normal_scale(b.size)),
                centre: b.center,
                radius: 0.5 * b.size.length(),
            }));
            // Static meshes in their distance range, the ground's shadow
            // casters apart (never seen). Their constants are made as they
            // are drawn: only the translation moves.
            let statics = &self.statics;
            lists.in_range.clear();
            lists.ground_casters.clear();
            for (i, (&origin, range)) in statics.origin.iter().zip(&statics.draw_range).enumerate() {
                // From the origin, which every level of a patch shares (not
                // the mesh's own bounding sphere: APE-102).
                if !in_draw_range(origin, range.map(|d| d * self.detail_distance), cam.position) {
                    continue;
                }
                match statics.role[i] {
                    StaticRole::ShadowOnly => lists.ground_casters.push(i as u32),
                    _ => lists.in_range.push(i as u32),
                }
            }
            let decal_count = self.decals.count();
            let decal_constants = self
                .decals
                .origin
                .map(|o| ObjectConstants::new(mesh_world(o, cam.position), &Material::default(), [1.0; 4]));
            let decal_vbv = self.decals.vbv(idx);
            // Dynamic meshes: constants, world centre and radius, the opaque
            // ones and the spoke blur discs and glass (drawn see-through)
            // apart.
            lists.instances.clear();
            lists.opaque.clear();
            lists.see_through.clear();
            lists.reserve_instances(scene.meshes.len());
            for i in scene.meshes {
                let Some(gpu) = self.meshes.get(i.mesh.0 as usize).and_then(Option::as_ref) else { continue };
                let world = instance_world(i.position, i.orientation, i.scale, cam.position);
                let s = i.scale;
                let k = lists.instances.len() as u32;
                lists.instances.push(InstanceDraw {
                    mesh: i.mesh.0,
                    constants: ObjectConstants::new(world, &i.material, normal_scale(i.scale)),
                    centre: i.position + i.orientation.rotate(Vec3::new(gpu.center.x * s.x, gpu.center.y * s.y, gpu.center.z * s.z)),
                    radius: gpu.radius * s.x.abs().max(s.y.abs()).max(s.z.abs()),
                    detail: i.material.detail,
                });
                if matches!(i.material.detail, Detail::Spokes | Detail::Glass) {
                    lists.see_through.push(k);
                } else {
                    lists.opaque.push(k);
                }
            }
            // The mirrors' images: the scene from the camera's reflection
            // in each glass that faces it, one above the other.
            lists.mirrors.clear();
            lists.mirrors.extend(scene.effects.mirrors.iter().take(MAX_MIRRORS).enumerate().filter(|(_, m)| m.faces(cam.position)).map(|(k, m)| {
                let (vp, sky) = m.view_projection(cam.position);
                (k as u32, vp, sky)
            }));
            views(scene, self.width, self.height, &mut lists.views);
            let objects = Objects { statics, meshes: &self.meshes, instances: &lists.instances, camera: cam.position };

            // Shadow pass: each cascade's depth seen from the sun, with only
            // the casters that can reach it.
            let mut cascade_counts = [(0u64, 0u64); CASCADES];
            if let Some(sm) = &self.shadow {
                apex_core::profile_scope!("shadow pass");
                list.ResourceBarrier(&[transition(&sm.texture, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_DEPTH_WRITE)]);
                list.SetPipelineState(&sm.pso);
                let size = self.shadow_size;
                list.RSSetViewports(&[D3D12_VIEWPORT { Width: size as f32, Height: size as f32, MaxDepth: 1.0, ..Default::default() }]);
                list.RSSetScissorRects(&[RECT { left: 0, top: 0, right: size as i32, bottom: size as i32 }]);
                for (k, cascade) in cascades.iter().enumerate() {
                    let before = (draws.get(), triangles.get());
                    let shadow_dsv = self.dsv(1 + k);
                    list.OMSetRenderTargets(0, None, false, Some(&shadow_dsv));
                    list.ClearDepthStencilView(shadow_dsv, D3D12_CLEAR_FLAG_DEPTH, 0.0, 0, None);
                    list.IASetVertexBuffers(0, Some(&[self.vbv]));
                    list.IASetIndexBuffer(Some(&self.ibv));
                    for b in &lists.boxes {
                        if cascade.may_cast(b.centre, b.radius) && cascade.resolves(b.radius) {
                            draw(&b.constants.with(cascade.view_proj, camera), CUBE_INDICES, 0, 0);
                        }
                    }
                    let mut bound: Option<*const GpuMesh> = None;
                    let mut cast = |d: Drawn, camera: [f32; 4]| {
                        // Off this cascade, or too small for its texels.
                        let (centre, radius) = objects.sphere(d);
                        if !cascade.may_cast(centre, radius) || !cascade.resolves(radius) {
                            return;
                        }
                        let Some((m, c, _)) = objects.get(d) else { return };
                        let id = m as *const GpuMesh;
                        if bound != Some(id) {
                            list.IASetVertexBuffers(0, Some(&[m.vbv]));
                            list.IASetIndexBuffer(Some(&m.ibv));
                            bound = Some(id);
                        }
                        draw(&c.with(cascade.view_proj, camera), m.index_count, 0, 0);
                    };
                    for &i in &lists.in_range {
                        if statics.cast_shadows[i as usize] && statics.detail[i as usize] != Detail::Leaves {
                            cast(Drawn::Static(i), camera);
                        }
                    }
                    for &k in &lists.opaque {
                        cast(Drawn::Instance(k), camera);
                    }
                    if GROUND_CASCADES.contains(&k) {
                        for &i in &lists.ground_casters {
                            cast(Drawn::Static(i), camera);
                        }
                    }
                    // Leaf cards, cut to their leaves, into the inner
                    // cascades: the outer one's texels (~0.4 m) only make
                    // noise of leaves, and the crowns' cores cast there.
                    // Each card is culled and thinned by its depth in the
                    // vertex shader (`vs_leaves_shadow`), from `camera`:
                    // where leaves blur [m], the lowest receiver
                    // (camera-relative height), -, the casters' reach [m].
                    if k < LEAF_CASCADES {
                        list.SetPipelineState(&sm.leaves_pso);
                        let lowest = focus.z - cam.position.z - GROUND_BELOW;
                        let card_camera = [SHARP_LEAVES as f32, lowest as f32, 0.0, cascade.reach.min(1e6) as f32];
                        for &i in &lists.in_range {
                            if statics.cast_shadows[i as usize] && statics.detail[i as usize] == Detail::Leaves {
                                cast(Drawn::Static(i), card_camera);
                            }
                        }
                        list.SetPipelineState(&sm.pso);
                    }
                    cascade_counts[k] = (draws.get() - before.0, triangles.get() - before.1);
                    if k + 1 < CASCADES {
                        timestamp(SPANS as u32 + 1 + k as u32);
                    }
                }
                list.ResourceBarrier(&[transition(&sm.texture, D3D12_RESOURCE_STATE_DEPTH_WRITE, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE)]);
            }
            timestamp(1);
            if self.shadow.is_none() {
                // Every query resolved is written, used or not.
                for k in 1..CASCADES as u32 {
                    timestamp(SPANS as u32 + k);
                }
            }
            let shadow_counts = (draws.get(), triangles.get());

            // A viewport (and its scissor) at x, y, w x h pixels.
            let set_rect = |x: u32, y: u32, w: u32, h: u32| {
                list.RSSetViewports(&[D3D12_VIEWPORT {
                    TopLeftX: x as f32,
                    TopLeftY: y as f32,
                    Width: w as f32,
                    Height: h as f32,
                    MaxDepth: 1.0,
                    ..Default::default()
                }]);
                list.RSSetScissorRects(&[RECT { left: x as i32, top: y as i32, right: (x + w) as i32, bottom: (y + h) as i32 }]);
            };
            let set_view = |x: u32, w: u32| set_rect(x, 0, w, self.height);
            // Constants for a pass over one view that is not an object's:
            // `world` unprojects its pixels, `base` is its viewport.
            let view_constants = |x: u32, y: u32, w: u32, h: u32, view_proj: Mat4| DrawConstants {
                view_proj,
                world: invert(&view_proj),
                base: [x as f32, y as f32, w as f32, h as f32],
                emissive: [0.0; 4],
                normal_scale: [0.0; 4],
                camera,
                surface: [0.0; 4],
            };
            // A full-screen triangle over that view.
            let full_screen = |x: u32, y: u32, w: u32, h: u32, view_proj: Mat4| {
                let c = view_constants(x, y, w, h, view_proj);
                list.SetGraphicsRoot32BitConstants(0, ROOT_CONSTANT_COUNT, &c as *const DrawConstants as *const c_void, 0);
                list.DrawInstanced(3, 1, 0, 0);
            };
            // Meshes, binding buffers only when the mesh changes (the same
            // mesh drawn many times in a row binds once).
            let draw_meshes = |meshes: &[Drawn], view_proj: Mat4| {
                let mut bound: Option<*const GpuMesh> = None;
                for &d in meshes {
                    let Some((m, c, _)) = objects.get(d) else { continue };
                    let id = m as *const GpuMesh;
                    if bound != Some(id) {
                        list.IASetVertexBuffers(0, Some(&[m.vbv]));
                        list.IASetIndexBuffer(Some(&m.ibv));
                        bound = Some(id);
                    }
                    draw(&c.with(view_proj, camera), m.index_count, 0, 0);
                }
            };
            // Lit meshes of draw group `group`, each drawn with the pipeline
            // whose entry point shades its detail: the group's own, unless
            // it is of a kind the group does not otherwise draw.
            let draw_lit = |psos: &ScenePipelines, group: Lit, meshes: &[Drawn], view_proj: Mat4| {
                let mut set: Option<Lit> = None;
                let mut bound: Option<*const GpuMesh> = None;
                for &d in meshes {
                    let Some((m, c, detail)) = objects.get(d) else { continue };
                    let lit = group.for_detail(detail);
                    if set != Some(lit) {
                        list.SetPipelineState(psos.lit_pso(lit));
                        set = Some(lit);
                    }
                    let id = m as *const GpuMesh;
                    if bound != Some(id) {
                        list.IASetVertexBuffers(0, Some(&[m.vbv]));
                        list.IASetIndexBuffer(Some(&m.ibv));
                        bound = Some(id);
                    }
                    draw(&c.with(view_proj, camera), m.index_count, 0, 0);
                }
            };
            // The boundary before draw group k (`SCENE_GROUPS`) of profiled
            // view `view`.
            let scene_profiler = self.timer.as_ref().map(|t| &t.scene);
            let mark = |view: Option<usize>, k: usize| {
                if let (Some(v), Some(p)) = (view, scene_profiler) {
                    p.mark(list, idx, v, k);
                }
            };
            // A view's opaque scene, its skid marks and its sky: `view_proj`
            // from camera-relative positions, `sky_proj` the same from the
            // view's own eye (it differs for a mirror), drawn with `psos`
            // into the viewport (x, y, w, h), from lists `v` refilled for
            // it; `profile`: the view's index among those profiled.
            let draw_scene = |v: &mut ViewLists, psos: &ScenePipelines, view_proj: Mat4, sky_proj: Mat4, rect: (u32, u32, u32, u32), profile: Option<usize>| {
                let (x, y, w, h) = rect;
                list.IASetVertexBuffers(0, Some(&[self.vbv]));
                list.IASetIndexBuffer(Some(&self.ibv));
                // Near to far, so the depth test spares the shading of what
                // is hidden: the car, the scenery, the track and terrain,
                // then the ground under it all.
                mark(profile, 0);
                list.SetPipelineState(&psos.boxes);
                for b in &lists.boxes {
                    draw(&b.constants.with(view_proj, camera), CUBE_INDICES, 0, 0);
                }
                // What this view can see (bounding spheres against its
                // frustum; the triple screens and mirrors each cull their
                // own).
                let planes = frustum_planes(&view_proj);
                let seen = |centre: Vec3, radius: f64| sphere_in_frustum(&planes, centre - cam.position, radius);
                // The cars; the crowns up close, their rims cut to leaves
                // in their own pipeline (APE-129); the rest of the scenery.
                // The hazy crowns further out (APE-147) and the leaf cards
                // come after it all, nearest first.
                v.cars.clear();
                v.cars.extend(lists.opaque.iter().filter(|&&k| seen(lists.instances[k as usize].centre, lists.instances[k as usize].radius)).map(|&k| Drawn::Instance(k)));
                v.crowns.clear();
                v.rest.clear();
                v.haze_order.clear();
                v.leaf_order.clear();
                for &i in &lists.in_range {
                    let (centre, radius) = (statics.centre[i as usize], statics.radius[i as usize]);
                    let role = statics.role[i as usize];
                    if matches!(role, StaticRole::Fence | StaticRole::ShadowOnly) || !seen(centre, radius) {
                        continue;
                    }
                    let distance = || (centre - cam.position).length() - radius;
                    match role {
                        StaticRole::Opaque => v.rest.push(Drawn::Static(i)),
                        StaticRole::Crown => v.crowns.push(Drawn::Static(i)),
                        StaticRole::Haze => v.haze_order.push((distance(), i)),
                        StaticRole::Leaves => v.leaf_order.push((distance(), i)),
                        StaticRole::Fence | StaticRole::ShadowOnly => {}
                    }
                }
                // Hazes nearest first, as the leaf cards: what they cover
                // hides what lies behind them.
                sort_nearest_first(&mut v.haze_order);
                v.hazes.clear();
                v.hazes.extend(v.haze_order.iter().map(|&(_, i)| Drawn::Static(i)));
                draw_lit(psos, Lit::Car, &v.cars, view_proj);
                mark(profile, 1);
                if !v.crowns.is_empty() {
                    list.SetPipelineState(&psos.crowns);
                    draw_meshes(&v.crowns, view_proj);
                }
                mark(profile, 2);
                // The rest in `draw_order` (scenery, track, terrain, far
                // land), each a group of its own when profiled.
                let order_of = |d: &Drawn| match *d {
                    Drawn::Static(i) => usize::from(statics.order[i as usize]),
                    Drawn::Instance(_) => usize::MAX,
                };
                let mut start = 0;
                for (order, group) in [Lit::Scenery, Lit::Track, Lit::Terrain, Lit::Grass].into_iter().enumerate() {
                    let end = start + v.rest[start..].partition_point(|d| order_of(d) <= order);
                    draw_lit(psos, group, &v.rest[start..end], view_proj);
                    start = end;
                    mark(profile, 3 + order);
                }
                // The hazy crowns after what is solid: they hide little,
                // and drawn before the scenery, the terrain and the hills
                // every one behind those was shaded too (0.84 times the
                // screen's pixels on a January bench).
                if !v.hazes.is_empty() {
                    list.SetPipelineState(&psos.hazes);
                    draw_meshes(&v.hazes, view_proj);
                }
                mark(profile, 7);
                // Leaf cards after what is solid (the crowns' cores hide
                // most of them), nearest first, so the depth test spares
                // what lies behind the leaves in front.
                if !v.leaf_order.is_empty() {
                    sort_nearest_first(&mut v.leaf_order);
                    v.leaves.clear();
                    v.leaves.extend(v.leaf_order.iter().map(|&(_, i)| Drawn::Static(i)));
                    list.SetPipelineState(&psos.leaves);
                    draw_meshes(&v.leaves, view_proj);
                }
                mark(profile, 8);
                list.SetPipelineState(&psos.ground);
                list.IASetVertexBuffers(0, Some(&[self.vbv]));
                list.IASetIndexBuffer(Some(&self.ibv));
                draw(&ground.with(view_proj, camera), QUAD_INDICES, CUBE_INDICES, CUBE_VERTICES);
                mark(profile, 9);
                // Skid marks over the surfaces (tested against their
                // depth, not written).
                if let Some(c) = &decal_constants
                    && decal_count > 0
                {
                    list.SetPipelineState(&psos.decals);
                    list.IASetVertexBuffers(0, Some(&[decal_vbv]));
                    list.IASetIndexBuffer(Some(&self.decals.ibv));
                    draw(&c.with(view_proj, camera), decal_count * 6, 0, 0);
                }
                // The sky last, only where nothing was drawn (depth test).
                list.SetPipelineState(&psos.sky);
                full_screen(x, y, w, h, sky_proj);
                mark(profile, SCENE_GROUPS.len());
            };
            // Fence fabric this view sees, see-through over everything
            // opaque and the sky, into `fences` refilled for it.
            let draw_fences = |fences: &mut Vec<Drawn>, pso: &ID3D12PipelineState, view_proj: Mat4| {
                let planes = frustum_planes(&view_proj);
                fences.clear();
                for &i in &lists.in_range {
                    let i_ = i as usize;
                    if statics.role[i_] == StaticRole::Fence && sphere_in_frustum(&planes, statics.centre[i_] - cam.position, statics.radius[i_]) {
                        fences.push(Drawn::Static(i));
                    }
                }
                if !fences.is_empty() {
                    list.SetPipelineState(pso);
                    draw_meshes(fences, view_proj);
                }
            };

            {
                let image = &self.mirrors.image;
                list.ResourceBarrier(&[transition(image, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_RENDER_TARGET)]);
                let (mirror_rtv, mirror_dsv) = (self.rtv(MIRROR_RTV), self.dsv(DSV_MIRROR));
                list.OMSetRenderTargets(1, Some(&mirror_rtv), false, Some(&mirror_dsv));
                list.ClearRenderTargetView(mirror_rtv, &BLACK, None);
                if !lists.mirrors.is_empty() {
                    list.ClearDepthStencilView(mirror_dsv, D3D12_CLEAR_FLAG_DEPTH, 0.0, 0, None);
                    let [w, h] = MIRROR_SIZE;
                    for &(k, vp, sky) in &lists.mirrors {
                        set_rect(0, k * h, w, h);
                        draw_scene(&mut lists.view, &self.mirror_psos, vp, sky, (0, k * h, w, h), None);
                        draw_fences(&mut lists.view.fences, &self.mirror_psos.fence, vp);
                    }
                }
                list.ResourceBarrier(&[transition(image, D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE)]);
            }
            timestamp(2);

            // The views: each one's opaque scene and sky.
            list.OMSetRenderTargets(1, Some(&scene_rtv), false, Some(&dsv));
            let views = &lists.views;
            for (v, &(x, w, view_proj)) in views.iter().enumerate() {
                set_view(x, w);
                draw_scene(&mut lists.view, &self.view_psos, view_proj, view_proj, (x, 0, w, self.height), (v < PROFILED_VIEWS).then_some(v));
            }
            let profiled_views = if scene_profiler.is_some() { views.len().min(PROFILED_VIEWS) } else { 0 };
            timestamp(3);

            // See-through effects over every view, the depth now read-only
            // (tested, and read by the particles to soften where they meet
            // it): fence fabric, spoke blur, particles, rain.
            let depth_write = D3D12_RESOURCE_STATE_DEPTH_WRITE;
            list.ResourceBarrier(&[transition(&targets.depth, depth_write, DEPTH_READ_STATE)]);
            let read_dsv = self.dsv(DSV_SCENE_READ);
            list.OMSetRenderTargets(1, Some(&scene_rtv), false, Some(&read_dsv));
            let rain = scene.effects.weather.rain.clamp(0.0, 1.0);
            let drops = (f64::from(rain) * f64::from(MAX_RAIN_DROPS)).round() as u32;
            let particle_vbv = D3D12_VERTEX_BUFFER_VIEW {
                BufferLocation: self.particle_buffers[idx].GetGPUVirtualAddress(),
                SizeInBytes: particle_count.max(1) * size_of::<ParticleInstance>() as u32,
                StrideInBytes: size_of::<ParticleInstance>() as u32,
            };
            for &(x, w, view_proj) in views {
                set_view(x, w);
                draw_fences(&mut lists.view.fences, &self.view_psos.fence, view_proj);
                let planes = frustum_planes(&view_proj);
                let blurred = &mut lists.view.blurred;
                blurred.clear();
                for &k in &lists.see_through {
                    let d = &lists.instances[k as usize];
                    if sphere_in_frustum(&planes, d.centre - cam.position, d.radius) {
                        blurred.push(Drawn::Instance(k));
                    }
                }
                if !blurred.is_empty() {
                    list.SetPipelineState(&self.spokes_pso);
                    draw_meshes(blurred, view_proj);
                }
                let c = view_constants(x, 0, w, self.height, view_proj);
                if particle_count > 0 {
                    list.SetPipelineState(&self.particle_pso);
                    list.IASetVertexBuffers(0, Some(&[particle_vbv]));
                    list.SetGraphicsRoot32BitConstants(0, ROOT_CONSTANT_COUNT, &c as *const DrawConstants as *const c_void, 0);
                    list.DrawInstanced(6, particle_count, 0, 0);
                }
                if drops > 0 {
                    list.SetPipelineState(&self.rain_pso);
                    list.SetGraphicsRoot32BitConstants(0, ROOT_CONSTANT_COUNT, &c as *const DrawConstants as *const c_void, 0);
                    list.DrawInstanced(6, drops, 0, 0);
                }
            }
            timestamp(4);

            // Ambient occlusion from the depth buffer, view by view (each
            // unprojects with its own frustum): first the depth at half
            // resolution, single-sampled, which its taps then read (from
            // the multisampled buffer they were scattered reads of a
            // texture eight times the size: 0.28 ms on triple screens).
            // The reflections march through the same copy, and read the
            // scene (its alpha says which ground is wet, its colour is what
            // they show): only while the track is wet.
            let (rt, read) = (D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
            let reflections = self.reflections && scene.effects.weather.wetness > 0.0;
            // The last frame's reflections are blended in unless the camera
            // cut (APE-140); this frame's go to the other target.
            let history = reflections && self.ssr_history.continues(&cam, views);
            let ssr_now_in_b = !self.ssr_history.in_b;
            let ssr_frame = self.ssr_history.frames;
            let last_ssr = (self.ssr_history.camera.map_or(cam.position, |c| c.position), &self.ssr_history.views);
            list.ResourceBarrier(&[transition(&targets.hdr, rt, read)]);
            let (_, half) = ao_size(self.width, self.height);
            // Half resolution (`rows` rows): the view's columns, halved.
            let views_at = |pso: &ID3D12PipelineState, rtv: usize, rows: u32| {
                let target = self.rtv(rtv);
                list.OMSetRenderTargets(1, Some(&target), false, None);
                list.SetPipelineState(pso);
                for &(x, w, view_proj) in views {
                    let (x0, x1) = (x / 2, (x + w).div_ceil(2));
                    set_rect(x0, 0, x1 - x0, rows);
                    full_screen(x, 0, w, self.height, view_proj);
                }
            };
            let half_views = |pso: &ID3D12PipelineState, rtv: usize| views_at(pso, rtv, half);
            // The reflection passes (`ssr_size`): their constants say the
            // frame and which targets hold what (shaders.hlsl
            // `ssr_frame`); `blend`: the pass that blends in the last
            // frame, which reprojects with each view's last `view_proj`.
            let ssr_views = |pso: &ID3D12PipelineState, rtv: usize, blend: bool| {
                let target = self.rtv(rtv);
                list.OMSetRenderTargets(1, Some(&target), false, None);
                list.SetPipelineState(pso);
                let rows = ssr_size(self.width, self.height).1;
                for (k, &(x, w, view_proj)) in views.iter().enumerate() {
                    let (x0, x1) = (x / 2, (x + w).div_ceil(2));
                    set_rect(x0, 0, x1 - x0, rows);
                    let mut c = view_constants(x, 0, w, self.height, view_proj);
                    let flag = |b: bool| if b { 1.0 } else { 0.0 };
                    c.surface = [(ssr_frame % 64) as f32, (ssr_frame % 2) as f32, flag(history), flag(ssr_now_in_b)];
                    if blend && history {
                        c.view_proj = moved_by(&last_ssr.1[k].2, last_ssr.0, cam.position);
                    }
                    list.SetGraphicsRoot32BitConstants(0, ROOT_CONSTANT_COUNT, &c as *const DrawConstants as *const c_void, 0);
                    list.DrawInstanced(3, 1, 0, 0);
                }
            };
            // The scene made readable and the depth copy are timed on their
            // own ("depth"): the composite needs the one and the
            // reflections the other, AO or not (APE-132).
            if self.ambient_occlusion || reflections {
                half_views(&self.ao_depth_pso, AO_DEPTH_RTV);
            }
            timestamp(5);
            if self.ambient_occlusion || reflections {
                // The mips, for the AO's far taps and the reflections' far
                // steps: each straight from the depth buffer (its blocks'
                // top-left pixels), so one draw over the whole mip,
                // whatever the views.
                list.SetPipelineState(&self.ao_depth_mip_pso);
                let (half_w, half_h) = ao_size(self.width, self.height);
                for mip in 1..u32::from(ao_depth_mips(self.width, self.height)) {
                    let target = self.rtv(AO_DEPTH_MIP_RTV + mip as usize - 1);
                    list.OMSetRenderTargets(1, Some(&target), false, None);
                    set_rect(0, 0, (half_w >> mip).max(1), (half_h >> mip).max(1));
                    // `surface.x`: full-resolution pixels per texel.
                    let c = DrawConstants { surface: [(2u32 << mip) as f32, 0.0, 0.0, 0.0], ..view_constants(0, 0, self.width, self.height, views[0].2) };
                    list.SetGraphicsRoot32BitConstants(0, ROOT_CONSTANT_COUNT, &c as *const DrawConstants as *const c_void, 0);
                    list.DrawInstanced(3, 1, 0, 0);
                }
                list.ResourceBarrier(&[transition(&targets.ao_depth, rt, read)]);
            }
            if self.ambient_occlusion {
                half_views(&self.ao_pso, AO_RTV);
            }
            timestamp(6);
            if reflections {
                // Marched, then streaked (a vertical blur as long as the
                // surface is rough, in each view's own columns) and blended
                // with the last frame's.
                ssr_views(&self.ssr_pso, SSR_RAW_RTV, false);
                let last = targets.ssr(!ssr_now_in_b);
                list.ResourceBarrier(&[transition(&targets.ssr_raw, rt, read), transition(last, rt, read)]);
                ssr_views(&self.ssr_streak_pso, if ssr_now_in_b { SSR_B_RTV } else { SSR_RTV }, true);
                list.ResourceBarrier(&[transition(&targets.ssr_raw, read, rt), transition(last, read, rt)]);
            }
            if self.ambient_occlusion || reflections {
                list.ResourceBarrier(&[transition(&targets.ao_depth, read, rt)]);
            }
            timestamp(7);

            // Composite into the back buffer: AO, reflections, exposure,
            // tone curve and the MSAA resolve, then the overlay on top.
            list.ResourceBarrier(&[
                transition(&targets.ao, rt, read),
                transition(targets.ssr(ssr_now_in_b), rt, read),
                transition(back, D3D12_RESOURCE_STATE_PRESENT, rt),
            ]);
            let output_rtv = self.rtv(FRAME_COUNT + idx);
            list.OMSetRenderTargets(1, Some(&output_rtv), false, None);
            set_view(0, self.width);
            list.SetPipelineState(&self.composite_pso);
            let whole = DrawConstants {
                view_proj: [0.0; 16],
                world: [0.0; 16],
                base: [0.0, 0.0, self.width as f32, self.height as f32],
                emissive: [0.0; 4],
                normal_scale: [0.0; 4],
                camera,
                // x: reflections drawn, y: views side by side (their blur
                // keeps to each one's columns), z: in `ssr_b`.
                surface: [if reflections { 1.0 } else { 0.0 }, views.len() as f32, if ssr_now_in_b { 1.0 } else { 0.0 }, 0.0],
            };
            list.SetGraphicsRoot32BitConstants(0, ROOT_CONSTANT_COUNT, &whole as *const DrawConstants as *const c_void, 0);
            list.DrawInstanced(3, 1, 0, 0);
            // The drops on the visor over it, a quad each.
            if visor > 0 {
                let rtv = self.rtv(idx);
                list.OMSetRenderTargets(1, Some(&rtv), false, None);
                list.SetPipelineState(&self.visor_pso);
                list.DrawInstanced(6, visor, 0, 0);
            }
            // The scene's luminance for the auto exposure, copied out for
            // the CPU to read when this slot comes round again.
            if let Some(m) = &mut self.metering {
                let lum_rtv = self.rtv_heap.GetCPUDescriptorHandleForHeapStart();
                let lum_rtv = D3D12_CPU_DESCRIPTOR_HANDLE { ptr: lum_rtv.ptr + LUMINANCE_RTV * self.rtv_size };
                list.OMSetRenderTargets(1, Some(&lum_rtv), false, None);
                let n = GRID as u32;
                list.RSSetViewports(&[D3D12_VIEWPORT { Width: n as f32, Height: n as f32, MaxDepth: 1.0, ..Default::default() }]);
                list.RSSetScissorRects(&[RECT { left: 0, top: 0, right: n as i32, bottom: n as i32 }]);
                list.SetPipelineState(&m.pso);
                list.DrawInstanced(3, 1, 0, 0);
                list.ResourceBarrier(&[transition(&m.target, rt, D3D12_RESOURCE_STATE_COPY_SOURCE)]);
                let layout = D3D12_PLACED_SUBRESOURCE_FOOTPRINT {
                    Offset: idx as u64 * LUMINANCE_BYTES,
                    Footprint: D3D12_SUBRESOURCE_FOOTPRINT { Format: LUMINANCE_FORMAT, Width: n, Height: n, Depth: 1, RowPitch: n * 8 },
                };
                let dst = D3D12_TEXTURE_COPY_LOCATION {
                    pResource: transmute_copy(&m.readback),
                    Type: D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT,
                    Anonymous: D3D12_TEXTURE_COPY_LOCATION_0 { PlacedFootprint: layout },
                };
                let src = D3D12_TEXTURE_COPY_LOCATION {
                    pResource: transmute_copy(&m.target),
                    Type: D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX,
                    Anonymous: D3D12_TEXTURE_COPY_LOCATION_0 { SubresourceIndex: 0 },
                };
                list.CopyTextureRegion(&dst, 0, 0, 0, &src, None);
                list.ResourceBarrier(&[transition(&m.target, D3D12_RESOURCE_STATE_COPY_SOURCE, rt)]);
                m.pending[idx] = true;
            }
            // Back to their resting states for the next frame.
            list.ResourceBarrier(&[
                transition(&targets.ao, read, rt),
                transition(targets.ssr(ssr_now_in_b), read, rt),
                transition(&targets.hdr, read, rt),
                transition(&targets.depth, DEPTH_READ_STATE, depth_write),
            ]);

            if overlay_vertices > 0 {
                let rtv = self.rtv(idx);
                list.OMSetRenderTargets(1, Some(&rtv), false, None);
                set_view(0, self.width);
                list.SetPipelineState(&self.overlay_pso);
                let buffer = &self.overlay_buffers[idx];
                list.IASetVertexBuffers(
                    0,
                    Some(&[D3D12_VERTEX_BUFFER_VIEW {
                        BufferLocation: buffer.GetGPUVirtualAddress(),
                        SizeInBytes: overlay_vertices * size_of::<OverlayVertex>() as u32,
                        StrideInBytes: size_of::<OverlayVertex>() as u32,
                    }]),
                );
                list.DrawInstanced(overlay_vertices, 1, 0, 0);
            }

            let mut readback = None;
            let shown_capture = std::mem::take(&mut self.capture_shown);
            if std::mem::take(&mut self.screenshot_requested) {
                let desc = back.GetDesc();
                let mut layout = D3D12_PLACED_SUBRESOURCE_FOOTPRINT::default();
                let mut total = 0u64;
                self.device.GetCopyableFootprints(&desc, 0, 1, 0, Some(&mut layout), None, None, Some(&mut total));
                // The last shot's buffer if it is big enough (it is until
                // the window grows): made once, not 25 MB a shot.
                let buffer = match self.spare_readback.take().filter(|b| b.GetDesc().Width >= total) {
                    Some(b) => b,
                    None => {
                        let heap = D3D12_HEAP_PROPERTIES { Type: D3D12_HEAP_TYPE_READBACK, ..Default::default() };
                        let mut buffer: Option<ID3D12Resource> = None;
                        self.device.CreateCommittedResource(
                            &heap,
                            D3D12_HEAP_FLAG_NONE,
                            &buffer_desc(total),
                            D3D12_RESOURCE_STATE_COPY_DEST,
                            None,
                            &mut buffer,
                        )?;
                        buffer.ok_or_else(Error::empty)?
                    }
                };
                list.ResourceBarrier(&[transition(back, D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_COPY_SOURCE)]);
                let dst = D3D12_TEXTURE_COPY_LOCATION {
                    pResource: transmute_copy(&buffer),
                    Type: D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT,
                    Anonymous: D3D12_TEXTURE_COPY_LOCATION_0 { PlacedFootprint: layout },
                };
                let src = D3D12_TEXTURE_COPY_LOCATION {
                    pResource: transmute_copy(back),
                    Type: D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX,
                    Anonymous: D3D12_TEXTURE_COPY_LOCATION_0 { SubresourceIndex: 0 },
                };
                list.CopyTextureRegion(&dst, 0, 0, 0, &src, None);
                list.ResourceBarrier(&[transition(back, D3D12_RESOURCE_STATE_COPY_SOURCE, D3D12_RESOURCE_STATE_PRESENT)]);
                readback = Some((buffer, layout));
            } else {
                list.ResourceBarrier(&[transition(back, D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_PRESENT)]);
            }

            timestamp(8);
            if let Some(t) = &self.timer {
                let first = idx as u32 * TIMESTAMPS;
                list.ResolveQueryData(&t.heap, D3D12_QUERY_TYPE_TIMESTAMP, first, TIMESTAMPS, &t.readback, u64::from(first) * 8);
                let p = &t.scene;
                if profiled_views > 0 {
                    // The profiled views' queries (they come first).
                    let first = SceneProfiler::stamp(idx, 0, 0);
                    let count = (profiled_views * GROUP_STAMPS) as u32;
                    list.ResolveQueryData(&p.stamps, D3D12_QUERY_TYPE_TIMESTAMP, first, count, &p.stamp_readback, u64::from(first) * 8);
                    if let Some((heap, readback)) = &p.statistics {
                        let first = SceneProfiler::statistic(idx, 0, 0);
                        let count = (profiled_views * SCENE_GROUPS.len()) as u32;
                        let size = size_of::<D3D12_QUERY_DATA_PIPELINE_STATISTICS>() as u64;
                        list.ResolveQueryData(heap, D3D12_QUERY_TYPE_PIPELINE_STATISTICS, first, count, readback, u64::from(first) * size);
                    }
                }
            }
            let with_shadows = self.shadow.is_some();
            let counts = &mut self.draw_counts;
            counts.frames += 1;
            counts.upload_bytes += uploaded;
            counts.draws += draws.get();
            counts.triangles += triangles.get();
            counts.shadow_draws += shadow_counts.0;
            counts.shadow_triangles += shadow_counts.1;
            for (k, (d, t)) in cascade_counts.iter().enumerate() {
                counts.cascade_draws[k] += d;
                counts.cascade_triangles[k] += t;
            }
            if let Some(t) = &mut self.timer {
                t.pending[idx] = true;
                t.with_shadows[idx] = with_shadows;
                t.screenshot[idx] = readback.is_some();
                t.scene.views[idx] = profiled_views;
            }
            // This frame's reflections are the next one's last frame,
            // unless it was a screenshot's: often from another camera, and
            // the frames after it go on from the one before (they write
            // over its reflections).
            if !reflections {
                self.ssr_history.valid = false;
            } else if readback.is_none() || shown_capture {
                let h = &mut self.ssr_history;
                (h.valid, h.in_b, h.camera, h.frames) = (true, ssr_now_in_b, Some(cam), ssr_frame.wrapping_add(1));
                // Copied into the history's own list: no allocation.
                h.views.clone_from(views);
            }
            self.lists = lists;

            list.Close()?;
            self.queue.ExecuteCommandLists(&[Some(list.cast()?)]);
            // A screenshot frame is not presented: the back buffer stays
            // current and the next frame draws over it. Nothing went to the
            // swapchain, so the latency waitable will not signal for it:
            // the next frame must not wait on it again.
            if readback.is_none() || shown_capture {
                apex_core::profile_scope!("present");
                self.swap_chain.Present(1, DXGI_PRESENT(0)).ok()?;
                self.frames += 1;
            } else {
                self.frame_ready = true;
            }

            self.fence_value += 1;
            self.queue.Signal(&self.fence, self.fence_value)?;
            self.frame_fence[idx] = self.fence_value;
            self.srv_version_fence[self.srv_version] = self.fence_value;
            // Held until this frame's barriers are done with them (one may
            // have been replaced already).
            for t in fresh {
                self.retired_textures.push((self.fence_value, t));
            }
            if let Some((buffer, layout)) = readback {
                self.readback = Some(Readback { buffer, layout, fence: self.fence_value });
            }
        }
        Ok(())
    }
}

impl Drop for Renderer {
    fn drop(&mut self) {
        let _ = self.wait_idle();
        self.report_debug_messages("end");
        // SAFETY: handles owned by self, closed once.
        unsafe {
            let _ = CloseHandle(self.fence_event);
            let _ = CloseHandle(self.latency_waitable);
        }
    }
}

/// The D3D12 debug layer, asked for with `APEX_D3D12_DEBUG` (APE-403):
/// `1` turns it on, `gpu` adds GPU-based validation. Off unless asked, in
/// test builds too: its DXBC-to-DXIL conversion (`dxilconv.dll`, under
/// `D3D12SDKLayers.dll`) crashed a GPU test now and then while making
/// pipelines, and its messages reached only a debugger. When on, they
/// are printed to stderr after startup and when the renderer is dropped.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum DebugLayer {
    Off,
    On,
    Gpu,
}

impl DebugLayer {
    fn from_env() -> Self {
        Self::parse(std::env::var("APEX_D3D12_DEBUG").ok().as_deref())
    }

    fn parse(value: Option<&str>) -> Self {
        match value.map(str::trim) {
            None | Some("" | "0") => Self::Off,
            Some("gpu") => Self::Gpu,
            Some(_) => Self::On,
        }
    }
}

#[cfg(test)]
mod debug_layer_tests {
    use super::DebugLayer;

    #[test]
    fn the_debug_layer_is_off_unless_asked_for() {
        assert_eq!(DebugLayer::parse(None), DebugLayer::Off);
        assert_eq!(DebugLayer::parse(Some("")), DebugLayer::Off);
        assert_eq!(DebugLayer::parse(Some("0")), DebugLayer::Off);
        assert_eq!(DebugLayer::parse(Some("1")), DebugLayer::On);
        assert_eq!(DebugLayer::parse(Some("gpu")), DebugLayer::Gpu);
    }
}

impl Renderer {
    /// Print the debug layer's stored warnings, errors and corruption
    /// messages to stderr, then clear them; how many were errors or
    /// corruption. Nothing without `APEX_D3D12_DEBUG`.
    fn report_debug_messages(&self, when: &str) -> usize {
        let Some(queue) = &self.info_queue else { return 0 };
        let mut errors = 0;
        // SAFETY: each message is read into a buffer of the byte length the
        // queue reports for it, aligned for D3D12_MESSAGE (u64s); its
        // description points inside that buffer and is read only while it
        // lives.
        unsafe {
            for i in 0..queue.GetNumStoredMessages() {
                let mut len = 0usize;
                if queue.GetMessage(i, None, &mut len).is_err() || len < std::mem::size_of::<D3D12_MESSAGE>() {
                    continue;
                }
                let mut buf = vec![0u64; len.div_ceil(8)];
                let message = buf.as_mut_ptr().cast::<D3D12_MESSAGE>();
                if queue.GetMessage(i, Some(message), &mut len).is_err() {
                    continue;
                }
                let m = &*message;
                let severity = match m.Severity {
                    D3D12_MESSAGE_SEVERITY_CORRUPTION => "corruption",
                    D3D12_MESSAGE_SEVERITY_ERROR => "error",
                    D3D12_MESSAGE_SEVERITY_WARNING => "warning",
                    _ => continue,
                };
                if m.Severity != D3D12_MESSAGE_SEVERITY_WARNING {
                    errors += 1;
                }
                let text = if m.pDescription.is_null() {
                    &[][..]
                } else {
                    std::slice::from_raw_parts(m.pDescription, m.DescriptionByteLength.saturating_sub(1))
                };
                eprintln!("d3d12 {severity} ({when}): {}", String::from_utf8_lossy(text));
            }
            queue.ClearStoredMessages();
        }
        errors
    }
}

/// The shadow map: `size`^2 per cascade, one array slice each, readable
/// by the pixel shaders (the state it rests in between shadow passes).
fn create_shadow_texture(device: &ID3D12Device, size: u32) -> Result<ID3D12Resource> {
    let heap = D3D12_HEAP_PROPERTIES { Type: D3D12_HEAP_TYPE_DEFAULT, ..Default::default() };
    let desc = D3D12_RESOURCE_DESC {
        Dimension: D3D12_RESOURCE_DIMENSION_TEXTURE2D,
        Width: u64::from(size),
        Height: size,
        DepthOrArraySize: CASCADES as u16,
        MipLevels: 1,
        Format: SHADOW_TYPELESS,
        SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
        Flags: D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL,
        ..Default::default()
    };
    let clear = D3D12_CLEAR_VALUE {
        Format: DEPTH_FORMAT,
        Anonymous: D3D12_CLEAR_VALUE_0 { DepthStencil: D3D12_DEPTH_STENCIL_VALUE { Depth: 0.0, Stencil: 0 } },
    };
    let mut r: Option<ID3D12Resource> = None;
    // SAFETY: descriptors are locals that outlive the call.
    unsafe {
        device.CreateCommittedResource(
            &heap,
            D3D12_HEAP_FLAG_NONE,
            &desc,
            D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE,
            Some(&clear),
            &mut r,
        )?;
    }
    r.ok_or_else(Error::empty)
}

/// Timestamp queries for every frame slot and a readback buffer they are
/// resolved into. Fails on queues without timestamps.
fn create_timer(device: &ID3D12Device, queue: &ID3D12CommandQueue, count_scene_pixels: bool) -> Result<GpuTimer> {
    let count = FRAME_COUNT as u32 * TIMESTAMPS;
    let desc = D3D12_QUERY_HEAP_DESC { Type: D3D12_QUERY_HEAP_TYPE_TIMESTAMP, Count: count, NodeMask: 0 };
    let heap_props = D3D12_HEAP_PROPERTIES { Type: D3D12_HEAP_TYPE_READBACK, ..Default::default() };
    // SAFETY: descriptors are locals that outlive the calls.
    unsafe {
        let frequency = queue.GetTimestampFrequency()?;
        let mut heap: Option<ID3D12QueryHeap> = None;
        device.CreateQueryHeap(&desc, &mut heap)?;
        let mut readback: Option<ID3D12Resource> = None;
        device.CreateCommittedResource(
            &heap_props,
            D3D12_HEAP_FLAG_NONE,
            &buffer_desc(u64::from(count) * 8),
            D3D12_RESOURCE_STATE_COPY_DEST,
            None,
            &mut readback,
        )?;
        Ok(GpuTimer {
            heap: heap.ok_or_else(Error::empty)?,
            readback: readback.ok_or_else(Error::empty)?,
            frequency,
            pending: [false; FRAME_COUNT],
            with_shadows: [false; FRAME_COUNT],
            screenshot: [false; FRAME_COUNT],
            stats: FrameStats::new(),
            scene: create_scene_profiler(device, count_scene_pixels)?,
        })
    }
}

/// The scene pass's group timestamps (and with `count_pixels` pipeline
/// statistics) for every frame slot, and their readback buffers.
fn create_scene_profiler(device: &ID3D12Device, count_pixels: bool) -> Result<SceneProfiler> {
    let stamps = (FRAME_COUNT * PROFILED_VIEWS * GROUP_STAMPS) as u32;
    let statistics = (FRAME_COUNT * PROFILED_VIEWS * SCENE_GROUPS.len()) as u32;
    let heap_props = D3D12_HEAP_PROPERTIES { Type: D3D12_HEAP_TYPE_READBACK, ..Default::default() };
    // SAFETY: descriptors are locals that outlive the calls.
    unsafe {
        let heap = |kind, count| -> Result<ID3D12QueryHeap> {
            let mut heap: Option<ID3D12QueryHeap> = None;
            device.CreateQueryHeap(&D3D12_QUERY_HEAP_DESC { Type: kind, Count: count, NodeMask: 0 }, &mut heap)?;
            heap.ok_or_else(Error::empty)
        };
        let readback = |bytes: u64| -> Result<ID3D12Resource> {
            let mut r: Option<ID3D12Resource> = None;
            device.CreateCommittedResource(&heap_props, D3D12_HEAP_FLAG_NONE, &buffer_desc(bytes), D3D12_RESOURCE_STATE_COPY_DEST, None, &mut r)?;
            r.ok_or_else(Error::empty)
        };
        Ok(SceneProfiler {
            stamps: heap(D3D12_QUERY_HEAP_TYPE_TIMESTAMP, stamps)?,
            stamp_readback: readback(u64::from(stamps) * 8)?,
            statistics: if count_pixels {
                let bytes = u64::from(statistics) * size_of::<D3D12_QUERY_DATA_PIPELINE_STATISTICS>() as u64;
                Some((heap(D3D12_QUERY_HEAP_TYPE_PIPELINE_STATISTICS, statistics)?, readback(bytes)?))
            } else {
                None
            },
            views: [0; FRAME_COUNT],
            stats: SceneStats::default(),
        })
    }
}

/// The shadow pass: depth only, from the sun, into one cascade's slice.
///
/// It draws back faces (front faces culled). Every caster is closed, so the
/// depth stored is the far side of each object: a lit surface sits a whole
/// thickness nearer the sun than its own shadow and cannot shadow itself
/// (no acne), while its far side still meets the ground where it touches it
/// (no peter-panning: contact shadows stay attached). Surfaces turned from
/// the sun are dark from N.L anyway. The small slope-scaled bias and the
/// shaders' normal offset cover smooth normals near the terminator. The
/// track and the ground as drawn do not cast: the ground's coarse caster
/// stands in for them (APE-144, `apex_track::caster`), a heightfield
/// just under the ground whose back faces are its slopes turned from a
/// sun lower than they are steep, the slopes that shade what lies beyond
/// them. Depth clipping is off so casters nearer the sun than the
/// cascade's near plane are clamped onto it instead of lost.
/// The shadow pass's pipeline: depth only (`ps` None), drawing back faces;
/// or, with a pixel shader that cuts it (leaf cards), both faces.
fn create_shadow_pso(
    pipelines: &Pipelines,
    label: &str,
    root: &ID3D12RootSignature,
    vs: &[u8],
    ps: Option<&[u8]>,
    layout: &[D3D12_INPUT_ELEMENT_DESC],
) -> Result<ID3D12PipelineState> {
    // SAFETY: the bytecode blob and the layout array outlive the call. The
    // root signature is copied without AddRef into a ManuallyDrop: balanced.
    unsafe {
        let desc = D3D12_GRAPHICS_PIPELINE_STATE_DESC {
            pRootSignature: transmute_copy(root),
            VS: bytecode(vs),
            PS: ps.map(bytecode).unwrap_or_default(),
            BlendState: D3D12_BLEND_DESC::default(),
            SampleMask: u32::MAX,
            RasterizerState: D3D12_RASTERIZER_DESC {
                FillMode: D3D12_FILL_MODE_SOLID,
                CullMode: if ps.is_some() { D3D12_CULL_MODE_NONE } else { D3D12_CULL_MODE_FRONT },
                FrontCounterClockwise: true.into(),
                // Reverse-Z: away from the sun is smaller depth, so the bias
                // is negative.
                DepthBias: -16,
                SlopeScaledDepthBias: -1.5,
                DepthBiasClamp: -0.001,
                DepthClipEnable: false.into(),
                ..Default::default()
            },
            DepthStencilState: D3D12_DEPTH_STENCIL_DESC {
                DepthEnable: true.into(),
                DepthWriteMask: D3D12_DEPTH_WRITE_MASK_ALL,
                DepthFunc: D3D12_COMPARISON_FUNC_GREATER,
                ..Default::default()
            },
            InputLayout: D3D12_INPUT_LAYOUT_DESC { pInputElementDescs: layout.as_ptr(), NumElements: layout.len() as u32 },
            PrimitiveTopologyType: D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE,
            NumRenderTargets: 0,
            DSVFormat: DEPTH_FORMAT,
            SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
            ..Default::default()
        };
        pipelines.graphics(label, &desc)
    }
}

/// The AO target's size: half the window's, rounded up.
fn ao_size(width: u32, height: u32) -> (u32, u32) {
    (width.div_ceil(2).max(1), height.div_ceil(2).max(1))
}

/// The reflections' size (`ps_ssr`, `ps_ssr_streak`): the half
/// resolution's columns and half its rows. A wet road's reflections are
/// streaked up and down, so the rows they skip are not missed. On triple
/// screens the march and the streaks took 0.12 ms at half resolution (the
/// streaks' taps most of it), 0.068 ms at this size (APE-122).
fn ssr_size(width: u32, height: u32) -> (u32, u32) {
    (width.div_ceil(2).max(1), height.div_ceil(4).max(1))
}

/// Mips of the AO's depth: `AO_DEPTH_MIPS`, or as many as its size has.
fn ao_depth_mips(width: u32, height: u32) -> u16 {
    let (w, h) = ao_size(width, height);
    (w.max(h).ilog2() + 1).min(u32::from(AO_DEPTH_MIPS)) as u16
}

/// The largest MSAA sample count at or below `requested` (1, 2, 4 or 8) that
/// the device supports for both the colour and the depth format.
fn supported_samples(device: &ID3D12Device, requested: u32) -> u32 {
    let supports = |format: DXGI_FORMAT, count: u32| {
        let mut q = D3D12_FEATURE_DATA_MULTISAMPLE_QUALITY_LEVELS {
            Format: format,
            SampleCount: count,
            Flags: D3D12_MULTISAMPLE_QUALITY_LEVELS_FLAG_NONE,
            NumQualityLevels: 0,
        };
        // SAFETY: the struct and its size match the feature queried.
        let ok = unsafe {
            device.CheckFeatureSupport(
                D3D12_FEATURE_MULTISAMPLE_QUALITY_LEVELS,
                &mut q as *mut _ as *mut c_void,
                size_of::<D3D12_FEATURE_DATA_MULTISAMPLE_QUALITY_LEVELS>() as u32,
            )
        };
        ok.is_ok() && q.NumQualityLevels > 0
    };
    [8, 4, 2]
        .into_iter()
        .find(|&n| n <= requested && supports(HDR_FORMAT, n) && supports(DEPTH_FORMAT, n))
        .unwrap_or(1)
}

/// A transition barrier. The resource pointer is borrowed without AddRef and
/// wrapped in ManuallyDrop, so no Release happens either: balanced.
fn transition(resource: &ID3D12Resource, before: D3D12_RESOURCE_STATES, after: D3D12_RESOURCE_STATES) -> D3D12_RESOURCE_BARRIER {
    D3D12_RESOURCE_BARRIER {
        Type: D3D12_RESOURCE_BARRIER_TYPE_TRANSITION,
        Flags: D3D12_RESOURCE_BARRIER_FLAG_NONE,
        Anonymous: D3D12_RESOURCE_BARRIER_0 {
            Transition: ManuallyDrop::new(D3D12_RESOURCE_TRANSITION_BARRIER {
                // SAFETY: see function docs.
                pResource: unsafe { transmute_copy(resource) },
                StateBefore: before,
                StateAfter: after,
                Subresource: D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES,
            }),
        },
    }
}

/// The grass and soil's anisotropic filtering at most (`aniso` at 16x
/// elsewhere): they cover most of a view and are fetched in up to three
/// layers a pixel, and their noisy texture shows no loss at 8x; the
/// asphalt ahead, where it does, keeps the full 16x. 16x to 8x on them
/// saved 0.1 ms of the scene pass on triple screens (APE-111). The
/// shaders' `ground_texels` assumes this limit.
const GROUND_ANISOTROPY: u32 = 8;

/// Leaf cards cast into this many of the sun's cascades, finest first.
const LEAF_CASCADES: usize = 2;

/// How far a static mesh's leaf cards reach past their centres (the
/// vertex positions) [m]: their largest corner. 0 for other meshes.
pub(crate) fn card_reach(mesh: &StaticMesh) -> f32 {
    if mesh.material.detail != Detail::Leaves {
        return 0.0;
    }
    mesh.vertices.iter().map(|v| v.uv[0].hypot(v.uv[1])).fold(0.0, f32::max)
}

/// Where a static mesh of this detail comes in the views' near-to-far
/// order. The ground's surfaces are the costliest to shade (several
/// anisotropic texture layers, the ground map) and cover most of a view,
/// and what stands on them (trees, stands, barriers) hides much of them:
/// drawn first, those let the depth test skip the hidden ground (APE-111).
/// The track before the terrain, which it lies in. Plain grass (the far
/// land's fields, kilometres off) last: much of it lies behind the
/// terrain's hills, and shaded first it was shaded for nothing (APE-101).
fn draw_order(detail: Detail) -> u8 {
    match detail {
        Detail::Asphalt | Detail::Line | Detail::Kerb | Detail::Gravel => 1,
        Detail::Terrain => 2,
        Detail::Grass => 3,
        _ => 0,
    }
}

/// Root signature: per-draw constants (b0), the per-frame constant buffer
/// (b1), a table of textures (t0 .. t14: shadow map, environment, HDR
/// target, depth, AO, surface albedo and detail, track map, ground map,
/// clear sky table, aerial perspective table, cloud map, mirror images,
/// the AO's depth, the reflections), the shadow map's
/// comparison sampler (s0), a trilinear clamp sampler for the environment,
/// the ground map and the atmosphere's tables (s1), an anisotropic
/// (`anisotropy`x, trilinear at 1) wrapping one for the track's surface
/// textures, the track map and the clouds (s2), and the same at most
/// [`GROUND_ANISOTROPY`]x for the grass, soil and macro noise (s3).
/// Also returns the root signature as serialised (for the pipeline
/// library's key).
fn create_root_signature(device: &ID3D12Device, anisotropy: u32) -> Result<(ID3D12RootSignature, Vec<u8>)> {
    let shadow_range = D3D12_DESCRIPTOR_RANGE {
        RangeType: D3D12_DESCRIPTOR_RANGE_TYPE_SRV,
        NumDescriptors: SRV_COUNT,
        BaseShaderRegister: 0,
        RegisterSpace: 0,
        OffsetInDescriptorsFromTableStart: 0,
    };
    let params = [
        D3D12_ROOT_PARAMETER {
            ParameterType: D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS,
            Anonymous: D3D12_ROOT_PARAMETER_0 {
                Constants: D3D12_ROOT_CONSTANTS { ShaderRegister: 0, RegisterSpace: 0, Num32BitValues: ROOT_CONSTANT_COUNT },
            },
            ShaderVisibility: D3D12_SHADER_VISIBILITY_ALL,
        },
        // The frame's constants and the textures are read by vertex shaders
        // too: particles are lit once each, in theirs.
        D3D12_ROOT_PARAMETER {
            ParameterType: D3D12_ROOT_PARAMETER_TYPE_CBV,
            Anonymous: D3D12_ROOT_PARAMETER_0 { Descriptor: D3D12_ROOT_DESCRIPTOR { ShaderRegister: 1, RegisterSpace: 0 } },
            ShaderVisibility: D3D12_SHADER_VISIBILITY_ALL,
        },
        D3D12_ROOT_PARAMETER {
            ParameterType: D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE,
            Anonymous: D3D12_ROOT_PARAMETER_0 {
                DescriptorTable: D3D12_ROOT_DESCRIPTOR_TABLE { NumDescriptorRanges: 1, pDescriptorRanges: &shadow_range },
            },
            ShaderVisibility: D3D12_SHADER_VISIBILITY_ALL,
        },
        // The visor's drops this frame (t20, after the table).
        D3D12_ROOT_PARAMETER {
            ParameterType: D3D12_ROOT_PARAMETER_TYPE_SRV,
            Anonymous: D3D12_ROOT_PARAMETER_0 { Descriptor: D3D12_ROOT_DESCRIPTOR { ShaderRegister: SRV_COUNT, RegisterSpace: 0 } },
            ShaderVisibility: D3D12_SHADER_VISIBILITY_VERTEX,
        },
    ];
    // Bilinear depth comparison (2x2 PCF per tap); lit where the
    // receiver's reverse-Z depth is at least the stored one.
    let shadow_sampler = D3D12_STATIC_SAMPLER_DESC {
        Filter: D3D12_FILTER_COMPARISON_MIN_MAG_LINEAR_MIP_POINT,
        AddressU: D3D12_TEXTURE_ADDRESS_MODE_CLAMP,
        AddressV: D3D12_TEXTURE_ADDRESS_MODE_CLAMP,
        AddressW: D3D12_TEXTURE_ADDRESS_MODE_CLAMP,
        ComparisonFunc: D3D12_COMPARISON_FUNC_GREATER_EQUAL,
        MaxLOD: 0.0,
        ShaderRegister: 0,
        RegisterSpace: 0,
        ShaderVisibility: D3D12_SHADER_VISIBILITY_ALL,
        ..Default::default()
    };
    let linear = D3D12_STATIC_SAMPLER_DESC {
        Filter: D3D12_FILTER_MIN_MAG_MIP_LINEAR,
        ComparisonFunc: D3D12_COMPARISON_FUNC_NEVER,
        MaxLOD: D3D12_FLOAT32_MAX,
        ShaderRegister: 1,
        ..shadow_sampler
    };
    let aniso = D3D12_STATIC_SAMPLER_DESC {
        Filter: if anisotropy > 1 { D3D12_FILTER_ANISOTROPIC } else { D3D12_FILTER_MIN_MAG_MIP_LINEAR },
        AddressU: D3D12_TEXTURE_ADDRESS_MODE_WRAP,
        AddressV: D3D12_TEXTURE_ADDRESS_MODE_WRAP,
        AddressW: D3D12_TEXTURE_ADDRESS_MODE_WRAP,
        MaxAnisotropy: anisotropy,
        ShaderRegister: 2,
        ..linear
    };
    let ground_anisotropy = anisotropy.min(GROUND_ANISOTROPY);
    let ground = D3D12_STATIC_SAMPLER_DESC {
        Filter: if ground_anisotropy > 1 { D3D12_FILTER_ANISOTROPIC } else { D3D12_FILTER_MIN_MAG_MIP_LINEAR },
        MaxAnisotropy: ground_anisotropy,
        ShaderRegister: 3,
        ..aniso
    };
    let samplers = [shadow_sampler, linear, aniso, ground];
    let desc = D3D12_ROOT_SIGNATURE_DESC {
        NumParameters: params.len() as u32,
        pParameters: params.as_ptr(),
        NumStaticSamplers: samplers.len() as u32,
        pStaticSamplers: samplers.as_ptr(),
        Flags: D3D12_ROOT_SIGNATURE_FLAG_ALLOW_INPUT_ASSEMBLER_INPUT_LAYOUT,
    };
    let mut blob: Option<ID3DBlob> = None;
    let mut errors: Option<ID3DBlob> = None;
    // SAFETY: desc, params, the range and the sampler outlive the calls;
    // blob contents read in place.
    unsafe {
        if let Err(e) = D3D12SerializeRootSignature(&desc, D3D_ROOT_SIGNATURE_VERSION_1, &mut blob, Some(&mut errors)) {
            return Err(Error::new(e.code(), errors.map(|b| blob_text(&b)).unwrap_or_default()));
        }
        let blob = blob.ok_or_else(Error::empty)?;
        Ok((device.CreateRootSignature(0, blob_bytes(&blob))?, blob_bytes(&blob).to_vec()))
    }
}

/// Every entry point of the shaders the renderer uses, and its target.
const ENTRY_POINTS: [(&CStr, &CStr); 38] = [
    (c"vs_main", c"vs_5_1"),
    (c"vs_colored", c"vs_5_1"),
    (c"vs_shadow", c"vs_5_1"),
    (c"vs_decal", c"vs_5_1"),
    (c"vs_fullscreen", c"vs_5_1"),
    (c"vs_particle", c"vs_5_1"),
    (c"vs_rain", c"vs_5_1"),
    (c"vs_overlay", c"vs_5_1"),
    (c"vs_leaves", c"vs_5_1"),
    (c"vs_leaves_shadow", c"vs_5_1"),
    (c"ps_leaves", c"ps_5_1"),
    (c"ps_leaves_shadow", c"ps_5_1"),
    (c"vs_visor_drop", c"vs_5_1"),
    (c"ps_crown", c"ps_5_1"),
    (c"vs_haze", c"vs_5_1"),
    (c"ps_haze", c"ps_5_1"),
    (c"ps_lit_plain", c"ps_5_1"),
    (c"ps_lit_car", c"ps_5_1"),
    (c"ps_lit_scenery", c"ps_5_1"),
    (c"ps_lit_track", c"ps_5_1"),
    (c"ps_lit_terrain", c"ps_5_1"),
    (c"ps_lit_grass", c"ps_5_1"),
    (c"ps_ground", c"ps_5_1"),
    (c"ps_fence", c"ps_5_1"),
    (c"ps_decal", c"ps_5_1"),
    (c"ps_sky", c"ps_5_1"),
    (c"ps_spokes", c"ps_5_1"),
    (c"ps_particle", c"ps_5_1"),
    (c"ps_rain", c"ps_5_1"),
    (c"ps_ao", c"ps_5_1"),
    (c"ps_ao_depth", c"ps_5_1"),
    (c"ps_ao_depth_mip", c"ps_5_1"),
    (c"ps_ssr", c"ps_5_1"),
    (c"ps_ssr_streak", c"ps_5_1"),
    (c"ps_luminance", c"ps_5_1"),
    (c"ps_composite", c"ps_5_1"),
    (c"ps_overlay", c"ps_5_1"),
    (c"ps_visor_drop", c"ps_5_1"),
];

/// Set to 1, a release build compiles its shaders without FXC's
/// optimiser (`/Od`), for fast iteration on them: every entry point in
/// well under a second, but the pipelines run slower (APE-146: the scenery
/// +0.003 ms), so never for measuring. Its shaders and pipelines are
/// cached apart from the optimised ones (their flags are in both keys).
const FAST_SHADERS_VAR: &str = "APEX_FAST_SHADERS";

/// The flags the shaders are compiled with.
fn compile_flags() -> u32 {
    if cfg!(debug_assertions) {
        D3DCOMPILE_DEBUG | D3DCOMPILE_SKIP_OPTIMIZATION
    } else if std::env::var_os(FAST_SHADERS_VAR).is_some_and(|v| v == "1") {
        D3DCOMPILE_SKIP_OPTIMIZATION
    } else {
        D3DCOMPILE_OPTIMIZATION_LEVEL3
    }
}

/// What identifies the shader compiler in use, for the cache's key: the
/// d3dcompiler DLL's path, size and modification time. None if it cannot
/// be told (then nothing is cached).
fn compiler_id() -> Option<String> {
    let mut path = [0u16; 1024];
    // SAFETY: a module handle looked up by name (no reference taken) and
    // its file name written into a local buffer of the length passed.
    let n = unsafe {
        let module = GetModuleHandleW(w!("d3dcompiler_47.dll")).ok()?;
        GetModuleFileNameW(Some(module), &mut path)
    } as usize;
    if n == 0 || n >= path.len() {
        return None;
    }
    let path = String::from_utf16(&path[..n]).ok()?;
    let meta = std::fs::metadata(&path).ok()?;
    let modified = meta.modified().ok()?.duration_since(std::time::UNIX_EPOCH).ok()?;
    Some(format!("{path} {} {}", meta.len(), modified.as_nanos()))
}

/// The shaders' bytecode by name: from the disk cache in `cache` when it
/// holds this set (`shader_cache.rs`), else compiled (and cached). Also
/// says which it was.
fn load_or_compile(
    entries: &[(&'static CStr, &'static CStr)],
    samples: u32,
    flags: u32,
    cache: Option<&std::path::Path>,
) -> Result<(HashMap<&'static str, Vec<u8>>, String)> {
    let names: Vec<&'static str> = entries.iter().map(|(e, _)| e.to_str().unwrap_or_default()).collect();
    let key = cache.zip(compiler_id()).map(|(dir, id)| (dir, shader_cache::key(SHADERS, &id, flags, samples, entries)));
    let unoptimised = if !cfg!(debug_assertions) && flags & D3DCOMPILE_SKIP_OPTIMIZATION != 0 { " /Od" } else { "" };
    if let Some((dir, key)) = key
        && let Some(codes) = shader_cache::load(dir, key, &names)
    {
        return Ok((names.into_iter().zip(codes).collect(), format!("shaders{unoptimised} (cached)")));
    }
    let shaders = compile_all(entries, samples, flags)?;
    let Some((dir, key)) = key else { return Ok((shaders, format!("shaders{unoptimised} (compiled)"))) };
    let set: Vec<(&str, &[u8])> = names.iter().map(|n| (*n, shaders[n].as_slice())).collect();
    // A cache that cannot be written only costs the next start the compile.
    let how = if shader_cache::store(dir, key, &set).is_ok() { "compiled, cached" } else { "compiled, cache not written" };
    Ok((shaders, format!("shaders{unoptimised} ({how})")))
}

/// A pipeline to make: its label, and what makes it.
type PipelineJob<'a> = (String, Box<dyn FnOnce() -> Result<ID3D12PipelineState> + Send + 'a>);

/// Make every pipeline of `jobs` at once, a thread each: a driver whose
/// own cache misses takes tens of ms over each. By label.
fn make_pipelines(jobs: Vec<PipelineJob>) -> Result<HashMap<String, ID3D12PipelineState>> {
    std::thread::scope(|scope| {
        let threads: Vec<_> = jobs.into_iter().map(|(label, job)| (label, scope.spawn(job))).collect();
        threads
            .into_iter()
            .map(|(label, thread)| {
                let pso = thread.join().map_err(|_| Error::new(HRESULT(-1), "a pipeline thread panicked"))??;
                Ok((label, pso))
            })
            .collect()
    })
}

/// Compile `entries` at once, a thread each: the compiler parses the whole
/// file for every entry point (about 0.1 s apiece, 2 s one after another).
/// Returns each one's bytecode by name.
fn compile_all(entries: &[(&'static CStr, &'static CStr)], samples: u32, flags: u32) -> Result<HashMap<&'static str, Vec<u8>>> {
    std::thread::scope(|scope| {
        let threads: Vec<_> = entries.iter().map(|&(entry, target)| scope.spawn(move || compile(entry, target, samples, flags))).collect();
        entries
            .iter()
            .zip(threads)
            .map(|(&(entry, _), thread)| {
                let code = thread.join().map_err(|_| Error::new(HRESULT(-1), "shader compiler thread panicked"))?;
                let code = code.map_err(|(code, msg)| Error::new(code, msg))?;
                Ok((entry.to_str().unwrap_or_default(), code))
            })
            .collect()
    })
}

/// Compile one entry point of the shaders with `flags`, `MSAA_SAMPLES`
/// defined to the scene's sample count: its bytecode, or the compiler's
/// error (as parts, which cross threads).
fn compile(entry: &CStr, target: &CStr, samples: u32, flags: u32) -> std::result::Result<Vec<u8>, (HRESULT, String)> {
    let (entry, target) = (PCSTR(entry.as_ptr().cast()), PCSTR(target.as_ptr().cast()));
    let value = format!("{samples}\0");
    let macros = [
        D3D_SHADER_MACRO { Name: s!("MSAA_SAMPLES"), Definition: PCSTR(value.as_ptr()) },
        D3D_SHADER_MACRO { Name: PCSTR::null(), Definition: PCSTR::null() },
    ];
    let mut code: Option<ID3DBlob> = None;
    let mut errors: Option<ID3DBlob> = None;
    // SAFETY: the source, the macro strings and the (null-terminated)
    // macro array outlive the call; outputs are owned blobs.
    unsafe {
        let r = D3DCompile(
            SHADERS.as_ptr() as *const c_void,
            SHADERS.len(),
            s!("shaders.hlsl"),
            Some(macros.as_ptr()),
            None,
            entry,
            target,
            flags,
            0,
            &mut code,
            Some(&mut errors),
        );
        if let Err(e) = r {
            let msg = errors.map(|b| blob_text(&b)).unwrap_or_default();
            return Err((e.code(), format!("shader compile failed: {msg}")));
        }
    }
    code.map(|b| blob_bytes(&b).to_vec()).ok_or((HRESULT(-1), "shader compile gave no code".to_string()))
}

fn element(name: PCSTR, format: DXGI_FORMAT, offset: u32) -> D3D12_INPUT_ELEMENT_DESC {
    D3D12_INPUT_ELEMENT_DESC {
        SemanticName: name,
        Format: format,
        AlignedByteOffset: offset,
        InputSlotClass: D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA,
        ..Default::default()
    }
}

/// Vertex layout: position and normal, plus a colour and texture
/// coordinates for meshes (`MeshVertex`).
fn input_layout(colored: bool) -> Vec<D3D12_INPUT_ELEMENT_DESC> {
    let f3 = DXGI_FORMAT_R32G32B32_FLOAT;
    let mut layout = vec![element(s!("POSITION"), f3, 0), element(s!("NORMAL"), f3, 12)];
    if colored {
        layout.push(element(s!("COLOR"), f3, 24));
        layout.push(element(s!("TEXCOORD"), DXGI_FORMAT_R32G32_FLOAT, 36));
    }
    layout
}

/// Decal vertex layout (`DecalVertex`).
fn decal_layout() -> Vec<D3D12_INPUT_ELEMENT_DESC> {
    vec![
        element(s!("POSITION"), DXGI_FORMAT_R32G32B32_FLOAT, 0),
        element(s!("TEXCOORD"), DXGI_FORMAT_R32G32_FLOAT, 12),
        element(s!("OPACITY"), DXGI_FORMAT_R32_FLOAT, 20),
    ]
}

/// Particle layout (`ParticleInstance`): per instance, the quad's corners
/// from the vertex id.
fn particle_layout() -> Vec<D3D12_INPUT_ELEMENT_DESC> {
    let per_instance = |name, offset| D3D12_INPUT_ELEMENT_DESC {
        InputSlotClass: D3D12_INPUT_CLASSIFICATION_PER_INSTANCE_DATA,
        InstanceDataStepRate: 1,
        ..element(name, DXGI_FORMAT_R32G32B32A32_FLOAT, offset)
    };
    vec![per_instance(s!("POSITION"), 0), per_instance(s!("PARAMS"), 16), per_instance(s!("VELOCITY"), 32), per_instance(s!("GLOW"), 48)]
}

/// Overlay vertex layout: clip-space xy, RGBA, the shape's frame,
/// parameters and kind (`OverlayVertex`).
fn overlay_layout() -> Vec<D3D12_INPUT_ELEMENT_DESC> {
    vec![
        element(s!("POSITION"), DXGI_FORMAT_R32G32_FLOAT, 0),
        element(s!("COLOR"), DXGI_FORMAT_R32G32B32A32_FLOAT, 8),
        element(s!("LOCAL"), DXGI_FORMAT_R32G32_FLOAT, 24),
        element(s!("SHAPE"), DXGI_FORMAT_R32G32B32A32_FLOAT, 32),
        element(s!("KIND"), DXGI_FORMAT_R32_UINT, 48),
    ]
}

/// How a pass uses the scene's depth buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DepthMode {
    /// No depth buffer.
    None,
    /// Depth-tested and written (reverse-Z: nearer is greater).
    Write,
    /// Drawn at depth 0 (infinitely far) only where nothing else was: the
    /// sky. Tested, not written.
    Behind,
    /// Tested, not written: decals on the surfaces drawn before them.
    Test,
}

/// How a pipeline writes its colour.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Blend {
    /// The output replaces what was there.
    Opaque,
    /// Alpha blended, alpha too (the overlay).
    Overlay,
    /// Alpha blended colour; the target's alpha (the scene's sky-light
    /// share, or a lamp's mark) kept as it is.
    Decal,
}

/// What differs between the pipelines.
#[derive(Debug, Clone, Copy)]
struct Pso {
    rtv: DXGI_FORMAT,
    samples: u32,
    depth: DepthMode,
    blend: Blend,
    /// Back faces culled (the 3D geometry).
    cull: bool,
}

/// A pipeline (`label`: its own name in the pipeline library).
fn create_pso(
    pipelines: &Pipelines,
    label: &str,
    root: &ID3D12RootSignature,
    vs: &[u8],
    ps: &[u8],
    layout: &[D3D12_INPUT_ELEMENT_DESC],
    kind: Pso,
) -> Result<ID3D12PipelineState> {
    let blended = kind.blend != Blend::Opaque;
    let mut blend = [D3D12_RENDER_TARGET_BLEND_DESC::default(); 8];
    blend[0] = D3D12_RENDER_TARGET_BLEND_DESC {
        BlendEnable: blended.into(),
        LogicOpEnable: false.into(),
        SrcBlend: if blended { D3D12_BLEND_SRC_ALPHA } else { D3D12_BLEND_ONE },
        DestBlend: if blended { D3D12_BLEND_INV_SRC_ALPHA } else { D3D12_BLEND_ZERO },
        BlendOp: D3D12_BLEND_OP_ADD,
        SrcBlendAlpha: D3D12_BLEND_ONE,
        DestBlendAlpha: if blended { D3D12_BLEND_INV_SRC_ALPHA } else { D3D12_BLEND_ZERO },
        BlendOpAlpha: D3D12_BLEND_OP_ADD,
        LogicOp: D3D12_LOGIC_OP_NOOP,
        RenderTargetWriteMask: if kind.blend == Blend::Decal {
            (D3D12_COLOR_WRITE_ENABLE_RED.0 | D3D12_COLOR_WRITE_ENABLE_GREEN.0 | D3D12_COLOR_WRITE_ENABLE_BLUE.0) as u8
        } else {
            D3D12_COLOR_WRITE_ENABLE_ALL.0 as u8
        },
    };
    // SAFETY: bytecode blobs and the layout array outlive the call. The root
    // signature is copied without AddRef into a ManuallyDrop: balanced.
    unsafe {
        let mut desc = D3D12_GRAPHICS_PIPELINE_STATE_DESC {
            pRootSignature: transmute_copy(root),
            VS: bytecode(vs),
            PS: bytecode(ps),
            BlendState: D3D12_BLEND_DESC { RenderTarget: blend, ..Default::default() },
            SampleMask: u32::MAX,
            RasterizerState: D3D12_RASTERIZER_DESC {
                FillMode: D3D12_FILL_MODE_SOLID,
                // Every mesh runs counter-clockwise seen from outside, and the
                // projections do not mirror, so faces towards the eye appear
                // counter-clockwise on screen. D3D's default front face is
                // clockwise: with it, culling removed the ground and track and
                // showed the inside of every box (seen in a screenshot).
                // Checked by the winding tests in lib.rs and apex-track.
                CullMode: if kind.cull { D3D12_CULL_MODE_BACK } else { D3D12_CULL_MODE_NONE },
                FrontCounterClockwise: true.into(),
                DepthClipEnable: true.into(),
                ..Default::default()
            },
            DepthStencilState: D3D12_DEPTH_STENCIL_DESC {
                DepthEnable: (kind.depth != DepthMode::None).into(),
                DepthWriteMask: if kind.depth == DepthMode::Write { D3D12_DEPTH_WRITE_MASK_ALL } else { D3D12_DEPTH_WRITE_MASK_ZERO },
                // Reverse-Z: nearer is greater; the sky at 0 passes only
                // where the clear value (0) is left; decals lie on (just
                // above) what they mark.
                DepthFunc: if matches!(kind.depth, DepthMode::Behind | DepthMode::Test) {
                    D3D12_COMPARISON_FUNC_GREATER_EQUAL
                } else {
                    D3D12_COMPARISON_FUNC_GREATER
                },
                ..Default::default()
            },
            InputLayout: D3D12_INPUT_LAYOUT_DESC {
                pInputElementDescs: if layout.is_empty() { std::ptr::null() } else { layout.as_ptr() },
                NumElements: layout.len() as u32,
            },
            PrimitiveTopologyType: D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE,
            NumRenderTargets: 1,
            DSVFormat: if kind.depth == DepthMode::None { DXGI_FORMAT_UNKNOWN } else { DEPTH_FORMAT },
            SampleDesc: DXGI_SAMPLE_DESC { Count: kind.samples, Quality: 0 },
            ..Default::default()
        };
        desc.RTVFormats[0] = kind.rtv;
        pipelines.graphics(label, &desc)
    }
}

/// The bytecode `code` points at (it outlives every use of the result).
fn bytecode(code: &[u8]) -> D3D12_SHADER_BYTECODE {
    D3D12_SHADER_BYTECODE { pShaderBytecode: code.as_ptr().cast(), BytecodeLength: code.len() }
}

fn blob_bytes(blob: &ID3DBlob) -> &[u8] {
    // SAFETY: pointer/size describe the blob's own buffer, alive as long as `blob`.
    unsafe { std::slice::from_raw_parts(blob.GetBufferPointer() as *const u8, blob.GetBufferSize()) }
}

fn blob_text(blob: &ID3DBlob) -> String {
    String::from_utf8_lossy(blob_bytes(blob)).trim_end_matches('\0').to_string()
}

fn as_bytes<T: Copy>(v: &[T]) -> &[u8] {
    // SAFETY: plain-old-data slices (repr(C) vertices, u16 indices).
    unsafe { std::slice::from_raw_parts(v.as_ptr() as *const u8, std::mem::size_of_val(v)) }
}

fn buffer_desc(size: u64) -> D3D12_RESOURCE_DESC {
    D3D12_RESOURCE_DESC {
        Dimension: D3D12_RESOURCE_DIMENSION_BUFFER,
        Width: size,
        Height: 1,
        DepthOrArraySize: 1,
        MipLevels: 1,
        SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
        Layout: D3D12_TEXTURE_LAYOUT_ROW_MAJOR,
        ..Default::default()
    }
}

/// A CPU-written buffer in the upload heap: the small shared box/quad
/// geometry, the overlay's per-frame vertices, and staging for textures.
fn upload_buffer(device: &ID3D12Device, data: &[u8]) -> Result<ID3D12Resource> {
    let heap = D3D12_HEAP_PROPERTIES { Type: D3D12_HEAP_TYPE_UPLOAD, ..Default::default() };
    let desc = buffer_desc(data.len() as u64);
    let mut buffer: Option<ID3D12Resource> = None;
    // SAFETY: mapped range is exactly `data.len()` bytes of a buffer we created.
    unsafe {
        device.CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &desc, D3D12_RESOURCE_STATE_GENERIC_READ, None, &mut buffer)?;
        let buffer = buffer.ok_or_else(Error::empty)?;
        let mut ptr: *mut c_void = std::ptr::null_mut();
        buffer.Map(0, None, Some(&mut ptr))?;
        if ptr.is_null() {
            return Err(Error::new(HRESULT(-1), "Map returned null"));
        }
        std::ptr::copy_nonoverlapping(data.as_ptr(), ptr as *mut u8, data.len());
        buffer.Unmap(0, None);
        Ok(buffer)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_core::math::Quat;

    fn apply(m: &Mat4, p: Vec3) -> [f64; 4] {
        let v = [p.x, p.y, p.z, 1.0];
        std::array::from_fn(|i| (0..4).map(|j| f64::from(m[i * 4 + j]) * v[j]).sum())
    }

    fn camera() -> Camera {
        Camera { position: Vec3::new(1234.5, -987.25, 31.0), orientation: Quat::from_axis_angle(Vec3::Z, 0.3), vertical_fov: 1.0 }
    }

    #[test]
    fn the_last_view_moved_by_the_camera_projects_a_point_as_it_did() {
        let last = camera();
        let now = last.position + Vec3::new(0.75, 0.75, 0.1);
        let m = crate::view_projection(&last, 16.0 / 9.0);
        let world = Vec3::new(1250.0, -980.0, 30.0);
        let a = apply(&moved_by(&m, last.position, now), world - now);
        let b = apply(&m, world - last.position);
        for k in 0..4 {
            assert!((a[k] - b[k]).abs() < 1e-4 * b[3].abs(), "{a:?} vs {b:?}");
        }
    }

    #[test]
    fn the_reflections_start_over_after_a_cut() {
        let cam = camera();
        let m = crate::view_projection(&cam, 16.0 / 9.0);
        let views = vec![(0, 1920, m)];
        let history = SsrHistory { valid: true, in_b: false, camera: Some(cam), views: views.clone(), frames: 7 };
        // A frame of driving at speed, turning.
        let step = Camera { position: cam.position + Vec3::new(1.4, 0.3, 0.0), orientation: cam.orientation * Quat::from_axis_angle(Vec3::Z, 0.04), ..cam };
        assert!(history.continues(&step, &views));
        // The chase camera, from the cockpit.
        let chase = Camera { position: cam.position - Vec3::new(6.0, 2.0, -1.3), ..cam };
        assert!(!history.continues(&chase, &views));
        // Looking another way, or through another lens.
        let turned = Camera { orientation: cam.orientation * Quat::from_axis_angle(Vec3::Y, 0.2), ..cam };
        assert!(!history.continues(&turned, &views));
        assert!(!history.continues(&Camera { vertical_fov: 0.8, ..cam }, &views));
        // Three screens after one.
        assert!(!history.continues(&cam, &[(0, 640, m), (640, 640, m), (1280, 640, m)]));
        // Nothing to go on.
        let views_left = views.clone();
        assert!(!SsrHistory { valid: false, views: views_left, camera: Some(cam), ..SsrHistory::default() }.continues(&cam, &views));
        assert!(!SsrHistory::default().continues(&cam, &views));
    }

    /// The kinds of `LIT_<name>` in shaders.hlsl, as `detail_id`s.
    fn hlsl_kinds(name: &str) -> Vec<u32> {
        let ids: HashMap<&str, u32> = SHADERS
            .lines()
            .filter_map(|l| l.strip_prefix("static const uint DETAIL_")?.strip_suffix(';')?.split_once(" = "))
            .map(|(k, v)| (k, v.parse().expect("a kind's number")))
            .collect();
        let line = SHADERS.lines().find_map(|l| l.strip_prefix(&format!("static const uint LIT_{name} = "))).expect("its kinds");
        line.split("KIND(DETAIL_").skip(1).map(|k| ids[&k[..k.find(')').expect("KIND(...)")]]).collect()
    }

    #[test]
    fn every_kind_is_shaded_by_the_pipeline_it_is_drawn_with() {
        const ALL: [Detail; 17] = [
            Detail::None,
            Detail::Asphalt,
            Detail::Line,
            Detail::Kerb,
            Detail::Grass,
            Detail::Terrain,
            Detail::Foliage,
            Detail::Fence,
            Detail::Spokes,
            Detail::Mirror,
            Detail::Carbon,
            Detail::Glass,
            Detail::Brushed,
            Detail::Turned,
            Detail::Leaves,
            Detail::Textured,
            Detail::Gravel,
        ];
        assert_eq!(ALL.map(|d| detail_id(d) as u32), std::array::from_fn(|k| k as u32), "every kind, once");
        for group in Lit::ALL {
            let name = group.entry().strip_prefix("ps_lit_").expect("a lit entry point").to_uppercase();
            let kinds = hlsl_kinds(&name);
            for detail in ALL {
                let id = detail_id(detail) as u32;
                assert_eq!(group.shades(detail), kinds.contains(&id), "{detail:?} in LIT_{name}");
                // Whatever group it turns up in, it is drawn with a
                // pipeline that shades it.
                assert!(group.for_detail(detail).shades(detail));
            }
            assert!(ENTRY_POINTS.iter().any(|(e, _)| e.to_str() == Ok(group.entry())), "{} compiled", group.entry());
        }
        assert_eq!(hlsl_kinds("PLAIN"), [0], "boxes are plain (`Material::matte`)");
        // The ground's draw groups take no detour.
        for (order, group) in [(1, Lit::Track), (2, Lit::Terrain), (3, Lit::Grass)] {
            assert!(ALL.iter().filter(|d| draw_order(**d) == order).all(|d| group.shades(*d)), "{group:?}");
        }
    }
}
