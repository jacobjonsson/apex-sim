//! Direct3D 12 backend.
//!
//! Frame: the 3D views (one, or one per physical screen) render into a
//! multisampled target, which is resolved (in linear light: sRGB-aware) and
//! copied to the back buffer; the 2D overlay is drawn on top of that without
//! multisampling, and the frame is presented. Before the views, the sun's
//! shadow map is drawn: one depth-only pass per cascade (`shadow.rs`).

use crate::shadow::{CASCADES, Cascade, SHADOW_MAP_SIZE, bounding_sphere};
use crate::{
    CUBE_INDICES, CUBE_VERTICES, Mat4, Material, Mesh, MeshId, MeshVertex, QUAD_INDICES, Scene, StaticMesh, Vertex, box_world,
    geometry, instance_world, mesh_world, normal_scale, views,
};
use apex_core::math::Vec3;
use std::ffi::c_void;
use std::mem::{ManuallyDrop, size_of, transmute_copy};
use windows::Win32::Foundation::{CloseHandle, HANDLE, HWND, RECT};
use windows::Win32::Graphics::Direct3D::Fxc::{
    D3DCOMPILE_DEBUG, D3DCOMPILE_OPTIMIZATION_LEVEL3, D3DCOMPILE_SKIP_OPTIMIZATION, D3DCompile,
};
use windows::Win32::Graphics::Direct3D::{D3D_FEATURE_LEVEL_11_0, D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST, ID3DBlob};
use windows::Win32::Graphics::Direct3D12::*;
use windows::Win32::Graphics::Dxgi::Common::*;
use windows::Win32::Graphics::Dxgi::*;
use windows::Win32::System::Performance::{QueryPerformanceCounter, QueryPerformanceFrequency};
use windows::Win32::System::Threading::{CreateEventW, INFINITE, WaitForSingleObject, WaitForSingleObjectEx};
use windows::core::{Error, HRESULT, Interface, PCSTR, Result, s};

const FRAME_COUNT: usize = 2;
const BACKBUFFER_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R8G8B8A8_UNORM;
/// The flip model forbids sRGB swapchain formats but allows sRGB views:
/// shaders output linear colour and the hardware encodes it.
const RTV_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R8G8B8A8_UNORM_SRGB;
/// The multisampled target and its resolve target are typeless, so they can
/// be resolved as sRGB (averaging in linear light) and then copied into the
/// UNORM back buffer.
const TYPELESS_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R8G8B8A8_TYPELESS;
const DEPTH_FORMAT: DXGI_FORMAT = DXGI_FORMAT_D32_FLOAT;
/// Shadow map: written as depth, read as a float texture.
const SHADOW_TYPELESS: DXGI_FORMAT = DXGI_FORMAT_R32_TYPELESS;
const SHADOW_SRV_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R32_FLOAT;
/// Timestamps per frame: start, after the shadow pass, end.
const TIMESTAMPS: u32 = 3;
/// Constant buffers are placed at 256-byte boundaries.
const FRAME_CONSTANTS_STRIDE: u64 = 256;
const SWAPCHAIN_FLAGS: DXGI_SWAP_CHAIN_FLAG = DXGI_SWAP_CHAIN_FLAG_FRAME_LATENCY_WAITABLE_OBJECT;
/// Linear sky colour, matching the shader's fog colour.
const SKY: [f32; 4] = [0.35, 0.55, 0.85, 1.0];
/// Overlay rectangles drawn per frame; any beyond are dropped.
const MAX_OVERLAY_RECTS: usize = 16_384;

const SHADERS: &str = include_str!("shaders.hlsl");

/// Renderer settings fixed at creation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RenderOptions {
    /// MSAA samples per pixel (1 = off). The largest count the GPU supports
    /// at or below this is used.
    pub msaa_samples: u32,
    /// Sun shadows (a shadow map with two cascades around
    /// `Scene::shadow_focus`).
    pub shadows: bool,
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self { msaa_samples: 4, shadows: true }
    }
}

/// Mean GPU time per frame since the renderer was made, from timestamps.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GpuTimes {
    pub frames: u64,
    /// Whole frame (shadow pass, views, resolve, overlay, screenshot copy)
    /// [ms].
    pub frame_ms: f64,
    /// The shadow pass alone [ms].
    pub shadow_ms: f64,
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

/// Root constants; layout matches `cbuffer Draw` in the shaders.
#[repr(C)]
#[derive(Clone, Copy)]
struct DrawConstants {
    view_proj: Mat4,
    world: Mat4,
    /// Material: base colour, roughness.
    base: [f32; 4],
    /// Material: emissive colour, specular.
    emissive: [f32; 4],
    /// 1 / scale^2 per object axis, for normals.
    normal_scale: [f32; 4],
    camera: [f32; 4],
}
const ROOT_CONSTANT_COUNT: u32 = (size_of::<DrawConstants>() / 4) as u32;
// Root constants, a root CBV (2 DWORDs) and a descriptor table (1 DWORD).
const _: () = assert!(ROOT_CONSTANT_COUNT + 3 <= 64, "root signatures hold at most 64 DWORDs");

/// Per-frame constants; layout matches `cbuffer Frame` in the shaders.
#[repr(C)]
#[derive(Clone, Copy)]
struct FrameConstants {
    shadow_proj: [Mat4; CASCADES],
    /// Texel size [m], depth per metre, 1 / map size, unused.
    shadow_params: [[f32; 4]; CASCADES],
    /// x: 1 = shadows on.
    shadow_on: [f32; 4],
}
const _: () = assert!(size_of::<FrameConstants>() as u64 <= FRAME_CONSTANTS_STRIDE);

/// Per-draw object constants: world matrix, material and normal scale.
#[derive(Clone, Copy)]
struct ObjectConstants {
    world: Mat4,
    base: [f32; 4],
    emissive: [f32; 4],
    normal_scale: [f32; 4],
}

impl ObjectConstants {
    fn new(world: Mat4, material: &Material, normal_scale: [f32; 4]) -> Self {
        let (b, e) = (material.base_color, material.emissive);
        Self {
            world,
            base: [b[0], b[1], b[2], material.roughness],
            emissive: [e[0], e[1], e[2], material.specular],
            normal_scale,
        }
    }

    fn with(&self, view_proj: Mat4, camera: [f32; 4]) -> DrawConstants {
        DrawConstants { view_proj, world: self.world, base: self.base, emissive: self.emissive, normal_scale: self.normal_scale, camera }
    }
}

/// Overlay vertex: clip-space position and linear RGBA.
#[repr(C)]
#[derive(Clone, Copy)]
struct OverlayVertex {
    pos: [f32; 2],
    color: [f32; 4],
}

/// Mesh vertices and indices in GPU memory.
#[derive(Debug)]
struct GpuMesh {
    _vertices: ID3D12Resource,
    _indices: ID3D12Resource,
    vbv: D3D12_VERTEX_BUFFER_VIEW,
    ibv: D3D12_INDEX_BUFFER_VIEW,
    index_count: u32,
    /// Bounding sphere in mesh coordinates, for culling shadow casters.
    center: Vec3,
    radius: f64,
}

/// A static mesh: drawn every frame where it was put.
#[derive(Debug)]
struct GpuStaticMesh {
    gpu: GpuMesh,
    origin: Vec3,
    material: Material,
}

/// Targets for multisampled rendering (absent when MSAA is off).
#[derive(Debug)]
struct MsaaTargets {
    color: ID3D12Resource,
    resolved: ID3D12Resource,
}

/// Readback of one frame for a screenshot.
#[derive(Debug)]
struct Readback {
    buffer: ID3D12Resource,
    layout: D3D12_PLACED_SUBRESOURCE_FOOTPRINT,
    fence: u64,
}

/// The sun's shadow map: one depth slice per cascade.
#[derive(Debug)]
struct ShadowMap {
    texture: ID3D12Resource,
    /// Depth-only pass: back faces, slope-scaled bias, no depth clip.
    pso: ID3D12PipelineState,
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
    frames: u64,
    frame_s: f64,
    shadow_frames: u64,
    shadow_s: f64,
}

#[derive(Debug)]
pub struct Renderer {
    device: ID3D12Device,
    queue: ID3D12CommandQueue,
    swap_chain: IDXGISwapChain3,
    latency_waitable: HANDLE,
    /// The waitable has been waited on for the next frame already.
    frame_ready: bool,
    /// Back buffer RTVs, then the multisampled target's RTV.
    rtv_heap: ID3D12DescriptorHeap,
    rtv_size: usize,
    dsv_heap: ID3D12DescriptorHeap,
    back_buffers: Vec<ID3D12Resource>,
    depth: Option<ID3D12Resource>,
    msaa_targets: Option<MsaaTargets>,
    samples: u32,
    allocators: Vec<ID3D12CommandAllocator>,
    list: ID3D12GraphicsCommandList,
    root_signature: ID3D12RootSignature,
    mesh_pso: ID3D12PipelineState,
    ground_pso: ID3D12PipelineState,
    colored_pso: ID3D12PipelineState,
    overlay_pso: ID3D12PipelineState,
    /// None: shadows off.
    shadow: Option<ShadowMap>,
    /// Shader-visible: the shadow map's SRV (a 1-texel stand-in when
    /// shadows are off, so the shaders' table is always valid).
    srv_heap: ID3D12DescriptorHeap,
    _shadow_stand_in: Option<ID3D12Resource>,
    /// Per-frame constants, one 256-byte slot per frame in flight.
    frame_constants: ID3D12Resource,
    timer: Option<GpuTimer>,
    static_meshes: Vec<GpuStaticMesh>,
    /// Uploaded with `add_mesh`, indexed by `MeshId`; `None` for an empty
    /// mesh (nothing to draw).
    meshes: Vec<Option<GpuMesh>>,
    _vertex_buffer: ID3D12Resource,
    _index_buffer: ID3D12Resource,
    vbv: D3D12_VERTEX_BUFFER_VIEW,
    ibv: D3D12_INDEX_BUFFER_VIEW,
    /// Per-frame upload buffers for overlay vertices.
    overlay_buffers: Vec<ID3D12Resource>,
    screenshot_requested: bool,
    readback: Option<Readback>,
    fence: ID3D12Fence,
    fence_event: HANDLE,
    fence_value: u64,
    frame_fence: [u64; FRAME_COUNT],
    width: u32,
    height: u32,
    frames: u64,
}

impl Renderer {
    pub fn new(hwnd: HWND, width: u32, height: u32, options: &RenderOptions) -> Result<Self> {
        let (width, height) = (width.max(1), height.max(1));
        // SAFETY: standard D3D12 initialisation. Every pointer passed below
        // references a local that outlives the call.
        unsafe {
            if cfg!(debug_assertions) {
                let mut debug: Option<ID3D12Debug> = None;
                if D3D12GetDebugInterface(&mut debug).is_ok()
                    && let Some(d) = debug
                {
                    d.EnableDebugLayer();
                }
            }
            let factory_flags = if cfg!(debug_assertions) { DXGI_CREATE_FACTORY_DEBUG } else { DXGI_CREATE_FACTORY_FLAGS(0) };
            let factory: IDXGIFactory6 = CreateDXGIFactory2(factory_flags)?;
            let adapter: IDXGIAdapter1 = factory.EnumAdapterByGpuPreference(0, DXGI_GPU_PREFERENCE_HIGH_PERFORMANCE)?;
            let mut device: Option<ID3D12Device> = None;
            D3D12CreateDevice(&adapter, D3D_FEATURE_LEVEL_11_0, &mut device)?;
            let device = device.ok_or_else(Error::empty)?;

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

            let rtv_heap: ID3D12DescriptorHeap = device.CreateDescriptorHeap(&D3D12_DESCRIPTOR_HEAP_DESC {
                Type: D3D12_DESCRIPTOR_HEAP_TYPE_RTV,
                NumDescriptors: FRAME_COUNT as u32 + 1,
                ..Default::default()
            })?;
            let rtv_size = device.GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_RTV) as usize;
            let dsv_heap: ID3D12DescriptorHeap = device.CreateDescriptorHeap(&D3D12_DESCRIPTOR_HEAP_DESC {
                Type: D3D12_DESCRIPTOR_HEAP_TYPE_DSV,
                // The scene's depth, then one per shadow cascade.
                NumDescriptors: 1 + CASCADES as u32,
                ..Default::default()
            })?;

            let allocators = (0..FRAME_COUNT)
                .map(|_| device.CreateCommandAllocator::<ID3D12CommandAllocator>(D3D12_COMMAND_LIST_TYPE_DIRECT))
                .collect::<Result<Vec<_>>>()?;
            let list: ID3D12GraphicsCommandList =
                device.CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, &allocators[0], None)?;
            list.Close()?;

            let samples = supported_samples(&device, options.msaa_samples);
            let root_signature = create_root_signature(&device)?;
            let vs = compile(s!("vs_main"), s!("vs_5_1"))?;
            let layout = input_layout(false);
            let scene_pso = PsoKind::Scene { samples };
            let ps_lit = compile(s!("ps_lit"), s!("ps_5_1"))?;
            let mesh_pso = create_pso(&device, &root_signature, &vs, &ps_lit, &layout, scene_pso)?;
            let ground_pso = create_pso(&device, &root_signature, &vs, &compile(s!("ps_ground"), s!("ps_5_1"))?, &layout, scene_pso)?;
            let colored_pso = create_pso(
                &device,
                &root_signature,
                &compile(s!("vs_colored"), s!("vs_5_1"))?,
                &ps_lit,
                &input_layout(true),
                scene_pso,
            )?;
            let overlay_pso = create_pso(
                &device,
                &root_signature,
                &compile(s!("vs_overlay"), s!("vs_5_1"))?,
                &compile(s!("ps_overlay"), s!("ps_5_1"))?,
                &overlay_layout(),
                PsoKind::Overlay,
            )?;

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

            let fence: ID3D12Fence = device.CreateFence(0, D3D12_FENCE_FLAG_NONE)?;
            let fence_event = CreateEventW(None, false, false, None)?;

            // Shadow map (or a 1-texel stand-in), its DSVs and its SRV.
            let shadow_size = if options.shadows { SHADOW_MAP_SIZE } else { 1 };
            let shadow_texture = create_shadow_texture(&device, shadow_size)?;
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
                NumDescriptors: 1,
                Flags: D3D12_DESCRIPTOR_HEAP_FLAG_SHADER_VISIBLE,
                ..Default::default()
            })?;
            let srv = D3D12_SHADER_RESOURCE_VIEW_DESC {
                Format: SHADOW_SRV_FORMAT,
                ViewDimension: D3D12_SRV_DIMENSION_TEXTURE2DARRAY,
                Shader4ComponentMapping: D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
                Anonymous: D3D12_SHADER_RESOURCE_VIEW_DESC_0 {
                    Texture2DArray: D3D12_TEX2D_ARRAY_SRV { MipLevels: 1, ArraySize: CASCADES as u32, ..Default::default() },
                },
            };
            device.CreateShaderResourceView(&shadow_texture, Some(&srv), srv_heap.GetCPUDescriptorHandleForHeapStart());
            let (shadow, shadow_stand_in) = if options.shadows {
                let vs = compile(s!("vs_shadow"), s!("vs_5_1"))?;
                let layout = [element(s!("POSITION"), DXGI_FORMAT_R32G32B32_FLOAT, 0)];
                let pso = create_shadow_pso(&device, &root_signature, &vs, &layout)?;
                (Some(ShadowMap { texture: shadow_texture, pso }), None)
            } else {
                (None, Some(shadow_texture))
            };
            let frame_constants = upload_buffer(&device, &vec![0u8; FRAME_COUNT * FRAME_CONSTANTS_STRIDE as usize])?;
            let timer = create_timer(&device, &queue).ok();

            let mut r = Self {
                device,
                queue,
                swap_chain,
                latency_waitable,
                frame_ready: false,
                rtv_heap,
                rtv_size,
                dsv_heap,
                back_buffers: Vec::new(),
                depth: None,
                msaa_targets: None,
                samples,
                allocators,
                list,
                root_signature,
                mesh_pso,
                ground_pso,
                colored_pso,
                overlay_pso,
                shadow,
                srv_heap,
                _shadow_stand_in: shadow_stand_in,
                frame_constants,
                timer,
                static_meshes: Vec::new(),
                meshes: Vec::new(),
                _vertex_buffer: vertex_buffer,
                _index_buffer: index_buffer,
                vbv,
                ibv,
                overlay_buffers,
                screenshot_requested: false,
                readback: None,
                fence,
                fence_event,
                fence_value: 0,
                frame_fence: [0; FRAME_COUNT],
                width,
                height,
                frames: 0,
            };
            r.create_size_dependent()?;
            Ok(r)
        }
    }

    /// MSAA samples per pixel in use (1 = off).
    pub fn msaa_samples(&self) -> u32 {
        self.samples
    }

    /// Whether sun shadows are drawn.
    pub fn shadows(&self) -> bool {
        self.shadow.is_some()
    }

    /// Mean GPU time per frame so far; None without timestamp support or
    /// before the first frame has come back.
    pub fn gpu_times(&self) -> Option<GpuTimes> {
        let t = self.timer.as_ref()?;
        if t.frames == 0 {
            return None;
        }
        let shadow_ms = if t.shadow_frames > 0 { t.shadow_s * 1e3 / t.shadow_frames as f64 } else { 0.0 };
        Some(GpuTimes { frames: t.frames, frame_ms: t.frame_s * 1e3 / t.frames as f64, shadow_ms })
    }

    /// Upload a static mesh to GPU memory; it is drawn every frame from now on.
    pub fn add_static_mesh(&mut self, mesh: &StaticMesh) -> Result<()> {
        if let Some(gpu) = self.upload_mesh(&mesh.vertices, &mesh.indices)? {
            self.static_meshes.push(GpuStaticMesh { gpu, origin: mesh.origin, material: mesh.material });
        }
        Ok(())
    }

    /// Upload a mesh to GPU memory once; draw it any number of times per
    /// frame through `Scene::meshes`. Blocks until the copy is done (a load
    /// time call).
    pub fn add_mesh(&mut self, mesh: &Mesh) -> Result<MeshId> {
        if mesh.indices.iter().any(|&i| i as usize >= mesh.vertices.len()) {
            return Err(Error::new(HRESULT(-1), "mesh index out of range"));
        }
        let gpu = self.upload_mesh(&mesh.vertices, &mesh.indices)?;
        self.meshes.push(gpu);
        Ok(MeshId((self.meshes.len() - 1) as u32))
    }

    /// Vertex and index buffers in GPU memory; None if there is nothing to
    /// draw.
    fn upload_mesh(&mut self, vertices: &[MeshVertex], indices: &[u32]) -> Result<Option<GpuMesh>> {
        if indices.is_empty() || vertices.is_empty() {
            return Ok(None);
        }
        let (center, radius) = bounding_sphere(vertices.iter().map(|v| v.position));
        let center = Vec3::new(f64::from(center[0]), f64::from(center[1]), f64::from(center[2]));
        let vb = self.upload_static(as_bytes(vertices))?;
        let ib = self.upload_static(as_bytes(indices))?;
        // SAFETY: querying addresses of buffers we own.
        let (vb_address, ib_address) = unsafe { (vb.GetGPUVirtualAddress(), ib.GetGPUVirtualAddress()) };
        Ok(Some(GpuMesh {
            vbv: D3D12_VERTEX_BUFFER_VIEW {
                BufferLocation: vb_address,
                SizeInBytes: std::mem::size_of_val(vertices) as u32,
                StrideInBytes: size_of::<MeshVertex>() as u32,
            },
            ibv: D3D12_INDEX_BUFFER_VIEW {
                BufferLocation: ib_address,
                SizeInBytes: std::mem::size_of_val(indices) as u32,
                Format: DXGI_FORMAT_R32_UINT,
            },
            index_count: indices.len() as u32,
            center,
            radius: f64::from(radius),
            _vertices: vb,
            _indices: ib,
        }))
    }

    /// Copy `data` into a new default-heap (GPU-local) buffer, through a
    /// temporary upload buffer. Blocks until the copy is done.
    fn upload_static(&mut self, data: &[u8]) -> Result<ID3D12Resource> {
        let staging = upload_buffer(&self.device, data)?;
        let heap = D3D12_HEAP_PROPERTIES { Type: D3D12_HEAP_TYPE_DEFAULT, ..Default::default() };
        let desc = buffer_desc(data.len() as u64);
        self.wait_idle()?;
        // SAFETY: resources created and used on our own queue; we wait for
        // the copy to finish before the staging buffer drops.
        unsafe {
            let mut buffer: Option<ID3D12Resource> = None;
            self.device.CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &desc, D3D12_RESOURCE_STATE_COMMON, None, &mut buffer)?;
            let buffer = buffer.ok_or_else(Error::empty)?;
            let alloc = &self.allocators[0];
            alloc.Reset()?;
            self.list.Reset(alloc, None)?;
            self.list.CopyBufferRegion(&buffer, 0, &staging, 0, data.len() as u64);
            self.list.ResourceBarrier(&[transition(&buffer, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_GENERIC_READ)]);
            self.list.Close()?;
            self.queue.ExecuteCommandLists(&[Some(self.list.cast()?)]);
            self.wait_idle()?;
            Ok(buffer)
        }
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
        for px in rgba.chunks_exact_mut(4) {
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
        self.depth = None;
        self.msaa_targets = None;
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

    /// This frame slot's constants: the shadow cascades.
    fn write_frame_constants(&self, idx: usize, cascades: &[Cascade; CASCADES]) -> Result<()> {
        let c = FrameConstants {
            shadow_proj: cascades.map(|c| c.view_proj),
            shadow_params: cascades.map(|c| [c.texel as f32, c.depth_per_metre as f32, 1.0 / SHADOW_MAP_SIZE as f32, 0.0]),
            shadow_on: [if self.shadow.is_some() { 1.0 } else { 0.0 }, 0.0, 0.0, 0.0],
        };
        let bytes = as_bytes(std::slice::from_ref(&c));
        let offset = idx * FRAME_CONSTANTS_STRIDE as usize;
        // SAFETY: the buffer holds FRAME_COUNT slots of 256 bytes and the
        // constants fit in one (asserted at compile time); the GPU is done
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
        if f > 0.0 && ticks[0] <= ticks[1] && ticks[1] <= ticks[2] {
            t.frames += 1;
            t.frame_s += (ticks[2] - ticks[0]) as f64 / f;
            if t.with_shadows[idx] {
                t.shadow_frames += 1;
                t.shadow_s += (ticks[1] - ticks[0]) as f64 / f;
            }
        }
        Ok(())
    }

    fn create_size_dependent(&mut self) -> Result<()> {
        let rtv_desc = D3D12_RENDER_TARGET_VIEW_DESC { Format: RTV_FORMAT, ViewDimension: D3D12_RTV_DIMENSION_TEXTURE2D, ..Default::default() };
        // SAFETY: descriptor writes into heaps we own; resources created here.
        unsafe {
            for i in 0..FRAME_COUNT {
                let buffer: ID3D12Resource = self.swap_chain.GetBuffer(i as u32)?;
                self.device.CreateRenderTargetView(&buffer, Some(&rtv_desc), self.rtv(i));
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
            let depth = texture(
                DEPTH_FORMAT,
                self.samples,
                D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL,
                D3D12_RESOURCE_STATE_DEPTH_WRITE,
                &depth_clear,
            )?;
            let dsv_desc = D3D12_DEPTH_STENCIL_VIEW_DESC {
                Format: DEPTH_FORMAT,
                ViewDimension: if self.samples > 1 { D3D12_DSV_DIMENSION_TEXTURE2DMS } else { D3D12_DSV_DIMENSION_TEXTURE2D },
                ..Default::default()
            };
            self.device.CreateDepthStencilView(&depth, Some(&dsv_desc), self.dsv_heap.GetCPUDescriptorHandleForHeapStart());
            self.depth = Some(depth);

            if self.samples > 1 {
                let color_clear = D3D12_CLEAR_VALUE { Format: RTV_FORMAT, Anonymous: D3D12_CLEAR_VALUE_0 { Color: SKY } };
                let color = texture(
                    TYPELESS_FORMAT,
                    self.samples,
                    D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET,
                    D3D12_RESOURCE_STATE_RENDER_TARGET,
                    &color_clear,
                )?;
                let ms_desc = D3D12_RENDER_TARGET_VIEW_DESC {
                    Format: RTV_FORMAT,
                    ViewDimension: D3D12_RTV_DIMENSION_TEXTURE2DMS,
                    ..Default::default()
                };
                self.device.CreateRenderTargetView(&color, Some(&ms_desc), self.rtv(FRAME_COUNT));
                let resolved = texture(
                    TYPELESS_FORMAT,
                    1,
                    D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET,
                    D3D12_RESOURCE_STATE_RESOLVE_DEST,
                    &color_clear,
                )?;
                self.msaa_targets = Some(MsaaTargets { color, resolved });
            }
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

    /// Write the overlay's rectangles into this frame's upload buffer as
    /// clip-space triangles. Returns the vertex count.
    fn write_overlay(&self, idx: usize, scene: &Scene) -> Result<u32> {
        let rects = &scene.overlay.rects()[..scene.overlay.rects().len().min(MAX_OVERLAY_RECTS)];
        if rects.is_empty() {
            return Ok(0);
        }
        let (sx, sy) = (2.0 / self.width as f32, 2.0 / self.height as f32);
        let mut v = Vec::with_capacity(rects.len() * 6);
        for r in rects {
            let (x0, x1) = (r.x * sx - 1.0, (r.x + r.w) * sx - 1.0);
            let (y0, y1) = (1.0 - r.y * sy, 1.0 - (r.y + r.h) * sy);
            let c = r.color;
            let p = |x, y| OverlayVertex { pos: [x, y], color: c };
            v.extend([p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y0), p(x1, y1), p(x0, y1)]);
        }
        let bytes = as_bytes(&v);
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
            self.collect_gpu_times(idx)?;
            let overlay_vertices = self.write_overlay(idx, scene)?;
            let cascades = Cascade::fit(scene.shadow_focus.unwrap_or(scene.camera.position), scene.camera.position);
            self.write_frame_constants(idx, &cascades)?;

            let alloc = &self.allocators[idx];
            alloc.Reset()?;
            let list = &self.list;
            list.Reset(alloc, &self.mesh_pso)?;
            list.SetGraphicsRootSignature(&self.root_signature);
            list.SetDescriptorHeaps(&[Some(self.srv_heap.clone())]);
            let frame_slot = self.frame_constants.GetGPUVirtualAddress() + idx as u64 * FRAME_CONSTANTS_STRIDE;
            list.SetGraphicsRootConstantBufferView(1, frame_slot);
            list.SetGraphicsRootDescriptorTable(2, self.srv_heap.GetGPUDescriptorHandleForHeapStart());
            let timestamp = |k: u32| {
                if let Some(t) = &self.timer {
                    list.EndQuery(&t.heap, D3D12_QUERY_TYPE_TIMESTAMP, idx as u32 * TIMESTAMPS + k);
                }
            };
            timestamp(0);

            let back = &self.back_buffers[idx];
            let (scene_rtv, msaa) = match &self.msaa_targets {
                Some(t) => (self.rtv(FRAME_COUNT), Some(t)),
                None => {
                    list.ResourceBarrier(&[transition(back, D3D12_RESOURCE_STATE_PRESENT, D3D12_RESOURCE_STATE_RENDER_TARGET)]);
                    (self.rtv(idx), None)
                }
            };
            let dsv = self.dsv_heap.GetCPUDescriptorHandleForHeapStart();
            list.OMSetRenderTargets(1, Some(&scene_rtv), false, Some(&dsv));
            list.ClearRenderTargetView(scene_rtv, &SKY, None);
            list.ClearDepthStencilView(dsv, D3D12_CLEAR_FLAG_DEPTH, 0.0, 0, None);
            list.IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);

            let cam = scene.camera;
            let paved = if scene.paved_ground { 1.0 } else { 0.0 };
            let camera = [cam.position.x.rem_euclid(100.0) as f32, cam.position.y.rem_euclid(100.0) as f32, cam.position.z as f32, paved];
            let draw = |c: &DrawConstants, index_count: u32, first_index: u32, base_vertex: i32| {
                list.SetGraphicsRoot32BitConstants(0, ROOT_CONSTANT_COUNT, c as *const DrawConstants as *const c_void, 0);
                list.DrawIndexedInstanced(index_count, 1, first_index, base_vertex, 0);
            };
            // Ground: a 20 km quad under the camera, just below the z = 0
            // plane so terrain-level track geometry draws over it cleanly.
            let half = 10_000.0f32;
            let mut ground = [0.0f32; 16];
            ground[0] = half;
            ground[5] = half;
            ground[10] = 1.0;
            ground[11] = (-cam.position.z - 0.05) as f32;
            ground[15] = 1.0;
            let ground = ObjectConstants::new(ground, &Material::default(), [1.0; 4]);
            // Per-object constants once per frame, shared by every view and
            // the shadow pass, with world bounding spheres (for culling
            // shadow casters per cascade).
            let boxes: Vec<(ObjectConstants, Vec3, f64)> = scene
                .boxes
                .iter()
                .map(|b| {
                    let c = ObjectConstants::new(box_world(b, cam.position), &Material::matte(b.color), normal_scale(b.size));
                    (c, b.center, 0.5 * b.size.length())
                })
                .collect();
            let statics: Vec<(&GpuMesh, ObjectConstants, Vec3, f64)> = self
                .static_meshes
                .iter()
                .map(|m| {
                    let c = ObjectConstants::new(mesh_world(m.origin, cam.position), &m.material, [1.0; 4]);
                    (&m.gpu, c, m.origin + m.gpu.center, m.gpu.radius)
                })
                .collect();
            let instances: Vec<(&GpuMesh, ObjectConstants, Vec3, f64)> = scene
                .meshes
                .iter()
                .filter_map(|i| {
                    let gpu = self.meshes.get(i.mesh.0 as usize)?.as_ref()?;
                    let world = instance_world(i.position, i.orientation, i.scale, cam.position);
                    let c = ObjectConstants::new(world, &i.material, normal_scale(i.scale));
                    let s = i.scale;
                    let center = i.position + i.orientation.rotate(Vec3::new(gpu.center.x * s.x, gpu.center.y * s.y, gpu.center.z * s.z));
                    let radius = gpu.radius * s.x.abs().max(s.y.abs()).max(s.z.abs());
                    Some((gpu, c, center, radius))
                })
                .collect();

            // Shadow pass: each cascade's depth seen from the sun, with only
            // the casters that can reach it.
            if let Some(sm) = &self.shadow {
                apex_core::profile_scope!("shadow pass");
                list.ResourceBarrier(&[transition(&sm.texture, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE, D3D12_RESOURCE_STATE_DEPTH_WRITE)]);
                list.SetPipelineState(&sm.pso);
                let size = SHADOW_MAP_SIZE;
                list.RSSetViewports(&[D3D12_VIEWPORT { Width: size as f32, Height: size as f32, MaxDepth: 1.0, ..Default::default() }]);
                list.RSSetScissorRects(&[RECT { left: 0, top: 0, right: size as i32, bottom: size as i32 }]);
                for (k, cascade) in cascades.iter().enumerate() {
                    let shadow_dsv = self.dsv(1 + k);
                    list.OMSetRenderTargets(0, None, false, Some(&shadow_dsv));
                    list.ClearDepthStencilView(shadow_dsv, D3D12_CLEAR_FLAG_DEPTH, 0.0, 0, None);
                    list.IASetVertexBuffers(0, Some(&[self.vbv]));
                    list.IASetIndexBuffer(Some(&self.ibv));
                    for (b, center, radius) in &boxes {
                        if cascade.may_cast(*center, *radius) {
                            draw(&b.with(cascade.view_proj, camera), CUBE_INDICES, 0, 0);
                        }
                    }
                    let mut bound: Option<*const GpuMesh> = None;
                    for (m, c, center, radius) in statics.iter().chain(&instances) {
                        if !cascade.may_cast(*center, *radius) {
                            continue;
                        }
                        let id = *m as *const GpuMesh;
                        if bound != Some(id) {
                            list.IASetVertexBuffers(0, Some(&[m.vbv]));
                            list.IASetIndexBuffer(Some(&m.ibv));
                            bound = Some(id);
                        }
                        draw(&c.with(cascade.view_proj, camera), m.index_count, 0, 0);
                    }
                }
                list.ResourceBarrier(&[transition(&sm.texture, D3D12_RESOURCE_STATE_DEPTH_WRITE, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE)]);
                list.OMSetRenderTargets(1, Some(&scene_rtv), false, Some(&dsv));
            }
            timestamp(1);

            for (x, w, view_proj) in views(scene, self.width, self.height) {
                list.RSSetViewports(&[D3D12_VIEWPORT {
                    TopLeftX: x as f32,
                    Width: w as f32,
                    Height: self.height as f32,
                    MaxDepth: 1.0,
                    ..Default::default()
                }]);
                list.RSSetScissorRects(&[RECT { left: x as i32, top: 0, right: (x + w) as i32, bottom: self.height as i32 }]);
                list.IASetVertexBuffers(0, Some(&[self.vbv]));
                list.IASetIndexBuffer(Some(&self.ibv));

                list.SetPipelineState(&self.ground_pso);
                draw(&ground.with(view_proj, camera), QUAD_INDICES, CUBE_INDICES, CUBE_VERTICES);

                list.SetPipelineState(&self.mesh_pso);
                for (b, _, _) in &boxes {
                    draw(&b.with(view_proj, camera), CUBE_INDICES, 0, 0);
                }

                if !statics.is_empty() || !instances.is_empty() {
                    list.SetPipelineState(&self.colored_pso);
                    // Buffers are bound only when the mesh changes, so the
                    // same mesh drawn many times in a row binds once.
                    let mut bound: Option<*const GpuMesh> = None;
                    for (m, c, _, _) in statics.iter().chain(&instances) {
                        let id = *m as *const GpuMesh;
                        if bound != Some(id) {
                            list.IASetVertexBuffers(0, Some(&[m.vbv]));
                            list.IASetIndexBuffer(Some(&m.ibv));
                            bound = Some(id);
                        }
                        draw(&c.with(view_proj, camera), m.index_count, 0, 0);
                    }
                }
            }

            if let Some(t) = msaa {
                // Resolve as sRGB (linear-light average), then copy into the
                // back buffer, which the overlay is drawn onto.
                list.ResourceBarrier(&[
                    transition(&t.color, D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_RESOLVE_SOURCE),
                ]);
                list.ResolveSubresource(&t.resolved, 0, &t.color, 0, RTV_FORMAT);
                list.ResourceBarrier(&[
                    transition(&t.resolved, D3D12_RESOURCE_STATE_RESOLVE_DEST, D3D12_RESOURCE_STATE_COPY_SOURCE),
                    transition(back, D3D12_RESOURCE_STATE_PRESENT, D3D12_RESOURCE_STATE_COPY_DEST),
                ]);
                list.CopyResource(back, &t.resolved);
                list.ResourceBarrier(&[
                    transition(back, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_RENDER_TARGET),
                    transition(&t.resolved, D3D12_RESOURCE_STATE_COPY_SOURCE, D3D12_RESOURCE_STATE_RESOLVE_DEST),
                    transition(&t.color, D3D12_RESOURCE_STATE_RESOLVE_SOURCE, D3D12_RESOURCE_STATE_RENDER_TARGET),
                ]);
            }

            if overlay_vertices > 0 {
                let rtv = self.rtv(idx);
                list.OMSetRenderTargets(1, Some(&rtv), false, None);
                list.RSSetViewports(&[D3D12_VIEWPORT {
                    Width: self.width as f32,
                    Height: self.height as f32,
                    MaxDepth: 1.0,
                    ..Default::default()
                }]);
                list.RSSetScissorRects(&[RECT { left: 0, top: 0, right: self.width as i32, bottom: self.height as i32 }]);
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
            if std::mem::take(&mut self.screenshot_requested) {
                let desc = back.GetDesc();
                let mut layout = D3D12_PLACED_SUBRESOURCE_FOOTPRINT::default();
                let mut total = 0u64;
                self.device.GetCopyableFootprints(&desc, 0, 1, 0, Some(&mut layout), None, None, Some(&mut total));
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
                let buffer = buffer.ok_or_else(Error::empty)?;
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

            timestamp(2);
            if let Some(t) = &self.timer {
                let first = idx as u32 * TIMESTAMPS;
                list.ResolveQueryData(&t.heap, D3D12_QUERY_TYPE_TIMESTAMP, first, TIMESTAMPS, &t.readback, u64::from(first) * 8);
            }
            let with_shadows = self.shadow.is_some();
            if let Some(t) = &mut self.timer {
                t.pending[idx] = true;
                t.with_shadows[idx] = with_shadows;
            }

            list.Close()?;
            self.queue.ExecuteCommandLists(&[Some(list.cast()?)]);
            // A screenshot frame is not presented: the back buffer stays
            // current and the next frame draws over it. Nothing went to the
            // swapchain, so the latency waitable will not signal for it:
            // the next frame must not wait on it again.
            if readback.is_none() {
                apex_core::profile_scope!("present");
                self.swap_chain.Present(1, DXGI_PRESENT(0)).ok()?;
                self.frames += 1;
            } else {
                self.frame_ready = true;
            }

            self.fence_value += 1;
            self.queue.Signal(&self.fence, self.fence_value)?;
            self.frame_fence[idx] = self.fence_value;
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
        // SAFETY: handles owned by self, closed once.
        unsafe {
            let _ = CloseHandle(self.fence_event);
            let _ = CloseHandle(self.latency_waitable);
        }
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
fn create_timer(device: &ID3D12Device, queue: &ID3D12CommandQueue) -> Result<GpuTimer> {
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
            frames: 0,
            frame_s: 0.0,
            shadow_frames: 0,
            shadow_s: 0.0,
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
/// ground and track face the sun, so they are culled here: they receive
/// shadows but never cast them, as on level ground they could not. Depth
/// clipping is off so casters nearer the sun than the cascade's near plane
/// are clamped onto it instead of lost.
fn create_shadow_pso(
    device: &ID3D12Device,
    root: &ID3D12RootSignature,
    vs: &ID3DBlob,
    layout: &[D3D12_INPUT_ELEMENT_DESC],
) -> Result<ID3D12PipelineState> {
    // SAFETY: the bytecode blob and the layout array outlive the call. The
    // root signature is copied without AddRef into a ManuallyDrop: balanced.
    unsafe {
        let desc = D3D12_GRAPHICS_PIPELINE_STATE_DESC {
            pRootSignature: transmute_copy(root),
            VS: bytecode(vs),
            BlendState: D3D12_BLEND_DESC::default(),
            SampleMask: u32::MAX,
            RasterizerState: D3D12_RASTERIZER_DESC {
                FillMode: D3D12_FILL_MODE_SOLID,
                CullMode: D3D12_CULL_MODE_FRONT,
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
        device.CreateGraphicsPipelineState(&desc)
    }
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
        .find(|&n| n <= requested && supports(RTV_FORMAT, n) && supports(DEPTH_FORMAT, n))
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

/// Root signature: per-draw constants (b0), the per-frame constant buffer
/// (b1), the shadow map (t0) and its comparison sampler (s0).
fn create_root_signature(device: &ID3D12Device) -> Result<ID3D12RootSignature> {
    let shadow_range = D3D12_DESCRIPTOR_RANGE {
        RangeType: D3D12_DESCRIPTOR_RANGE_TYPE_SRV,
        NumDescriptors: 1,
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
        D3D12_ROOT_PARAMETER {
            ParameterType: D3D12_ROOT_PARAMETER_TYPE_CBV,
            Anonymous: D3D12_ROOT_PARAMETER_0 { Descriptor: D3D12_ROOT_DESCRIPTOR { ShaderRegister: 1, RegisterSpace: 0 } },
            ShaderVisibility: D3D12_SHADER_VISIBILITY_PIXEL,
        },
        D3D12_ROOT_PARAMETER {
            ParameterType: D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE,
            Anonymous: D3D12_ROOT_PARAMETER_0 {
                DescriptorTable: D3D12_ROOT_DESCRIPTOR_TABLE { NumDescriptorRanges: 1, pDescriptorRanges: &shadow_range },
            },
            ShaderVisibility: D3D12_SHADER_VISIBILITY_PIXEL,
        },
    ];
    // Bilinear depth comparison (2x2 PCF per tap); lit where the
    // receiver's reverse-Z depth is at least the stored one.
    let sampler = D3D12_STATIC_SAMPLER_DESC {
        Filter: D3D12_FILTER_COMPARISON_MIN_MAG_LINEAR_MIP_POINT,
        AddressU: D3D12_TEXTURE_ADDRESS_MODE_CLAMP,
        AddressV: D3D12_TEXTURE_ADDRESS_MODE_CLAMP,
        AddressW: D3D12_TEXTURE_ADDRESS_MODE_CLAMP,
        ComparisonFunc: D3D12_COMPARISON_FUNC_GREATER_EQUAL,
        MaxLOD: 0.0,
        ShaderRegister: 0,
        RegisterSpace: 0,
        ShaderVisibility: D3D12_SHADER_VISIBILITY_PIXEL,
        ..Default::default()
    };
    let desc = D3D12_ROOT_SIGNATURE_DESC {
        NumParameters: params.len() as u32,
        pParameters: params.as_ptr(),
        NumStaticSamplers: 1,
        pStaticSamplers: &sampler,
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
        device.CreateRootSignature(0, blob_bytes(&blob))
    }
}

fn compile(entry: PCSTR, target: PCSTR) -> Result<ID3DBlob> {
    let flags = if cfg!(debug_assertions) {
        D3DCOMPILE_DEBUG | D3DCOMPILE_SKIP_OPTIMIZATION
    } else {
        D3DCOMPILE_OPTIMIZATION_LEVEL3
    };
    let mut code: Option<ID3DBlob> = None;
    let mut errors: Option<ID3DBlob> = None;
    // SAFETY: source string outlives the call; outputs are owned blobs.
    unsafe {
        let r = D3DCompile(
            SHADERS.as_ptr() as *const c_void,
            SHADERS.len(),
            s!("shaders.hlsl"),
            None,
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
            return Err(Error::new(e.code(), format!("shader compile failed: {msg}")));
        }
    }
    code.ok_or_else(Error::empty)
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

/// Vertex layout: position and normal, plus a colour for static meshes.
fn input_layout(colored: bool) -> Vec<D3D12_INPUT_ELEMENT_DESC> {
    let f3 = DXGI_FORMAT_R32G32B32_FLOAT;
    let mut layout = vec![element(s!("POSITION"), f3, 0), element(s!("NORMAL"), f3, 12)];
    if colored {
        layout.push(element(s!("COLOR"), f3, 24));
    }
    layout
}

/// Overlay vertex layout: clip-space xy and RGBA.
fn overlay_layout() -> Vec<D3D12_INPUT_ELEMENT_DESC> {
    vec![
        element(s!("POSITION"), DXGI_FORMAT_R32G32_FLOAT, 0),
        element(s!("COLOR"), DXGI_FORMAT_R32G32B32A32_FLOAT, 8),
    ]
}

#[derive(Debug, Clone, Copy)]
enum PsoKind {
    /// 3D: depth-tested, back faces culled, multisampled.
    Scene { samples: u32 },
    /// 2D overlay: alpha-blended over the resolved image, no depth.
    Overlay,
}

fn create_pso(
    device: &ID3D12Device,
    root: &ID3D12RootSignature,
    vs: &ID3DBlob,
    ps: &ID3DBlob,
    layout: &[D3D12_INPUT_ELEMENT_DESC],
    kind: PsoKind,
) -> Result<ID3D12PipelineState> {
    let overlay = matches!(kind, PsoKind::Overlay);
    let samples = match kind {
        PsoKind::Scene { samples } => samples,
        PsoKind::Overlay => 1,
    };
    let mut blend = [D3D12_RENDER_TARGET_BLEND_DESC::default(); 8];
    blend[0] = D3D12_RENDER_TARGET_BLEND_DESC {
        BlendEnable: overlay.into(),
        LogicOpEnable: false.into(),
        SrcBlend: if overlay { D3D12_BLEND_SRC_ALPHA } else { D3D12_BLEND_ONE },
        DestBlend: if overlay { D3D12_BLEND_INV_SRC_ALPHA } else { D3D12_BLEND_ZERO },
        BlendOp: D3D12_BLEND_OP_ADD,
        SrcBlendAlpha: D3D12_BLEND_ONE,
        DestBlendAlpha: if overlay { D3D12_BLEND_INV_SRC_ALPHA } else { D3D12_BLEND_ZERO },
        BlendOpAlpha: D3D12_BLEND_OP_ADD,
        LogicOp: D3D12_LOGIC_OP_NOOP,
        RenderTargetWriteMask: D3D12_COLOR_WRITE_ENABLE_ALL.0 as u8,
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
                CullMode: if overlay { D3D12_CULL_MODE_NONE } else { D3D12_CULL_MODE_BACK },
                FrontCounterClockwise: true.into(),
                DepthClipEnable: true.into(),
                ..Default::default()
            },
            DepthStencilState: D3D12_DEPTH_STENCIL_DESC {
                DepthEnable: (!overlay).into(),
                DepthWriteMask: if overlay { D3D12_DEPTH_WRITE_MASK_ZERO } else { D3D12_DEPTH_WRITE_MASK_ALL },
                DepthFunc: D3D12_COMPARISON_FUNC_GREATER, // reverse-Z
                ..Default::default()
            },
            InputLayout: D3D12_INPUT_LAYOUT_DESC { pInputElementDescs: layout.as_ptr(), NumElements: layout.len() as u32 },
            PrimitiveTopologyType: D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE,
            NumRenderTargets: 1,
            DSVFormat: if overlay { DXGI_FORMAT_UNKNOWN } else { DEPTH_FORMAT },
            SampleDesc: DXGI_SAMPLE_DESC { Count: samples, Quality: 0 },
            ..Default::default()
        };
        desc.RTVFormats[0] = RTV_FORMAT;
        device.CreateGraphicsPipelineState(&desc)
    }
}

fn bytecode(blob: &ID3DBlob) -> D3D12_SHADER_BYTECODE {
    // SAFETY: the blob outlives every use of the returned struct.
    unsafe { D3D12_SHADER_BYTECODE { pShaderBytecode: blob.GetBufferPointer(), BytecodeLength: blob.GetBufferSize() } }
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
/// geometry, the overlay's per-frame vertices, and staging for static
/// meshes (see `upload_static`).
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
