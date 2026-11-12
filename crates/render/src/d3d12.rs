//! Direct3D 12 backend.

use crate::{Mat4, MeshVertex, Scene, StaticMesh, box_world, mesh_world, view_projection};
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
use windows::Win32::System::Threading::{CreateEventW, INFINITE, WaitForSingleObject, WaitForSingleObjectEx};
use windows::core::{Error, HRESULT, Interface, PCSTR, Result, s};

const FRAME_COUNT: usize = 2;
const BACKBUFFER_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R8G8B8A8_UNORM;
/// The flip model forbids sRGB swapchain formats but allows sRGB views:
/// shaders output linear colour and the hardware encodes it.
const RTV_FORMAT: DXGI_FORMAT = DXGI_FORMAT_R8G8B8A8_UNORM_SRGB;
const DEPTH_FORMAT: DXGI_FORMAT = DXGI_FORMAT_D32_FLOAT;
const SWAPCHAIN_FLAGS: DXGI_SWAP_CHAIN_FLAG = DXGI_SWAP_CHAIN_FLAG_FRAME_LATENCY_WAITABLE_OBJECT;
/// Linear sky colour, matching the shader's fog colour.
const SKY: [f32; 4] = [0.35, 0.55, 0.85, 1.0];

const SHADERS: &str = include_str!("shaders.hlsl");

#[repr(C)]
#[derive(Clone, Copy)]
struct Vertex {
    pos: [f32; 3],
    nrm: [f32; 3],
}

/// Root constants; layout matches `cbuffer Draw` in the shaders.
#[repr(C)]
#[derive(Clone, Copy)]
struct DrawConstants {
    view_proj: Mat4,
    world: Mat4,
    color: [f32; 4],
    camera: [f32; 4],
}
const ROOT_CONSTANT_COUNT: u32 = (size_of::<DrawConstants>() / 4) as u32;

/// A static mesh in GPU memory.
#[derive(Debug)]
struct GpuMesh {
    _vertices: ID3D12Resource,
    _indices: ID3D12Resource,
    vbv: D3D12_VERTEX_BUFFER_VIEW,
    ibv: D3D12_INDEX_BUFFER_VIEW,
    index_count: u32,
    origin: Vec3,
}

// Index ranges inside the shared index buffer.
const CUBE_INDICES: u32 = 36;
const CUBE_VERTICES: i32 = 24;
const QUAD_INDICES: u32 = 6;

#[derive(Debug)]
pub struct Renderer {
    device: ID3D12Device,
    queue: ID3D12CommandQueue,
    swap_chain: IDXGISwapChain3,
    latency_waitable: HANDLE,
    rtv_heap: ID3D12DescriptorHeap,
    rtv_size: usize,
    dsv_heap: ID3D12DescriptorHeap,
    back_buffers: Vec<ID3D12Resource>,
    depth: Option<ID3D12Resource>,
    allocators: Vec<ID3D12CommandAllocator>,
    list: ID3D12GraphicsCommandList,
    root_signature: ID3D12RootSignature,
    mesh_pso: ID3D12PipelineState,
    ground_pso: ID3D12PipelineState,
    colored_pso: ID3D12PipelineState,
    static_meshes: Vec<GpuMesh>,
    _vertex_buffer: ID3D12Resource,
    _index_buffer: ID3D12Resource,
    vbv: D3D12_VERTEX_BUFFER_VIEW,
    ibv: D3D12_INDEX_BUFFER_VIEW,
    fence: ID3D12Fence,
    fence_event: HANDLE,
    fence_value: u64,
    frame_fence: [u64; FRAME_COUNT],
    width: u32,
    height: u32,
    frames: u64,
}

impl Renderer {
    pub fn new(hwnd: HWND, width: u32, height: u32) -> Result<Self> {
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
                NumDescriptors: FRAME_COUNT as u32,
                ..Default::default()
            })?;
            let rtv_size = device.GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_RTV) as usize;
            let dsv_heap: ID3D12DescriptorHeap = device.CreateDescriptorHeap(&D3D12_DESCRIPTOR_HEAP_DESC {
                Type: D3D12_DESCRIPTOR_HEAP_TYPE_DSV,
                NumDescriptors: 1,
                ..Default::default()
            })?;

            let allocators = (0..FRAME_COUNT)
                .map(|_| device.CreateCommandAllocator::<ID3D12CommandAllocator>(D3D12_COMMAND_LIST_TYPE_DIRECT))
                .collect::<Result<Vec<_>>>()?;
            let list: ID3D12GraphicsCommandList =
                device.CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, &allocators[0], None)?;
            list.Close()?;

            let root_signature = create_root_signature(&device)?;
            let vs = compile(s!("vs_main"), s!("vs_5_1"))?;
            let layout = input_layout(false);
            let mesh_pso = create_pso(&device, &root_signature, &vs, &compile(s!("ps_mesh"), s!("ps_5_1"))?, &layout)?;
            let ground_pso = create_pso(&device, &root_signature, &vs, &compile(s!("ps_ground"), s!("ps_5_1"))?, &layout)?;
            let colored_pso = create_pso(
                &device,
                &root_signature,
                &compile(s!("vs_colored"), s!("vs_5_1"))?,
                &compile(s!("ps_colored"), s!("ps_5_1"))?,
                &input_layout(true),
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

            let fence: ID3D12Fence = device.CreateFence(0, D3D12_FENCE_FLAG_NONE)?;
            let fence_event = CreateEventW(None, false, false, None)?;

            let mut r = Self {
                device,
                queue,
                swap_chain,
                latency_waitable,
                rtv_heap,
                rtv_size,
                dsv_heap,
                back_buffers: Vec::new(),
                depth: None,
                allocators,
                list,
                root_signature,
                mesh_pso,
                ground_pso,
                colored_pso,
                static_meshes: Vec::new(),
                _vertex_buffer: vertex_buffer,
                _index_buffer: index_buffer,
                vbv,
                ibv,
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

    /// Upload a static mesh to GPU memory; it is drawn every frame from now on.
    pub fn add_static_mesh(&mut self, mesh: &StaticMesh) -> Result<()> {
        if mesh.indices.is_empty() {
            return Ok(());
        }
        let vertices = self.upload_static(as_bytes(&mesh.vertices))?;
        let indices = self.upload_static(as_bytes(&mesh.indices))?;
        // SAFETY: querying addresses of buffers we own.
        let (vb, ib) = unsafe { (vertices.GetGPUVirtualAddress(), indices.GetGPUVirtualAddress()) };
        self.static_meshes.push(GpuMesh {
            vbv: D3D12_VERTEX_BUFFER_VIEW {
                BufferLocation: vb,
                SizeInBytes: std::mem::size_of_val(mesh.vertices.as_slice()) as u32,
                StrideInBytes: size_of::<MeshVertex>() as u32,
            },
            ibv: D3D12_INDEX_BUFFER_VIEW {
                BufferLocation: ib,
                SizeInBytes: std::mem::size_of_val(mesh.indices.as_slice()) as u32,
                Format: DXGI_FORMAT_R32_UINT,
            },
            index_count: mesh.indices.len() as u32,
            origin: mesh.origin,
            _vertices: vertices,
            _indices: indices,
        });
        Ok(())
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

    /// Adapt to a new client size. A zero size (minimised) is ignored.
    pub fn resize(&mut self, width: u32, height: u32) -> Result<()> {
        if width == 0 || height == 0 || (width, height) == (self.width, self.height) {
            return Ok(());
        }
        self.wait_idle()?;
        self.back_buffers.clear();
        self.depth = None;
        // SAFETY: no outstanding references to the old buffers remain.
        unsafe {
            self.swap_chain.ResizeBuffers(FRAME_COUNT as u32, width, height, BACKBUFFER_FORMAT, SWAPCHAIN_FLAGS)?;
        }
        self.width = width;
        self.height = height;
        self.create_size_dependent()
    }

    fn create_size_dependent(&mut self) -> Result<()> {
        // SAFETY: descriptor writes into heaps we own; resources created here.
        unsafe {
            let rtv_desc = D3D12_RENDER_TARGET_VIEW_DESC {
                Format: RTV_FORMAT,
                ViewDimension: D3D12_RTV_DIMENSION_TEXTURE2D,
                ..Default::default()
            };
            let start = self.rtv_heap.GetCPUDescriptorHandleForHeapStart();
            for i in 0..FRAME_COUNT {
                let buffer: ID3D12Resource = self.swap_chain.GetBuffer(i as u32)?;
                let handle = D3D12_CPU_DESCRIPTOR_HANDLE { ptr: start.ptr + i * self.rtv_size };
                self.device.CreateRenderTargetView(&buffer, Some(&rtv_desc), handle);
                self.back_buffers.push(buffer);
            }

            let heap = D3D12_HEAP_PROPERTIES { Type: D3D12_HEAP_TYPE_DEFAULT, ..Default::default() };
            let desc = D3D12_RESOURCE_DESC {
                Dimension: D3D12_RESOURCE_DIMENSION_TEXTURE2D,
                Width: u64::from(self.width),
                Height: self.height,
                DepthOrArraySize: 1,
                MipLevels: 1,
                Format: DEPTH_FORMAT,
                SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
                Flags: D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL,
                ..Default::default()
            };
            let clear = D3D12_CLEAR_VALUE {
                Format: DEPTH_FORMAT,
                Anonymous: D3D12_CLEAR_VALUE_0 { DepthStencil: D3D12_DEPTH_STENCIL_VALUE { Depth: 0.0, Stencil: 0 } },
            };
            let mut depth: Option<ID3D12Resource> = None;
            self.device.CreateCommittedResource(
                &heap,
                D3D12_HEAP_FLAG_NONE,
                &desc,
                D3D12_RESOURCE_STATE_DEPTH_WRITE,
                Some(&clear),
                &mut depth,
            )?;
            let depth = depth.ok_or_else(Error::empty)?;
            self.device.CreateDepthStencilView(&depth, None, self.dsv_heap.GetCPUDescriptorHandleForHeapStart());
            self.depth = Some(depth);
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

    pub fn render(&mut self, scene: &Scene) -> Result<()> {
        // SAFETY: command recording and submission on objects owned by self;
        // root constants point at a local that outlives the call.
        unsafe {
            // Block until the swapchain wants a new frame: this is what keeps
            // latency at one frame instead of a queue of stale ones.
            WaitForSingleObjectEx(self.latency_waitable, 1000, true);
            let idx = self.swap_chain.GetCurrentBackBufferIndex() as usize;
            self.wait_for(self.frame_fence[idx])?;

            let alloc = &self.allocators[idx];
            alloc.Reset()?;
            let list = &self.list;
            list.Reset(alloc, &self.mesh_pso)?;
            list.SetGraphicsRootSignature(&self.root_signature);
            list.RSSetViewports(&[D3D12_VIEWPORT {
                Width: self.width as f32,
                Height: self.height as f32,
                MaxDepth: 1.0,
                ..Default::default()
            }]);
            list.RSSetScissorRects(&[RECT { left: 0, top: 0, right: self.width as i32, bottom: self.height as i32 }]);

            let back = &self.back_buffers[idx];
            list.ResourceBarrier(&[transition(back, D3D12_RESOURCE_STATE_PRESENT, D3D12_RESOURCE_STATE_RENDER_TARGET)]);
            let rtv = D3D12_CPU_DESCRIPTOR_HANDLE { ptr: self.rtv_heap.GetCPUDescriptorHandleForHeapStart().ptr + idx * self.rtv_size };
            let dsv = self.dsv_heap.GetCPUDescriptorHandleForHeapStart();
            list.OMSetRenderTargets(1, Some(&rtv), false, Some(&dsv));
            list.ClearRenderTargetView(rtv, &SKY, None);
            list.ClearDepthStencilView(dsv, D3D12_CLEAR_FLAG_DEPTH, 0.0, 0, None);
            list.IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
            list.IASetVertexBuffers(0, Some(&[self.vbv]));
            list.IASetIndexBuffer(Some(&self.ibv));

            let cam = scene.camera;
            let view_proj = view_projection(&cam, f64::from(self.width) / f64::from(self.height));
            let paved = if scene.paved_ground { 1.0 } else { 0.0 };
            let camera = [cam.position.x.rem_euclid(100.0) as f32, cam.position.y.rem_euclid(100.0) as f32, cam.position.z as f32, paved];
            let draw = |c: &DrawConstants, index_count: u32, first_index: u32, base_vertex: i32| {
                list.SetGraphicsRoot32BitConstants(0, ROOT_CONSTANT_COUNT, c as *const DrawConstants as *const c_void, 0);
                list.DrawIndexedInstanced(index_count, 1, first_index, base_vertex, 0);
            };

            // Ground: a 20 km quad under the camera, just below the z = 0
            // plane so terrain-level track geometry draws over it cleanly.
            list.SetPipelineState(&self.ground_pso);
            let half = 10_000.0f32;
            let mut ground = [0.0f32; 16];
            ground[0] = half;
            ground[5] = half;
            ground[10] = 1.0;
            ground[11] = (-cam.position.z - 0.05) as f32;
            ground[15] = 1.0;
            draw(&DrawConstants { view_proj, world: ground, color: [1.0; 4], camera }, QUAD_INDICES, CUBE_INDICES, CUBE_VERTICES);

            if !self.static_meshes.is_empty() {
                list.SetPipelineState(&self.colored_pso);
                for m in &self.static_meshes {
                    list.IASetVertexBuffers(0, Some(&[m.vbv]));
                    list.IASetIndexBuffer(Some(&m.ibv));
                    let c = DrawConstants { view_proj, world: mesh_world(m.origin, cam.position), color: [1.0; 4], camera };
                    draw(&c, m.index_count, 0, 0);
                }
                list.IASetVertexBuffers(0, Some(&[self.vbv]));
                list.IASetIndexBuffer(Some(&self.ibv));
            }

            list.SetPipelineState(&self.mesh_pso);
            for b in scene.boxes {
                let c = DrawConstants {
                    view_proj,
                    world: box_world(b, cam.position),
                    color: [b.color[0], b.color[1], b.color[2], 1.0],
                    camera,
                };
                draw(&c, CUBE_INDICES, 0, 0);
            }

            list.ResourceBarrier(&[transition(back, D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_PRESENT)]);
            list.Close()?;
            self.queue.ExecuteCommandLists(&[Some(list.cast()?)]);
            self.swap_chain.Present(1, DXGI_PRESENT(0)).ok()?;

            self.fence_value += 1;
            self.queue.Signal(&self.fence, self.fence_value)?;
            self.frame_fence[idx] = self.fence_value;
        }
        self.frames += 1;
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

fn create_root_signature(device: &ID3D12Device) -> Result<ID3D12RootSignature> {
    let param = D3D12_ROOT_PARAMETER {
        ParameterType: D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS,
        Anonymous: D3D12_ROOT_PARAMETER_0 {
            Constants: D3D12_ROOT_CONSTANTS { ShaderRegister: 0, RegisterSpace: 0, Num32BitValues: ROOT_CONSTANT_COUNT },
        },
        ShaderVisibility: D3D12_SHADER_VISIBILITY_ALL,
    };
    let desc = D3D12_ROOT_SIGNATURE_DESC {
        NumParameters: 1,
        pParameters: &param,
        Flags: D3D12_ROOT_SIGNATURE_FLAG_ALLOW_INPUT_ASSEMBLER_INPUT_LAYOUT,
        ..Default::default()
    };
    let mut blob: Option<ID3DBlob> = None;
    let mut errors: Option<ID3DBlob> = None;
    // SAFETY: desc and param outlive the calls; blob contents read in place.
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

/// Vertex layout: position and normal, plus a colour for static meshes.
fn input_layout(colored: bool) -> Vec<D3D12_INPUT_ELEMENT_DESC> {
    let element = |name: PCSTR, offset: u32| D3D12_INPUT_ELEMENT_DESC {
        SemanticName: name,
        Format: DXGI_FORMAT_R32G32B32_FLOAT,
        AlignedByteOffset: offset,
        InputSlotClass: D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA,
        ..Default::default()
    };
    let mut layout = vec![element(s!("POSITION"), 0), element(s!("NORMAL"), 12)];
    if colored {
        layout.push(element(s!("COLOR"), 24));
    }
    layout
}

fn create_pso(
    device: &ID3D12Device,
    root: &ID3D12RootSignature,
    vs: &ID3DBlob,
    ps: &ID3DBlob,
    layout: &[D3D12_INPUT_ELEMENT_DESC],
) -> Result<ID3D12PipelineState> {
    let mut blend = [D3D12_RENDER_TARGET_BLEND_DESC::default(); 8];
    blend[0] = D3D12_RENDER_TARGET_BLEND_DESC {
        BlendEnable: false.into(),
        LogicOpEnable: false.into(),
        SrcBlend: D3D12_BLEND_ONE,
        DestBlend: D3D12_BLEND_ZERO,
        BlendOp: D3D12_BLEND_OP_ADD,
        SrcBlendAlpha: D3D12_BLEND_ONE,
        DestBlendAlpha: D3D12_BLEND_ZERO,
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
                // No culling yet: the box generator's winding has not been
                // verified against the mirrored (right-to-left-handed) view.
                CullMode: D3D12_CULL_MODE_NONE,
                DepthClipEnable: true.into(),
                ..Default::default()
            },
            DepthStencilState: D3D12_DEPTH_STENCIL_DESC {
                DepthEnable: true.into(),
                DepthWriteMask: D3D12_DEPTH_WRITE_MASK_ALL,
                DepthFunc: D3D12_COMPARISON_FUNC_GREATER, // reverse-Z
                ..Default::default()
            },
            InputLayout: D3D12_INPUT_LAYOUT_DESC { pInputElementDescs: layout.as_ptr(), NumElements: layout.len() as u32 },
            PrimitiveTopologyType: D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE,
            NumRenderTargets: 1,
            DSVFormat: DEPTH_FORMAT,
            SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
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
/// geometry, and staging for static meshes (see `upload_static`).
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

/// Unit cube (24 vertices, flat normals) followed by a unit quad in the
/// z = 0 plane (4 vertices, +z normal).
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
