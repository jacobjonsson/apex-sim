use crate::d3d12::card_reach;
use crate::shadow::bounding_sphere;
use crate::texture::BlockArray;
use crate::skin::{self, SkinBlend, SkinnedMesh};
use crate::{Material, Mesh, MeshVertex, PackedMeshTextures, StaticMesh};
use apex_core::math::Vec3;
use std::ffi::c_void;
use windows::Win32::Foundation::HANDLE;
use windows::Win32::Graphics::Direct3D12::*;
use windows::Win32::Graphics::Dxgi::Common::{
    DXGI_FORMAT, DXGI_FORMAT_BC1_TYPELESS, DXGI_FORMAT_BC3_UNORM, DXGI_FORMAT_BC3_UNORM_SRGB, DXGI_FORMAT_BC5_SNORM, DXGI_FORMAT_BC5_UNORM,
    DXGI_FORMAT_BC6H_TYPELESS, DXGI_FORMAT_BC7_UNORM_SRGB, DXGI_SAMPLE_DESC,
};
use windows::core::{Error, HRESULT, Interface, Result};

pub const STAGING_BYTES: u64 = 32 << 20;

const ALIGN: u64 = 256;
const ZEROS: [u8; ALIGN as usize] = [0; ALIGN as usize];

#[derive(Debug, Clone, Copy)]
pub(crate) struct Part {
    pub vertex_offset: u64,
    pub vertex_bytes: u32,
    pub index_offset: u64,
    pub index_bytes: u32,
    pub index_count: u32,
    pub center: Vec3,
    pub radius: f64,
}

#[derive(Debug)]
pub struct PackedMeshes {
    pub(crate) buffer: Option<ID3D12Resource>,
    pub(crate) parts: Vec<Option<Part>>,
}

impl PackedMeshes {
    pub fn len(&self) -> usize {
        self.parts.len()
    }

    pub fn is_empty(&self) -> bool {
        self.parts.is_empty()
    }

    pub fn bytes(&self) -> u64 {
        // SAFETY: reading the description of a buffer we own.
        self.buffer.as_ref().map_or(0, |b| unsafe { b.GetDesc() }.Width)
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct StaticInfo {
    pub origin: Vec3,
    pub material: Material,
    pub draw_range: [f64; 2],
    pub cast_shadows: bool,
    pub shadow_only: bool,
    pub reach: f32,
}

#[derive(Debug)]
pub struct PackedStatics {
    pub(crate) meshes: PackedMeshes,
    pub(crate) info: Vec<StaticInfo>,
}

impl PackedStatics {
    pub fn len(&self) -> usize {
        self.info.len()
    }

    pub fn is_empty(&self) -> bool {
        self.info.is_empty()
    }

    pub fn bytes(&self) -> u64 {
        self.meshes.bytes()
    }
}

#[derive(Debug)]
pub struct PackedSkin {
    pub(crate) source: ID3D12Resource,
    pub(crate) output: ID3D12Resource,
    pub(crate) vertex_count: u32,
    pub(crate) index_offset: u64,
    pub(crate) index_count: u32,
    pub(crate) joint_count: u32,
    pub(crate) blend: SkinBlend,
    pub(crate) bounds: (Vec3, f64),
    pub(crate) spheres: Vec<Option<(Vec3, f64)>>,
}

impl PackedSkin {
    pub fn bytes(&self) -> u64 {
        // SAFETY: reading the descriptions of buffers we own.
        unsafe { self.source.GetDesc().Width + self.output.GetDesc().Width }
    }
}

#[derive(Debug, Clone)]
pub struct MeshPacker {
    device: ID3D12Device,
    queue: ID3D12CommandQueue,
}

impl MeshPacker {
    pub(crate) fn new(device: &ID3D12Device) -> Result<Self> {
        // SAFETY: creating a queue on a device we hold.
        let queue: ID3D12CommandQueue = unsafe {
            device.CreateCommandQueue(&D3D12_COMMAND_QUEUE_DESC { Type: D3D12_COMMAND_LIST_TYPE_COPY, ..Default::default() })?
        };
        Ok(Self { device: device.clone(), queue })
    }

    pub fn pack_meshes(&self, meshes: &[&Mesh]) -> Result<PackedMeshes> {
        let geometry: Vec<(&[MeshVertex], &[u32])> = meshes.iter().map(|m| (m.vertices.as_slice(), m.indices.as_slice())).collect();
        self.pack(&geometry)
    }

    pub fn pack_statics(&self, meshes: &[StaticMesh]) -> Result<PackedStatics> {
        let kept: Vec<&StaticMesh> = meshes.iter().filter(|m| !m.indices.is_empty() && !m.vertices.is_empty()).collect();
        let geometry: Vec<(&[MeshVertex], &[u32])> = kept.iter().map(|m| (m.vertices.as_slice(), m.indices.as_slice())).collect();
        let packed = self.pack(&geometry)?;
        let info = kept
            .iter()
            .map(|m| StaticInfo { origin: m.origin, material: m.material, draw_range: m.draw_range, cast_shadows: m.cast_shadows, shadow_only: m.shadow_only, reach: card_reach(m) })
            .collect();
        Ok(PackedStatics { meshes: packed, info })
    }

    pub fn pack_skinned(&self, mesh: &SkinnedMesh) -> Result<PackedSkin> {
        mesh.check().map_err(|e| Error::new(HRESULT(-1), e))?;
        if mesh.mesh.indices.is_empty() {
            return Err(Error::new(HRESULT(-1), "skinned mesh: no triangles"));
        }
        let sources = skin::sources(mesh);
        let source_bytes = as_bytes(&sources);
        let index_offset = (source_bytes.len() as u64).div_ceil(ALIGN) * ALIGN;
        let size = index_offset + std::mem::size_of_val(mesh.mesh.indices.as_slice()) as u64;
        let source = create_buffer(&self.device, D3D12_HEAP_TYPE_DEFAULT, size, D3D12_RESOURCE_STATE_COMMON)?;
        let mut copy = Copier::new(self, &source, size.min(STAGING_BYTES))?;
        copy.write_at(0, source_bytes)?;
        copy.write_at(index_offset, as_bytes(&mesh.mesh.indices))?;
        copy.finish()?;
        let out_bytes = (mesh.mesh.vertices.len() * std::mem::size_of::<MeshVertex>()) as u64;
        let output = create_buffer_with(&self.device, D3D12_HEAP_TYPE_DEFAULT, out_bytes, D3D12_RESOURCE_STATE_COMMON, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS)?;
        Ok(PackedSkin {
            source,
            output,
            vertex_count: mesh.mesh.vertices.len() as u32,
            index_offset,
            index_count: mesh.mesh.indices.len() as u32,
            joint_count: mesh.joint_count as u32,
            blend: mesh.blend,
            bounds: mesh.bounds,
            spheres: skin::joint_spheres(mesh),
        })
    }

    fn pack(&self, meshes: &[(&[MeshVertex], &[u32])]) -> Result<PackedMeshes> {
        if meshes.iter().any(|(v, i)| i.iter().any(|&i| i as usize >= v.len())) {
            return Err(Error::new(HRESULT(-1), "mesh index out of range"));
        }
        let align = |n: u64| n.div_ceil(ALIGN) * ALIGN;
        let mut size = 0u64;
        let parts: Vec<Option<Part>> = meshes
            .iter()
            .map(|(v, i)| {
                if v.is_empty() || i.is_empty() {
                    return None;
                }
                let (vb, ib) = (std::mem::size_of_val(*v) as u64, std::mem::size_of_val(*i) as u64);
                let vertex_offset = size;
                let index_offset = align(vertex_offset + vb);
                size = align(index_offset + ib);
                let (center, radius) = bounding_sphere(v.iter().map(|p| p.position));
                Some(Part {
                    vertex_offset,
                    vertex_bytes: vb as u32,
                    index_offset,
                    index_bytes: ib as u32,
                    index_count: i.len() as u32,
                    center: Vec3::new(f64::from(center[0]), f64::from(center[1]), f64::from(center[2])),
                    radius: f64::from(radius),
                })
            })
            .collect();
        if size == 0 {
            return Ok(PackedMeshes { buffer: None, parts });
        }
        let buffer = create_buffer(&self.device, D3D12_HEAP_TYPE_DEFAULT, size, D3D12_RESOURCE_STATE_COMMON)?;
        let mut copy = Copier::new(self, &buffer, size.min(STAGING_BYTES))?;
        for ((v, i), part) in meshes.iter().zip(&parts) {
            let Some(part) = part else { continue };
            copy.write_at(part.vertex_offset, as_bytes(v))?;
            copy.write_at(part.index_offset, as_bytes(i))?;
        }
        copy.finish()?;
        Ok(PackedMeshes { buffer: Some(buffer), parts })
    }
}

impl MeshPacker {
    pub(crate) fn upload_texture(&self, desc: &D3D12_RESOURCE_DESC, subresources: &[&[u8]], texel_bytes: usize) -> Result<ID3D12Resource> {
        let count = subresources.len() as u32;
        let mut layouts = vec![D3D12_PLACED_SUBRESOURCE_FOOTPRINT::default(); subresources.len()];
        let mut total = 0u64;
        // SAFETY: the layout array holds `count` entries.
        unsafe { self.device.GetCopyableFootprints(desc, 0, count, 0, Some(layouts.as_mut_ptr()), None, None, Some(&mut total)) };
        let block = if block_compressed(desc.Format) { 4 } else { 1 };
        for (layout, data) in layouts.iter().zip(subresources) {
            let fp = layout.Footprint;
            let row = (fp.Width as usize).div_ceil(block) * texel_bytes;
            if data.len() != row * (fp.Height as usize).div_ceil(block) * fp.Depth as usize {
                return Err(Error::new(HRESULT(-1), "texture subresource has the wrong size"));
            }
        }
        let staging = create_buffer(&self.device, D3D12_HEAP_TYPE_UPLOAD, total.max(1), D3D12_RESOURCE_STATE_GENERIC_READ)?;
        // SAFETY: the staging buffer is `total` bytes, and every row written
        // lies inside it (GetCopyableFootprints' offsets and pitches, sizes
        // checked above). Objects are created on a device we hold; the
        // copy is waited for before `staging` drops (a null event makes
        // SetEventOnCompletion block). Copy locations borrow the resources
        // without AddRef (transmute_copy into ManuallyDrop fields).
        unsafe {
            let mut ptr: *mut c_void = std::ptr::null_mut();
            staging.Map(0, None, Some(&mut ptr))?;
            if ptr.is_null() {
                return Err(Error::new(HRESULT(-1), "Map returned null"));
            }
            let base = ptr as *mut u8;
            for (layout, data) in layouts.iter().zip(subresources) {
                let fp = layout.Footprint;
                let row = (fp.Width as usize).div_ceil(block) * texel_bytes;
                for (y, src) in data.chunks_exact(row).enumerate() {
                    let at = layout.Offset as usize + y * fp.RowPitch as usize;
                    std::ptr::copy_nonoverlapping(src.as_ptr(), base.add(at), row);
                }
            }
            staging.Unmap(0, None);
            let heap = D3D12_HEAP_PROPERTIES { Type: D3D12_HEAP_TYPE_DEFAULT, ..Default::default() };
            let mut texture: Option<ID3D12Resource> = None;
            self.device.CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, desc, D3D12_RESOURCE_STATE_COMMON, None, &mut texture)?;
            let texture = texture.ok_or_else(Error::empty)?;
            let allocator: ID3D12CommandAllocator = self.device.CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_COPY)?;
            let list: ID3D12GraphicsCommandList = self.device.CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_COPY, &allocator, None)?;
            for (i, layout) in layouts.iter().enumerate() {
                let dst = D3D12_TEXTURE_COPY_LOCATION {
                    pResource: std::mem::transmute_copy(&texture),
                    Type: D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX,
                    Anonymous: D3D12_TEXTURE_COPY_LOCATION_0 { SubresourceIndex: i as u32 },
                };
                let src = D3D12_TEXTURE_COPY_LOCATION {
                    pResource: std::mem::transmute_copy(&staging),
                    Type: D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT,
                    Anonymous: D3D12_TEXTURE_COPY_LOCATION_0 { PlacedFootprint: *layout },
                };
                list.CopyTextureRegion(&dst, 0, 0, 0, &src, None);
            }
            list.Close()?;
            let fence: ID3D12Fence = self.device.CreateFence(0, D3D12_FENCE_FLAG_NONE)?;
            self.queue.ExecuteCommandLists(&[Some(list.cast()?)]);
            self.queue.Signal(&fence, 1)?;
            if fence.GetCompletedValue() < 1 {
                fence.SetEventOnCompletion(1, HANDLE::default())?;
            }
            Ok(texture)
        }
    }
}

#[derive(Debug, Clone)]
pub struct UploadedMeshTextures {
    pub(crate) arrays: [(ID3D12Resource, DXGI_FORMAT, u32, u32); 3],
}

impl MeshPacker {
    pub fn upload_mesh_textures(&self, packed: &PackedMeshTextures) -> Result<UploadedMeshTextures> {
        let one = |a: &BlockArray, format: DXGI_FORMAT| -> Result<(ID3D12Resource, DXGI_FORMAT, u32, u32)> {
            let desc = D3D12_RESOURCE_DESC {
                Dimension: D3D12_RESOURCE_DIMENSION_TEXTURE2D,
                Width: a.size as u64,
                Height: a.size as u32,
                DepthOrArraySize: a.layers.len() as u16,
                MipLevels: a.mips() as u16,
                Format: format,
                SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
                ..Default::default()
            };
            let subresources: Vec<&[u8]> = a.layers.iter().flatten().map(Vec::as_slice).collect();
            let texture = self.upload_texture(&desc, &subresources, a.format.block_bytes())?;
            Ok((texture, format, a.layers.len() as u32, a.mips() as u32))
        };
        Ok(UploadedMeshTextures {
            arrays: [one(&packed.color, DXGI_FORMAT_BC3_UNORM_SRGB)?, one(&packed.orm, DXGI_FORMAT_BC3_UNORM)?, one(&packed.normal, DXGI_FORMAT_BC5_UNORM)?],
        })
    }
}

fn block_compressed(format: DXGI_FORMAT) -> bool {
    (DXGI_FORMAT_BC1_TYPELESS.0..=DXGI_FORMAT_BC5_SNORM.0).contains(&format.0) || (DXGI_FORMAT_BC6H_TYPELESS.0..=DXGI_FORMAT_BC7_UNORM_SRGB.0).contains(&format.0)
}

struct Copier<'a> {
    packer: &'a MeshPacker,
    target: &'a ID3D12Resource,
    staging: ID3D12Resource,
    mapped: *mut u8,
    capacity: u64,
    fill: u64,
    start: u64,
    allocator: ID3D12CommandAllocator,
    list: ID3D12GraphicsCommandList,
    fence: ID3D12Fence,
    fence_value: u64,
}

impl<'a> Copier<'a> {
    fn new(packer: &'a MeshPacker, target: &'a ID3D12Resource, capacity: u64) -> Result<Self> {
        let device = &packer.device;
        let staging = create_buffer(device, D3D12_HEAP_TYPE_UPLOAD, capacity, D3D12_RESOURCE_STATE_GENERIC_READ)?;
        // SAFETY: objects created on a device we hold; the staging buffer
        // is mapped whole and stays mapped while it lives (an upload heap
        // allows that).
        unsafe {
            let mut ptr: *mut c_void = std::ptr::null_mut();
            staging.Map(0, None, Some(&mut ptr))?;
            if ptr.is_null() {
                return Err(Error::new(HRESULT(-1), "Map returned null"));
            }
            let allocator: ID3D12CommandAllocator = device.CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_COPY)?;
            let list: ID3D12GraphicsCommandList = device.CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_COPY, &allocator, None)?;
            list.Close()?;
            let fence: ID3D12Fence = device.CreateFence(0, D3D12_FENCE_FLAG_NONE)?;
            Ok(Self { packer, target, staging, mapped: ptr as *mut u8, capacity, fill: 0, start: 0, allocator, list, fence, fence_value: 0 })
        }
    }

    fn write_at(&mut self, offset: u64, bytes: &[u8]) -> Result<()> {
        let end = self.start + self.fill;
        debug_assert!(offset >= end, "writes go forward");
        let mut gap = offset.saturating_sub(end);
        while gap > 0 {
            let n = gap.min(ZEROS.len() as u64);
            self.put(&ZEROS[..n as usize])?;
            gap -= n;
        }
        self.put(bytes)
    }

    fn put(&mut self, mut bytes: &[u8]) -> Result<()> {
        while !bytes.is_empty() {
            let n = (self.capacity - self.fill).min(bytes.len() as u64) as usize;
            // SAFETY: `fill + n <= capacity`, the mapped size.
            unsafe { std::ptr::copy_nonoverlapping(bytes.as_ptr(), self.mapped.add(self.fill as usize), n) };
            self.fill += n as u64;
            bytes = &bytes[n..];
            if self.fill == self.capacity {
                self.flush()?;
            }
        }
        Ok(())
    }

    fn flush(&mut self) -> Result<()> {
        if self.fill == 0 {
            return Ok(());
        }
        // SAFETY: recording and submitting on objects we created; the
        // allocator is reset only after the previous copy's fence was
        // reached, and the staging buffer is not touched until this copy's
        // is (a null event makes SetEventOnCompletion block). The fence
        // value is kept only once signalled, so `drop` never waits for one
        // that will not come.
        unsafe {
            self.allocator.Reset()?;
            self.list.Reset(&self.allocator, None)?;
            self.list.CopyBufferRegion(self.target, self.start, &self.staging, 0, self.fill);
            self.list.Close()?;
            self.packer.queue.ExecuteCommandLists(&[Some(self.list.cast()?)]);
            self.packer.queue.Signal(&self.fence, self.fence_value + 1)?;
            self.fence_value += 1;
            if self.fence.GetCompletedValue() < self.fence_value {
                self.fence.SetEventOnCompletion(self.fence_value, HANDLE::default())?;
            }
        }
        self.start += self.fill;
        self.fill = 0;
        Ok(())
    }

    fn finish(mut self) -> Result<()> {
        self.flush()
    }
}

impl Drop for Copier<'_> {
    fn drop(&mut self) {
        // SAFETY: as in `flush`.
        unsafe {
            if self.fence_value > 0 && self.fence.GetCompletedValue() < self.fence_value {
                let _ = self.fence.SetEventOnCompletion(self.fence_value, HANDLE::default());
            }
            self.staging.Unmap(0, None);
        }
    }
}

fn create_buffer(device: &ID3D12Device, heap: D3D12_HEAP_TYPE, size: u64, state: D3D12_RESOURCE_STATES) -> Result<ID3D12Resource> {
    create_buffer_with(device, heap, size, state, D3D12_RESOURCE_FLAG_NONE)
}

fn create_buffer_with(device: &ID3D12Device, heap: D3D12_HEAP_TYPE, size: u64, state: D3D12_RESOURCE_STATES, flags: D3D12_RESOURCE_FLAGS) -> Result<ID3D12Resource> {
    let props = D3D12_HEAP_PROPERTIES { Type: heap, ..Default::default() };
    let desc = D3D12_RESOURCE_DESC {
        Dimension: D3D12_RESOURCE_DIMENSION_BUFFER,
        Width: size,
        Height: 1,
        DepthOrArraySize: 1,
        MipLevels: 1,
        SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
        Layout: D3D12_TEXTURE_LAYOUT_ROW_MAJOR,
        Flags: flags,
        ..Default::default()
    };
    let mut buffer: Option<ID3D12Resource> = None;
    // SAFETY: the out-parameter is a local.
    unsafe { device.CreateCommittedResource(&props, D3D12_HEAP_FLAG_NONE, &desc, state, None, &mut buffer)? };
    buffer.ok_or_else(Error::empty)
}

fn as_bytes<T: Copy>(v: &[T]) -> &[u8] {
    // SAFETY: plain-old-data slices (repr(C) vertices, u32 indices).
    unsafe { std::slice::from_raw_parts(v.as_ptr() as *const u8, std::mem::size_of_val(v)) }
}
