use crate::MeshVertex;
use crate::dxil;
use crate::pipeline_cache::Pipelines;
use crate::skin::{SkinBlend, SkinPose, joint_record, posed_bounds};
use crate::upload::PackedSkin;
use apex_core::math::{Transform, Vec3};
use std::ffi::c_void;
use std::mem::{ManuallyDrop, size_of, transmute_copy};
use windows::Win32::Foundation::HANDLE;
use windows::Win32::Graphics::Direct3D::ID3DBlob;
use windows::Win32::Graphics::Direct3D12::*;
use windows::Win32::Graphics::Dxgi::Common::DXGI_SAMPLE_DESC;
use windows::core::{Error, HRESULT, Interface, Result};

pub(crate) const MAX_FRAME_JOINTS: usize = 4096;
const JOINT_BYTES: usize = size_of::<[f32; 8]>();
const GROUP: u32 = 64;
const PARAMS: u32 = 4;

#[derive(Debug)]
pub(crate) struct GpuSkin {
    mesh: u32,
    source: ID3D12Resource,
    output: ID3D12Resource,
    vertex_count: u32,
    joint_count: u32,
    dual: bool,
    skinned: bool,
    spheres: Vec<Option<(Vec3, f64)>>,
    bounds: Option<(Vec3, f64)>,
}

pub(crate) struct SkinPass {
    root: ID3D12RootSignature,
    pso: ID3D12PipelineState,
    joints: Vec<ID3D12Resource>,
    skins: Vec<GpuSkin>,
    work: Vec<(usize, u32)>,
    barriers: Vec<D3D12_RESOURCE_BARRIER>,
}

impl std::fmt::Debug for SkinPass {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SkinPass").field("skins", &self.skins).field("work", &self.work).finish_non_exhaustive()
    }
}

pub(crate) fn create_root_signature(device: &ID3D12Device) -> Result<(ID3D12RootSignature, Vec<u8>)> {
    let srv = |register: u32| D3D12_ROOT_PARAMETER {
        ParameterType: D3D12_ROOT_PARAMETER_TYPE_SRV,
        Anonymous: D3D12_ROOT_PARAMETER_0 { Descriptor: D3D12_ROOT_DESCRIPTOR { ShaderRegister: register, RegisterSpace: 1 } },
        ShaderVisibility: D3D12_SHADER_VISIBILITY_ALL,
    };
    let params = [
        D3D12_ROOT_PARAMETER {
            ParameterType: D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS,
            Anonymous: D3D12_ROOT_PARAMETER_0 { Constants: D3D12_ROOT_CONSTANTS { ShaderRegister: 0, RegisterSpace: 1, Num32BitValues: PARAMS } },
            ShaderVisibility: D3D12_SHADER_VISIBILITY_ALL,
        },
        srv(0),
        srv(1),
        D3D12_ROOT_PARAMETER {
            ParameterType: D3D12_ROOT_PARAMETER_TYPE_UAV,
            Anonymous: D3D12_ROOT_PARAMETER_0 { Descriptor: D3D12_ROOT_DESCRIPTOR { ShaderRegister: 0, RegisterSpace: 1 } },
            ShaderVisibility: D3D12_SHADER_VISIBILITY_ALL,
        },
    ];
    let desc = D3D12_ROOT_SIGNATURE_DESC { NumParameters: params.len() as u32, pParameters: params.as_ptr(), ..Default::default() };
    let mut blob: Option<ID3DBlob> = None;
    let mut errors: Option<ID3DBlob> = None;
    // SAFETY: desc and params outlive the calls; blob contents read in place.
    unsafe {
        if let Err(e) = D3D12SerializeRootSignature(&desc, D3D_ROOT_SIGNATURE_VERSION_1, &mut blob, Some(&mut errors)) {
            return Err(Error::new(e.code(), errors.map(|b| text(&b)).unwrap_or_default()));
        }
        let blob = blob.ok_or_else(Error::empty)?;
        let bytes = std::slice::from_raw_parts(blob.GetBufferPointer() as *const u8, blob.GetBufferSize());
        Ok((device.CreateRootSignature(0, bytes)?, bytes.to_vec()))
    }
}

fn text(blob: &ID3DBlob) -> String {
    // SAFETY: pointer and size describe the blob's own buffer.
    let bytes = unsafe { std::slice::from_raw_parts(blob.GetBufferPointer() as *const u8, blob.GetBufferSize()) };
    String::from_utf8_lossy(bytes).into_owned()
}

fn upload(device: &ID3D12Device, size: u64) -> Result<ID3D12Resource> {
    let heap = D3D12_HEAP_PROPERTIES { Type: D3D12_HEAP_TYPE_UPLOAD, ..Default::default() };
    let desc = D3D12_RESOURCE_DESC {
        Dimension: D3D12_RESOURCE_DIMENSION_BUFFER,
        Width: size,
        Height: 1,
        DepthOrArraySize: 1,
        MipLevels: 1,
        SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
        Layout: D3D12_TEXTURE_LAYOUT_ROW_MAJOR,
        ..Default::default()
    };
    let mut buffer: Option<ID3D12Resource> = None;
    // SAFETY: the out-parameter is a local.
    unsafe { device.CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &desc, D3D12_RESOURCE_STATE_GENERIC_READ, None, &mut buffer)? };
    buffer.ok_or_else(Error::empty)
}

fn transition(resource: &ID3D12Resource, before: D3D12_RESOURCE_STATES, after: D3D12_RESOURCE_STATES) -> D3D12_RESOURCE_BARRIER {
    D3D12_RESOURCE_BARRIER {
        Type: D3D12_RESOURCE_BARRIER_TYPE_TRANSITION,
        Flags: D3D12_RESOURCE_BARRIER_FLAG_NONE,
        Anonymous: D3D12_RESOURCE_BARRIER_0 {
            Transition: ManuallyDrop::new(D3D12_RESOURCE_TRANSITION_BARRIER {
                // SAFETY: borrowed without AddRef; the barrier is used while
                // the resource lives and dropped without Release.
                pResource: unsafe { transmute_copy(resource) },
                StateBefore: before,
                StateAfter: after,
                Subresource: D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES,
            }),
        },
    }
}

impl SkinPass {
    pub(crate) fn new(device: &ID3D12Device, pipelines: &Pipelines, root: ID3D12RootSignature, samples: u32, frames: usize) -> Result<Self> {
        let code = dxil::shader("cs_skin", samples).ok_or_else(|| Error::new(HRESULT(-1), "shader cs_skin not compiled"))?;
        // SAFETY: the root signature is borrowed without AddRef into a
        // ManuallyDrop field and outlives the call; the bytecode is static.
        let pso = unsafe {
            let desc = D3D12_COMPUTE_PIPELINE_STATE_DESC {
                pRootSignature: transmute_copy(&root),
                CS: D3D12_SHADER_BYTECODE { pShaderBytecode: code.as_ptr().cast(), BytecodeLength: code.len() },
                ..Default::default()
            };
            pipelines.compute("skin", &desc)?
        };
        let joints = (0..frames).map(|_| upload(device, (MAX_FRAME_JOINTS * JOINT_BYTES) as u64)).collect::<Result<Vec<_>>>()?;
        Ok(Self { root, pso, joints, skins: Vec::new(), work: Vec::new(), barriers: Vec::new() })
    }

    pub(crate) fn add(&mut self, mesh: u32, packed: &PackedSkin) {
        self.remove(mesh);
        self.skins.push(GpuSkin {
            mesh,
            source: packed.source.clone(),
            output: packed.output.clone(),
            vertex_count: packed.vertex_count,
            joint_count: packed.joint_count,
            dual: packed.blend == SkinBlend::DualQuaternion,
            skinned: false,
            spheres: packed.spheres.clone(),
            bounds: None,
        });
        self.work.reserve(self.skins.len());
        self.barriers.reserve(self.skins.len());
    }

    pub(crate) fn remove(&mut self, mesh: u32) {
        self.skins.retain(|s| s.mesh != mesh);
    }

    pub(crate) fn len(&self) -> usize {
        self.skins.len()
    }

    pub(crate) fn record(&mut self, list: &ID3D12GraphicsCommandList, idx: usize, poses: &[SkinPose]) -> Result<u64> {
        self.work.clear();
        if self.skins.is_empty() {
            return Ok(0);
        }
        let buffer = &self.joints[idx];
        let mut used = 0usize;
        // SAFETY: the buffer holds MAX_FRAME_JOINTS records and every write
        // below stays under that count; the GPU finished with this frame
        // slot's buffer (its fence was waited on before this call).
        unsafe {
            let mut ptr: *mut c_void = std::ptr::null_mut();
            buffer.Map(0, Some(&D3D12_RANGE::default()), Some(&mut ptr))?;
            if ptr.is_null() {
                return Err(Error::new(HRESULT(-1), "Map returned null"));
            }
            let records = ptr as *mut [f32; 8];
            let mut write = |joints: &mut dyn Iterator<Item = Transform>, n: usize| -> Option<u32> {
                if used + n > MAX_FRAME_JOINTS {
                    return None;
                }
                let base = used as u32;
                for (k, t) in joints.take(n).enumerate() {
                    records.add(used + k).write(joint_record(&t));
                }
                used += n;
                Some(base)
            };
            for pose in poses {
                let mut shared: Option<(u32, usize)> = None;
                for mesh in pose.meshes {
                    let Some(k) = self.skins.iter().position(|s| s.mesh == mesh.0) else { continue };
                    let n = self.skins[k].joint_count as usize;
                    if pose.joints.len() < n || self.work.iter().any(|w| w.0 == k) {
                        continue;
                    }
                    let base = match shared {
                        Some((base, written)) if written >= n => Some(base),
                        _ => write(&mut pose.joints.iter().copied(), n),
                    };
                    if base.is_some() {
                        let s = &mut self.skins[k];
                        s.bounds = posed_bounds(&s.spheres, &pose.joints[..n]);
                    }
                    if let Some(base) = base {
                        shared = Some((base, n.max(shared.map_or(0, |s| s.1))));
                        self.work.push((k, base));
                    }
                }
            }
            for (k, s) in self.skins.iter().enumerate() {
                if !s.skinned && !self.work.iter().any(|w| w.0 == k)
                    && let Some(base) = write(&mut std::iter::repeat(Transform::IDENTITY), s.joint_count as usize)
                {
                    self.work.push((k, base));
                }
            }
            buffer.Unmap(0, Some(&D3D12_RANGE { Begin: 0, End: used * JOINT_BYTES }));
            if self.work.is_empty() {
                return Ok(0);
            }
            self.barriers.clear();
            self.barriers.extend(self.work.iter().map(|&(k, _)| transition(&self.skins[k].output, D3D12_RESOURCE_STATE_COMMON, D3D12_RESOURCE_STATE_UNORDERED_ACCESS)));
            list.ResourceBarrier(&self.barriers);
            list.SetComputeRootSignature(&self.root);
            list.SetPipelineState(&self.pso);
            list.SetComputeRootShaderResourceView(2, buffer.GetGPUVirtualAddress());
            for &(k, base) in &self.work {
                let s = &self.skins[k];
                let params = [s.vertex_count, base, u32::from(s.dual), 0];
                list.SetComputeRoot32BitConstants(0, PARAMS, params.as_ptr() as *const c_void, 0);
                list.SetComputeRootShaderResourceView(1, s.source.GetGPUVirtualAddress());
                list.SetComputeRootUnorderedAccessView(3, s.output.GetGPUVirtualAddress());
                list.Dispatch(s.vertex_count.div_ceil(GROUP), 1, 1);
            }
            self.barriers.clear();
            self.barriers.extend(
                self.work.iter().map(|&(k, _)| transition(&self.skins[k].output, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER)),
            );
            list.ResourceBarrier(&self.barriers);
        }
        for &(k, _) in &self.work {
            self.skins[k].skinned = true;
        }
        Ok((used * JOINT_BYTES) as u64)
    }

    pub(crate) fn bounds(&self) -> impl Iterator<Item = (u32, (Vec3, f64))> + '_ {
        self.work.iter().filter_map(|&(k, _)| self.skins[k].bounds.map(|b| (self.skins[k].mesh, b)))
    }

    pub(crate) fn dispatched(&self) -> bool {
        !self.work.is_empty()
    }

    pub(crate) fn read(&self, device: &ID3D12Device, queue: &ID3D12CommandQueue, mesh: u32) -> Result<Option<Vec<MeshVertex>>> {
        let Some(s) = self.skins.iter().find(|s| s.mesh == mesh) else { return Ok(None) };
        let bytes = u64::from(s.vertex_count) * size_of::<MeshVertex>() as u64;
        let heap = D3D12_HEAP_PROPERTIES { Type: D3D12_HEAP_TYPE_READBACK, ..Default::default() };
        let desc = D3D12_RESOURCE_DESC {
            Dimension: D3D12_RESOURCE_DIMENSION_BUFFER,
            Width: bytes,
            Height: 1,
            DepthOrArraySize: 1,
            MipLevels: 1,
            SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
            Layout: D3D12_TEXTURE_LAYOUT_ROW_MAJOR,
            ..Default::default()
        };
        // SAFETY: objects created on a device we hold; the copy is waited for
        // (a null event makes SetEventOnCompletion block) before the
        // readback buffer is mapped, and the mapped range is its whole size.
        unsafe {
            let mut readback: Option<ID3D12Resource> = None;
            device.CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &desc, D3D12_RESOURCE_STATE_COPY_DEST, None, &mut readback)?;
            let readback = readback.ok_or_else(Error::empty)?;
            let allocator: ID3D12CommandAllocator = device.CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT)?;
            let list: ID3D12GraphicsCommandList = device.CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, &allocator, None)?;
            list.CopyBufferRegion(&readback, 0, &s.output, 0, bytes);
            list.Close()?;
            let fence: ID3D12Fence = device.CreateFence(0, D3D12_FENCE_FLAG_NONE)?;
            queue.ExecuteCommandLists(&[Some(list.cast()?)]);
            queue.Signal(&fence, 1)?;
            if fence.GetCompletedValue() < 1 {
                fence.SetEventOnCompletion(1, HANDLE::default())?;
            }
            let mut ptr: *mut c_void = std::ptr::null_mut();
            readback.Map(0, Some(&D3D12_RANGE { Begin: 0, End: bytes as usize }), Some(&mut ptr))?;
            if ptr.is_null() {
                return Err(Error::new(HRESULT(-1), "Map returned null"));
            }
            let out = std::slice::from_raw_parts(ptr as *const MeshVertex, s.vertex_count as usize).to_vec();
            readback.Unmap(0, Some(&D3D12_RANGE::default()));
            Ok(Some(out))
        }
    }
}
