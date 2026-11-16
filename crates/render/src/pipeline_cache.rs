//! Pipelines kept on disk between runs (APE-143).
//!
//! With the shaders cached (`shader_cache.rs`), making the renderer's 30
//! pipelines still cost the driver about a second (0.6 s on threads)
//! whenever its own cache missed: after a shader edit, and for an
//! executable it had not seen (its cache is per executable). Each pipeline
//! made is asked for the driver's cached blob (`GetCachedBlob`), and the
//! blobs are kept in a file; the next start hands each back with its
//! description (`CachedPSO`), and the driver skips the compile: the 30 in
//! about 40 ms for an executable it has not seen, as fast as its own cache
//! (about 8 ms) for one it has. A D3D12 pipeline library did worse on the
//! RTX 5070 Ti: about 450 ms for an unseen executable.
//!
//! When a blob is offered: the file is named by a digest of the adapter
//! (vendor, device, subsystem, revision), its driver's version, the root
//! signature as serialised and the scene's sample count ([`key`]). Inside
//! it each pipeline is kept under its label and a digest of its whole
//! description ([`describe`]: the shaders' bytecode, the input layout, the
//! blend, rasteriser and depth states, the formats), so a pipeline whose
//! shaders or states changed finds no blob and is made afresh. Whenever any
//! pipeline had to be made, the file is written again with this run's
//! pipelines only, so it never fills with stale ones. The driver itself
//! refuses a blob from another driver or adapter
//! (`D3D12_ERROR_DRIVER_VERSION_MISMATCH`, `D3D12_ERROR_ADAPTER_NOT_FOUND`)
//! or one that does not match the description (`E_INVALIDARG`): each of
//! those, like a missing or damaged file, only means that pipeline is made
//! the ordinary way.
//!
//! Like the shaders, only with `RenderOptions::shader_cache` set (the tests
//! leave it unset and make every pipeline).

use crate::shader_cache;
use apex_core::digest::Fnv64;
use std::collections::HashMap;
use std::ffi::CStr;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};
use windows::Win32::Graphics::Direct3D::ID3DBlob;
use windows::Win32::Graphics::Direct3D12::*;
use windows::Win32::Graphics::Dxgi::{IDXGIAdapter1, IDXGIDevice};
use windows::core::{Interface, Result};

/// Bump when what goes into the key or the names changes meaning.
const VERSION: u32 = 1;

/// What every pipeline in a file depends on besides its own description,
/// digested: the adapter and its driver (`adapter`, from [`adapter_id`]),
/// the root signature (`root_signature`: its serialised bytes), the
/// scene's sample count and the shaders' compile flags (so the pipelines
/// of an unoptimised set, `APEX_FAST_SHADERS`, are kept apart and switching
/// does not drop the others).
pub(crate) fn key(adapter: &str, root_signature: &[u8], samples: u32, shader_flags: u32) -> u64 {
    let mut h = Fnv64::new();
    let mut field = |bytes: &[u8]| {
        h.bytes(&(bytes.len() as u64).to_le_bytes());
        h.bytes(bytes);
    };
    field(&VERSION.to_le_bytes());
    field(adapter.as_bytes());
    field(root_signature);
    field(&samples.to_le_bytes());
    field(&shader_flags.to_le_bytes());
    h.finish()
}

/// The adapter and its user-mode driver's version, as text for [`key`].
/// The version is left out when DXGI will not tell it (the driver still
/// refuses a blob from another driver).
pub(crate) fn adapter_id(adapter: &IDXGIAdapter1) -> Option<String> {
    // SAFETY: plain queries on an adapter we hold, into locals.
    unsafe {
        let desc = adapter.GetDesc1().ok()?;
        let driver = adapter.CheckInterfaceSupport(&IDXGIDevice::IID).ok();
        let name = String::from_utf16_lossy(&desc.Description);
        Some(format!(
            "{} {:04x}:{:04x}:{:08x}:{:02x} driver {driver:?}",
            name.trim_end_matches('\0'),
            desc.VendorId,
            desc.DeviceId,
            desc.SubSysId,
            desc.Revision
        ))
    }
}

/// Makes pipelines, from the driver's blobs on disk when it has them.
pub(crate) struct Pipelines {
    device: ID3D12Device,
    /// The blobs read, by name.
    blobs: HashMap<String, Vec<u8>>,
    /// Where to write them again, and under what key.
    store: Option<(PathBuf, u64)>,
    /// This run's pipelines, by name, to write.
    made: Mutex<Vec<(String, ID3D12PipelineState)>>,
    loaded: AtomicUsize,
    created: AtomicUsize,
}

impl Pipelines {
    /// Pipelines for `device`, kept in `dir` (None: made every time) under
    /// `key`.
    pub(crate) fn open(device: &ID3D12Device, dir: Option<&Path>, key: u64) -> Self {
        Self {
            device: device.clone(),
            blobs: dir.and_then(|d| shader_cache::load_pipelines(d, key)).unwrap_or_default(),
            store: dir.map(|d| (d.to_path_buf(), key)),
            made: Mutex::new(Vec::new()),
            loaded: AtomicUsize::new(0),
            created: AtomicUsize::new(0),
        }
    }

    /// The pipeline `desc` describes (`desc.CachedPSO` empty): from the
    /// driver's blob for it when there is one and the driver takes it, else
    /// made. Any number of threads may call this at once.
    pub(crate) fn graphics(&self, label: &str, desc: &D3D12_GRAPHICS_PIPELINE_STATE_DESC) -> Result<ID3D12PipelineState> {
        let name = format!("{label} {:016x}", describe(desc));
        let cached = self.blobs.get(&name).and_then(|blob| {
            // A copy of the description with the blob: bit for bit, so the
            // root signature is not AddRef'd (its field is a ManuallyDrop,
            // and the copy is never released either).
            // SAFETY: `desc`, the blob and all they point at outlive the
            // call. The driver checks the blob against the description and
            // its own version, and fails instead of using a wrong one.
            unsafe {
                let mut with_blob: D3D12_GRAPHICS_PIPELINE_STATE_DESC = std::ptr::read(desc);
                with_blob.CachedPSO = D3D12_CACHED_PIPELINE_STATE { pCachedBlob: blob.as_ptr().cast(), CachedBlobSizeInBytes: blob.len() };
                self.device.CreateGraphicsPipelineState::<ID3D12PipelineState>(&with_blob).ok()
            }
        });
        let pso = match cached {
            Some(pso) => {
                self.loaded.fetch_add(1, Ordering::Relaxed);
                pso
            }
            None => {
                self.created.fetch_add(1, Ordering::Relaxed);
                // SAFETY: `desc` and all it points at outlive the call.
                unsafe { self.device.CreateGraphicsPipelineState(desc)? }
            }
        };
        if self.store.is_some() {
            self.made.lock().unwrap_or_else(|e| e.into_inner()).push((name, pso.clone()));
        }
        Ok(pso)
    }

    /// Write the blobs again if any pipeline had to be made; says how the
    /// pipelines came (for `Renderer::startup_steps`).
    pub(crate) fn finish(self) -> String {
        let (loaded, created) = (self.loaded.load(Ordering::Relaxed), self.created.load(Ordering::Relaxed));
        let Some((dir, key)) = &self.store else { return "pipelines".to_string() };
        if created == 0 {
            return format!("pipelines ({loaded} cached)");
        }
        let made = self.made.into_inner().unwrap_or_else(|e| e.into_inner());
        // SAFETY: pipelines we hold; each blob is the driver's own buffer.
        let blobs: Option<Vec<ID3DBlob>> = made.iter().map(|(_, pso)| unsafe { pso.GetCachedBlob() }.ok()).collect();
        // Pipelines that cannot be kept only cost the next start their
        // making.
        let written = blobs.is_some_and(|blobs| {
            let set: Vec<(&str, &[u8])> = made.iter().zip(&blobs).map(|((name, _), blob)| (name.as_str(), blob_bytes(blob))).collect();
            shader_cache::store_pipelines(dir, *key, &set).is_ok()
        });
        format!("pipelines ({loaded} cached, {created} made, {})", if written { "cached" } else { "cache not written" })
    }
}

fn blob_bytes(blob: &ID3DBlob) -> &[u8] {
    // SAFETY: pointer and size describe the blob's own buffer, alive as
    // long as `blob`.
    unsafe { std::slice::from_raw_parts(blob.GetBufferPointer() as *const u8, blob.GetBufferSize()) }
}

/// A digest of everything in `desc` that makes the pipeline what it is,
/// for its name in the file: the shaders' bytecode, the input layout,
/// the states and the formats (not the root signature: that is in the
/// file's [`key`]).
pub(crate) fn describe(desc: &D3D12_GRAPHICS_PIPELINE_STATE_DESC) -> u64 {
    let mut h = Fnv64::new();
    for code in [desc.VS, desc.PS, desc.DS, desc.HS, desc.GS] {
        let bytes: &[u8] = if code.pShaderBytecode.is_null() {
            &[]
        } else {
            // SAFETY: the caller's bytecode, alive for the call.
            unsafe { std::slice::from_raw_parts(code.pShaderBytecode.cast(), code.BytecodeLength) }
        };
        h.bytes(&(bytes.len() as u64).to_le_bytes());
        h.bytes(bytes);
    }
    let layout = &desc.InputLayout;
    let elements: &[D3D12_INPUT_ELEMENT_DESC] = if layout.pInputElementDescs.is_null() {
        &[]
    } else {
        // SAFETY: the caller's layout, alive for the call.
        unsafe { std::slice::from_raw_parts(layout.pInputElementDescs, layout.NumElements as usize) }
    };
    for e in elements {
        // SAFETY: semantic names are null-terminated static strings.
        let semantic = unsafe { CStr::from_ptr(e.SemanticName.0.cast()) };
        h.bytes(semantic.to_bytes_with_nul());
        let _ = write!(
            h,
            "{} {} {} {} {} {};",
            e.SemanticIndex, e.Format.0, e.InputSlot, e.AlignedByteOffset, e.InputSlotClass.0, e.InstanceDataStepRate
        );
    }
    let _ = write!(
        h,
        "{:?} {:?} {:?} {:?} {:?}",
        desc.BlendState, desc.SampleMask, desc.RasterizerState, desc.DepthStencilState, desc.StreamOutput.NumEntries
    );
    let _ = write!(
        h,
        "{:?} {:?} {:?} {:?} {:?} {:?} {:?} {:?}",
        desc.IBStripCutValue, desc.PrimitiveTopologyType, desc.NumRenderTargets, desc.RTVFormats, desc.DSVFormat, desc.SampleDesc, desc.NodeMask, desc.Flags
    );
    h.finish()
}

#[cfg(test)]
mod tests {
    use super::*;
    use windows::Win32::Graphics::Dxgi::Common::*;
    use windows::core::s;

    /// A device, a root signature and a tiny shader pair to make pipelines
    /// with; None without a D3D12 device.
    fn gpu() -> Option<(ID3D12Device, ID3D12RootSignature, Vec<u8>, Vec<u8>)> {
        use windows::Win32::Graphics::Direct3D::D3D_FEATURE_LEVEL_11_0;
        use windows::Win32::Graphics::Direct3D::Fxc::D3DCompile;
        const SOURCE: &str = "float4 vs(uint id : SV_VertexID) : SV_Position { return float4(id, 0, 0, 1); }\n\
                              float4 ps() : SV_Target { return float4(1, 0, 0, 1); }\n";
        let compile = |entry, target| -> Option<Vec<u8>> {
            let mut code: Option<ID3DBlob> = None;
            // SAFETY: the source and names outlive the call; the output is
            // an owned blob.
            unsafe { D3DCompile(SOURCE.as_ptr().cast(), SOURCE.len(), None, None, None, entry, target, 0, 0, &mut code, None).ok()? };
            Some(blob_bytes(&code?).to_vec())
        };
        let mut device: Option<ID3D12Device> = None;
        // SAFETY: device creation on the default adapter; the root
        // signature's desc and blob outlive the calls.
        unsafe {
            windows::Win32::Graphics::Direct3D12::D3D12CreateDevice(None, D3D_FEATURE_LEVEL_11_0, &mut device).ok()?;
            let device = device?;
            let mut blob: Option<ID3DBlob> = None;
            D3D12SerializeRootSignature(&D3D12_ROOT_SIGNATURE_DESC::default(), D3D_ROOT_SIGNATURE_VERSION_1, &mut blob, None).ok()?;
            let root: ID3D12RootSignature = device.CreateRootSignature(0, blob_bytes(&blob?)).ok()?;
            Some((device, root, compile(s!("vs"), s!("vs_5_1"))?, compile(s!("ps"), s!("ps_5_1"))?))
        }
    }

    #[test]
    fn a_kept_pipeline_is_taken_back_and_a_refused_blob_is_only_a_miss() {
        let _gpu = apex_platform::gpu_lock::for_test();
        let Some((device, root, vs, ps)) = gpu() else {
            eprintln!("no D3D12 device: skipped");
            return;
        };
        let desc = |format| {
            let mut d = D3D12_GRAPHICS_PIPELINE_STATE_DESC {
                // SAFETY: copied without AddRef into the ManuallyDrop field,
                // never released through it: balanced.
                pRootSignature: unsafe { std::mem::transmute_copy(&root) },
                VS: D3D12_SHADER_BYTECODE { pShaderBytecode: vs.as_ptr().cast(), BytecodeLength: vs.len() },
                PS: D3D12_SHADER_BYTECODE { pShaderBytecode: ps.as_ptr().cast(), BytecodeLength: ps.len() },
                BlendState: D3D12_BLEND_DESC {
                    RenderTarget: [D3D12_RENDER_TARGET_BLEND_DESC { RenderTargetWriteMask: 15, ..Default::default() }; 8],
                    ..Default::default()
                },
                SampleMask: u32::MAX,
                RasterizerState: D3D12_RASTERIZER_DESC { FillMode: D3D12_FILL_MODE_SOLID, CullMode: D3D12_CULL_MODE_NONE, ..Default::default() },
                PrimitiveTopologyType: D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE,
                NumRenderTargets: 1,
                SampleDesc: DXGI_SAMPLE_DESC { Count: 1, Quality: 0 },
                ..Default::default()
            };
            d.RTVFormats[0] = format;
            d
        };
        let dir = std::env::temp_dir().join(format!("apex-pipeline-blob-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let run = |format| {
            let p = Pipelines::open(&device, Some(&dir), 9);
            p.graphics("test", &desc(format)).expect("a pipeline either way");
            p.finish()
        };
        assert_eq!(run(DXGI_FORMAT_R8G8B8A8_UNORM), "pipelines (0 cached, 1 made, cached)");
        assert_eq!(run(DXGI_FORMAT_R8G8B8A8_UNORM), "pipelines (1 cached)");
        // Another description: not found, made, and the file holds it alone.
        assert_eq!(run(DXGI_FORMAT_R16G16B16A16_FLOAT), "pipelines (0 cached, 1 made, cached)");
        assert_eq!(shader_cache::load_pipelines(&dir, 9).map(|b| b.len()), Some(1));
        // A blob the driver will not take (its contents garbled under the
        // right name): made instead.
        let blobs = shader_cache::load_pipelines(&dir, 9).unwrap();
        let garbled: Vec<(&str, Vec<u8>)> = blobs.iter().map(|(n, b)| (n.as_str(), b.iter().map(|x| x ^ 0x5a).collect())).collect();
        let set: Vec<(&str, &[u8])> = garbled.iter().map(|(n, b)| (*n, b.as_slice())).collect();
        shader_cache::store_pipelines(&dir, 9, &set).unwrap();
        assert_eq!(run(DXGI_FORMAT_R16G16B16A16_FLOAT), "pipelines (0 cached, 1 made, cached)");
        assert_eq!(run(DXGI_FORMAT_R16G16B16A16_FLOAT), "pipelines (1 cached)");
        // Without a directory: made, nothing kept.
        let p = Pipelines::open(&device, None, 9);
        p.graphics("test", &desc(DXGI_FORMAT_R8G8B8A8_UNORM)).unwrap();
        assert_eq!(p.finish(), "pipelines");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_key_changes_with_the_adapter_the_root_signature_the_samples_and_the_flags() {
        let base = key("GPU 10de:2c05:00000000:a1 driver Some(1)", &[1, 2, 3], 4, 0);
        assert_eq!(base, key("GPU 10de:2c05:00000000:a1 driver Some(1)", &[1, 2, 3], 4, 0));
        for other in [
            key("GPU 10de:2c05:00000000:a1 driver Some(2)", &[1, 2, 3], 4, 0),
            key("GPU 10de:2c06:00000000:a1 driver Some(1)", &[1, 2, 3], 4, 0),
            key("GPU 10de:2c05:00000000:a1 driver Some(1)", &[1, 2, 4], 4, 0),
            key("GPU 10de:2c05:00000000:a1 driver Some(1)", &[1, 2, 3], 1, 0),
            key("GPU 10de:2c05:00000000:a1 driver Some(1)", &[1, 2, 3], 4, 4),
        ] {
            assert_ne!(other, base);
        }
    }

    #[test]
    fn a_pipeline_is_named_by_everything_it_is_made_of() {
        let (vs, ps) = ([1u8, 2, 3], [4u8, 5]);
        let layout = [D3D12_INPUT_ELEMENT_DESC { SemanticName: s!("POSITION"), Format: DXGI_FORMAT_R32G32B32_FLOAT, ..Default::default() }];
        let desc = |vs: &[u8], ps: &[u8], layout: &[D3D12_INPUT_ELEMENT_DESC]| {
            let mut d = D3D12_GRAPHICS_PIPELINE_STATE_DESC {
                VS: D3D12_SHADER_BYTECODE { pShaderBytecode: vs.as_ptr().cast(), BytecodeLength: vs.len() },
                PS: D3D12_SHADER_BYTECODE { pShaderBytecode: ps.as_ptr().cast(), BytecodeLength: ps.len() },
                InputLayout: D3D12_INPUT_LAYOUT_DESC { pInputElementDescs: layout.as_ptr(), NumElements: layout.len() as u32 },
                SampleMask: u32::MAX,
                NumRenderTargets: 1,
                SampleDesc: DXGI_SAMPLE_DESC { Count: 4, Quality: 0 },
                ..Default::default()
            };
            d.RTVFormats[0] = DXGI_FORMAT_R16G16B16A16_FLOAT;
            d
        };
        let base = describe(&desc(&vs, &ps, &layout));
        // The same contents elsewhere in memory: the same name.
        let (vs2, layout2) = (vs.to_vec(), layout.to_vec());
        assert_eq!(describe(&desc(&vs2, &ps, &layout2)), base);
        let other_layout = [D3D12_INPUT_ELEMENT_DESC { SemanticName: s!("NORMAL"), ..layout[0] }];
        let mut changed = vec![
            describe(&desc(&[1, 2, 4], &ps, &layout)),
            describe(&desc(&vs, &[4], &layout)),
            describe(&desc(&vs, &ps, &other_layout)),
            describe(&desc(&vs, &ps, &[])),
        ];
        let mut d = desc(&vs, &ps, &layout);
        d.SampleDesc.Count = 1;
        changed.push(describe(&d));
        let mut d = desc(&vs, &ps, &layout);
        d.RasterizerState.DepthBias = -16;
        changed.push(describe(&d));
        let mut d = desc(&vs, &ps, &layout);
        d.BlendState.RenderTarget[0].RenderTargetWriteMask = 7;
        changed.push(describe(&d));
        let mut d = desc(&vs, &ps, &layout);
        d.RTVFormats[0] = DXGI_FORMAT_R8G8B8A8_UNORM;
        changed.push(describe(&d));
        for (i, c) in changed.into_iter().enumerate() {
            assert_ne!(c, base, "change {i}");
        }
    }
}
