# Pipelines are kept on disk as the driver's cached blobs, not in a D3D12 pipeline library

- Status: accepted
- Code: `crates/render/src/pipeline_cache.rs` (`key`, `adapter_id`, `describe`, `Pipelines::graphics`, `Pipelines::finish`, `store_file`, `prune`)
- Issues: APE-143

## Context

Making the renderer's pipelines costs the driver about a second (0.6 s on threads)
whenever its own cache misses: after a shader edit, and for an executable it has not
seen (its cache is per executable).

## Decision

- Each pipeline made is asked for the driver's cached blob (`GetCachedBlob`), and the
  blobs are kept in a file; the next start hands each back with its description
  (`CachedPSO`), and the driver skips the compile: the 30 in about 40 ms for an
  executable it has not seen, as fast as its own cache (about 8 ms) for one it has. A
  D3D12 pipeline library did worse on the RTX 5070 Ti: about 450 ms for an unseen
  executable.
- The file is named by a digest of the adapter (vendor, device, subsystem, revision),
  its driver's version, the root signature as serialised, the scene's sample count
  and how the shaders were compiled (`dxil::COMPILER`, so a debug build's pipelines
  are kept apart from a release build's and switching does not drop the others).
  Inside it each pipeline is kept under its label and a digest of its whole
  description (the shaders' DXIL, the input layout, the blend, rasteriser and depth
  states, the formats), so a pipeline whose shaders or states changed finds no blob
  and is made afresh.
- Whenever any pipeline had to be made, the file is written again with this run's
  pipelines only, so it never fills with stale ones. It is written to a file of its
  own first and renamed over, so a reader never sees half of one; the directory keeps
  the newest 12 files.
- The driver itself refuses a blob from another driver or adapter
  (`D3D12_ERROR_DRIVER_VERSION_MISMATCH`, `D3D12_ERROR_ADAPTER_NOT_FOUND`) or one that
  does not match the description (`E_INVALIDARG`): each of those, like a missing or
  damaged file, only means that pipeline is made the ordinary way.
- The description handed back with the blob is a bit-for-bit copy, so the root
  signature is not AddRef'd (its field is a `ManuallyDrop`, and the copy is never
  released either).
- Only with `RenderOptions::pipeline_cache` set: the tests leave it unset and make
  every pipeline; `drive` keeps it in `out/pipeline-cache`, which git ignores.

## Consequences

The shaders themselves are compiled when the crate is built (`build-dxil-at-build-time.md`);
this cache holds only the driver's compiled pipelines.
