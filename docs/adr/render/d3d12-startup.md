# The renderer starts by doing its CPU work, the device and the pipelines side by side

- Status: accepted
- Code: `crates/render/src/d3d12.rs` (`Renderer::with_sky`, `make_pipelines`, `PipelineJob`)
- Issues: APE-143

## Context

A driver that has not seen a pipeline compiles it, tens of ms apiece, and the sky and
the procedural textures cost CPU time too.

## Decision

- The CPU's share runs on threads alongside the device and the shaders: the sky (its
  tables and the prefiltered environment, ~0.2 s, then its textures uploaded as soon
  as there is a device to take them, ~20 ms) and the procedural surface textures and
  cloud map (~0.2 s). If the sky's upload fails there, `set_prepared_sky` uploads it.
- Every pipeline is made side by side, a thread each (APE-143), unless the pipeline
  cache has its blob from an earlier run (`pipeline_cache.rs`).

## Consequences

Startup takes about as long as its longest step, not their sum (`startup_steps` prints
where the time went).
