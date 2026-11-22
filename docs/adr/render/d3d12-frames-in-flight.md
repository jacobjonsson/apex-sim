# Nothing a frame in flight reads is changed or freed under it; nothing waits for it either

- Status: accepted
- Code: `crates/render/src/d3d12.rs` (`Decals`, `GpuTimer`, `Renderer::retired`, `retire`, `retire_texture`, `release_retired`)
- Issues: none named

## Context

Two frames are in flight (`FRAME_COUNT`). Per-frame data lives in one slot per frame,
and the CPU reads a slot's results only when that slot comes round again.

## Decision

- Decals (skid marks) are a ring of quads on the CPU, copied into each frame slot's
  upload buffer as far as that slot has not seen them yet, so a frame in flight never
  has its vertices changed under it.
- Meshes and textures dropped from the scene while frames that draw them may still be
  in flight are kept with the fence value after those frames, and freed once the
  fence passes it (`release_retired`), instead of waiting.
- A frame slot's GPU timings are read when the slot comes round again, frames later,
  so its tags (shadows drawn, screenshot frame, views profiled) are kept with it. A
  screenshot frame is not presented, and the next frame reuses its slot (and reads
  its timestamps) straight away.

## Consequences

Loading a track or a car never stalls the frames being drawn. Memory of what was
replaced lingers a frame or two.
