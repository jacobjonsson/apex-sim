# Meshes and textures go to GPU memory on a copy queue from any thread, through a bounded staging buffer

- Status: accepted
- Code: `crates/render/src/upload.rs` (`MeshPacker`, `STAGING_BYTES`, `Copier`, `MeshPacker::upload_texture`)
- Issues: APE-128, APE-137

## Context

Loading a track or a car must not hold up the frames being drawn (APE-128).

## Decision

- A `MeshPacker` works on any thread. It lays a batch of meshes end to end in one
  buffer in GPU memory, each mesh's vertices then its indices, writing them through a
  staging buffer in the upload heap of at most `STAGING_BYTES` (32 MB): a batch larger
  than this goes over in chunks, each copied before the next is written, so a track of
  any size holds no more than this in system memory for its upload. Each chunk is
  copied on the renderer's copy queue and waited for on its own fence, never the
  frames being drawn, before the staging buffer is written again or freed.
- What it hands back is in GPU memory and finished copying, so the render thread only
  adds it to the scene: a front end packs a track or a car on its worker and the
  render thread neither uploads nor waits.
- States: the buffer (and a texture) is created in the common state and copied into on
  the copy queue; it is promoted to the copy destination implicitly and decays back to
  common when the copy's command list completes. The direct queue promotes a buffer to
  the vertex and index buffer states when it first draws from it; a texture is moved
  from common to the pixel shader resource state at the start of the first frame that
  draws with it. The copy is complete before anything leaves the packer, so no frame
  reads it early.
- Textures go the same way (APE-137): the sky's tables and the track's maps are
  uploaded on the worker that made them, and the render thread only points
  descriptors at them.

## Consequences

The render thread never stalls on an upload; a worker's upload waits only for its own
copies.
