# The renderer's formats, descriptor tables and constant layouts follow fixed rules shared with the shaders

- Status: accepted
- Code: `crates/render/src/d3d12.rs` (`RTV_FORMAT`, `OUTPUT_FORMAT`, `AO_DEPTH_MIPS`, `LUMINANCE_BYTES`, `MAX_DECALS`, `SRV_VERSIONS`, `srv_cpu_heap`, `publish_srvs`, `fresh_textures`, `DrawConstants`, `FrameConstants`, `DecalVertex`, `ParticleInstance`, `PreparedSky`, `pack_ground_map`, `transition`, `GROUND_ANISOTROPY`, `create_root_signature`)
- Issues: APE-111, APE-137

## Context

Rust and HLSL share structures and indices the compiler cannot check, and D3D12 and
DXGI put rules on formats, alignment, descriptor lifetimes and resource states.

## Decision

Formats:

- The flip model forbids sRGB swapchain formats but allows sRGB views. The overlay
  (and the visor's drops) draw through the back buffer's sRGB view: they output
  linear colour, the hardware encodes it, and each drop blends with the image behind
  it in linear light. The composite pass writes the back buffer through a plain UNORM
  view: it encodes sRGB itself, so it can dither the encoded values.
- The luminance readback's rows are 512 bytes, a multiple of the 512-byte placement
  alignment.
- Decals: at most 16 384 kept (`MAX_DECALS`), 4 vertices each, so u16 indices reach
  them all.
- The ground map's texture holds the shape in its lower half and the cover in its
  upper; the shader samples each half.

Shared with the shaders:

- `DrawConstants` (root constants) matches `cbuffer Draw`; `FrameConstants` matches
  `cbuffer Frame`; `DecalVertex` matches `VSDecalIn`; `ParticleInstance` matches
  `VSParticleIn`. Change both sides together.
- `AO_DEPTH_MIPS` matches the shaders' `AO_DEPTH_MIPS`; a tiny window has fewer
  mips (`ao_depth_mips`) and a tap in a missing one reads as sky.
- The frame's constants and the texture table are visible to vertex shaders too:
  particles are lit once each, in theirs.
- Camera xy goes to the shaders modulo 1000 m. Every pattern the shaders draw from
  world coordinates repeats over a divisor of 200 m, so nothing jumps when it wraps.

Descriptors (APE-137):

- The SRV table is written in a heap the shaders do not see, and copied into one of
  `SRV_VERSIONS` (frames in flight + 1) copies in the shader-visible heap before the
  next frame (`publish_srvs`). A frame in flight keeps reading its own copy, so
  changing a texture (a new track's maps, the sky) waits for no frame. The copy
  written next was last used `SRV_VERSIONS - 1` changes ago, so its frames are done
  unless the table changes every frame (then publishing waits for them).
- The shadow map is a 1-texel stand-in when shadows are off, so the table is always
  valid.

Resource states:

- Textures from the copy queue arrive in the common state. The next frame that draws
  with them moves them to the pixel shader resource state first, once; they rest
  there from then on.
- `transition` borrows the resource pointer without AddRef and wraps it in
  `ManuallyDrop`, so no Release happens either: balanced.

Loading off the render thread:

- A `PreparedSky` (the atmosphere's tables and the prefiltered environment, a few
  hundred ms of CPU) can be made on any thread, and its textures uploaded there too;
  the render thread then only writes descriptors.

Sampling (APE-111): the grass and soil are filtered at most 8x anisotropic
(`GROUND_ANISOTROPY`), the asphalt and the rest at the full setting (16x). The ground
covers most of a view and is fetched in up to three layers a pixel, and its noisy
texture shows no loss at 8x; 16x to 8x on it saved 0.1 ms of the scene pass on triple
screens. The shaders' `ground_texels` assumes this limit.

## Consequences

A new texture slot changes `SRV_COUNT`, the root signature's table and the shaders'
registers together. A new shared struct needs a `#[repr(C)]` twin of its HLSL layout.
