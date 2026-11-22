# Textures are block-compressed on the CPU at load time by our own BC encoder

- Status: accepted
- Code: `crates/render/src/bc.rs` (`encode_bc3`, `encode_bc5`, `bc4_*`, `bc1_*`, `pack_bc1`, `flat_tables`, `flat_ends`)
- Issues: none named

## Context

The surface textures' albedo goes to the GPU as BC3 (`texture.rs`), and the textured
meshes' colour, orm and normals as BC3 and BC5 (`mesh_textures.rs`). Blocks are 4 x 4
texels in Direct3D's BC formats.

## Decision

- **BC4** (one channel, 8 bytes a block): two 8-bit endpoints and a 3-bit index per
  texel into the 8 levels between them. The encoder fits the endpoints to the block's
  range, then refines them by least squares on the chosen indices, keeping whichever
  is closer. Error at most 1/14 of the block's range (and 0.5 for a flat block).
- **BC5**: two BC4 blocks, for two independent channels (16 bytes).
- **BC1 colour** (8 bytes): two RGB 5:6:5 endpoints and a 2-bit index per texel into
  the 4 colours on the line between them. The encoder takes the line along the
  block's colours' principal axis (power iteration on the covariance), fits its ends
  to their range, refines them by least squares, and also tries the best flat colour
  for the block's mean, looked up per channel (per 8-bit value, the 5-bit and 6-bit
  endpoint pair whose two-thirds point comes closest), so a flat block's 5:6:5
  rounding mostly cancels between the two ends. It keeps the closest.
- Always the four-colour mode (first endpoint larger, c0 > c1; swapped with the
  indices remapped if not), as BC3 decodes its colour. Equal ends use index 0
  throughout, which every mode reads alike.
- **BC3** (16 bytes): a BC4 block for alpha, then a BC1 colour block.
- Colour is fitted in the values as stored (sRGB-encoded for the albedo): that is
  where the formats interpolate, and what the eye judges evenly. The decoders here
  interpolate as Direct3D specifies, rounded to bytes.
- Images whose side is not a multiple of 4 (the 2 x 2 and 1 x 1 mips) fill their
  block by repeating their last row and column.

## Consequences

No dependency and no offline step: textures, procedural or scanned, are compressed when
they load. Noise is the worst case (four colours cannot hold 16 random ones).
