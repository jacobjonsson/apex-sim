# A frame can be drawn as one diagnostic buffer instead of the picture, through the same passes, switched by one frame constant

- Status: accepted
- Code: `crates/render/src/shaders.hlsl` (`diagnostic_view`, `diagnostic_texel`, `diagnostic_pixel`, `object_colour`), `crates/render/src/lib.rs` (`Diagnostic`), `crates/render/src/d3d12.rs` (`Renderer::set_diagnostic`, `EffectConstants::new`)
- Issues: APE-340

## Context

A visual regression in the finished picture says that something
changed, not where. Seeing the inputs of shading (depth, normals, base
colour, roughness and metallic, the sun's visibility, occlusion, which
draw covers a pixel) shows which part of the frame moved. The renderer
is forward shaded: there is no G-buffer to show.

## Decision

- `Diagnostic` selects what a frame draws: beauty (the picture), depth,
  normals, albedo, material, shadow, occlusion or object. Its index
  travels in the frame constants' spare `grade.z` (no layout change).
- **Surfaces** go through `shade_detailed` (and the brushed metal's own
  path), where the inputs of shading are at hand: in a diagnostic frame
  it returns them instead of lighting them. Normals are the shading
  normal in world axes mapped to 0..1; material is roughness, metallic
  and clearcoat as RGB; shadow is the sun's visibility from the shadow
  map times the clouds' shadow (zero facing away); occlusion is the
  material's own; object is a colour hashed (PCG) from the draw's colour,
  material and translation, so each draw gets its own colour and a moved
  or recoloured draw a new one.
- **Transparent and screen effects** (glass, haze, particles, rain,
  visor drops) discard in a diagnostic frame, and the sky draws black:
  they have no surface to describe.
- **The composite** skips SSR, tone mapping, grading and dither and
  writes the buffer's values straight to the 8-bit target (resolved
  over the MSAA samples); depth is drawn there from the depth buffer,
  log scale from the near plane (5 cm, black) to 20 km (white, and the
  sky), and occlusion is multiplied by the screen-space AO.
- **Auto exposure** does not meter a diagnostic frame, so taking one
  does not move the picture's exposure.
- Motion vectors are not available: the renderer keeps no velocity
  buffer, having no temporal passes (`Diagnostic::UNAVAILABLE` says so).

## Consequences

- A diagnostic frame costs what a normal one does: the same passes run.
- The beauty frame is unchanged by the switch: the fixtures' beauty
  images are byte-identical before and after it went in.
- A shader that shades without `shade_detailed` shows its own colour in
  the diagnostic buffers until it calls `diagnostic_texel`.
