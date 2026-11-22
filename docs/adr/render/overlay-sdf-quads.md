# The 2D overlay draws rectangles and signed-distance shaped quads, with no textures

- Status: accepted
- Code: `crates/render/src/overlay.rs` (`Overlay`, `OverlayQuad`, `ShapeKind`, `OverlayQuad::distance`, `OverlayQuad::coverage`), `crates/render/src/shaders.hlsl` (`VSOverlayIn`, `overlay_distance`, `ps_overlay`)
- Issues: none named

## Context

The HUD and the front end need text, rounded boxes, lines and arcs, antialiased, at any
size.

## Decision

- Solid rectangles in window pixels, text in a built-in 5 x 7 pixel font drawn as
  rectangles, and shaped quads (rounded boxes, lines with round caps, arcs, gradients)
  whose edges the pixel shader smooths from a signed distance. Each kind is a signed
  distance [px] in the quad's own frame, and a pixel's coverage is half a pixel either
  side of its zero.
- On the GPU every quad is a clip-space quad with a linear RGBA colour, alpha blended
  over the tone-mapped image. A shaped quad (`ShapeKind`) carries its own frame in
  pixels and its shape's parameters.
- No textures, so the overlay needs nothing beyond the renderer's one coloured-quad
  pipeline; the front end's vector font (`font.rs`) and track maps are antialiased
  without a texture.
- `OverlayQuad::distance` is the shader's twin (`overlay_distance`, called by
  `ps_overlay`), kept in step with it, for tests and anything that needs to know what
  is lit.

## Consequences

A new shape is a new kind in both `ps_overlay` (`overlay_distance`) and `distance`.
