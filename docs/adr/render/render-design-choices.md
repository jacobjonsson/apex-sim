# The renderer is built for latency, precision far from the origin, and a grade that leaves the light alone

- Status: accepted
- Code: `crates/render/src/lib.rs` (`Grade`, `instance_world`, `normal_scale`, `screen_projection`, `TripleScreen`)
- Issues: APE-193

## Context

A sim shows the newest physics state on kilometre-scale tracks, on one screen or three,
and lets a program choose its look.

## Decision

- Low latency: a flip-model swapchain with a frame-latency waitable object and maximum
  latency 1, so a frame shows the newest physics state (`d3d12-presentation-latency.md`).
- Precision: the CPU subtracts the camera position in f64; the GPU only sees
  camera-relative f32, so kilometre-scale worlds don't jitter. A static mesh's
  positions are f32 relative to its own origin, which keeps millimetre precision
  across a few kilometres (`shaders-frame-pipeline.md`).
- Depth: reverse-Z with an infinite far plane (`d3d12-winding-and-reverse-z.md`).
- Normals under a non-uniform scale: the shaders multiply object-space normals by
  `normal_scale` before the world matrix:

  ```text
  world = R S,   R S (S^-2 n) = R S^-1 n   (the inverse transpose)
  ```

  which keeps normals perpendicular to the surface.
- Physical screens: each screen's view is the off-axis ("generalised perspective")
  frustum from the eye through its lit area. Depth is measured along the screen's
  normal, so each screen's near plane is parallel to it.
- The grade (APE-193) is applied after the tone curve, to the displayed
  (sRGB-encoded) image, not the light: it never changes what a surface reflects, only
  how the picture reads. Contrast bends the luma towards a smoothstep about its middle
  and every channel moves alike, so hues hold. The HUD is drawn after it, untouched.
  The default is no grade; a program chooses its look (`drive`'s `[display]
  contrast` and `saturation`).

## Consequences

Everything public is camera-relative or f64 world; nothing hands the GPU a world
position in f32.
