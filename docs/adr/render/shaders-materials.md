# Carbon weave, brushed metal and textured meshes are shaded without per-vertex tangents

- Status: accepted
- Code: `crates/render/src/shaders.hlsl` (`shade_carbon`, `CARBON_TOW`, `shade_brushed`, `BRUSH_GRAIN`, `ggx_aniso_d`, `smith_aniso_v`, `shade_textured`)
- Issues: APE-118, APE-183

## Context

Car parts need anisotropic and woven materials and glTF textures, but
the vertex formats carry no tangents.

## Decision

**Carbon fibre.** A 2x2 twill of tows `CARBON_TOW` = 3 mm wide in the
vertex uv [m], each going over two and under two, a step further along
each row. A tow is rounded across its fibres, so its sheen turns across
it (the shading normal tilts that way, in the uv's frame on the surface)
and the warp and weft catch the light differently; where a tow dips under
its neighbours it is shaded a little. All of it under the clearcoat, and
faded to the weave's average once a tow is under a couple of pixels.

**Brushed and turned metal** (APE-118). The grain runs along one of the
mesh's own axes (brushed) or in circles round it through the mesh's
origin (turned), both read from the draw's `world` matrix, so no
tangents in the vertices. The axis is z, or x or y for `axis` 1 or 2
(`GrainAxis` in lib.rs: steps round the cycle z -> x -> y, so the other
two stay a right-handed pair). The grain's lines (`BRUSH_GRAIN` = 0.3 mm
apart, and coarser streaks) vary roughness and colour a little, faded
out under a pixel; the highlight is anisotropic GGX, narrow along the
grain and wide across it, and the sky's reflection is bent the same way
(a normal turned towards the eye about the grain, as on a fine cylinder).
Where the grain runs into the surface (a tube's end) or round a point (a
turned face's centre) it is isotropic.

**Textured meshes** (APE-183, `MeshTextures` in `mesh_textures.rs`):
glTF's metallic-roughness images by the vertex uv. The base colour
multiplies the material's and the vertex colour; the ORM image's
roughness (g) and metalness (b) multiply the material's, its occlusion
(r) the sky's light; the clearcoat stays the material's. The normal image
is in the tangent frame the uv draw on the surface (x along +u, y up the
image, i.e. along -v, as glTF and Blender have it).

**Tangent frame from derivatives.** The uv's directions on the surface
come from screen derivatives (a cotangent frame). Those gradients come
out multiplied by `dot(ng, dp1 x dp2)`, which is negative for a face
towards the eye (Direct3D's screen y runs down): the sign is undone, or
every tilt comes out reversed.

## Consequences

A new material that needs a tangent frame can use the same derivative
frame; it must undo the same sign.
