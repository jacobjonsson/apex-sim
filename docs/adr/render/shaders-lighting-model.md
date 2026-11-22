# Surfaces are lit by metallic-roughness PBR from the sun and a prefiltered sky

- Status: accepted
- Code: `crates/render/src/lib.rs` (`Material`, `BRUSHED_ANISOTROPY`), `crates/render/src/shaders.hlsl` (`shade_detailed`, `env_brdf`, `sky_specular`, `env_map`, `mesh_normal_tex`)
- Issues: none named

## Context

One lighting model shades the car, the track and the scenery under a sun
and a sky that change with the time of day and the weather. Boxes,
static and dynamic meshes share one material model.

## Decision

**Model.** Metallic-roughness PBR, lit by the sun (GGX, height-correlated
Smith, Schlick Fresnel; Lambert diffuse taking what the specular does not
reflect) and by the sky (irradiance spherical harmonics for diffuse, the
prefiltered environment for specular), with an optional clearcoat and a
self-lit term. Then the haze. `ng` is the geometry's normal (shadows,
horizon), `ns` the shading normal (detail normals), `occlusion` how much
of the sky light reaches the point.

**Brushed and turned metal** draw the highlight out across the grain with
anisotropic GGX: the roughness along the grain is `1 - k` of the
material's, across it `1 + k`, with `k` the anisotropy in
`detail_params[0]` (`BRUSHED_ANISOTROPY`, 0.7, by default).

**Environment map.** Mip k is the sky prefiltered for roughness
k / last mip. The specular's directional albedo is Karis' fit of the
split-sum lookup table (scale and bias on F0), not a table.

**Normal rules.**

- The shadow scales only the sun's light, and a detail normal cannot
  light a face the geometry turns from the sun (`dot(ng, l) > 0`).
- A smooth normal turned away from the eye (along a silhouette) is bent
  back to face it for the specular, or the reflection flips.
- Sky reflections that point into the surface (bent normals, detail the
  geometry does not have) fade out instead of showing the sky from below.

**Mesh normal maps** are tangent-space x, y with +y up the image.

## Consequences

Textured materials (glTF) map onto the same parameters
(`mesh_textures-gltf-layout.md`).

The returned alpha is the sky-light share (or a lamp's mark), as
`shaders-frame-pipeline.md` describes.
