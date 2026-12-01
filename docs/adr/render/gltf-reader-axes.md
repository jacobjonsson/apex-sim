# glTF models are read by our own reader and turned into the sim's axes on reading

- Status: accepted
- Code: `crates/render/src/gltf.rs` (`parse_glb`, `axes`, `axes_mat`, `node_pose`, `primitives_in`, `resample`, `Skin`, `skin_pose`)
- Issues: APE-192, GitHub issue 9

## Context

Car models come from Blender as binary `.glb` files (APE-192). glTF is +y up; the sim is
z up (x forward, y left, z up, docs/CONVENTIONS.md).

## Decision

- A reader with no dependency (the header through `json.rs`, the images through
  `png.rs` and `jpeg.rs`), for what a car model needs:
  - nodes: names, the hierarchy, and each node's pose (translation, rotation, scale,
    or a matrix);
  - meshes: triangle primitives with positions, normals, the first set of texture
    coordinates and vertex colours, indexed or not, from any of glTF's component
    types (floats, or integers normalised as the accessor says), interleaved or not;
    one `Mesh` per primitive;
  - materials: glTF's metallic-roughness model (base colour, metalness and roughness,
    normal, occlusion and emissive images and factors), `alphaMode`, `doubleSided`,
    and the extensions Blender writes for its Principled BSDF:
    `KHR_materials_emissive_strength`, `KHR_materials_clearcoat`,
    `KHR_materials_transmission`;
  - images embedded in the binary chunk, PNG or JPEG, decoded;
  - skins (GitHub issue 9): each skin's joints (nodes) and inverse bind matrices
    (`MAT4` accessors, in the sim's axes as a node's matrix is), a node's `skin`, and
    each primitive's `JOINTS_0` (unsigned bytes or shorts) and `WEIGHTS_0` (floats or
    normalised integers) as its `Influence`s. `skin_pose` gives each joint's skinning
    transform, its world pose times its inverse bind matrix (glTF's joint matrix; the
    skinned node's own transform is not applied, as the spec says). More than four
    influences a vertex (`JOINTS_1`), joints without weights, a joint past the skin's
    count, or a skinned node with a primitive lacking joints are errors.
    `tools/blender/skin_testdata.py` makes the test file `testdata/skinned_arm.glb` as
    Blender's exporter writes skins (automatic weights, four influences).
- Not read: animations, morph targets, cameras, lights, sparse accessors, other
  primitive modes than triangles, texture coordinate sets past the first, samplers
  (wrapping is the renderer's), and buffers or images in files of their own (a `.glb`
  holds everything).
- Axes: everything is converted on reading by the rotation Blender's exporter undoes:

  ```text
  sim (x, y, z) = glTF (x, -z, y)
  linear maps: C m C^T, C's rows pick x, -z and y
  quaternions: the vector part turns with the axes
  scale: glTF's y is the sim's z
  ```

  A model built in Blender in the sim's axes and exported with "+Y up" (the default)
  so reads back in the axes it was built in. Lengths stay in metres.
- Winding: glTF's front faces are counter-clockwise, as the renderer's; a node mirrored
  by a negative scale has its triangles turned over so they still face out. Normals
  map by the inverse transpose.
- Images are resampled in their stored values (sRGB colour stays sRGB): halved by
  2 x 2 boxes while at least twice as large, then filtered bilinearly between texel
  centres.

## Consequences

A model's file is self-contained; anything outside the list above is ignored or an
error (a second texture coordinate set is an error).
