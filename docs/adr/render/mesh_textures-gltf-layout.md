# Textured meshes use glTF's metallic-roughness image layout, as texture arrays

- Status: accepted
- Code: `crates/render/src/mesh_textures.rs` (`MeshTextures`, `TextureLayers`, `MeshTextures::pack`, `encode`, `color_mips`, `normal_mips`)
- Issues: APE-183

## Context

A model made in Blender and exported as glTF should bring its own images and be shaded
like the procedural ones (APE-183).

## Decision

- Three slots, in glTF 2.0's metallic-roughness layout:
  - colour: sRGB base colour and alpha (`baseColorTexture`), multiplied by the
    material's base colour and the vertex colour;
  - orm: occlusion in red (`occlusionTexture`), roughness in green and metalness in
    blue (`metallicRoughnessTexture`), linear; roughness and metalness multiply the
    material's;
  - normal: the tangent-space normal's x and y (`normalTexture`; z rebuilt), +x along
    increasing u, +y up the image, towards decreasing v (glTF's and Blender's
    "OpenGL" convention), the surface's tangent frame taken from the mesh's uv in the
    shader.
- Texture coordinates follow glTF: u to the right and v down the image from its top
  left corner, which is Direct3D's convention too.
- Every image of a slot shares one size (a square power of two) and is a layer of that
  slot's texture array; a material names a layer per slot, so liveries can share the
  car's normal and orm images and differ only in colour.
- Mips: colour averaged in linear light, alpha as it is; normals averaged as vectors
  and made unit again (a bumpy patch far off is a flat one, not a tilted one). The
  sRGB curve goes both ways by tables (a car's 2048 x 2048 layer is 4 million texels,
  its mips another 1.4 million): to linear exactly per byte, back to a byte from
  linear in steps of 1/16384.
- Block compression: BC3 colour and orm, BC5 normals.
- Threads: one per layer, and each layer's largest mips in bands of block rows on
  threads of their own (one car's three layers would leave most cores idle).

## Consequences

Packing can run on a worker (`MeshTextures::pack`, `MeshPacker::upload_mesh_textures`)
and the render thread only points descriptors at the arrays.
