# Procedural mesh builders return closed, outward-wound meshes with creased normals

- Status: accepted
- Code: `crates/render/src/mesh.rs` (`CREASE_ANGLE`, `lathe`, `lathe_uv`, `loft`, `loft_uv`, `Mesh::open_edges`, `Mesh::signed_volume`, `Mesh::min_normal_agreement`)
- Issues: APE-183

## Context

Moving objects (the car) are built from primitives in the object's own frame (metres;
f32 is plenty at car scale; the f64 pose is applied per instance, camera-relative).
The renderer culls clockwise triangles and the shadow pass draws back faces, so every
mesh must be closed and wound outward.

## Decision

- Every builder returns a closed mesh whose triangles run counter-clockwise seen from
  outside, with outward unit normals: smooth across gentle bends and split at creases
  sharper than `CREASE_ANGLE` (50 deg). `open_edges`, `signed_volume` and
  `min_normal_agreement` check that, for these and for anything assembled from them.
- `lathe` and `loft` leave texture coordinates zero: shading that reads them as flags
  (the trees' foliage) relies on it. `lathe_uv` and `loft_uv` give them (APE-183).
- With texture coordinates, each ring's (or outline's) seam vertex is doubled so the
  coordinate runs on to its end and no triangle wraps back across the seam.

## Consequences

A mesh assembled from builders can be checked as a whole; touching closed parts (two
tubes end to end) still count as closed.
