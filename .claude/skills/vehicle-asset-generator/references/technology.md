# Technology choices

The rule: the smallest toolchain that reaches the quality bar, no paid
services, nothing a fresh machine cannot install in one step.

| Responsibility | Chosen | Considered | Why |
|---|---|---|---|
| Procedural geometry | Blender Python API (bmesh, numpy) | CadQuery / OpenCascade | Car bodies are freeform lofts, not B-rep solids; Blender gives lofts, exact booleans, normals, UVs, rendering and glTF in one process. CadQuery would add a second kernel and a tessellation step for no gain in the closed-coupe builder. Worth revisiting for machined parts (uprights, calipers) if they need CAD-grade fillets. |
| Surface definition | monotone cubic sections through 8 control points per station, PCHIP along the car | Catmull-Rom (overshot the roof by 12 mm), NURBS, subdivision cages | Monotone curves cannot overshoot, so dimensions hold by construction; NURBS / subdivision are the next quality step (limitations.md). |
| Booleans | Blender EXACT solver | MANIFOLD (faster, needs manifold input), manual grid cutting | EXACT tolerates the sliver geometry and carries the panel attribute from the cutters into the result, which names the wheel wells and ducts. |
| Mesh processing, validation | bmesh + mathutils BVHTree + numpy (inside Blender) | trimesh, Open3D | Everything already lives in the Blender scene; BVH overlap, ray casts, signed volume and winding checks cover the validators without moving meshes between libraries. |
| Image processing | numpy inside Blender (masks, flood fill, profiles, IoU, DLT) | OpenCV | The comparisons are masks and per-column edges; OpenCV would only be needed for feature matching or learned segmentation. |
| Photogrammetry | not used | COLMAP + OpenMVS | Heavy (CUDA builds, many photos) and not needed for drawings or silhouettes; the natural next step for 3D reference fitting. |
| UVs | own projection layout for paint, Blender smart project elsewhere | Blender unwrap with seams for everything | A projection of world positions is stable across rebuilds, LODs and refinements, which interchangeable liveries need. |
| LODs | procedural rebuild at lower resolution + edge collapse | decimation alone, meshoptimizer | Rebuilding keeps silhouettes and panel edges clean; collapse only trims the remainder to budget. |
| Rendering | EEVEE (beauty), Workbench (silhouettes) headless | Cycles | EEVEE is seconds per view; Workbench gives exact binary silhouettes with transparent film. Cycles is available for hero shots by changing the render settings. |
| Export | glTF 2.0 binary via Blender's exporter; stdlib reader for checks | FBX, USD | glTF is the open real-time standard and what apex-sim reads; an independent reader catches exporter surprises. |
| Visual evaluation | the agent reading renders, or `VEHICLE_GEN_REVIEW_CMD` | built-in calls to a hosted model | Keeps the baseline free and offline; reviews are advisory. |
| Schema | JSON Schema 2020-12, built-in subset validator | `jsonschema` required | No dependency for the baseline; `jsonschema` is used when present. |
