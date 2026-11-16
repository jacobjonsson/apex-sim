# Validation

`vehicle-gen validate WORKDIR` (and `build`) runs every check and writes
`validation/report.json` (machine-readable) and `report.md`. Each
finding: `id`, `severity` (error fails the gate, warning, info),
`category` (geometry, rendering, production), `component`, `message`,
`measured`, `expected`, `hint`. Exit code 1 when any error remains.

| Id | Check | Error when | Usual fix |
|---|---|---|---|
| G001 | body length, width, height vs spec | outside the dimension's tolerance (default 15 mm) | station table, caps; width is solved, height = max `top` |
| G002 | wheelbase, tracks from the wheel nodes; tires on the ground | > 2 mm; lowest tire point > 3 mm off z = 0 | wheel centre z must equal the radius |
| G003 | required components and empties, one hierarchy | any missing; any object outside the root | a builder failed or a spec switch removed it |
| G004 | finite coordinates, degenerate faces, loose vertices, consistent winding | non-finite; > 4 degenerate faces; inconsistent winding | `geom.finalize`, recalc normals in the builder |
| G005 | outward normals | a closed piece with negative signed volume; an open panel with > 35 % of its area facing into the car | flip / recalc before splitting |
| G006 | tires against body, aero, wells; calipers and discs against rims; wing against the body; tire clearance | any intersection (warning when clearance < `min_tire_body_clearance`) | arch clearance, disc size, wing height |
| G007 | tires covered from above (GT rule of thumb) | warning only | widen `hw` / reduce `sh_in` at the axle stations |
| G008 | left/right pairs mirror each other (mirrors excepted: toed in to the driver) | warning > 2 mm | a builder not mirroring exactly |
| R001 | left vs mirrored right silhouette IoU | < 0.985 | asymmetric geometry |
| R002 | every face has a known material; PBR values plausible | unknown or empty slot | material keys in the spec |
| R003 | beauty renders: magenta (missing texture), NaN, empty image | any | texture paths, render setup |
| R004 | cockpit: roof above the eye, forward sightline through the windscreen, wheel ahead of and below the eye, seat behind; parts present | sightline blocked, parts missing | eye, dash, roof front |
| R005 | LOD silhouette IoU vs LOD0 (left, front, top) | below `lod_min_silhouette_iou` | raise the level's ratio |
| P001 | UV maps on every mesh; finite; livery layout in [0,1]; painted-texel overlap; zero-area UV triangles | no UVs; overlap > 2 % (warning > 0.2 %); warning when > 2 % of a mesh's triangles have zero UV area | uv.py region rules; zero-area UVs come from boolean slivers in wells and ducts (tiled dark material, harmless) and can differ left to right because the boolean's slivers do |
| P002 | every LOD n mesh has a LOD0 counterpart with the same parent | any | build naming |
| P003 | textures power of two, under `max_texture_size`, files present | too big, missing | quality preset |
| P004 | triangles per level within budget and decreasing | over budget, not decreasing | lods ratios, budgets |
| P005 | wheel / tire / rim pivots at the wheel centre; steering column axis; door hinge | pivot > 1 mm off | `set_pivot` calls |
| E001 | each GLB parses (stdlib reader): header, chunks, buffers, accessors, node tree | invalid | export options |
| E002 | each GLB reopened in Blender: names, triangles, bounds match what was written; LOD files share LOD0's node names | any mismatch | name clashes (`.001`), export selection |
| E003 | extents along the profile's axes (gltf: +Z forward, +Y up; apex: x forward, +Y up) | wrong axis or size | profile rotation |
| X000 | a check crashed | always an error | the traceback is in `hint` |

Example result (standard preset): 0 errors, warnings for UV slivers in
the boolean-cut wells and ducts (2-6 % zero-area triangles; they carry
the tiled dark material only), 0.64 % livery overlap, one loose vertex
in a LOD1 light patch.

Visual realism is not checked here. A passing gate means the asset is
consistent with its spec and well formed, not that it looks like a
particular real car or that its proportions are right for one: that
needs references (reconstruction.md) and a person's eye.
