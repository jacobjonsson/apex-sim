# Package format

## Frame and conventions

Track frame: x east, y north, z up, metres (docs/CONVENTIONS.md). s runs
from 0 on the start/finish line in driving order. Lateral offsets are
positive to the left; bank is positive with the left edge higher. z = 0
is the lowest ground; terrain fades to 0 over its outer 150 m (apex-sim's
heightmap rule). Reconstructions carry `frame.geo` (grid, easting,
northing, height and datum of the origin).

## Files

| file | content |
|---|---|
| `track.json` | canonical package, schema `assets/schema/track-package.schema.json` |
| `terrain/heightfield.f32` | float32 LE rows from the south-west corner (x east, then y north); `track.json` `terrain` gives origin, cell, cols, rows |
| `physics/road_surface.apxsurf` | high-resolution drivable surface (below) |
| `physics/<id>_collision.glb` | road surface at physics resolution, terrain, closed barrier and building solids, tree trunks; node extras `collision_class`, material extras `material_id` and physics |
| `physics/surfaces.json` | material table: grip (relative to dry racing asphalt), wet ratio, rolling resistance, roughness scale, drainage, source |
| `visual/<id>_lod{0,1,2}.glb` | visual levels of detail, tiled; LOD0 trees as EXT_mesh_gpu_instancing |
| `visual/streaming.json` | per LOD and tile: bounds, triangles, node names; LOD switch distances |
| `meta/racing.json` | timing lines and sectors, speed trap, grid slots, pit lane (entry, exit, boxes, speed limit), track limits rule, marshal posts, corners |
| `meta/ai.json` | per metre: racing-line offset (minimum curvature within the asphalt), test-car speeds, widths; braking points |
| `sim/` | apex-sim track file, heightmap, scenery file |
| `report/quality.json`, `report/provenance.json` | fidelity statement, sources, class per element |

## .apxsurf (physics surface)

Little-endian: `APXSURF1`, u32 header length, header JSON (space-padded
to 8 bytes), then per section (`lap` closed, `pit_lane` open): `s` f64
[n], positions f64 [n][m][3] (track frame), materials u8 per cell (n
rows closed, n - 1 open; m - 1 columns), each padded to 8. The header
lists sections and offsets, material codes, the column bands (verge,
kerb, line, asphalt, line, kerb, verge), kerb profile parameters (ridges
baked only when the sampling resolves them, else parametric), the
roughness amplitude (never baked: there is no measured microtexture) and
a payload SHA-256. `tgen.surface.read` reads it.

The surface is evaluated from the centreline: the banked road plane, an
optional crown, kerbs rising 30 mm over 0.25 m and fading in over 4 m at
their ends, grass 30 mm and gravel 60 mm below the plane with blended
transitions, and the outer metre returning to grass level where the
terrain takes over. Inside tight bends the outer columns stop short of
the centre of curvature (no folds); `folded_samples` counts them. Visual
levels of detail sample the same evaluator coarsely and never touch this
file.

## GLB layout

Root node `<id>` -> `tile_<i>_<j>` (translation = tile centre; positions
float32 relative to it) -> `tile_<i>_<j>/<component>` (road, pit_lane,
terrain, barriers, buildings, grandstands, trackside, roads, vegetation)
with one primitive per material. glTF axes: X = x, Y = z, Z = -y. Texture
coordinates are metres divided by the texture's tile size; textures are
procedural stand-ins embedded as PNG.

## Materials

Stable ids (never renumbered): asphalt 1, line_paint 2, kerb 3, grass 4,
gravel 5, runoff_asphalt 6, pit_asphalt 7, terrain 8, dirt 9, concrete 10,
barrier_steel 20, tyre_rubber 21, fence_mesh 22, building_wall 30,
building_roof 31, glass 32, seat_plastic 33, paint_orange 34, signboard 35,
lamp 36, leaf_broad 40, leaf_conifer 41, bark 42. Road physics values are
apex-sim's own estimates; none is a measured coefficient.
