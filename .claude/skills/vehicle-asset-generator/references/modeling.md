# How the car is built

All geometry is built in Blender's Python API from the resolved spec
(`scripts/bl`). No text-to-3D, no imported meshes. Modules:

| Module | Builds |
|---|---|
| `geom.py` | monotone cubics, Catmull-Rom, lofts, lathes, rotation-minimising sweeps, extruded outlines, booleans, pivots, BVH ray casts, canonical vertex/face order, mesh hashes |
| `body.py` | the shell, arch and opening cuts, side windows, panel split, shut lines, arch lips, normals |
| `wheels.py` | tire, rim, disc and bell, caliper, upright |
| `aero.py` | splitter, dive planes, diffuser and strakes, side skirts, wing (NACA section, gurney, endplates, mounts), mirrors, lights, louvres, exhausts |
| `cockpit.py` | inner shell, dash and display, steering wheel and column, seat, roll cage, pedals |
| `build.py` | hierarchy, pivots, tags, LOD levels, suspension hardpoints, collision, manifest |

## Body shell

1. Stations are sampled every `station_step` metres along x, plus every
   panel line and window margin exactly.
2. Each station's half section is a monotone cubic through C0..C7
   (spec-format.md), mirrored to a closed loop; consecutive sections are
   joined in quads. Monotone curves cannot overshoot: a roof never bulges
   above its centre line (Catmull-Rom did, by 12 mm).
3. End caps: rings pulled in sideways and down from the top (never up
   from the floor) while moving out along x, closing in a flat fan.
4. Every face gets a panel id from its (u, v): floor, bumpers, hood,
   roof, decklid, fenders, doors, sills, glass. Side windows: the shell's
   greenhouse sides are bisected along the daylight-opening polygon and
   the faces inside become glass, so window edges are exact lines.
5. One EXACT boolean subtracts a cylinder per wheel (radius = tire +
   clearance, from inside the track out past the body) and a prism per
   opening. What remains of the cutters inside the shell becomes the
   wheel well liners and the ducts, with their own panel ids (the panel
   attribute travels through the boolean).
6. The lateral scale is solved (up to four rebuilds) so the cut body
   with its arch lips is exactly the spec width.
7. The shell is split into one object per panel. Each painted panel's
   open edges are pulled back by half the shut-line gap and turned down
   into a dark flange: panels read as separate pieces.
8. Normals: custom split normals interpolated from the uncut analytic
   shell, so boolean slivers and flanges shade like the smooth surface.
9. Vertex and face order are canonicalised by position (Blender's bmesh
   operators order new elements by memory address); the same spec gives
   byte-identical meshes.

Arch lips are lofts of a rolled profile along each arch edge, placed by
ray casts onto the uncut shell.

## Placement by ray casts

Parts that sit on the body (splitter outline, dive planes, skirts,
diffuser roof, wing mounts, mirrors, lights, louvres, exhausts) find the
surface by casting into a BVH of the body. When the stations change,
they follow.

Light and intake patches: a convex outline is gridded in its projection
plane, clipped to the outline by bisecting planes (clean edges), and
every vertex dropped onto the body along the projection direction,
offset a few millimetres.

## Wheels

Built in the left wheel's own frame (axle along y, outboard +y, origin
at the wheel centre), mirrored for the right side.

- Tire: closed lathe of a slick's profile (bead, bulging sidewall,
  shoulder radius, crowned tread, bead seat); analytic UVs (round,
  along the profile).
- Rim: closed barrel with lips; spokes swept as rounded rectangles from
  a recessed hub to the barrel (split spokes fork into Y), hub, hex
  centre-lock nut.
- Brakes: disc (annulus, lathe), bell to the hub, caliper as a curved
  block around the disc edge behind the axle, inside the rim barrel.
- Hierarchy: `corner_XX` (steers, holds upright and caliper) >
  `wheel_XX` (spins) > tire, rim, nut, disc, bell.

## Suspension

Double wishbones from inferred hardpoints (wheel size and track):
upper and lower A-arms, tie rod, pushrod; the hardpoints are written to
the physics metadata marked `inferred`.

## Cockpit

The inner shell is the body's own sections offset 30 mm inwards, faces
turned in, with the glass areas left open and bulkhead and firewall
closing the ends; the cage tubes follow the same offset sections (main
hoop, A-pillar bars, door bars, roof diagonal, rear stays). The steering
wheel's frame has x along the column (forward and down), which is what
animation and apex-sim's `steering_wheel` node need.

## Levels of detail

Coarser levels are the same car rebuilt at a coarser resolution (station
step x2^n, section samples /2^n, round segments /2^n), then reduced by
edge collapse to `ratio` x LOD0 triangles (and `max_triangles`), and
stripped of the level's `drop_tags`. Rebuilding rather than only
decimating keeps silhouettes and panel edges clean, and the projected
livery UVs line up across levels.

## Extending

- New body topology: add a builder alongside `body.Body` with the same
  interface (`build_shell`, `cut_arches`, `split`, `section`, `x_of_u`,
  `classify`), register it in `spec.SUPPORTED_TOPOLOGIES`, choose by
  `body.topology` in `build.build_level`.
- New component: a function returning `{name: (verts, faces, material)}`
  added in `build.build_level` with `add(...)`; give it a tag if a LOD
  may drop it; list it in `build.REQUIRED` if every car must have it.
- Keep it deterministic: no unordered sets feeding geometry order, no
  random numbers without the spec's seed.
