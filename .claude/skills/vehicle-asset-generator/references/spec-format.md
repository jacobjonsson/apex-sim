# Vehicle spec format (spec_version 1.0)

Schema: `assets/schema/vehicle-spec.schema.json` (JSON Schema 2020-12;
checked by the built-in validator, or by `jsonschema` when installed).
`vehicle-gen check SPEC` runs the schema and the semantic checks and
prints the resolved layout and provenance.

## Templates and partial specs

A spec names its class (`vehicle.class`, or `template`). Anything it
leaves out comes from `assets/templates/<class>.json` (deep merge:
objects merge key by key, lists are replaced). `init --full` writes the
whole template into the spec instead.

| Class | Body topology | Generates |
|---|---|---|
| `gt3` | `closed_coupe` | yes (reference implementation) |
| `gt4` | `closed_coupe` (extends gt3) | yes |
| `lmp2`, `hypercar` | `closed_prototype` | no: validates, `generate` exits 2 |
| `formula` | `open_wheel` | no: validates, `generate` exits 2 |

## Axes and origin

x forward, y left, z up, metres (apex-sim's convention). Origin on the
ground plane, on the centreline, at the middle of the wheelbase. The
front axle is at x = +wheelbase/2, the rear at -wheelbase/2.

## Quantities and provenance

Any dimension or wheel size is a number or
`{"value", "source", "tolerance", "reference", "note"}` with source:

- `measured`: from a drawing, a datasheet or a measurement of the real
  object. Give `tolerance` and `reference`.
- `inferred`: estimated from class norms or from references.
- `design`: a creative choice (fictional cars).

The resolved spec lists every quantity's source (`provenance`) and the
validation report summarises them. Do not mark a value `measured`
without a source you can name; do not fabricate manufacturer data.
Dimension tolerances become the validator's tolerances.

## Spec hash

`spec_hash` (in `check`, the resolved spec and every report) covers
everything that shapes the asset, including the active quality preset.
`check SPEC` resolves with the spec's own preset; `build SPEC --preset
draft` resolves with draft, so their hashes differ. Stages rerun when it
changes.

## Top-level fields

| Field | Meaning |
|---|---|
| `vehicle` | `id` (lower_snake, file names), `name`, `class`, `fictional`, `notes` |
| `seed` | integer, recorded; generation is deterministic without randomness today |
| `dimensions` | length, width (no mirrors), height (roof), wheelbase, front_overhang, track_front/rear (tire centres), ride_height_front/rear |
| `wheels.front/rear` | tire_width, tire_diameter, rim_diameter_in, rim_width_in |
| `wheels.rim/tire/brakes` | spokes and style (split / straight), centre lock; sidewall bulge, shoulder; disc diameters and thicknesses, caliper pistons |
| `body` | topology, stations, section_segments, panel_lines, greenhouse, caps, arches, shut_lines, louvres, openings |
| `aero` | splitter, dive_planes, diffuser, side_skirts, rear_wing (NACA 4-digit section, inverted; mounts swan_neck / pedestal) |
| `cockpit` | driver_side, eye, seat, steering_wheel, dash, roll_cage, bulkhead_u, firewall_u |
| `suspension` | per axle: type (double_wishbone), inboard_y |
| `lights`, `exhausts`, `mirrors` | outlines in metres, positions |
| `materials` | PBR values per key (see production.md) |
| `livery` | `layout` (`stable_v1`), `primary`, `secondary`, `accent` (RGB 0..1, linear, as Blender's base colour), `number` (0..999), `pattern` (`solid`, `stripe`, `split`), or `image` (a PNG on the layout, relative to the spec; replaces the procedural livery) |
| `references` | `images` (see reconstruction.md), named `landmarks` [x, y, z] |
| `quality` | `preset` and `presets` (station_step, section_scale, round_segments, texture_size, render_size, render_samples) |
| `lods` | per level: ratio of LOD0 triangles, max_triangles, drop_tags (detail, interior, suspension, brakes) |
| `export` | profiles (gltf, apex), image format |
| `validation` | tolerances and thresholds (dimension_tolerance, min_tire_body_clearance, lod_min_silhouette_iou, ...) |
| `physics` | mass_kg, cg_height, weight_distribution_front: metadata only, with provenance |

## Body stations (the shape)

`body.stations.columns` is fixed:

```
u  top  belt  hw  zmax  floor_rise  sh_in  c5y  c5z  top_hw  crown
```

`u` is the station coordinate: -1 tail, 0 rear axle, 1 front axle, 2
nose, linear in x between those anchors, so changing the wheelbase or
overhangs stretches the right part of the car and the arches stay on the
wheels. Rows run from u = 2 down to u = -1.

At each station the half section passes through eight control points:

| Point | y | z |
|---|---|---|
| C0 floor centre | 0 | ride height + floor_rise |
| C1 floor edge | hw - inset | as C0 |
| C2 rocker | hw - 12 mm | just above the floor |
| C3 widest point | `hw` | `zmax` |
| C4 shoulder | `hw - sh_in` | `belt` |
| C5 greenhouse base / fender inner crest | `c5y` | `c5z` |
| C6 roof rail / hood edge | `top_hw` | `top - crown` |
| C7 top centre | 0 | `top` |

z values are fractions of `height`, y values fractions of half `width`,
`floor_rise` is in metres. Columns are interpolated along u with
monotone cubics; sections are monotone cubic curves through C0..C7 with
a fixed sample count per segment (`section_segments`), so control points
and panel lines are grid lines. The builder enforces the measured
dimensions: the largest `top` is the height; the lateral scale is solved
so the finished body (after the arch cuts, with its lips) is exactly
`width`; the end caps finish exactly at the length.

Constraints checked: rows strictly decreasing in u, from 2 to -1;
fractions in 0..1; zmax < belt; top_hw < c5y < hw - sh_in.

## Panel lines and greenhouse

`panel_lines` (u values) split the shell into panels: front bumper,
hood (u_cowl .. u_hood_front, inboard of C5), roof, decklid, rear
bumper, front fenders, doors (u_door_rear .. u_door_front), sills, rear
quarters, floor. Required order: hood_front > bumper_front > door_front,
cowl > roof_front > roof_rear > rear_window_base > bumper_rear,
cowl < bumper_front, door_front > door_rear > bumper_rear.

`greenhouse`: windscreen (u_roof_front .. u_cowl, v >= windscreen_v_min,
where v is the section parameter, 5..6 being C5..C6), rear window, and
the side windows' daylight opening `side_window_dlo_uz` ([u, z/height]
convex polygon in side view; the shell is bisected along it, so window
edges are exact).

## Openings

`body.openings`: intakes and vents cut into the shell before it is split.
Each is a convex outline (`outline_yz` metres for `front`/`rear`,
`outline_uz` for `side`), a `depth` and `mirror`. The cut leaves a duct
(walls and back, dark mesh material) named `duct_<name>[_L|_R]`.
