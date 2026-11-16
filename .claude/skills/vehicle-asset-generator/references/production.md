# Game-ready production

## Component hierarchy and names

```
<vehicle id>                    root; in the gltf profile it carries the axis rotation
  body                          body_hood, body_roof, body_decklid, body_bumper_front/rear, body_floor,
                                body_door_L/R, body_fender_front_L/R, body_fender_rear_L/R, body_sill_L/R,
                                body_arch_lip_XX, glass_windscreen, glass_rear, glass_side_L/R,
                                wheel_well_XX, duct_<opening>[_L|_R], light_head_L/R, light_drl_L/R,
                                light_tail_L/R, vent_louvre_L/R (+ slats), mirror_housing/stalk/glass_L/R, exhaust_L/R
  aero                          aero_splitter, aero_dive_plane_L1.., aero_diffuser, aero_diffuser_strake_N,
                                aero_side_skirt_L/R, aero_wing_main, aero_wing_gurney, aero_wing_endplate_L/R, aero_wing_mount_L/R
  cockpit                       cockpit_shell, cockpit_dash, cockpit_display, cockpit_seat, cockpit_roll_cage,
                                cockpit_pedals, cockpit_steering_column, cockpit_steering_wheel (> plate, spokes, display), eye
  chassis                       susp_{upper,lower}_wishbone_XX, susp_tie_rod_XX, susp_pushrod_XX,
                                corner_XX > upright_XX, caliper_XX, wheel_XX > tire_XX, rim_XX, rim_nut_XX, brake_disc_XX, brake_bell_XX
  collision                     collision_body_lower, collision_body_upper, collision_wing, collision_wheel_XX
```

XX is FL, FR, RL, RR. Pivots: wheels, tires, rims at the wheel centre
(spin about local y); corners at the wheel centre (steer about z); doors
on the front hinge line; hood at the cowl (rear hinge); decklid at its
front edge; steering wheel on the column (local x along the column);
everything else at its bounding-box centre. Every mesh object carries
custom properties `vg_component`, `vg_group`, `vg_level`, `vg_tags`
(exported as glTF `extras`).

`build/manifest.json` lists every object: parent, level, tags,
materials, triangles, vertices, world bounds, pivot, UV layers and a
geometry hash.

## Materials

Principled BSDF with glTF metallic-roughness values from the spec's
`materials`: `paint` (clearcoat, base colour from the livery image),
`carbon` (twill weave albedo + normal map, clearcoat), `glass`
(transmission + alpha 0.35, blended, two-sided), `tire`, `rim`,
`brake_disc`, `caliper`, `suspension`, `interior`, `seat`, `cage`,
`wheel_well` (also the shut-line flanges), `grille` (hex mesh albedo +
normal: ducts), `headlight` and `taillight` (emissive), `light_housing`,
`mirror` (name starting `mirror` = mirror glass for apex-sim), `display`
(emissive), `exhaust`. Opaque materials cull back faces (glTF
`doubleSided: false`). Textures are generated with numpy into
`build/textures/*.png`, power-of-two, at most the preset's texture size.

## UVs

- Painted body panels: the stable livery layout `stable_v1`
  (`scripts/bl/uv.py`): each face is projected orthographically on the
  view its normal faces most and placed in a fixed rectangle of the unit
  square (left, right, top, front, rear, bottom), scaled from the car's
  bounds with uniform texel density. Overlap of painted texels is
  measured (0.6 % on the example: folds at view boundaries) and gated
  (warning > 0.2 %, error > 2 %).
- Tires and discs: analytic lathe UVs.
- Everything else: smart projection, rescaled so 1 UV unit = 0.25 m, for
  tiled materials (carbon weave, hex mesh). These UVs leave the unit
  square on purpose; baking a single atlas per part group (as
  `tools/blender/game_model.py` does for apex-sim's hand-scripted cars)
  is a next step.

## Liveries on the stable layout

`export/livery_template.png` shows the regions and every painted face's
UV outline; `export/livery_layout.json` gives the rectangles, the world
bounds behind them and how each view is oriented. Paint a 2048 or 4096
image on the template (left view: nose to the left, as seen; right:
nose to the right; top: nose to the right, left side up) and

```bash
vehicle-gen livery out/vehicle-gen/<id> --image my_livery.png   # or --primary r,g,b --number 8
```

It applies the image to `paint`, checks every mesh's geometry hash is
unchanged, and rewrites the GLBs. Because the layout is a projection of
world positions, the same template fits every level of detail and every
refinement of the car; the regions mean the same thing on every car.
The procedural livery (`livery.pattern`: solid, stripe, split; number
roundels) is painted in world space through the same map.

## Levels of detail

LOD0 at the preset's resolution; LOD n rebuilt at 2^-n resolution and
reduced to `ratio` x LOD0 triangles (and under `max_triangles`), minus
its `drop_tags`. Template: LOD1 30 % without `detail`, LOD2 8 % without
`detail`, `interior` and `suspension`. The example (standard preset):
115k / 34k / 9k triangles. Gated on silhouette IoU against LOD0 from the
side, front and top (0.97 / 0.93) and on fewer triangles per level.

## Collision and physics metadata

`<id>_collision.glb`: convex hulls of the lower body, the greenhouse and
the wing (at most 240 faces each), and a 16-sided cylinder per wheel, no
materials, `extras.vg_collision` = convex / cylinder. `<id>.physics.json`:
wheel centres, radii, widths, wheelbase and tracks, suspension
hardpoints (inferred), eye point, the geometric frontal area (front
silhouette), and the spec's mass, CG height and weight distribution with
their sources. Nothing physical is derived from appearance; the file
says so.

## Export profiles

- `gltf`: `<id>_lod0.glb`, `_lod1.glb`, `_lod2.glb` with identical node
  names (a coarser file lacks only what its level drops). glTF axes: +Y
  up, +Z forward, +X left; the root node holds the rotation from the
  vehicle frame, nodes below keep vehicle-frame pivots. Images embedded.
- `apex`: apex-sim's `[visual] model` contract (`tools/drive/src/
  visual.rs`): `body`, `body_lod1`, `body_lod2` (everything on the sprung
  body, joined), `wheel_front`, `wheel_rear` (+ `_lod1`, `_lod2`; the left
  wheel of each axle in its own frame), `steering_wheel` (frame on the
  column), `mirror_left`, `mirror_right` (glass toed in towards the eye),
  `eye`; origin on the ground under the CG (x moved by
  weight_distribution_front x wheelbase from the rear axle).

Every file is reopened in a clean Blender scene (names, triangles,
bounds compared with what was written) and read again by the
standard-library GLB reader (`vehicle-gen inspect`): structure, accessor
bounds, node tree, and extents along the expected axes.

## Into an engine

- Load `<id>_lod0.glb` (and the other levels as you switch by distance).
  Spin `wheel_XX` about its local y, steer `corner_XX` about z, turn
  `cockpit_steering_wheel` about its local x, open doors about their
  pivots. Use `eye` for the cockpit camera.
- Glass is alpha-blended (or use KHR_materials_transmission); paint has
  clearcoat (KHR_materials_clearcoat); emissive strengths use
  KHR_materials_emissive_strength.
- Collision from `<id>_collision.glb`, physics numbers from
  `<id>.physics.json` (check the `source` of each before trusting it).
- apex-sim: set `[visual] model = "<path>/<id>.apex.glb"` in a car file
  (relative to `data/`, or absolute). The physics comes from the car
  file, not the model: wheelbase and track must match the model's or the
  wheels sit apart from the arches. Seen working with the Golf's physics
  and the track set to the GT3's in `drive preview` (no warnings beyond
  glass drawn opaque).
