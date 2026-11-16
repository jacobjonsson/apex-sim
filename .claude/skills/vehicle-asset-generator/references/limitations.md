# Limitations and next steps

## Not supported yet

- **Body topologies:** only `closed_coupe` (GT3, GT4). LMP2, Hypercar
  (`closed_prototype`) and Formula (`open_wheel`) specs validate but
  `generate` refuses them (exit 2). They need their own builders: a tub
  with separate fender pods, an open cockpit with halo, exposed
  front/rear wings.
- **Photogrammetry:** COLMAP / OpenMVS are not used or wrapped. Multi-view
  reconstruction would give a dense reference surface to fit the
  stations to in 3D (closest-point residuals) instead of silhouettes.
- **Automatic repair from perspective photos:** photos can be
  calibrated and compared; only orthographic / silhouette references
  drive station edits. The edits are per station column, so features
  narrower than the station spacing (a sharp crease, a vent) cannot be
  fitted.
- **Segmentation:** masks come from alpha, a plain background or a mask
  you supply. No learned segmentation.
- **Texture generation:** procedural only (livery, carbon weave, hex
  mesh). No image-generation backend, no baked atlas (ambient occlusion,
  panel-line normal map, dirt), no tire sidewall lettering.
- **Surface quality:** sections are monotone cubics through eight
  points, lofted linearly between densified stations; no subdivision or
  NURBS surface, no character lines sharper than a section segment
  allows, wheel arches are cylinders with a rolled lip, headlights are
  conforming patches, not modelled lamps.
- **Interior:** dash, display, seat, cage, pedals, wheel without
  buttons, switch panel, harness, fire extinguisher, driver or helmet.
- **Suspension and mechanicals:** visual double wishbones from inferred
  hardpoints; no springs/dampers, driveshafts, engine, radiators.
- **Damage, animation clips:** pivots are animation-ready, but no damage
  states, deformation or authored animation.
- **UVs:** non-painted parts get world-scaled smart projections that
  overlap in [0,1]; fine for tiling materials, not for baked unique
  textures. Livery overlap of about 0.6 % at view boundaries.
- **Platform:** developed and tested on Windows 11 with Blender 5.3; other
  platforms are expected to work (paths, discovery) but are untested.

## What was verified

See `tests/` (35 tests): spec validation and error paths, determinism
(byte-identical meshes from the same spec), parameter changes moving
the geometry as expected, required components and hierarchy, dimensions
and wheel placement, mesh integrity, UVs, LOD budgets and silhouettes,
GLB validity and reopening, axis conventions, livery swap without
geometry change, the refine loop recovering perturbed stations, budget
stop, and camera calibration. The apex profile was loaded in apex-sim's
`drive preview` (robot driving, cockpit and chase cameras, mirror images
working).

## Next steps towards simulator-grade assets

1. Surface quality: subdivision-surface cages built from the station
   grid (or NURBS lofts), feature lines (crease weights) along shut
   lines, fender peaks and the beltline; arch flares as part of the
   surface, not a lip.
2. Bake per part group: AO, curvature and panel-gap normal maps into a
   non-overlapping atlas (reuse `tools/blender/game_model.py`'s baking),
   tire sidewall and brake disc detail.
3. Prototype and open-wheel builders sharing wheels, cockpit and aero.
4. 3D reference fitting: photogrammetry (COLMAP + OpenMVS) or scanned
   meshes, closest-point residuals per station, uncertainty per station
   from view coverage.
5. Perspective-photo repair: differentiate silhouettes through the
   calibrated camera (finite differences over station columns).
6. Interior detail kit (wheel buttons, switch panel, harness, driver).
7. A learned mask backend and an optional image-generation backend for
   livery artwork, both pluggable and off by default.
