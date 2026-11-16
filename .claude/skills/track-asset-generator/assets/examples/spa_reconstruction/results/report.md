# Validation: Spa-Francorchamps

**PASSED**: 48 pass, 2 warn

Kinematic lap (point-mass test car, not apex-sim's dynamics): 163.54 s, 51.5 .. 244.0 km/h.

| status | check | measured | expected | hint |
|---|---|---|---|---|
| warn | `grid.straight` | a slot is in a bend | radius > 300 m at every slot | move the line or shorten the grid |
| warn | `lap.liftoff` | lift-off margin 1.20 at s=5780 | >= 1.3 (crest speed / lap speed) | a crest at speed would launch the car: soften it |
| pass | `layout.closed` | last-to-first step 1.000 m | <= 3.00 m (3 samples) |  |
| pass | `layout.turning_number` | -1.000 | +1 or -1 (one loop, no figure of eight) |  |
| pass | `layout.even_sampling` | step 1.000 .. 1.000 m | within 1.5x |  |
| pass | `layout.self_clearance` | 27.6 m between s=382 and s=418 | >= 17.9 m (both half widths and kerbs) |  |
| pass | `geometry.min_radius` | 12.7 m at s=400 | >= 10 m (passable) |  |
| pass | `geometry.curvature_continuity` | max d(curvature)/ds 0.0068 1/m^2 at s=6758 | < 0.02 1/m^2 (no kinks) |  |
| pass | `geometry.width_range` | 11.34 .. 16.37 m | 7 .. 30 m |  |
| pass | `geometry.width_rate` | max dw/ds 0.096 | <= 0.15 (1:7 taper) |  |
| pass | `elevation.grade` | 15.1 % at s=1200 | <= 20 % |  |
| pass | `elevation.vertical_curvature` | -0.0042 1/m at s=412 | |kv| <= 0.02 1/m (radius >= 50 m) |  |
| pass | `elevation.steps` | max |dz| 0.012 m per 1.00 m at s=391 | consistent with the grade |  |
| pass | `camber.range` | 4.39 deg | <= 15 deg (35 on ovals) |  |
| pass | `camber.transition` | max d(bank)/ds 0.128 deg/m | <= 0.5 deg/m |  |
| pass | `kerbs.present` | 36 kerbs | kerbs at corners tighter than kerb_radius |  |
| pass | `kerbs.profile` | 0 out of range | width 0..3 m, height <= 50 mm |  |
| pass | `terrain.max_slope` | 69.6 deg at (61, 35) | <= 35 deg for generated ground (measured ground is as measured) |  |
| pass | `surface.finite` | all finite | finite |  |
| pass | `surface.orientation` | min normal z 0.782 | > 0.3 (all faces up, no folds) |  |
| pass | `surface.degenerate` | min cell area 7.42e-03 m^2 | > 1e-6 |  |
| pass | `surface.asphalt_slope_across` | max 7.7 % across the asphalt | <= 35 % (bank and crown) |  |
| pass | `surface.continuity_along` | max centre slope 15.31 % | <= the grade (15.1 %) + margin |  |
| pass | `surface.material_coverage` | asphalt, grass, kerb, line_paint | every cell a known material |  |
| pass | `surface.asphalt_band` | asphalt or paint across the road | every cell between the edges asphalt or paint |  |
| pass | `surface.kerb_coverage` | 36 of 36 kerbs in the surface | all |  |
| pass | `pit.entry_on_asphalt` | 0.09 m from centre, half width 5.00 | within the lap's asphalt (7.61 m) |  |
| pass | `pit.exit_on_asphalt` | 0.44 m from centre, half width 5.00 | within the lap's asphalt (7.76 m) |  |
| pass | `pit.min_radius` | 17.2 m | >= 15 m |  |
| pass | `pit.clear_of_lap` | min gap 1.70 m | >= 1 m (room for a pit wall) |  |
| pass | `pit.boxes` | 29 boxes | >= 1 |  |
| pass | `barriers.off_track` | nearest 6.96 m beyond the asphalt edge (barrier_001 at (636, -504)) | >= 2 m |  |
| pass | `barriers.coverage_left` | 101 % of the lap | >= 50 % |  |
| pass | `barriers.coverage_right` | 87 % of the lap | >= 50 % |  |
| pass | `timing.order` | lines at 0, 2116, 4313 m | start/finish at 0, sectors increasing |  |
| pass | `timing.crossings` | crossings per line [np.int64(1), np.int64(1), np.int64(1)] | exactly 1 each |  |
| pass | `grid.placement` | 24 slots, 15 .. 199 m behind the line | on the asphalt, behind the line, in order |  |
| pass | `lap.kinematic` | lap 163.5 s, 52 .. 244 km/h | slowest corner >= 25 km/h |  |
| pass | `collision.barriers_closed` | 3/3 closed | every barrier a closed solid |  |
| pass | `collision.buildings_closed` | 2/2 closed | every building a closed solid |  |
| pass | `collision.road_manifold` | 0 non-manifold edges, 28510 boundary edges | 0 non-manifold |  |
| pass | `export.glb_lod0` | reopened: 1043142 triangles (+5000 instances), 500 primitives, 18 materials | 1043142 triangles, known materials |  |
| pass | `export.glb_lod1` | reopened: 302856 triangles (+0 instances), 327 primitives, 13 materials | 302856 triangles, known materials |  |
| pass | `export.glb_lod2` | reopened: 66290 triangles (+0 instances), 207 primitives, 11 materials | 66290 triangles, known materials |  |
| pass | `export.collision_glb` | reopened: 4851280 triangles | 4851280 |  |
| pass | `export.physics_surface` | 2 sections, lap 14035 x 80 | reads back, checksum ok |  |
| pass | `export.independent_reader` | 1049514 triangles, 333 nodes | the vehicle skill's stdlib GLB reader finds no problems |  |
| pass | `provenance.survey_backed` | 3 elements claim survey, 1 survey sources | a survey claim needs a survey source |  |
| pass | `provenance.elements` | 0 elements without a provenance class | all classified |  |
| pass | `sim.spline_matches` | plan max 0.0001 m, length 0.027 m | <= 0.25 m and <= 1 m |  |
