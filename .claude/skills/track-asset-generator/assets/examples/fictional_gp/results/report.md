# Validation: Circuito Valle Verde

**PASSED**: 51 pass

Kinematic lap (point-mass test car, not apex-sim's dynamics): 93.48 s, 64.7 .. 237.8 km/h.

| status | check | measured | expected | hint |
|---|---|---|---|---|
| pass | `layout.closed` | last-to-first step 1.000 m | <= 3.00 m (3 samples) |  |
| pass | `layout.turning_number` | -1.000 | +1 or -1 (one loop, no figure of eight) |  |
| pass | `layout.even_sampling` | step 1.000 .. 1.002 m | within 1.5x |  |
| pass | `layout.self_clearance` | 30.1 m between s=1714 and s=1748 | >= 16.6 m (both half widths and kerbs) |  |
| pass | `layout.length` | 4100.7 m (+0.02 %) | 4100 m +- 1.0 % |  |
| pass | `geometry.min_radius` | 20.0 m at s=1729 | >= 10 m (passable) |  |
| pass | `geometry.curvature_continuity` | max d(curvature)/ds 0.0034 1/m^2 at s=2436 | < 0.02 1/m^2 (no kinks) |  |
| pass | `geometry.width_range` | 12.50 .. 15.00 m | 7 .. 30 m |  |
| pass | `geometry.width_rate` | max dw/ds 0.100 | <= 0.15 (1:7 taper) |  |
| pass | `elevation.grade` | 6.2 % at s=1631 | <= 20 % |  |
| pass | `elevation.vertical_curvature` | 0.0014 1/m at s=256 | |kv| <= 0.02 1/m (radius >= 50 m) |  |
| pass | `elevation.steps` | max |dz| 0.025 m per 1.00 m at s=301 | consistent with the grade |  |
| pass | `camber.range` | 3.00 deg | <= 15 deg (35 on ovals) |  |
| pass | `camber.transition` | max d(bank)/ds 0.232 deg/m | <= 0.5 deg/m |  |
| pass | `kerbs.present` | 20 kerbs | kerbs at corners tighter than kerb_radius |  |
| pass | `kerbs.profile` | 0 out of range | width 0..3 m, height <= 50 mm |  |
| pass | `terrain.max_slope` | 18.8 deg at (-52, -1292) | <= 35 deg for generated ground (measured ground is as measured) |  |
| pass | `surface.finite` | all finite | finite |  |
| pass | `surface.orientation` | min normal z 0.979 | > 0.3 (all faces up, no folds) |  |
| pass | `surface.degenerate` | min cell area 2.76e-02 m^2 | > 1e-6 |  |
| pass | `surface.asphalt_slope_across` | max 5.2 % across the asphalt | <= 35 % (bank and crown) |  |
| pass | `surface.continuity_along` | max centre slope 6.16 % | <= the grade (6.2 %) + margin |  |
| pass | `surface.material_coverage` | asphalt, grass, gravel, kerb, line_paint, runoff_asphalt | every cell a known material |  |
| pass | `surface.asphalt_band` | asphalt or paint across the road | every cell between the edges asphalt or paint |  |
| pass | `surface.kerb_coverage` | 20 of 20 kerbs in the surface | all |  |
| pass | `pit.entry_on_asphalt` | 5.70 m from centre, half width 1.50 | within the lap's asphalt (7.50 m) |  |
| pass | `pit.exit_on_asphalt` | 5.70 m from centre, half width 1.50 | within the lap's asphalt (7.50 m) |  |
| pass | `pit.min_radius` | 113.7 m | >= 15 m |  |
| pass | `pit.clear_of_lap` | min gap 4.60 m | >= 1 m (room for a pit wall) |  |
| pass | `pit.boxes` | 20 boxes | >= 1 |  |
| pass | `barriers.off_track` | nearest 7.18 m beyond the asphalt edge (barrier_017 at (24, -660)) | >= 2 m |  |
| pass | `barriers.coverage_left` | 113 % of the lap | >= 50 % |  |
| pass | `barriers.coverage_right` | 86 % of the lap | >= 50 % |  |
| pass | `timing.order` | lines at 0, 1040, 2464 m | start/finish at 0, sectors increasing |  |
| pass | `timing.crossings` | crossings per line [np.int64(1), np.int64(1), np.int64(1)] | exactly 1 each |  |
| pass | `grid.placement` | 24 slots, 15 .. 199 m behind the line | on the asphalt, behind the line, in order |  |
| pass | `grid.straight` | all slots on a straight | radius > 300 m at every slot |  |
| pass | `lap.kinematic` | lap 93.5 s, 65 .. 238 km/h | slowest corner >= 25 km/h |  |
| pass | `lap.liftoff` | lift-off margin 3.33 at s=1676 | >= 1.3 (crest speed / lap speed) |  |
| pass | `collision.barriers_closed` | 22/22 closed | every barrier a closed solid |  |
| pass | `collision.buildings_closed` | 11/11 closed | every building a closed solid |  |
| pass | `collision.road_manifold` | 0 non-manifold edges, 17148 boundary edges | 0 non-manifold |  |
| pass | `export.glb_lod0` | reopened: 1201412 triangles (+5000 instances), 452 primitives, 22 materials | 1201412 triangles, known materials |  |
| pass | `export.glb_lod1` | reopened: 284200 triangles (+0 instances), 294 primitives, 17 materials | 284200 triangles, known materials |  |
| pass | `export.glb_lod2` | reopened: 47612 triangles (+0 instances), 190 primitives, 15 materials | 47612 triangles, known materials |  |
| pass | `export.collision_glb` | reopened: 2597096 triangles | 2597096 |  |
| pass | `export.physics_surface` | 2 sections, lap 8201 x 119 | reads back, checksum ok |  |
| pass | `export.independent_reader` | 1206970 triangles, 280 nodes | the vehicle skill's stdlib GLB reader finds no problems |  |
| pass | `provenance.survey_backed` | 0 elements claim survey, 0 survey sources | a survey claim needs a survey source |  |
| pass | `provenance.elements` | 0 elements without a provenance class | all classified |  |
| pass | `sim.spline_matches` | plan max 0.0062 m, length 0.011 m | <= 0.25 m and <= 1 m |  |

## apex-sim

- track_info: {'exit': 0, 'lines': ['Circuito Valle Verde: 4101 m, 12.5 .. 15.0 m wide, 4101 stations', 'elevation 10.3 .. 30.0 m', 'sectors: 0 .. 1040 .. 2464 .. 4101 m; track limits 6.2 .. 7.5 m either side of the centreline (edge line inside)', 'surface: painted lines 0.90 dry, wetness 0.00: grip asphalt 1.000, lines 0.900, kerbs 0.850, grass 0.550', 'terrain 0.00 .. 33.05 m, steepest off the track 42.76 deg at (6, -430); verge meets it within 14.56 mm']}
- robot_laps: {'exit': 0, 'laps': [['1', '1:43.495'], ['2', '1:40.314'], ['3', '1:39.674']], 'summary': 'C:\\Users\\jacob\\code\\apex-sim\\.claude\\worktrees\\ape-309-track-asset-generator\\out\\track-gen\\valle_verde\\logs\\sim_lap_summary.json', 'tail': ['  lap 3: 1:39.674  38/38 degC 151 kPa grip 0.981/0.970 | 42/43 degC 154 kPa grip 0.987/0.979', '         brake discs 355 degC (298..418) friction 1.000 | 239 degC (201..279) friction 1.000', '         brakes 576 kJ, pads to 297 degC, calipers to 131 degC, pedal travel to 26 %, pads -28.0 um (11.92 mm left) | 372 kJ, pads to 198 degC, calipers to 91 degC, pedal travel to 21 %, pads -16.4 um (11.95 mm left)', '         sectors 25.677 / 35.045 / 38.952  valid, most-inside tire 1.67 m inside the edge', "306 s simulated in 10.95 s (28x real time); furthest from the centreline 7.5 m, from the robot's line 0.60 m (after lap 1)", '3/3 laps valid; best sectors 25.677 / 35.045 / 38.952, ideal lap 1:39.674; closest to the track limits: 0.86 m inside; outermost tire 0.67 m past the edge', 'replay: out/drive/lap.replay (306023 steps, 3.19 MB, 10.4 bytes per step; `drive replay out/drive/lap.replay`)', 'summary: C:\\Users\\jacob\\code\\apex-sim\\.claude\\worktrees\\ape-309-track-asset-generator\\out\\track-gen\\valle_verde\\logs\\sim_lap_summary.json'], 'summary_json': {'car': 'cars/ff1600_placeholder.toml', 'checks': [{'detail': '3 of 3', 'name': 'laps_driven', 'pass': True}, {'detail': '3/3 valid', 'name': 'laps_valid', 'pass': True}], 'command': ['lap', '3', '--track', 'C:\\Users\\jacob\\code\\apex-sim\\.claude\\worktrees\\ape-309-track-asset-generator\\out\\track-gen\\valle_verde\\sim\\valle_verde.toml', '--summary', 'C:\\Users\\jacob\\code\\apex-sim\\.claude\\worktrees\\ape-309-track-asset-generator\\out\\track-gen\\valle_verde\\logs\\sim_lap_summary.json'], 'failure': None, 'files': {'replay': 'out/drive/lap.replay'}, 'laps_asked': 3, 'mode': 'lap', 'pass': True, 'robot_lap_window_s': None, 'sessions': [{'best_s': 99.67376736621677, 'furthest_from_centreline_m': 7.481740226102541, 'furthest_from_line_m': 0.5966387334695227, 'ideal_s': 99.67376736621677, 'laps': [{'lap': 1, 'sectors_s': [29.022844075200613, 35.23423503127226, 39.237810537485004], 'time_s': 103.49488964395788, 'valid': True, 'validity': 'valid'}, {'lap': 2, 'sectors_s': [25.85520332010941, 35.2218719540071, 39.23665613676803], 'time_s': 100.31373141088454, 'valid': True, 'validity': 'valid'}, {'lap': 3, 'sectors_s': [25.67723838106653, 35.045024434358936, 38.9515045507913], 'time_s': 99.67376736621677, 'valid': True, 'validity': 'valid'}], 'outermost_tire_m': 0.6650526606004874, 'qualifying': False, 'real_time_factor': 27.95439026782362, 'simulated_s': 306.0229999996754, 'valid': 3}], 'track': None, 'wall_s': 14.2949442}}
