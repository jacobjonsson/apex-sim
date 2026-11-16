# Validation checks

Written to `validation/report.{json,md}`; any `fail` exits 1. Each check
gives its component, the measured and expected values and a hint.

| id | what | fix |
|---|---|---|
| layout.closed, layout.turning_number, layout.even_sampling | closed loop, one turn, even samples | generator bug or bad import |
| layout.self_clearance | parts of the lap closer than both half widths and kerbs | move parts apart (`min_separation_m`) |
| layout.length | fictional length within tolerance | straights, corners |
| geometry.min_radius | >= 10 m | open the corner |
| geometry.curvature_continuity | d(curvature)/ds < 0.02 1/m^2 (warn < 0.05) | transitions; smooth a noisy import |
| geometry.width_range, geometry.width_rate | 7..30 m; taper <= 1:7 | widths |
| elevation.grade, elevation.vertical_curvature, elevation.steps | <= 20 %; crest radius >= 50 m; no steps | elevation range, features |
| camber.range, camber.transition | <= 15 deg (35 on ovals); <= 0.5 deg/m | bank ramps |
| kerbs.present, kerbs.profile | kerbs where corners are tight; sizes | kerb_radius |
| surface.* | finite; faces up (no folds); no degenerate cells; asphalt band; slope across; continuity along; material coverage; kerbs in the surface | surface evaluator |
| pit.* | ends on the lap's asphalt; radius >= 15 m; >= 1 m from the lap; boxes | taper, side |
| barriers.off_track, barriers.coverage_* | >= 2 m beyond the asphalt; coverage (warn) | clearance |
| timing.order, timing.crossings | lines ordered; each crossed exactly once by the lap | sector positions |
| grid.placement, grid.straight | on the asphalt behind the line; on a straight (warn) | line_at, slots |
| lap.kinematic, lap.liftoff | slowest corner >= 25 km/h; crest lift-off margin >= 1.3 (warn >= 1.0) | corners, crests |
| collision.* | closed barrier and building solids; manifold road | geometry |
| export.* | GLBs and .apxsurf reopen with the same counts; the vehicle skill's independent GLB reader agrees | writer bug |
| provenance.survey_backed, provenance.elements | no survey claim without a survey source; every element classified | provenance |
| sim.spline_matches | apex-sim's spline through the exported points within 0.25 m (warn) | export spacing |

`sim-check` adds apex-sim's own verdict: the track loads (`track-info`)
and its robot completes valid laps (`drive lap N`, the sim's vehicle
dynamics). The kinematic lap is a geometric check with a point mass, not
a substitute for that.
