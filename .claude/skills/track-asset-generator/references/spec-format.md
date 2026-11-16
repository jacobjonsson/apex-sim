# Spec format (spec_version 1.0)

Schema: `assets/schema/track-spec.schema.json`. Unset fields come from
the template (`assets/templates/<name>.json`), then the defaults in
`scripts/tgen/spec.py` (`DEFAULTS`). `track-gen check SPEC --full` prints
the resolved spec. Units: metres, degrees, km/h where named.

| section | fields |
|---|---|
| `track` | `id` (lower case, `_`), `name`, `fictional`, `category` (club, national, international, grade1, oval, kart), `vehicle_classes`, `country`, `location` [lat, lon] (for the sun), `time_zone`, `notes` |
| `layout` | `target_length_m`, `length_tolerance_pct`, `direction`, `orientation_deg` (main straight heading, anticlockwise from east), `width_m`, `start_width_m` (grid), `main_straight_m`, `line_at` (line position along the main straight), `min_straight_m`, `min_separation_m` (centreline clearance between parts), `order` (fixed, or free to reorder corners), `max_attempts`, `corners` or `corner_count` |
| corner | `name`, `type` (hairpin, tight, medium, fast, kink, carousel, chicane, esses), `direction` (left/right), `angle_deg`, `radius_m`, `spiral_m` (clothoid each side), `fixed_angle`, `straight_after_m`, `bank_deg` (outside up), `widen_m`, `gap_m` and `count` (chicane, esses) |
| `elevation` | `range_m`, `max_grade_pct`, `main_straight_flat`, `features` [{type crest/dip, at_m or at_frac, height_m, length_m}] |
| `banking` | `corner_deg` (default per corner), `max_deg`, `crossfall_pct` (straights) |
| `surface` | `crown_pct` (physics surface only), `kerb_radius_m`, `kerb_width_m`, `kerb_profile`, `verge_width_m`, `roughness_m` (amplitude metadata), `line_grip` |
| `pit_lane` | `enabled`, `side` (inside, outside, left, right), `width_m`, `boxes`, `box_spacing_m`, `speed_limit_kph`, `taper_m` |
| `grid` | `slots`, `offset_m` (behind the line), `spacing_m` per slot |
| `timing` | `sectors_m`: "auto" (straightest point near each third) or [s2, s3] |
| `runoff` | `policy` (mixed, gravel, asphalt, grass), `gravel_from_kph`, `asphalt_from_kph`, explicit `zones` [{surface, side, from, to, depth}] |
| `barriers` | `default`, `corner_outside` (guard_rail, tyre_wall, wall, catch_fence, fence), `clearance_m` |
| `terrain` | `style` (flat, rolling, hilly, mountain), `relief_m`, `margin_m` |
| `environment` | `biome`, `tree_density`, `grandstands`, `paddock_buildings`, `floodlights`, `marshal_post_spacing_m`, `braking_boards` |
| `vehicle` | the kinematic test car: `lat_accel_g`, `brake_g`, `accel_g`, `top_speed_kph` (not the sim's car) |
| `quality` | `preset` draft, standard, high |

## How the layout is solved

The lap is the main straight (with the start/finish line), then each
corner followed by a straight, back onto the main straight. Corners are
clothoid-arc-clothoid, so curvature is continuous. The free corners
turning the lap's way are scaled so the lap turns exactly once; the
straight lengths are then the bounded least-squares solution of closure
(x, y) and the target length nearest the desired straights. A layout
whose parts come closer than `min_separation_m` is rejected and retried
with jittered straights (and other corner orders with `order: free`).
Every attempt is in `report/layout_attempts.json`.

Elevation is periodic relief plus the spec's crests and dips, flattened
on the main straight and scaled within the grade limit. Banking follows
each corner's curvature, so it ramps with the clothoids; straights carry
the crossfall leaning into the next corner. Run-off zones come from the
test car's entry speed per corner and are clipped where another part of
the lap is near.

## Quality presets

| preset | model ds | physics ds x across | terrain cell | textures | trees |
|---|---|---|---|---|---|
| draft | 2 m | 1.0 x 0.5 m | 8 m | 128 px | 1500 |
| standard | 1 m | 0.5 x 0.25 m | 4 m | 256 px | 5000 |
| high | 0.5 m | 0.25 x 0.125 m | 2 m | 512 px | 15000 |
