# The sky follows the track's place and the clock, rain overcasts it and shortens the view, and the picture is graded to match photographs

- Status: accepted
- Code: `tools/drive/src/app/config.rs` (`SkyConfig::settings`, `Place`, `LOOK`), `tools/drive/src/app/tests.rs` (`every_track_has_a_place_and_the_default_sky_is_a_summer_afternoon`)
- Issues: APE-193

## Context

The sun's place comes from the date, the local time and the track's location (`data/tracks/library.toml`: latitude, longitude, the bearing of true north in the track's frame). Rain is drawn only (the grip follows the track's wetness), but a rainy picture under a clear sky looks wrong. The tone curve alone left the circuits flatter than photographs of them.

## Decision

- The sun's bearing in the track's frame is the true bearing turned by `true_north_deg`.
- Rain forces the sky over and shortens the visibility:

  ```text
  cloud_cover   = max(cloud_cover, 0.85 + 0.15 * rain)
  visibility_km = min(visibility_km, 40 / (1 + 12 * rain))
  ```

  At least 85 % cloud in any rain, overcast in heavy rain (rain 1, ~15 mm/h); about 9 km of visibility in light rain, 3 km in heavy.
- The grade after the tone curve (`apex_render::Grade`) is contrast 0.25, saturation 1.0 (`LOOK`): matched to photographs of the circuits taken from the same spots (APE-193).
- The test's expected sun at Zandvoort on 20 June at 14:00 CEST: the sun is highest at about 13:44 CEST at 4.54 E, at 90 - 52.4 + 23.4 = 61.0 deg, so at 14:00 it is just below that (60.9 deg), a little west of south (188 deg). At 21:00 it is ~8 deg up, in the north-west.

## Consequences

A new track needs its location and true north in the library, or its sun is wrong. Changing the grade changes every screenshot reference and should be matched against photographs again.
