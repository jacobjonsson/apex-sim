# An asphalt edge is the half-way crossing of the step from dark asphalt to its brighter border

- Status: accepted
- Code: `tools/track-import/src/build.rs` (`intensity_edge`, `asphalt_ceilings`, `CEILING_REACH`, `CEILING_ABOVE`, `EdgeTuning`, `ASPHALT_MAX`, `BRIGHTER_FACTOR`, `BRIGHTER_BY`, `INTENSITY_MIN`, `INTENSITY_MAX`)
- Issues: APE-316, APE-433

## Context

Asphalt returns little of the laser; grass, paint and kerbs much more.
In the photo's asphalt-ness band asphalt reads low too. Surveys differ in
scale: asphalt ~40 and grass 150-500 in the 2018 Brands Hatch intensity
tile, asphalt ~15 and grass 40-130 in the 2021 ones.

## Decision

Along the ray out from the centre, sampled every 0.25 m:

- the asphalt level is the median over the first 2 m (at most
  `asphalt_max`, else no edge). Where the lap's own asphalt reads
  brighter (Paul Ricard's pale surface in IGN's photo), the limit at a
  station is the median of the lap's levels within 40 m plus 6: the
  centre is on asphalt, so its own level says what asphalt is there,
  and a roof or shade by the centre still stands out against it. On
  dark asphalt the limit stays `asphalt_max` (Zandvoort, Magny-Cours and
  the Nurburgring build as before);
- the step is the first point beyond 1.5 m that stays clearly brighter
  for 1.25 m: `brighter_factor` times the level or `brighter_by` more,
  whichever is more;
- the border's level is the median 1.5-4 m beyond the step;
- the edge is where the profile crosses half-way between the two levels,
  searched back from the step: the middle of a blurred step (the 1 m
  pixels smear it). It counts between 2 and 9 m out.

For LiDAR intensity: asphalt at most 120, the border 2.5 times brighter
or 25 more. The factor does the work; the margin only guards a
near-black asphalt level against noise. Each band has its own levels
(`photo::TUNING` for the photo, where asphalt reads near zero and the
factor is no use: `photo-asphaltness.md`).

## Consequences

A painted line or kerb by the edge is a step too: the edge lands on the
line's inner side. Where the step is not clear the mapped grass decides.
At Paul Ricard the photo finds the edges at 92 % of station sides (53 %
with the fixed limit). A thin white line before darker ground (painted
run-off in a building's shade) is still no step.
