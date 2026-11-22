# The ground's cover is sorted from the aerial photo's colours, and beyond it from the far land's land use

- Status: accepted
- Code: `tools/track-import/src/cover.rs` (`class`, `measure`, `default_cover`, `bytes`, `CELL`, `MOWN`, `MIN_SORTED`, `MIN_USE_TEXELS`)
- Issues: APE-359, APE-361

## Context

Round Zandvoort lie the dunes' bare sand, marram grass and low scrub,
and paved ground (the paddock, car parks, service roads). The sim drew
one lawn round the whole circuit.

## Decision

- Each photo pixel is sorted by its colour: sand pale, warm and fairly
  unsaturated (paler than dry grass, warmer than concrete and white
  roofs); vegetation green or olive, of which scrub is dark, lawn lush
  green (greener than red by a margin), the rest marram grass
  (grey-green, straw); paved grey like the track (the run-off
  measurement's rule); the rest (shade, water, roofs, cars, paint) left
  out. The thresholds are set on the hazy, pale 2024 photo: lawn about
  (101, 122, 81), marram grass (121, 125, 105), a blow-out's sand
  (210, 200, 185).
- A texel of the cover grid (2 m, on the heightmap's nodes) holds the
  share of each class among its sorted pixels, in fifteenths (a nibble,
  0..15). Texels with too few sorted pixels are filled from their
  measured neighbours. Within 3 m of the kerbs' outer edge the ground is
  the track's mown verge, whatever the photo shows (paint, kerbs, tyre
  marks).
- Beyond the photo, on the dunes' land uses (sand, grassland and heath,
  scrub), the cover is what the photo shows on average on that land use
  (APE-361: OpenStreetMap maps the dunes as scrub, heath and grassland;
  the photo shows each a mix), given 500 texels of it in the photo; else
  what the use stands for (mapped sand in the dunes: blow-outs, a third
  of them grown over; built land half paved). Bilinear between the far
  land's samples, so its areas' edges are soft, not 20 m steps.
- The file (`<track>.ground`): two bytes a texel, row by row from the
  south-west; sand and marram grass in the first byte's low and high
  nibble, scrub and paving in the second's; lawn the rest.

## Consequences

The colour rules are the 2024 PDOK photo's; another photo needs its
classes checked in `cover.png` before its cover is trusted. The
renderer's tones are set from the classes' median colours in the report.
