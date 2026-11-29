# The asphalt's edges are found in a warmth-and-brightness band of the aerial photo

- Status: accepted
- Code: `tools/track-import/src/photo.rs` (`asphaltness`, `asphaltness_ign`, `TUNING`, `IGN_TUNING`, `RLP_TUNING`, `LAYER`, `WARM_FLOOR`, `IGN_BRIGHT_FROM`)
- Issues: APE-316, APE-416, APE-448, APE-433

## Context

The Dutch circuits have no LiDAR intensity to find the edges in (AHN
serves it only inside point clouds); PDOK serves the national aerial
photos. France and Rhineland-Palatinate have photos too. The edge search
(`build-intensity-edges.md`) needs a band where asphalt reads low.

## Decision

- **PDOK's layer** is the summer 2024 flight (`2024_orthoHR`, 8 cm). The
  2025 and 2026 flights were in early spring: dry, pale verges, little
  colour against the asphalt.
- **Band** (inverted asphalt-ness): grey and dark asphalt (and its
  shadows) is near-neutral, a little blue; verges are green or straw,
  sand yellow, kerbs red and white, lines white. So the warmth
  `(r + g) / 2 - b` scaled by the brightness (it holds up in shadow,
  where every channel drops alike; below `WARM_FLOOR` not scaled up
  more), plus how far the brightness is above light asphalt's (lines,
  kerbs, concrete). At Zandvoort in the 2024 photo: asphalt 0-3 in sun
  or shade; green verges 10-17, dry or worn ones 6-10; sand and straw
  15-30; white lines and kerbs 40-55. Shade on grass reads blue, like
  asphalt: there the edge falls back to the mapped grass.
- **Levels:** asphalt up to 12, the verge at least 6 more (the factor is
  no use where asphalt reads near zero). Of the steps tried (4 to 16), 6
  agrees best with the mapped grass edges where both are found (half
  within 0.67 m, 80 % within 1.4 m) and still takes the dull verges: 12
  finds a third fewer sides, 16 a third as many.
- **IGN's BD ORTHO** (Magny-Cours, flown in a dry September 2023) is
  duller: asphalt (75..105, 85..110, 95..115); white lines and kerbs'
  white only 150..200 (PDOK's band starts counting brightness at 200:
  the lines read as asphalt); dry verges and gravel straw-grey,
  (115..150, 115..150, 105..135); painted run-off green or blue
  (86, 151, 145). Its band is the same warmth, plus the brightness above
  the lightest asphalt's (112) at half weight, plus the colourfulness
  beyond asphalt's slight blue: asphalt 0-1, asphalt run-off and shade 0,
  dry verges 9-25, white lines 20-45, kerbs 25-60, painted run-off
  20-40. Its borders read 8 and up, so PDOK's levels serve.

## Consequences

Rhineland-Palatinate's DOP20 (summer 2023 at the Nurburgring: green
verges, sand-coloured gravel, red and white kerbs, bright lines) is as
saturated as PDOK's and takes its band. Its levels were measured along
the Nurburgring's lap: the asphalt's level 0 (95 %; its pixels blue-grey,
(115..175, 118..175, 126..177)), green verges 3 (5 %), 8 (10 %), 13
(median). They keep PDOK's numbers in a constant of their own: a step of
4 or 5 finds 4 to 7 % more edge sides, but the straights' fitted edges
scatter more (rms 0.18 to 0.60 m on the long straight).

Paul Ricard's asphalt is pale and varies along the lap: in IGN's band
it reads 0 to 26 (5-95 %, median 10), above the usual 12 on two thirds
of the lap. There the edge search takes the lap's own level instead
(`build-intensity-edges.md`). Each new photo
service needs its band looked at (`photo_band.png`, `photo_closeups.png`)
before its levels are set.
