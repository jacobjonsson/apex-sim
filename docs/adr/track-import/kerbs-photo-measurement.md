# Kerbs are found in the aerial photo as paint beside white along the asphalt's edge

- Status: accepted
- Code: `tools/track-import/src/kerbs.rs` (`measure_with`, `Levels`, `PDOK_LEVELS`, `RLP_LEVELS`, `IGN_LEVELS`, `WINDOW`, `SHADE`, `MIN_SHADE`, `FLAT_FROM`, `FLAT_STRIPE`)
- Issues: APE-354, APE-416, APE-455, APE-448

## Context

With `kerbs = "photo"` the kerbs are measured rather than put on the
bends by `apex_track`'s curvature rule. The photo shows paint, not
heights.

## Decision

- Each station side looks across the edge every 0.1 m and, at each
  offset, at the 5 m either side along the lap: it is kerb where that
  window holds red, orange or yellow paint beside white (or a long block
  of paint) and little else. The window is longer than one of a flat
  kerb's blocks (about 7 m at Zandvoort), so it always holds both
  colours. The band starts at the asphalt's edge, or within 2.5 m of it
  where it borders the road.
- The photo is read every 0.2 m along the lap (about its pixel), between
  the 1 m stations, not at the stations alone: a raised kerb's stripes
  are about a metre long, so samples a metre apart alias on them, and
  the kerbs changed by metres (Gerlachbocht's end by 7 m, one of Hans
  Ernst's split in two) when the stations slid a fraction of a metre
  along the lap with the asphalt unchanged. A station's window, its own
  paint (for the trimmed ends), its shade and the grass check inside
  the band read all the rows in or around it, and a kerb's ends are
  placed to the row (0.2 m) past the end station where the window and
  the station's paint still hold.
- A kerb is a run of such stations, gaps up to 8 m closed (up to 30 m
  where the band stays white or painted: faded paint), at least 6 m
  long, its ends trimmed to the station's own paint. Its width is the
  median of how far out the paint reaches.
- Its kind: flat if the paint is at least 1.5 m wide and in blocks of
  3 m or more (Zandvoort's wide kerbs are flat painted blocks of about
  7 m), else raised (the narrow serrated ones, in stripes of about a
  metre). The kinds' shapes are estimates.
- Where the photo cannot be read (outside it, or in shade over 15 m
  along: the median brightness across the edge under 100, with sunny
  asphalt ~155, grass ~120 and shade ~90) the curvature rule's kerbs
  stand.
- Each photo service has its own colour levels:
  - PDOK's 2024 photo (Zandvoort): white 230-255; the paint brighter and
    warmer than sand, which reads up to about 25 red over blue there (the
    narrow kerbs' red, mixed with white in the 0.2 m pixels, 30-50):
    white at least 200 within 25, paint red at least 200 and 32 over
    blue.
  - Rhineland-Palatinate's DOP20 (the Nurburgring, summer 2023): duller,
    its kerbs' white 175-210 and their red at most (210, 127, 121),
    mostly (150-190, 110-135, 105-125); the gravel traps' sand
    (198, 191, 184) reads white but never as paint. The paint must also
    be 15 redder than green, so bare earth (red barely over green) is
    not: white 165 within 22, paint 140 and 22 over blue.
  - IGN's BD ORTHO (Magny-Cours, Paul Ricard): the red stripes are pink,
    as blue as they are red over green: measured over Jacob's 20 hand
    kerbs at Magny-Cours, the reddish pixels' red 160-228 (10-90 %), 13-45
    over blue and 15-48 over green (the found kerbs' means
    (183..227, 143..189, 148..210)); their white 207 and up within 12
    (median). The verges are straw-grey, (150, 140, 128) and paler, 2-22
    redder than green. So the paint is told by red over green: white at
    least 200 within 25, paint 160, 8 over blue and 20 over green. Over
    the hand kerbs 17 % of pixels read as paint (PDOK's levels 1.7 %),
    0.4 % of the verge beyond them.

## Consequences

With its own levels the photo finds 1419 m of the 1966 m of kerbs at
Magny-Cours that Jacob drew or the photo found before (340 m with PDOK's
levels), and 154 m elsewhere. A new photo service needs its own levels
read off `kerbs.png`.
