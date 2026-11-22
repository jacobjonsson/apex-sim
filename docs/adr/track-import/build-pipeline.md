# A track is built from a smoothed OpenStreetMap outline, measured asphalt edges and a plane fitted to the LiDAR

- Status: accepted
- Code: `tools/track-import/src/build.rs` (`build`, `edge_pass`, `OUTLINE_SIGMA`, `EDGE_SIGMA`, `SHIFT_LIMIT`, `WIDTH_BELOW`, `WIDTH_ABOVE`, `FIT_INSET`, `HEIGHT_SIGMA`, `BANK_SIGMA`, `COARSE_CELL`, `KNOT_EVERY`, `FADE`)
- Issues: APE-316, APE-358, APE-366, APE-174

## Context

OpenStreetMap's raceway ways give the lap's shape but not its width, and
their line can run metres off the asphalt's middle. The LiDAR gives the
heights; the edges are found in LiDAR intensity, the aerial photo or the
mapped grass.

## Decision

1. **Outline:** the ways in driving order, projected to the grid,
   resampled every metre and smoothed (Gaussian, sigma 5 m) to take the
   corners off the mapped polyline.
2. **Edges:** each side of every station, the edge in the band (LiDAR
   intensity, or the photo's asphalt-ness, APE-316), else a ray to the
   nearest mapped grass edge 3-9 m away. Both sides found: the width is
   their sum and the centre moves to their middle; one side: the centre
   is half the typical width from it. The typical width is the median of
   the two-sided widths, or the recipe's `width` with under 10 % of
   stations two-sided. Both are interpolated over gaps, smoothed over
   15 m and limited (shift 3 m, width typical - 1.5 .. + 3.5 m), which
   also absorbs most of the datum shift's few metres. With a band the
   edges are measured twice: from the outline, then again from the
   centre moved onto the asphalt's middle (where the outline runs metres
   off-centre, the near edge is too close to find from it).
3. **Surface:** at every station a plane fitted to the LiDAR across the
   asphalt (0.6 m in from each edge, 1 m either side along, 0.5 m apart):
   its height on the centre is the track's, its cross slope the bank.
   Heights are smoothed with sigma 3 m and banks with 8 m: the 1 m
   composite is good to ~0.15 m, so shorter features are noise (the
   track file adds its own fine roughness). What the plane leaves is the
   cross-section profile (APE-358), which carries a banking that steepens
   to the outside (Hugenholtzbocht: 4 deg inside, 17 outside, which the
   plane averages to 10) and the straights' crown. On coarse terrain
   (cells over a third of the asphalt's width, e.g. a 5 m DTM under an
   11 m track, APE-174) the cross slope is mostly the ground beside the
   road, so the bank is left level and the heights are despiked and
   smoothed over two cells (`build-despike.md`).
4. **Knots** every 4 m: [x, y, z, bank, width], x east and y north from
   the start line, z up from the lowest ground in the heightmap. The
   width was measured level (from above); the track lays it along the
   banked plane, so it is written as the slant width, level width over
   cos bank (APE-366: on Arie Luyendykbocht's 17 deg the level width put
   each edge 0.28 m inside). The stations (diagnostics, the pit lane)
   keep the level width.
5. **Ground:** the LiDAR every 2 m over the track's extent and a margin,
   faded down to the lowest height (z = 0) over the outer 150 m
   (`apex_track::HEIGHTMAP_FADE`, the rim the far land covers). Measuring
   from the lowest ground keeps all of it on or above the renderer's
   z = 0 ground plane, which would otherwise hide what lies below it.

## Consequences

The track frame's z = 0 moves when the lowest ground does (elevation
edits that lower the ground move it). The lap's typical width is assumed
where neither edge is found.
