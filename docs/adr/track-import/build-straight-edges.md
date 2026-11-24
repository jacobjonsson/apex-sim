# On a long straight the asphalt edges are straight lines fitted to the photo's edge hits

- Status: accepted
- Code: `tools/track-import/src/build.rs` (`straighten`, `straight_runs`, `robust_edge_line`, `STRAIGHT_*`)
- Issues: APE-409

## Context

The centre is moved, station by station, to the middle of the asphalt
edges found in the aerial photo, smoothed over `EDGE_SIGMA` (15 m). On
Zandvoort's main straight the 2024 photo was taken in the Grand Prix
build-up: vehicles on the track, white lines and clutter along the pit
wall make single readings jump by 2-3 m. Smoothing over 15 m turns
those jumps into waves 50-100 m long. The straight wandered ±1.2 m and
its heading swung 18-28 deg, though OpenStreetMap's way is straight to
0.22 m over 670 m. Smoothing more would also blur the corners.

## Decision

A run of the smoothed outline is a straight when every 100 m window
(`STRAIGHT_WINDOW` either side) lies within `STRAIGHT_TOL` (0.3 m) of
its chord, the whole run lies within `STRAIGHT_RUN_TOL` (0.5 m) of its
chord, and it is at least `STRAIGHT_MIN` (300 m) long. The window test
keeps corners out, and the whole-run test keeps out a gentle arc made of
straight-looking windows. At 300 m only Zandvoort's main straight
qualifies; the next longest, 249 m before Kumho, does not.

On a straight, each side's edge hits are put in the chord's frame and
fitted with a line, allowing a slight taper. The fit starts from the
median offset and drops hits more than `STRAIGHT_CUT` (2.5) robust
sigmas (1.4826 x the median absolute residual, at least
`STRAIGHT_FLOOR`, 0.15 m) off the line, then refits until the kept set
holds. A car or a white line is a minority of the hits, so it is
dropped. If more than half of a side's hits would be dropped, or fewer
than `STRAIGHT_SHARE` (0.3) of the stations have a hit, the straight
keeps its measured edges and the report says so.

The centre and width from the lines replace the measured ones. At each
end of the run, the step between the lines and the measured centre and
width at the run's end station is eased out with a smoothstep over
`STRAIGHT_EASE` (40 m) inside the run, so stations outside it are
unchanged and the join is continuous. Inside the ease, the measured
values are not used: they carry the same noise as the rest of the
straight. Blending toward them brought back a 0.4 m S-bend just before
Tarzan. The width band and the
shift limit still hold. Stations say `straight`, as well as any band or
shift limit that held them. Hand-drawn edges are applied after this and
win.

## Consequences

On Zandvoort the straight is within ±0.3 m of a line (it was ±1.26 m)
and 11.7-12.6 m wide as the photo shows (it was pinned at 9.64 m in
places). The lap gets about 1 m shorter, so every station after it
slides along the lap by up to 0.4 m. The photo kerb and run-off searches
sample at the stations, so their ends move by a metre or so even where
the track has not moved.

A real straight with a kink or a sudden change of width longer than the
ease would be flattened into a line. Shorten the run with a hand edge,
or raise `STRAIGHT_MIN`.
