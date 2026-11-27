# A track is built from a closed centreline into cross-sections every metre, with rules for kerbs, run-off, the pit lane and overlapping parts

- Status: accepted
- Code: `crates/track/src/lib.rs` (`Track::build`, `TrackDefinition`, `RunoffDefinition`, `runoff.rs` (`RunoffProfile`, `runoff_stations`), `Track::along_the_ground`, `GROUND_EDGE_LIFT`, `ACROSS_ABEAM`, `KerbDefinition`, `curvature_kerbs`, `neighbour_limits`, `pit_lane`, `Triangle::rank`, `Track::data_digest`, `track_render_mesh`, `Grid`, `Footprint`, `GRASS_COLOR`, `STRIPE`, `FLAT_KERB_BLOCK`, `KERB_END_RAMP`, `RUNOFF_END_RAMP`)
- Issues: APE-100, APE-193, APE-347, APE-354, APE-356, APE-358, APE-363, APE-423, APE-471, APE-476

## Context

A track is defined by a closed centreline (control points with
elevation, banking and width, `data/tracks/`). From it the crate builds
the surface the tires touch, the materials, the terrain, a render mesh,
lap timing and a racing line. Imported circuits bring hairpins whose legs
run side by side, pit lanes that join the lap, kerbs and run-off from
aerial photos.

## Decision

**Surface.** Cross-sections every metre (asphalt with painted edge
lines, kerbs, a grass verge that slopes down to the terrain, stopping
short where another part of the lap passes beside; `[[runoff]]` zones
put a gravel trap or paved run-off in place of the verge's flat grass),
triangulated and indexed in a uniform grid so a wheel's ground query
costs a handful of triangle tests. The grid's cells are 2 m
(`TRIANGLE_GRID_CELL`) and each triangle's plan-view edges are kept
beside it (`Footprint`), so a query tests ~13 triangles without reading
their nodes (APE-471): the tire envelope asks ~80 heights a step, and at
Zandvoort 4 m cells meant ~31 tests and 200 ns a height (2 m: 130 ns,
the surface phase 18.7 -> 15.2 us). Any triangle that holds the point is
in its cell, in triangle order, whatever the size, so the answer does
not depend on it. Small height detail the geometry does
not carry (kerb ridges, the roughness of asphalt and grass) is
deterministic noise.

**Signs.** A point's bank is positive when it raises the left edge;
offsets are positive left.

**Cross-section profile** (APE-358): optional, one row per point, the
asphalt's height above the point's banked plane at `PROFILE_KNOTS` = 5
places from the right edge to the left (a quarter of the width apart),
interpolated along the lap as the points are and straight across. With a
profile the asphalt has nodes at those places too, and every node from
the edge lines out to the flat verge stands at the profile's height: the
edges' height, its outermost quarter's slope carried on across the kerb
strip (a banked apron goes on rising), then held.

**Kerbs.** A track file's `[[kerb]]` list (APE-354) replaces the
curvature rule. Without one, a bend is where the curvature (averaged
over 6 m) is tighter than `kerb_radius` one way, carried on (hysteresis)
while it stays tighter than twice that radius the same way; bends the
same way within `KERB_MERGE` are joined. The inside gets an apex kerb
through the whole bend, the outside one from the apex to `KERB_EXIT`
past its end; both reach far enough that their ramped ends lie outside
the bend. Kerbs on one side may not overlap; where the pit lane joins the
lap the kerb gives way to it. Paint from the 2024 aerial photo at
Zandvoort (APE-354): raised kerbs' stripes about a metre (0.7-1.5 m,
mostly 0.8-1.0), flat kerbs' blocks about 7 m.

**Ramps at the ends.** Kerbs reach full height `KERB_END_RAMP` = 4 m from
their ends (no square edge to hit when driving along them). A run-off
zone's surface goes from the grass verge's height to its own (paved
3 cm up to the asphalt's, gravel 3 cm further down) over
`RUNOFF_END_RAMP` = 4 m: a step within one cross-section was a load
spike in a wheel riding the edge.

**Run-off.** A zone's depth is one number or a profile along it,
`[[s, depth], ...]` at absolute lap distances (APE-363: a trap 17-44 m
deep along its length is not one depth; absolute positions survive a
zone being cut by an edit). Zones on one side may not overlap; zones
that meet (a station's gap between them closed) are one run-off area,
and the area, not each zone, widens from the verge's flat 3 m at 45
degrees from its ends: a paved strip and the gravel trap behind it no
longer each narrow to 3 m where they meet. Along an area the depth
changes by at most a metre a metre: a sharper step turns the slope's
triangles over and the felt surface, smoothed along the lap, rises off
the drawn one. Each zone keeps its own surface ramp (`RUNOFF_END_RAMP`)
so the kerbs' ends feel as they did. A gravel zone may have a paved band
in front of it (`paved`, a number or a profile): with any band in the
file, each cross-section gets one more node a side between the kerb
strip and the flat, at the band's width (at the strip where there is no
band), the band is paved and flush, the strip beside it paved too. Deeper
than the flat, a zone continues level (a banked plane carried tens of
metres out would climb or fall metres) on blended terrain, which then
meets it; on measured ground it reaches that instead over
`RUNOFF_GROUND_BLEND`, which a real trap's bed is part of.

**Inner limit.** A cross-section reaches on each side at most 0.9 of the
way to where it would meet a neighbouring one's (APE-423,
`bends-fold-limits.md`); the verge gives its slope, then its gravel, to
fit. Where the limit
leaves the verge's slope to the ground narrower than
`VERGE_SLOPE_MIN_WIDTH` = 0.5 m, its outer edge goes only that share of
the way to the ground (APE-476): at s 3056 the flat's end and the ground
edge were 3 cm apart with 5.6 cm between their heights, a vertical step
of 48 slivers. The flat and the kerbs are not moved.

**Neighbour limit.** Where another part of the lap passes beside a
station (more than twice the grass verge's reach both ways along the
lap; run-off reaches further across but does not make a hairpin's other
leg the same stretch), the verge on that side stops halfway across the
grass between the two parts' kerbs. Otherwise one part's verge lies over
the other's asphalt, and where it is a little higher the surface lookup
reads grass on the other part's racing line.
A part that passes at an angle (its station more than 30 degrees off
abeam, `ACROSS_ABEAM`) stops the verge at 0.9 of the way to the
bisector of the two centres (APE-363: Hans Ernst's deeper run-off
reached nearer s 3178's centreline than its own s 3064); a parallel
part never binds there before its halfway line.

**The outermost strip in pieces.** The tire feels the outermost verge
strip lifted to the ground along its outer edge (APE-475); the edge is
drawn straight between stations. Where the ground at the middle of that
edge is more than `GROUND_EDGE_LIFT` = 3 cm off it, the strip is drawn
in pieces every `GROUND_EDGE_STEP` = 0.5 m along the lap (at most 8),
their outer corners on the ground, when that brings the drawn strip
nearer the felt one (at the pit entry's cutting the felt strip's crease
does not follow the pieces): a run-off area 50 m out on Tarzan's dune
was drawn 0.22 m off; 452 triangles.

**Pit lane** (APE-100). Its first and last cross-sections lie on the
lap's asphalt, so a car leaves the lap onto the lane without crossing
grass. Beside it the verge stops short, leaving room for the pit wall.
Where the lane ends on the lap's asphalt, the verge beside the clipped
stretch narrows at `PIT_VERGE_TAPER` instead of jumping from its full
reach to the lane's skirt in one station (a steep ramp a metre long from
the terrain up to the asphalt, APE-347). Where the lane set the verge's
reach, its outer edge is blended to the terrain as the lane's skirt is,
so the two meet at the seam; where the lane lies across the verge, the
terrain under it (a tunnel's cutting under Zandvoort's pit entry) would
pull it metres down. Placing lane samples against the lap: round a
hairpin's inside the lane covers in tens of metres what the lap takes
over a hundred and fifty to, so past the search window the nearest
station further on is taken when it is `PIT_JUMP_NEARER` nearer.

**Layering** where surfaces overlap (`Track::triangle_at`): the lap's
asphalt and lines rank 2, the pit lane 1, kerbs and grass 0, so where the
lane joins the lap the lap's asphalt wins and the lane wins over the
lap's kerbs and verge. The render mesh draws what wins (APE-476). A lap
verge quad with a corner over the lane's asphalt is not drawn: where the
lane runs on or beside the lap, the verge's 0.5 m minimum strip lay
within 1 cm of the lane's asphalt, above it in places, and z-fought it
over 110 m at both ends. The lane's skirt covers the strip between the two
edges. Every lane node under the lap's asphalt or lines, by the lap's own
triangles rather than its nearest station, is drawn `PIT_RENDER_SINK` =
5 cm low, eased out to nothing `PIT_RENDER_SINK_REACH` = 10 cm past the
lap's edge, so its skirt and edge do not touch the lap's edge line where
the two edges meet. Neither changes the surface the tires feel: the
lane already outranks the verge, and the lap the lane.

**Render mesh.** Every triangle is wound counter-clockwise seen from the
side its normal points to (up): the renderer culls the others. Vertices
carry track coordinates for the rubber map; paved run-off and the pit
lane keep to the map's border (no rubber), as the map wraps across.

**Grass colour** (APE-193): an olive green, the hue of the circuits'
grass in summer photographs (about 63 deg; the emerald it had, 110 deg,
read as computer-made); red at least two thirds of green.

**Data digest.** FNV-1a 64 (`apex_core::digest`) of the data the track
was built from: the track file's text then its heightmap's bytes, the
TOML text, or the definition's `Debug` rendering. Replays record it, so
playback can tell a changed track from the recorded one. CRLF hashes as
LF, so a Windows checkout and a Unix one agree. Wetness set after loading
does not change it.

## Consequences

A track file that lists kerbs or run-off turns the generic rules off for
them. Changing a layering rank or the neighbour rule changes which
surface a wheel finds where parts of the lap meet.
