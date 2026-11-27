# The surface a tire feels is smoothed across facet edges, picked by rank, and queried bit for bit the same way

- Status: accepted
- Code: `crates/track/src/lib.rs` (`Track::build` vertex normals, `felt_height`, `smooth_height`, `ground_edge_lift`, `GROUND_STRIPS`, `render_surface`, `Surface::contact`, `Track::height`, `Track::locate`)
- Issues: APE-391, APE-409, APE-475

## Context

The track mesh is flat facets meeting at small angles (up to ~0.7 deg on
a banked hairpin). A tire crossing a facet edge at speed sees steps the
real road does not have.

## Decision

**Normals.** Smooth vertex normals (area-weighted averages of the
adjacent triangles'), interpolated across each triangle. Crossing a facet
edge at speed the suspension velocity along the normal would jump
(30 m/s x 0.012 rad = 0.35 m/s in one step): a kick at every edge, felt
as rumble and enough to bounce a lightly loaded wheel off the road. The
interpolated normal is continuous. The closing ring shares normals with
the first.

**Height.** Inside a triangle the height is a cubic (Catmull-Rom over
the neighbouring cross-sections) along the quad's two lengthwise edges,
blended linearly across. The flat facets kink in slope at every
cross-section and along each quad's diagonal; a wheel crossing a kink at
speed gets a step in vertical velocity, and with the unsprung mass on the
tire spring a step every metre rang the 19 Hz wheel-hop mode (column
rumble near the limit). Across the track the profile stays piecewise
linear, so its designed creases (kerb, verge) stay sharp. Straight, level
track gives the facets exactly. The quad coordinates come from inverting
the quad's bilinear map in plan view (Newton, from the triangle's
estimate, exact for a parallelogram): the estimate alone kinks across the
diagonal of a tapered quad, as on a tight bend.

**Outer slope of the verge** (APE-409, APE-475). The verge's slope from
its flat to the ground is `GROUND_STRIPS` = 4 strips. Its nodes stand on
the surface APE-409 chose for the tire there: the flat's height blended
linearly across to the ground's own height under each node. A single
strip drawn straight across the 5 m to the ground sat up to 2.2 m off
that surface on Zandvoort's dunes (s 3605), where the ground the tire
felt was not the ground drawn. On these strips the tire feels the drawn
facet itself (`Felt::Facet`, no cubic: the ground has no smooth line to
follow), so the drawn and felt slopes agree. The outermost strip, where
the verge meets the ground, adds the ground's distance from the straight
outer edge between two cross-sections, fading in from its inner nodes
(`Felt::GroundEdge`): at Zandvoort the ground strays up to 0.19 m from
that straight line (s 750, s 3966), and without it a wheel would drop
off the verge's edge onto the ground. There the drawn and felt track
then differ by at most 0.14 m (was 2.22 m; that much only near the
outer edge, where the lift fades in), and the verge meets the ground at
every point along its edge. Where the verge is shaped to meet the pit lane, its outer nodes
are not on the ground: there the strips keep the cubic (`Felt::Smooth`)
and their nodes lie straight between the flat and the outer node, so the
surface is the single strip's (up to 0.04 m off the ground at Zandvoort's
pit entry and exit).

**Which surface.** Of the surfaces not far above the query point, the
highest ranked (the lap's asphalt over the pit lane over grass), then the
highest; if every candidate is above it, the lowest.

**Height-only query** (APE-391): `height` returns the contact's height
bit for bit (no normal or material, the lap distance only on a kerb).

**Locate.** With a hint (the previous result's index) only the 60
stations either side of it are searched; of stations at equal distance
the first from the window's start (from 0 without a hint) is chosen.

## Consequences

The tests walk a wheel's line over Zandvoort and require the normal not
to jump by more than 0.002 rad per 5 cm (facets jumped by up to 0.012)
and the slope not to kink by more than 0.002 (facets: 0.013).
