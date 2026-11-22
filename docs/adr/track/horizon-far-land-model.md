# The land beyond a track's ground is measured where a far file exists and made up from noise elsewhere

- Status: accepted
- Code: `crates/track/src/horizon.rs` (`Horizon`, `Measured`, `place_trees`, `place_hedges`, `place_fields`, `clear_buildings`, `roofed`, `sea_beyond`, `EDGE_STEP`, `TREE_PEAK`, `ROOF_REACH`, `SEA_REACH`, `SEAM`, `MEASURED_TAPER`, `step_max`)
- Issues: APE-101, APE-130, APE-153, APE-154, APE-160, APE-355, APE-418

## Context

A track's ground (`Terrain`) covers its extent plus a margin; beyond,
the world is the flat z = 0 plane, and a measured heightmap fades down
to it over its outer `HEIGHTMAP_FADE`. Imported tracks sit on hillsides
tens of metres above that plane, so from the track the land seemed to end
in a cliff of grass with nothing on it (APE-101). The renderer draws the
far land as low meshes the aerial perspective fades.

## Decision

Everything is in the track's frame and deterministic (hashed from the
grid), so it is the same every run.

**Measured** (APE-130), where the scenery file names a far file:

- **The ground** is its samples' (20 m), drawn as their triangles, which
  `Horizon::height` follows exactly. Within `SEAM` of `inner`'s edge it
  is pulled onto the track's own ground there (the two are sampled
  differently; the difference smoothed along the edge, fading out), so it
  runs on from the rim without a step; over the grid's last
  `MEASURED_TAPER` it sinks to the flat world beyond, which lies under
  all of it (`plane_level`; the renderer puts its ground plane there).
- **The sea** (APE-355) stays at its level, neither pulled nor sunk, and
  runs on beyond the grid (`sea_beyond`): each run of sea samples along
  an edge runs straight out, and a sea corner fills the square beyond it,
  out to `SEA_REACH` = 40 km, to the haze, as the renderer's ground plane
  does (an 80 km square under the eye). A coast runs on roughly straight
  beyond a grid kilometres wide.
- **Woods and trees** (APE-153). Outside `core`, a treed sample is wood
  in a mapped wood or among `WOOD_NEIGHBOURS` = 4 of its eight
  neighbours treed; else, within `HEDGE_SAMPLE_REACH` of a mapped hedge,
  it is that hedge's; else it stands in the fields: a tree `TREE_PEAK` =
  1.25 times its canopy tall (a sample's canopy is the mean of its tall
  10 m cells, under the tree's top), jittered off the sample, and next to
  another such sample a hedge between them, a tree only where its canopy
  reaches `LINE_TREE_MIN`. Mapped hedges' trees stand on their own (as a
  swelling of the hedge's bank they were solid lumps, brown in winter).
- **Roofs.** The canopy is the surface over the ground, roofs and all:
  within half a sample and `ROOF_REACH` = 4 m of a building's footprint
  (APE-154), outside a mapped wood, it is a roof, neither wood nor tree.
- **Buildings** (APE-160) are drawn up to the circuit, inside the
  track's ground too (its scenery maps buildings only round the circuit,
  so between those and the far land there were none), but clear of its
  asphalt and of its own scenery: where that maps one, that one stands.

**Made up**, elsewhere, continuing what was measured: the ground at the
inner edge of the heightmap's rim is the measured height there, smoothed
along the edge; outward it drifts to the edge's mean and gains hills of
value noise (kilometres across, as high as the edge's own relief), and
over its last `TAPER` sinks to z = 0. Edge heights are sampled every
`EDGE_STEP` = 8 m and smoothed twice: each sample is drawn out along the
edge's normal, and unsmoothed the bumps of the edge would run out as
ridges. It is laid over the rim; what stands there is lifted onto it.
Fields on a jittered grid (about `FIELD` across) run from the edge of
everything the scenery covers out to `RADIUS`: pasture, arable or woods
where a low-frequency noise is high; hedgerows along most edges between
open fields.

## Consequences

The seam between the track's 2 m ground and the far land's 20 m grid is
checked by `seamless`, which allows a step of 2.0 m (2.5 m at the
Nurburgring): Zandvoort's edge crosses the dunes' faces, 1.83 m north of
the circuit (APE-355; 5 of 27,456 steps over 1.3 m); the Nurburgring's
crosses the Eifel's hillsides and the circuit's embankments, 25 % and
steeper, which the 20 m samples (its ground's cell means, APE-418)
smooth: 2.00 m west of the Mercedes-Arena.
