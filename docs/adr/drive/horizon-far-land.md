# The far land is low batched meshes faded by the haze, with skirts over level-of-detail cracks, hazy crowns for woods and no shadows of its own

- Status: accepted
- Code: `tools/drive/src/horizon.rs` (`far_land`, `ground_caster`, `measured_land`, `crop`, `use_color`, `dune_mosaic`, `wood_crown`, `LAND_PATCH`, `LAND_NEAR`, `MEASURED_PATCH`, `MEASURED_COARSE`, `SKIRT`)
- Issues: APE-101, APE-130, APE-144, APE-153, APE-160, APE-355, APE-361

## Context

Beyond the track's own ground the scene shows fields, hedgerows, woods, villages and water out to the haze: procedural land on made-up hills (`apex_track::horizon`, APE-101), or measured far land from samples (APE-130). It covers kilometres, so it must be cheap, and seams between its pieces must not show.

## Decision

- **Procedural**: each field is a 4 x 4 grid on the hills, shared edges split alike so neighbours meet without cracks; a strip over the heightmap's faded rim lies a little under the fields where they overlap it. Hedgerows are a rounded bank of leaves swelling into a crown where a tree stands, finely shaped up to `LAND_NEAR` (2500 m) from their patch, coarse beyond. Woods are a canopy over the whole field, its edge dropping to the ground. Batched by look in 1000 m squares.
- **Measured** (APE-130): the samples' triangles in patches of 48 samples (960 m at 20 m), every sample up to `LAND_NEAR` from the patch and every 4th (80 m) beyond. Where a near patch meets a far one their edges differ between the far one's vertices, so each patch's edge hangs a skirt 8 m down. Cells wholly inside the track's own measured ground are left out, and the vertices of those that reach into it move onto its edge, so the land meets the track's ground there.
- **Shadows**: none of the far land casts shadows. The ground's coarse caster (`ground_caster`, APE-144: the track's terrain and the far land round it, a little under them) stands in for its hills, drawn only into the sun's outer cascades (`track/caster-ground-shadow-caster.md`).
- **Woods** (APE-153): a hazy crown (`Look::Haze`) over each lattice vertex under trees, as wide as the samples it stands for and a little more so crowns run into each other, jittered off the lattice, its top 1.1 times the canopy's height (a sample's canopy is the mean over its trees, under their tops) and its foot near the lowest ground under it, so a wood's edge is leaves (or twigs) down to the ground. In leaf dense and ragged at the rim; bare, a see-through cloud of twigs. Solid columns 20 m square were blocky from 300 m out and solid brown in winter. A crown's normals are the unit sphere's it is stretched from, so the haze's chord through it (n.v) is the ellipsoid's own looked at level or from above; its true normals, tilted up on a flattened crown, made its sides thin. A patch draws the crowns of its vertices but the last row and column (the next patch's first), save at the grid's edge.
- **Crops** (APE-160): each measured arable field is one of an English rotation's crops, a little ahead of or behind the next through its year: winter wheat (green from spring, gold from July, stubble after the harvest, drilled again in the autumn), winter barley (gold three weeks sooner), oilseed rape (yellow in flower in late April and May) or a spring crop (beet, potatoes, maize: ploughed soil until the rows close in early summer). So arable land reads as a patchwork in June too, not as grass, as one crop curve for all of it did.
- **Dunes** (APE-361): the dunes' scrub is a mosaic in the near ground's tones (APE-359, `shaders.hlsl`'s DUNE_*), as the 2024 aerial photo shows OpenStreetMap's scrub round the circuit (track-import's cover.txt): marram grass 72 %, bare sand 14 %, scrub 9 %, lawn 5 %. The dunes' grassland and heath take as much sand and less scrub (76 % marram, 5 % scrub).
- **Water** (APE-355): cells whose corners are all water are drawn as water (the sky mirrored at a low angle), the sea's in runs along each row as one quad; where the grid reaches the sea, a level quad over each of `Measured::sea_beyond`'s rectangles carries it on to the haze.

## Consequences

The far land's look depends on these estimates and on the sample spacing; the measured far land's test checks it lies on its ground, no taller than the LiDAR's tallest trees, and casts no shadow, on every library track with a `.far` file.
