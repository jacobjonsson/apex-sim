# Static scenery is batched in 120 m patches, and trees switch level of detail a patch at a time

- Status: accepted
- Code: `tools/drive/src/scenery.rs` (`PATCH`, `TREE_NEAR`, `Batches`, `Look`, `SceneryMeshes::build`, `add_tree`, `leaf_cards`, `haze_lump`, `HAZE_SIZE`, `spruce_core`, `limbs`, `photo_albedo`)
- Issues: APE-101, APE-102, APE-129, APE-134, APE-138, APE-142, APE-147, APE-151, APE-359

## Context

A circuit carries thousands of barriers, buildings, stands and trees. They
never move, the renderer must cull them cheaply (per view on triple
screens), and trees must read right both up close and as a skyline.

## Decision

**Batching.** Everything that never moves is baked into static meshes,
batched by material (`Look`) and by `PATCH` (120 m) square patches, so the
renderer culls a patch at a time and draws each batch in one call. Each
patch switches level of detail as a whole at its distance range, measured
from the patch's origin (APE-102).

**Tree levels of detail.** Three per patch:

- Near (up to `TREE_NEAR`, 160 m): the trunk and branches, a solid core of
  the crown's masses shrunk inside leaf cards (`leaf_cards`,
  `Detail::Leaves`: cut to leaves in the shader, so the sky shows between
  them and the silhouette breaks up). Past ~150 m a leaf is under a pixel
  and the cards draw their mean cover, so the near level's detail no longer
  shows.
- Mid range: a haze the size of the crown, solid through the middle and
  ragged at the rim. A bare broadleaf in winter and a pine are see-through
  haze from mid range out (APE-147: drawn solid, the lumps were dark
  six-sided lollipops on the skyline); a broadleaf in leaf is a dense haze
  of leaves (APE-151: a lump showed six-sided against the sky). A pine gets
  a few big cards on top, where the crown meets the sky; a broadleaf none
  (APE-151: its four cards stood out above it, paler, as puffs on the
  skyline).
- Far: a coarser haze.

**Shadows of hazy crowns.** The shadow map has no see-through crowns, so
the solid lump a haze replaced still casts its shadow (`Look::CrownShadow`)
and is never seen. A bare crown's boughs show through its haze and are
drawn as the trunks are, lit per pixel: they are few pixels, while in the
haze's mesh, lit at its vertices, they were most of its vertices.

**Haze lump.** The lump a hazy crown is drawn on is the crown's hull
scaled by `HAZE_SIZE` (0.88: its rim is all but clear, and every pixel of
it is shaded) and a little uneven, its normals the hull's own (the shader
takes n.v for the chord through it, nothing at the rim).

**Winter twigs.** A bare crown has no solid core: limbs out into the crown
and cards of twigs through it, the sky between. The twig cards are as big
as the leaves' (half size 0.4 of the mean lobe, 0.6 .. 1.6 m; APE-142: at
half a lobe the twigs hung well past the limbs, and nearly every pixel of a
near winter crown was several cards deep).

**Limbs.** Three levels (boughs through each lobe, rising then arching;
branches out to the lobe's surface, more up than down; three twigs on out
of each, about half the branch's length, APE-138), each tapering to a point
and bent, the trunk tapering on up into the crown (beeches and ashes near
the top, an oak a short way), at about as many triangles as the straight
blunt tubes they replaced (APE-129, APE-134). A hazy crown gets the trunk
and boughs only.

**Spruce core.** A cone out to 0.75 of the needle cards' radius all the way
up (0.6 at the foot hardly showed, APE-138), its underside a shallow cone,
open at the tip, 10 sides, 30 triangles. Its sides are lit as facing out
and a little down, as needles hang on a spruce's drooping branches, not up
the cone's slope: the crown's shading cuts a mass to needles where it faces
away from the eye, and from under the crown, looking up from the track, a
slope facing up was all rim and the core all but vanished.

**Draw order.** The trees nearest the track go first, each one's cards on
its track side first: the eye is on the track, so a patch's cards are drawn
roughly front to back and the depth test spares many of those behind
(APE-129).

**Photo colours.** A building's or stand's colour taken from the aerial
photo (sRGB) is made linear and scaled as the photo's lawn (about
(101, 122, 81)) is to the sim's grass, because the photo is hazy and bright
(APE-359).

## Consequences

The levels of each patch must share its origin and tile [0, inf) with no
overlap (a test checks it). A new tree look needs its own shadow stand-in
if it is see-through.
