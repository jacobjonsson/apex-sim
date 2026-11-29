# Trees are leaf cards up close, cut crowns between and hazes far off, with coverage hashed where they stand

- Status: accepted
- Code: `crates/render/src/shaders.hlsl` (`shade_foliage`, `vs_leaves`, `vs_leaves_shadow`, `ps_leaves`, `ps_leaves_shadow`, `leaf_cover`, `nearest_leaf`, `twig_hash`, `shade_twigs`, `shade_crown`, `ps_crown`, `haze_cover`, `vs_haze`, `ps_haze`, `hashed_mask`, `card_mask`, `haze_mask`)
- Issues: APE-101, APE-129, APE-141, APE-142, APE-147, APE-151, APE-152, APE-157, APE-159, APE-408

## Context

Trees stand by the thousand round a circuit and are seen from a metre to
kilometres away, against the sky. Solid lumps read as computer-made;
pixel-by-pixel lighting of every leaf costs too much; alpha blending
does not sort.

## Decision

### Leaf cards (`Detail::Leaves`)

A card's four vertices share its centre, their uv its corners in its own
plane [m]. The vertex shader stands the card up facing the eye (the sun,
for the shadow map); the pixel shader cuts it to leaves in clumps and
covers as many of the pixel's samples as the leaves cover of the pixel,
so the sky shows between them and, with MSAA, their edges are smooth.
The seed is a whole number over 2^24, the same at the four corners.

Leaves: one per cell of a grid a leaf's length apart, jittered and
turned, there or not as the clump is dense at its centre (the clump's
fill and gradient carried to the cell centre: one look-up of the noise
rather than one per leaf). Up close each leaf is cut with an
anti-aliased edge; once a leaf is under a pixel or so, the clump's mean
cover takes over (leaves too fine to draw would only sparkle). Where the
clump has thinned to nothing within reach of any leaf the search is
skipped. Leaves on a card are seen more face on than the crown's surface
there (at a crown's rim they mirrored the bright sky at a grazing angle,
white).

Bare twigs (a broadleaf in winter, APE-129): each cell's twig runs from a
point jittered in it to one of the three cells above, so they join into a
network branching up the card. A cell's twig is one hash (APE-142: the
search runs on most of a winter crown's pixels, and one hash per number
was most of its cost). Twigs are lit once per card, at its centre
(APE-142): the sun's shadow and the clouds', the haze and the sky's
reflection were most of what their pixels cost, and across a card of thin
dark twigs they hardly change. Leaves stay lit pixel by pixel.

### Shadows of the cards (`vs_leaves_shadow`, `ps_leaves_shadow`)

In the shadow map a card faces the sun and lies 1.5 times its half size
further from it than its centre: the card as the eye sees it is then
never shadowed by itself, only by the leaves and the crown nearer the
sun. A cascade draws a card (APE-141; a patch's cards are one draw,
culled on the CPU only as a whole) by how far up the sun of its near
plane it is: none below its far plane, none beyond its casters' reach
(`camera.w`), none whose shadow meets the ground before it reaches the
receivers (`camera.y`). Beyond `camera.x` [m] the sun's width blurs the
leaves' shadows together: a card draws its mean cover, and of those
further still only a share (`nrm.y`, by seed), each the darker, the same
shade in all from fewer texels. A card not drawn has its four corners at
one point off the map.

The shadow map keeps leaves by a dither on their cover; the 3x3 shadow
filter turns that into partial shade. The dither is the texel's own
(interleaved gradient noise) shifted by the card's seed over the share
kept (APE-157): unshifted, cards behind each other up the sun kept the
same texels and cast no denser a shadow than the densest of them. It
stays the texel's, not hashed: the map is only seen through the 3x3
filter, and any 3x3 block of this dither holds an even spread of
thresholds, so the filtered shade is smooth, where a hash's would be
grainy.

### Crowns up close (`shade_crown`, `ps_crown`)

A tree's solid masses inside the cards (`Detail::Foliage`) draw leaves in
the cards' pattern, mapped along the world axis the facet faces most
(each axis's grid shifted so leaves do not line up where two meet; the
facet's own normal is used, since mapped by the bent vertex normals the
leaves smeared down the lumps' steep sides); between them the crown
further in, darker and in more shade (APE-129). Past ~100 m a leaf is
under a pixel: the mean. Towards the rim, in a band wandering with the
clumps, gaps between leaves are cut away as the cards' are, so the
outline against the sky is leaves rather than a smooth curve.

### Crowns far off (`haze_cover`, `vs_haze`, `ps_haze`)

A crown far off is a haze (APE-147, APE-151): twigs, needles or leaves
round a lump the size of the crown. Its cover is that of a cloud of them
looked through along the eye's chord through the crown: about its
diameter times n.v, thinning towards the rim as n.v^1.5 and fading over
its outer reaches where the lump's facets are, thicker or thinner in
clumps a few metres and half a metre across so the outline never shows.
Twigs let the sky through even at the middle; needles hardly; leaves are
solid through the middle, the clumps only thinning them, breaking the
rim up over a wider band. Looked down on (APE-152), the eye sees the
crown's top, a shell of twigs seen across: the cloud is denser the
steeper the eye looks down (1 + `HAZE_DOWN` times from 24 degrees down)
and thins less towards the rim; level or from below it keeps its density,
so against the sky the rim stays thin. Needles and leaves are not
thickened: their rims showed the lump's facets.

A haze is lit at its vertices (APE-142): lit per pixel, a whole crown's
pixels layered through a wood cost ten times the twig cards they
replace. Diffuse only; the normal leans towards the eye. Past 400 m the
foliage noise has faded out and far trees skip it (APE-101).

### Which samples a partial cover fills

Alpha to coverage by hand (`hashed_mask`): the target's alpha holds the
sky-light share, so a surface covering `cover` of a pixel fills that
share of its samples, rounded with a dither and turned, both from a hash
of where the pixel lands on the surface. The pixel's own dither, the same
for every surface, showed as a fine regular stipple round crowns and
cards, and surfaces behind each other filled the same samples, so
layered twigs added no density. So:

- `card_mask` (APE-157) hashes in the card's own plane and by its seed: a
  card turns to face the eye as it moves, so world cells would swim
  across its leaves, while card cells stay on them. Cells are under half
  a pixel wide, from 1/4096 m.
- `haze_mask` (APE-152) hashes in world cells under a pixel wide, a power
  of two metres (a crown's cells only change where its distance
  doubles), repeating every 1000 m as the camera's modulo does; from
  1/4096 m. A crown's rim leaves use it too (APE-159): the masses stand
  still in the world, as the hazes do.

Only where cover is fractional does the hash matter: a leaf's edge is as
sharp as its cut.

### The crowns' cuts are `precise`

A crown maps its leaves from the world position (camera + view-relative,
hundreds of metres at Zandvoort) over the leaf size (a few centimetres),
so its leaf coordinates run to 10^4, where a float's last place is about
a thousandth of a leaf. Every leaf edge is a contour of `cover` against
the dither of `hashed_mask` (`floor(cover * samples + dither)`), and a
thousandth of a leaf over the pixel's footprint moves enough of them
across a sample's step. Left to the compiler, the rounding of that chain
(a reciprocal for the divide, fused multiply-adds) changes with the
build's flags: DXC's default against strict IEEE (`-Gis`) flipped
samples on 1.5 % of the conifer shot's pixels by up to 217 of 255, the
rest of the picture almost none (APE-408). So in `shade_crown`,
`ps_crown`, `haze_mask` and `ps_haze` the values that reach a cut (the
leaf coordinates and their footprint, the facet's axis test, the distance
to the leaf, the rim, the cover, the hash cells) are `precise`: compiled
to the same IEEE operations whatever the flags. Default against `-Gis`
the conifer shot then differs in 0.07 % of its pixels, the trees shot in
0.09 %, about what the overview shot does (0.05 %). Marking the cards'
cuts (`leaf_cover`, `card_mask`) changed nothing: their coordinates are
the card's own, under a few hundred.

## Consequences

The mean covers (twigs 0.35, leaves 0.8) are shared by `leaf_cover`,
`leaf_mean_cover` and `vs_leaves_shadow`; change them together. The
shadow dither depends on the 3x3 PCF of `shadow-cascades.md`. A new cut
fed by world coordinates over a small length needs the same `precise`
marks, or it moves with the compiler's flags (`APEX_DXC_FLAGS=-Gis`
against the default build shows it).
