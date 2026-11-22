# Track and ground surfaces are shaded from tiling world-mapped texture arrays, scans optional, without visible repetition

- Status: accepted
- Code: `crates/render/src/texture.rs` (`SurfaceTextures`, `Layer::tile`, `encode_mips`, `ground_gradient_scale`, `ScannedSet`, `ScannedSet::flatten`, `gravel`, `BlockArray::bc3`), `crates/render/src/shaders.hlsl` (`ground_texels`, `fetch_layer`, `rotate345`, `layer_at`, `asphalt`, `mowing`, `shade_surface`, `DUNE_*`)
- Issues: APE-135, APE-149, APE-193, APE-359

## Context

The track's surfaces (asphalt, concrete, grass, soil, gravel) are shaded
from texture arrays mapped from above in world coordinates, procedural or
photo-scanned, plus the rubber of the track map (by the vertex's track
coordinates) and, for the terrain, the ground map. A tiled texture
repeats visibly, and the grass is sampled densely next to the car on
triple screens.

## Decision

### The textures (`texture.rs`)

- Two texture arrays with one layer per surface, square, with a full mip
  chain: albedo (linear colour stored as sRGB, alpha = perceptual
  roughness) and detail (x and y of the surface normal, along the world's
  x and y; paint coverage; cavity). The detail's extra last layer holds
  four independent smooth noises, sampled over tens of metres.
- Every layer tiles seamlessly: all the noise lattices wrap at the tile.
  A tile is a divisor of 200 m (a scan's own size is rounded to one), so
  the patterns stay continuous where the shaders' world coordinates wrap
  (modulo 1000 m, and rotated by a 3-4-5 triangle, below).
- The shaders scale albedo by the vertex colour over the layer's mean, so
  the textures add detail and variation while the track's colours keep
  their tone.
- Mips are 2x2 box averages, colour in linear light. What is averaged is
  roughness squared squared (GGX alpha^2, which is what adds). Where the
  detail normals of a texel's footprint disagree their average is shorter
  than 1, and that lost variation goes into the roughness (Toksvig), so
  far-away stone tops do not sparkle and the asphalt keeps its sheen
  instead of turning into a mirror.
- The GPU gets the albedo block-compressed as BC3 (sRGB colour, roughness
  in its alpha block), a quarter of RGBA8's memory. The detail stays
  RGBA8: its four independent channels would take two BC5 arrays and so a
  third texture fetch per layer, which cost the scene pass more than the
  bandwidth it saved (`drive bench`, high, procedural: scene 0.715 ms all
  RGBA8, 0.805 ms with the detail split into BC5, 0.705 ms with the albedo
  alone in BC3).
- Gravel stones vary in brightness only: a block of four colours along a
  line, as BC3 keeps, holds that and not hue too; the shaders vary the
  tint over metres.
- Photo-scanned sets can take a layer's place: they go through the same
  mips, Toksvig and seam-hiding in the shaders, at their own tile size.
  What a scan has no notion of stays procedural: the paint coverage.
  Without sets the textures are exactly the procedural ones.
- A scan is laid with its columns along world x and its rows along world
  y (the shaders' uv; from above, north up, it shows upside down, which no
  ground scan minds): a normal map's red is world x and its green world
  y, or -y for OpenGL-style maps, whose green points up the image,
  towards row 0.
- A scan's albedo variation broader than `flatten` is taken out: its
  uneven light and blotches repeat with every tile and give the tiling
  away; the shaders' macro noise varies the surface over tens of metres
  instead.

### Filtering (`shaders.hlsl`)

Layers are fetched with explicit gradients, so a layer can be fetched
inside a branch (only where it is needed). The track's surfaces get the
full anisotropy, the ground's is capped at `GROUND_ANISOTROPY`; `layer`
is a constant at every call, so the choice folds away. `ground_texels`
models what the anisotropic filter does: a pixel is filtered down to its
footprint's minor axis, or a `GROUND_ANISOTROPY`th of the major where
that is longer.

The grass and soil are sampled at no more than 256 texels a metre (the
procedural grass's density): a scanned set finer than that has its
gradients widened to it (`SurfaceTextures::ground_gradient_scale`; 1 when
procedural). A scanned lawn at 1024 texels over 1.25 m would otherwise
be read at three times that density over most of the screen, for detail
too fine to see from the car: with the stand-in sets the scene pass took
5.8 % longer than procedural (`drive bench`, high), 3.4 % with this cap.
The soil takes it everywhere; the grass only from some 20 m out
(`fetch_layer`). Nearer, the full cap left the verge next to the car as
blurred as a 6 mm texel against the procedural grass's 4 mm grain
(APE-149): there the grass is read at its own resolution where a pixel
covers under a texel of that density, widening with the footprint to the
full scale where it covers `g` of them.

### No visible repetition

A layer is either the tile as it is, or turned and shifted, chosen by a
large-scale noise with a soft seam where both are fetched. The turn is
the 3-4-5 triangle's angle (cos 0.8, sin 0.6): a shift of 1000 m in x or
y moves the rotated coordinates by whole multiples of 200 m, so rotated
patterns survive the camera's wrap too. The seam spans 0.46 .. 0.54 of
the noise (on half the ground it did): at 0.42 .. 0.58 twice the ground
paid both fetches, 0.012 ms of the track's and terrain's 0.30 on triple
screens; on noisy asphalt and grass the narrower blend shows no seam
(APE-135).

### Grass

The near tile, and further away a five times larger one blended in, so
the distance shows clumps and patches rather than an even, repeating
carpet. The far one takes only colour and roughness: the near tile's
normals and cavities stand for its own, which from 12 m out the pixel
filters down to little, and the detail fetch they took was 0.024 ms of
the terrain's 0.205 on triple screens (APE-135). The macro noise tints
it over tens of metres from drier and yellower to lusher, never bluer
(APE-193: the blue end read as emerald).

**Mowing stripes** (APE-193): bands `MOW_WIDTH` = 1.6 m across, every
other one laid the other way, so a band looks lighter seen along its lay
and darker against it, and the pattern turns over as the view does. On
the verges along the track (their track coordinates), in straight runs
across the infield elsewhere. Strongest seen low, as from a car; faded
out where a band is under a couple of pixels, so it never shimmers. The
track's direction on the ground is solved from the screen derivatives of
the position and the offset, taken before any branch on the pixel.

### Ground cover (APE-359)

On the measured terrain and the verges that lead into it, the shares of
bare sand, marram grass, low scrub and paving (mown lawn the rest) come
from the ground map's upper half. Their tones are set from the 2024
aerial photo's class colours at Zandvoort (track-import's `cover.txt`),
scaled as its lawn is to the sim's: dry dune sand (as the far land's,
APE-355), marram grass grey-green and straw, low scrub dark olive, the
paddock's mixed asphalt and concrete.

## Consequences

Tiles must divide 200 m. A checkout without the downloaded sets looks
exactly as with the procedural textures. The cover tones are tied to the
Zandvoort photo; a new venue's cover classes would need their own.
