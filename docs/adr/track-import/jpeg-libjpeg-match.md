# The JPEG decoder follows libjpeg's defaults where they show in the pixels

- Status: accepted
- Code: `tools/track-import/src/jpeg.rs` (`decode`, `to_rgb`, `idct`)
- Issues: APE-316

## Context

PDOK serves its aerial photo as JPEG only (baseline, 4:2:0, optimized
Huffman tables). The importer decodes it itself.

## Decision

A baseline decoder (ITU T.81): sequential DCT with Huffman coding,
8-bit, one or three components, any sampling factors, restart intervals.
Progressive, lossless, arithmetic-coded and 12-bit files are refused.
Where libjpeg's defaults show in the pixels it follows them: chroma
upsampled with its "fancy" triangle filter (2x across, and 2x across and
down) and converted to RGB with its 16-bit fixed-point coefficients. The
IDCT is a separable floating-point one; libjpeg's integer IDCT agrees to
a level or so.

## Consequences

A real PDOK tile decodes to within 2 levels of Windows' own decoder
(the test's tolerance). A source that sends progressive JPEG needs more
decoder.
