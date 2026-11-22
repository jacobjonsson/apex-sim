# Map tiles are coded by the editor's own baseline JPEG and fixed-code PNG encoders

- Status: accepted
- Code: `tools/track-editor/src/jpeg_enc.rs` (`encode_rgba`, `basis`, `scaled`), `tools/track-editor/src/tiles.rs` (`encode`, `png_rgba`, `deflate_fixed`)
- Issues: APE-412

## Context

The map's tiles go to the browser many at a time. A photo tile is 262 KB
as an uncompressed PNG.

## Decision

- Opaque tiles (photo, hillshade, asphalt, slope) are a baseline JPEG
  (ITU T.81, JFIF): YCbCr with 4:2:0 chroma, the standard tables of
  annex K scaled by a quality as libjpeg scales them, and a separable
  floating-point DCT with the basis

  ```text
  C[u][x] = c(u) / 2 * cos((2x + 1) u pi / 16)
  ```

  A 256 px photo tile is about 20-30 KB this way (docs/TRACK_EDITOR.md
  measures 4-12 KB for a close photo tile).
- Tiles with transparency are an 8-bit RGBA PNG deflated with the fixed
  codes (RFC 1951, 3.2.6) and runs repeating the pixel before (distance
  4), so clear areas shrink to nearly nothing.

## Consequences

No image crate is needed for the tiles. The PNG's compression is modest
(no Huffman tables of its own, no long matches) but enough for a local
tool.
