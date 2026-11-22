# PNG is read and written by our own minimal codec

- Status: accepted
- Code: `crates/render/src/png.rs` (`encode_png`, `decode_png`, `inflate_zlib`), `crates/render/src/testdata/`
- Issues: none named

## Context

Screenshots and stand-in texture sets are written as PNG, and photo-scanned texture
sets read from it. The renderer takes no dependency for its image formats.

## Decision

- Writer (screenshots, stand-in texture sets): 8-bit RGBA, stored (uncompressed)
  deflate blocks, with an sRGB chunk. Larger files than a real encoder.
- Reader (photo-scanned texture sets, `texture.rs`): every colour type at every bit
  depth (grey, grey + alpha, RGB, RGBA, palette with its transparency), all five row
  filters, with a full inflate (stored, fixed and dynamic Huffman blocks). Interlaced
  files are refused: texture sets are not published that way. Samples come out as 16
  bits (8-bit values scaled by 257), so 8- and 16-bit maps read the same; no colour
  conversion (an sRGB file's samples are still sRGB-encoded).
- The reader's test files in `testdata/` come from zlib (Python's), one per colour
  type and depth, through stored, fixed and dynamic blocks and every row filter (row
  y uses filter y % 5), split over two IDAT chunks. Their samples follow a formula:

  ```text
  sample      = (37 x + 91 y + 53 c + 11) mod 2^d
  16-bit      = ((37 x + 91 y + 53 c) 251 + 7) mod 65536
  palette     = index (x + 2 y) mod 16 into (16 i, 255 - 8 i, 3 i), alpha 60 i for the first 4
  ```

## Consequences

Regenerating the test files needs that generator; the formula is the contract the test
checks.
