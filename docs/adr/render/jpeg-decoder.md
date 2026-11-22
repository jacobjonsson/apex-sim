# Photo-scanned textures are decoded by our own JPEG decoder

- Status: accepted
- Code: `crates/render/src/jpeg.rs` (`decode_jpeg`, `encode_jpeg`)
- Issues: none named

## Context

The photo-scanned texture sets (`texture.rs`) come as JPEG from Poly Haven and
ambientCG. The renderer takes no dependency for its image formats, like `png.rs`.

## Decision

- Read: Huffman-coded DCT JPEG, 8-bit samples, baseline and extended sequential (SOF0,
  SOF1) and progressive (SOF2: spectral selection and successive approximation, EOB
  runs); greyscale or three components (YCbCr as JFIF says, or RGB when an Adobe
  marker says so) at any sampling factors (4:4:4, 4:2:2, 4:2:0, ...); restart
  intervals.
- Not read: arithmetic coding, lossless and hierarchical JPEG, 12-bit samples, CMYK
  (no texture set comes so).
- The coefficients of every scan are gathered, then each block is dequantised and
  inverse-transformed (a separable float IDCT). Chroma is upsampled bilinearly between
  sample centres (for 2:1, libjpeg's "fancy" triangle filter), then converted to RGB.
  Samples come out as `Image`'s 16-bit (the byte times 257).
- `encode_jpeg` writes baseline files (4:2:0, Huffman tables fitted to the image) for
  the stand-in sets; the tests also have it write progressive files and restart
  markers, so the test files come from the encoder, not from downloads.

## Consequences

A texture set in a format outside the list fails to load with a message rather than
decoding wrongly.
