# shots writes its PNGs with its own compressing encoder

- Status: accepted
- Code: `tools/shots/src/encode.rs` (`encode_png_rgb`, `filter_rows`, `lz77`, `code_lengths`, `canonical`); `tools/shots/Cargo.toml` (`apex-render`)
- Issues: none named

## Context

The renderer's `encode_png` stores its deflate blocks uncompressed. That
suits screenshots taken mid-run (it is fast) but makes a 2,400 px
comparison image some 13 MB.

## Decision

- `shots` has its own PNG writer for 8-bit RGB: per-row adaptive
  filters (the filter, 0 to 4, whose output has the smallest sum of
  magnitudes), then deflate with greedy LZ77 over hash chains of
  three-byte prefixes and dynamic Huffman blocks of up to 64 Ki tokens.
  Its files are a few times smaller.
- Huffman code lengths are limited (15 bits for literals, lengths and
  distances, 7 for the code-length code), and at least two symbols
  always get a code (a lone symbol gets a partner), so every code is a
  complete prefix code that any inflater accepts.
- The crate depends on `apex-render` only for its PNG reader
  (`decode_png`, every colour type and bit depth), a full independent
  inflate the encoder is tested against.

## Consequences

Encoding costs more time than the renderer's stored blocks; that is
fine for an offline tool. The encoder's tests rely on `decode_png`
staying a full inflate.
