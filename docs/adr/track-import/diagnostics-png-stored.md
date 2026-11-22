# Diagnostic PNGs are written with stored deflate blocks, without a dependency

- Status: accepted
- Code: `tools/track-import/src/diagnostics.rs` (`png`, `crc32`)

## Context

Every import writes overlay and close-up pictures to look at before a
build is trusted. They are read by people and agents, not shipped.

## Decision

The PNG writer is the importer's own: 8-bit RGB, filter none, the image
data in stored (uncompressed) deflate blocks with the zlib wrapper and
checksums. No compression, no image or compression crate.

## Consequences

The files are as large as the raw pixels (a 2400 px overlay side is the
largest drawn, `MAX_SIDE`). They live in the git-ignored `out/`.
