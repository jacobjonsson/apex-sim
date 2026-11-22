# Generated files keep the words "track-import" in their header so a rebuild is byte for byte the same

- Status: accepted
- Code: `tools/track-import/src/pipeline.rs` (`generated_by`, `EDITS_JOIN`)
- Issues: APE-435

## Context

Every generated file says where it comes from: the recipe's path, and
the edits file's. The importer is now a library the track editor runs,
not a program called `track-import`. Zandvoort's built files are frozen
inputs of the FF1600 envelope, checked by SHA-256.

## Decision

The header line keeps the words "track-import" (this library, the
importer) as the built files already have them. The recipe's path is
written as given, relative to the repository, so a build is byte for
byte the same from any folder.

## Consequences

Changing the header's words changes every generated track file, which
trips the FF1600 envelope's frozen inputs and needs Jacob's approval.
