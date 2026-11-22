# The edits file is written in one fixed layout so the editor's saves diff cleanly

- Status: accepted
- Code: `tools/track-import/src/edits.rs` (`Edits::to_toml`, `quote`)
- Issues: APE-413

## Context

The track editor and agents both write `data/tracks/edits/<id>.edits.toml`,
which is kept beside the recipe and rebuilt from on every build.

## Decision

`to_toml` writes the file's text by hand in a fixed layout: one point a
line, coordinates in centimetres. So the editor's saves diff cleanly, and
a file it writes reads back equal (tested).

## Consequences

A save changes only the lines of the edits that changed. A new field
must be added to `to_toml` by hand, or a save drops it.
