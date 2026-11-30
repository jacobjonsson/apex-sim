# A build rewrites only its own track's block in the library

- Status: accepted
- Code: `tools/track-import/src/library.rs` (`upsert`, `Entry::block`)

## Context

`data/tracks/library.toml` lists every track with its length, credits
and licence. The robot's lap windows, which only `drive lap` can
measure, were kept there too until APE-502 moved them to each car's
targets file (`data/targets/<car>.toml`, `[[robot_lap]]`): a window is
the car's as much as the track's.

## Decision

A build whose recipe has a `[library]` table writes its track's entry,
so the length, credits and licence follow the data the track was
actually built from. Only that track's `[[track]]` block changes: it is
replaced in place, or appended when the id is new. The header comments
and every other entry are left as they are. Every line of the block is
the build's: nothing in it is measured by hand any more. The result is
checked by the track crate's own parser.

## Consequences

A new track has no robot lap window, and `cargo test`'s per-track
checks fail for it until `drive lap 3 --car FILE` measures one for each
car with windows and it is added to that car's targets file by hand.
