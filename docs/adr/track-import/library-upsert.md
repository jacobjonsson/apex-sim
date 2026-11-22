# A build rewrites only its own track's block in the library and keeps its robot_lap line

- Status: accepted
- Code: `tools/track-import/src/library.rs` (`upsert`, `Entry::block`)

## Context

`data/tracks/library.toml` lists every track with its length, credits
and licence, and a `robot_lap` window that only `drive lap` can measure.
The per-track tests ask every entry for one.

## Decision

A build whose recipe has a `[library]` table writes its track's entry,
so the length, credits and licence follow the data the track was
actually built from. Only that track's `[[track]]` block changes: it is
replaced in place, or appended when the id is new. The header comments
and every other entry are left as they are. The block's `robot_lap` line
(and its comment) is kept. The result is checked by the track crate's
own parser.

## Consequences

A new entry gets no `robot_lap`, and `cargo test`'s per-track checks fail
for it until `drive lap 3` measures one and it is added by hand.
