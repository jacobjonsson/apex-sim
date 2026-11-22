# A circuit no national source holds gets its time zone from rough boxes

- Status: accepted
- Code: `tools/track-import/src/zones.rs` (`BOXES`, `at`, `names`), `tools/track-import/Cargo.toml` (dev-dependency `apex-render`)
- Issues: APE-419

## Context

The library entry's `time_zone` is what `drive` sets the sun by
(`apex_render::sun::ZONES` knows each name and its summer time). A
national terrain source carries its own zone. A circuit on Copernicus
GLO-30 alone, anywhere in the world, has none.

## Decision

Rough boxes [south, west, north, east] [deg], most particular first; the
first that holds the point wins.

- The borders between zones of one rule (central Europe's, say) are not
  followed closely: either name gives the same clocks.
- The borders between zones whose clocks differ are kept off the
  circuits.
- A place in no box keeps UTC.

`apex-render` is a dev-dependency only for the test that every name
`zones` can give is one the sun knows, with its summer time.

## Consequences

Check the library entry's `time_zone` after importing a circuit in a new
place: one in no box reads UTC. A new name needs a box here and an entry
in `apex_render::sun::ZONES`, or the test fails.
