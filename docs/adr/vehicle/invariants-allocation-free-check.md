# The invariant check reads fixed name tables and builds text only for a violation

- Status: accepted
- Code: `crates/vehicle/src/invariants.rs` (`check`, `WHEEL_STATE`, `CORNER_OUTPUT`)
- Issues: APE-334, APE-397

## Context

`check` runs after every step of every scenario and property run, so it
must cost nothing on a car that breaks nothing.

## Decision

`check` reads the numbers against fixed tables of names (`WHEEL_STATE`,
`CORNER_OUTPUT`) and builds text only for a violation, so a car that breaks
nothing costs no allocation (APE-397). The arrays are sized by their
literals and read through one chain: no offsets to keep in step, and no
filler slot that would pass as finite.

## Consequences

A test checks that the fixed tables name each corner's numbers as the
check named them when it built the names every step. A new state or output
number needs its name added to the tables.
