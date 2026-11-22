# Run digests are FNV-1a 64 over a value's Debug rendering

- Status: accepted
- Code: `crates/core/src/digest.rs` (`Fnv64`, `debug_digest`)
- Issues: none

## Context

Replays and determinism tests check that two runs ended in bit-identical
states, and write the digest into files to compare later.

## Decision

A small, stable 64-bit FNV-1a. It is not cryptographic and not for hash
tables: it exists because the standard library's hashers are randomly
seeded or unspecified across releases, and a digest written into a file
must mean the same thing when read back.

`Fnv64` implements `std::fmt::Write`, so `write!(h, "{state:?}")` digests a
`Debug` rendering without building the string. `Debug` prints an `f64` as
the shortest text that parses back to the same bits (and tells -0.0 from
0.0), so equal renderings mean equal values.

## Consequences

Only NaN payloads are lost. A change to a type's `Debug` output changes
its digests.
