# The refs check reads both registries, so dropping a reference from the list does not hide a change to it

- Status: accepted
- Code: `tools/xtask/src/refs.rs` (`check`)
- Issues: APE-332

## Context

The governed references are listed in `data/verify/references.toml`, and
that list is itself governed. A branch could remove an entry and then
change the file it named.

## Decision

The `refs` step takes the entries of both registries, the approved one on
`main` and the working tree's, and compares every reference either lists.

## Consequences

A branch cannot escape review by dropping a reference from the registry.
