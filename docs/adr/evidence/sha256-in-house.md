# Evidence hashes with its own SHA-256 rather than a dependency

- Status: accepted
- Code: `tools/evidence/src/sha256.rs` (`Sha256`, `of_bytes`, `of_file`)
- Issues: APE-331

## Context

Evidence bundles content-address every artifact by SHA-256
(`sha256:<hex>`).

## Decision

SHA-256 (FIPS 180-4) is written here: it is small enough to keep in the
crate rather than add a dependency. It is checked against the
standard's test vectors in the module's tests, including a million 'a's
fed in uneven pieces.

## Consequences

The tests are what vouch for it; a change to the implementation must
keep the FIPS 180-4 vectors passing.
