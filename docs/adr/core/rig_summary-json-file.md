# Headless rigs write their key numbers as a byte-stable JSON file

- Status: accepted
- Code: `crates/core/src/rig_summary.rs` (`RigSummary`, `RigSummary::to_json`, `number`)
- Issues: APE-372

## Context

`cargo xtask envelope` and other tools need a rig's numbers by name rather
than parsing its printout, and compare runs bit for bit.

## Decision

`--summary FILE` writes:

```json
{ "mode": "chassis-rig", "car": "cars/ff1600_placeholder.toml", "pass": true, "failure": null,
  "metrics": [ { "name": "validation.zero_to_100", "value": 5.22, "unit": "s",
                 "target": { "min": 4.8, "max": 6.5, "basis": "pub", "source": "..." } } ] }
```

- Names are dotted, `group.metric`, unique in a file.
- A value that is not finite is written `null`.
- Values use Rust's shortest round-trip formatting, so a deterministic
  rig's file is bit-for-bit the same run to run.
- `basis` is reg, pub or est (docs/VALIDATION.md).

## Consequences

Renaming a metric breaks the envelope reference's entry for it.
