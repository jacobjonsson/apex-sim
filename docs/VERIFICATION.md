# Verification results

How apex-sim's checks report what they found, so that an agent (or a
person) can read every validator's outcome the same way, see where each
threshold comes from and rerun a single failing check.

## The result schema (APE-330)

Every validator writes a report in one JSON schema,
`apex-sim/verification-result`, version 1 (`tools/evidence`, crate
`apex-evidence`):

| Producer | File |
|---|---|
| `cargo xtask verify` | `out/verify/summary.json` |
| `drive scenario ...` | `out/scenario/result.json` (or beside `--trace`) |

One reader handles all of them:

```bash
cargo xtask report                        # out/verify/summary.json
cargo xtask report out/scenario           # a directory holding a result
```

It prints the verdict, the provenance, a line per check, and for each
check that did not pass the failure excerpt, the metrics over their
limits, the evidence files and the command that reruns just that check.
It exits with the report's status.

### Status

| Status | Meaning | Exit code |
|---|---|---|
| `pass` | every check held against an approved reference | 0 |
| `fail` | a check failed | 1 |
| `needs_review` | not judged: a reference was missing, or changed on the branch being verified. A person decides; never report it as a pass | 3 |

A report's status is its worst check's (fail over needs_review over
pass). A check that fails is never softened to needs_review.

### Fields

A report has `schema`, `schema_version`, `tool`, `status`,
`started_utc`, `seconds`, `command` (the command that made it, from the
workspace root), `config` (the tool's options), `provenance` and
`checks`.

`provenance`: `commit` (full hash), `branch`, `dirty` and `changed` (the
uncommitted paths), `reference_ref` and `reference_commit` (where
approved references are read, APE-332), `machine` (OS, CPU, threads,
GPU when it rendered) and `rustc`.

Each check has:

- `id`: stable and unique in the report: `verify.lap`, `verify.perf-gate`,
  `test.<package>.<test path>` (one per failing test),
  `scenario.<name>.seed-<k>`
- `status`, `summary` (one line), `seconds`, `seed`
- `inputs`: what decides the result besides the code (track, car, laps,
  `--set` values)
- `metrics`: `name`, `value`, `unit`, and, when judged, `threshold`
  (`min`, `max`) and `status`. A threshold names its `source`: `kind`,
  `reference` (the file and key or item that holds it), `revision` (the
  commit it was read at) and a `note`
- `assertions`: named pass/fail conditions without a number of their own
- `evidence`: `role` (log, summary, shot, trace, replay, csv), `path`,
  and once hashed `sha256` and `bytes`
- `failure` (an excerpt), `review` (why it needs review), `rerun` (the
  command that reruns just it), `details` (the tool's own numbers)

Threshold source kinds keep real-world targets apart from our own
numbers: `measured`, `regulatory` and `published` (the real thing),
`estimated` (plausible, not measured), `baseline` (our own earlier
result: a perf baseline, a robot lap window; a regression reference,
not truth), `policy` (a rule we set: a budget, zero warnings) and
`mixed` (tagged per value where they live, as in docs/VALIDATION.md).

### Versioning

Within a version fields are only added; readers ignore fields they do
not know and default the ones that are missing. Renaming or removing a
field, or changing what one means, takes a new `schema_version`, and the
reader refuses versions newer than its own.
