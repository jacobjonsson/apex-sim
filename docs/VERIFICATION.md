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
| `props run ...` | `out/props/result.json` (docs/PROPERTIES.md) |
| `track-editor report TRACK` | `out/track-editor/<id>/report/result.json` (docs/TRACK_EDITOR.md, Diagnostic report) |
| `shots score BASE NOW OUT` | `OUT/result.json` (docs/VISUAL_SCORING.md) |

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

## Evidence bundles (APE-331)

Each `cargo xtask verify` and `drive scenario` run is also kept as a
bundle, one directory holding everything needed to judge it and to
reproduce every failed check:

```text
out/evidence/
  latest                      the newest bundle's id
  verify-20261117T011853Z-af02512-dirty-1a2b3c4d/
    manifest.json             the report, its paths relative to here
    report.txt                the same for people
    files/<check id>/<name>   each check's evidence, copied: logs, drive
                              summaries, shots, replays, CSVs, traces
    inputs/worktree.diff      `git diff HEAD --binary`: what was not committed
    inputs/untracked/<path>   untracked files (up to 20 MB in all)
```

The id is the tool, the start time (UTC), the commit (`-dirty` with
uncommitted changes) and the first 8 hex digits of the manifest's
SHA-256. Every artifact in the manifest has its `sha256` and `bytes`, so
`sha256:<hex>` names it wherever the bundle goes, and `source` says where
it was copied from. The run's own `summary.json` / `result.json` carry
the same hashes and the bundle's id.

```bash
cargo xtask report latest                 # the newest bundle
cargo xtask report out/evidence/<id>      # any bundle
```

A bundle is checked against its hashes when read: a changed or missing
file, or an edited manifest, is reported.

To reproduce a failed check, follow the manifest's `reproduce.steps`
(`<bundle>` is the bundle's directory):

```bash
git worktree add --detach <dir> <commit>
cd <dir>
git apply --binary <bundle>/inputs/worktree.diff
cp -r <bundle>/inputs/untracked/. .
<the check's rerun command>
```

Scenario traces are deterministic (no wall time in them), so a rerun's
trace has the bundled SHA-256. The newest 5 bundles per tool are kept
(`APEX_EVIDENCE_KEEP=N`); a preview's shots are about 160 MB.

## Reference governance (APE-332)

What verification judges against is listed in
`data/verify/references.toml`, each with the kind of truth it stands for:

| id | file | kind |
|---|---|---|
| `perf_baseline` | `data/perf/baseline.toml` | baseline |
| `perf_tolerances` | `tools/xtask/src/perf.rs` (`spec`) | policy |
| `robot_lap_windows` | `data/targets/` (each car's `[[robot_lap]]` per track, APE-502) | baseline |
| `gpu_budget` | `tools/drive/src/quality.rs` (`TARGET_HZ`, `GPU_SHARE`, `PASS_SHARES`) | policy |
| `latency_targets` | `crates/core/src/latency.rs` | policy |
| `ff1600_targets` | `crates/vehicle/src/validation.rs` (`FF1600_TARGETS`) | mixed ([reg], [pub], [est]) |
| `scenario_specs` | `data/scenarios/` (each spec's `[[assert]]` bands, docs/SCENARIOS.md) | mixed (each assertion's `source`) |
| `invariant_limits` | `crates/vehicle/src/invariants.rs` (`Limits`) | policy |
| `property_tolerances` | `tools/props/src/lib.rs` (`PROPERTIES`: assumptions, tolerances) | policy |
| `visual_scoring` | `data/visual/scoring.toml` | policy |
| `kept_property_cases` | `data/props/cases/` | baseline |
| `ff1600_provenance` | `data/provenance/ff1600_placeholder.toml` (APE-370) | mixed (reg, pub, inf, est, model per parameter) |
| `ff1600_lap_bands` | `data/targets/ff1600.toml` (APE-351, lap-time bands per track) | mixed (each band's basis) |
| `ff1600_envelope` | `data/reference/ff1600_v1.toml` (APE-372) | mixed (each banded metric's basis; the rest our V1 baseline) |
| `registry` | the list itself | policy |

The rules:

- **Approved means on `main`.** References are read at the merge base of
  HEAD and `main` (`provenance.reference_commit`). The perf gate takes
  its baseline, and the lap step the car's robot lap window, from there,
  never from the branch. Each threshold's `source.revision` names the
  commit. On `main` itself (a merge being landed), that is HEAD.
- **A branch's changes need review.** The `refs` check (always run, last;
  `--only refs` alone) compares every reference with its approved
  version. A change makes it `needs_review`, never `pass`, and is
  classified so an improvement can be told from an accepted regression:
  `tightened` (a better baseline number, a narrower window), `loosened`
  (a worse number, a wider window: a regression accepted), `shifted`,
  `added`, `removed`, `changed` (a code item; a scenario spec's set-up).
  A scenario spec's bands are classified one by one. `out/verify/refs.log`
  has each change and the `git diff`.
- **Missing references need review.** No approved baseline for this
  machine and track, a metric without one, no approved robot lap
  window for the car and track, no `main` to read from: not judged, so `needs_review`, never
  `pass`.
- **Saving is not approving.** `--save-baseline` writes the working
  tree's file; the run needs review, and the numbers judge later runs
  only once Jacob approves them and they land on `main`.

To change a reference, commit it on its own, say why in the commit, and
have it approved when it lands (the land skill asks Jacob).
