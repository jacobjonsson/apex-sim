# cargo xtask test runs the test binaries side by side, slowest first, the GPU tests in one lane

- Status: accepted
- Code: `tools/xtask/src/run_tests.rs` (`jobs`, `Job::last`, `run_doc`)
- Issues: none named

## Context

`cargo test --workspace` runs its ~40 test binaries one after another,
each using every thread only while its own slowest test lasts. The long
ones (drive's robot laps, apex-props, the GPU tests that queue on the
machine-wide lock) set the pace, and most of the run the machine waits on
one test.

## Decision

- The binaries are built as cargo builds them (`cargo test --no-run`),
  then run `--jobs` at a time, the slowest of the last run first (their
  times in `out/test/times.json`; ties keep cargo's order), with the doc
  tests beside them: 97 s -> ~46 s on the 9800X3D.
- A binary with no time yet counts as infinitely slow, so a new binary
  starts early in case it is slow. A filtered run does not write the
  times.
- The binaries that take the machine-wide GPU lock (an integration test
  whose source names `gpu_lock`) run one after another in one lane: side
  by side, all but one would only wait on the lock, holding a slot, and
  their times (the waits) would put them first next time.
- Each binary's output is printed whole when it ends, as `cargo test`
  prints it (its `Running ...` line, then libtest's output), so verify's
  parser and the failing tests' rerun commands read it the same way. Each
  runs in its package's directory with `CARGO_MANIFEST_DIR` set, as under
  cargo.
- The doc tests' stderr (the `Doc-tests x` lines, compile errors) is
  printed before their stdout (the results): captured apart, they cannot
  be put back in order.

## Consequences

The log reads like `cargo test --workspace`'s, binary by binary, though
not in cargo's order.
