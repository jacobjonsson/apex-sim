# Verify runs from an uncanonicalized root, checks references last, and reports the GPU budget rather than gating it

- Status: accepted
- Code: `tools/xtask/src/main.rs` (`root`, `verify`, the `bench` and `perf` steps)
- Issues: APE-332

## Context

`cargo xtask verify` runs cargo and `drive` from the workspace root,
judges references as approved on `main`, and runs the bench on triple
screens on a machine other agents share.

## Decision

- The workspace root is `CARGO_MANIFEST_DIR` two levels up, not
  canonicalized: on Windows that gives a `\\?\` path, and cargo run from
  there sees another workspace path and rebuilds everything.
- The `refs` step runs last, so it sees a baseline this run saved.
- The bench is there for the perf gate: a run that finished every preset
  passes, and its own GPU budget (triple screens, over on a busy GPU) is
  only reported; the gate judges change.
- A perf preview over the GPU budget still times the chain; only a run
  that did not finish fails the perf step.

## Consequences

A slow GPU fails verify only through the gate's comparison with this
machine's baseline, not through the bench's absolute budget.
