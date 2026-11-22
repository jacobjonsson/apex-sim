# The track-replacement GPU tests run one at a time

- Status: accepted
- Code: `crates/render/tests/replace.rs` (`ONE_AT_A_TIME`, `one_at_a_time`)
- Issues: APE-263

## Context

The switching test checks that video memory stays flat while one track replaces
another. `video_memory` counts the whole process, and the staging test's batch
(70-180 MB while it uploads) read as growth when it landed on the switching test's
last sample (APE-263).

## Decision

The tests in `replace.rs` hold a shared mutex, so they run one at a time; the guard is
taken back even after another test failed holding it.

## Consequences

The file's tests do not overlap, whatever the test harness's thread count.
