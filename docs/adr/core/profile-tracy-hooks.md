# Tracy hooks compile to nothing unless apex-core's tracy feature is on

- Status: accepted
- Code: `crates/core/src/profile.rs` (`profile_scope!`, `profile_frame!`, `profile_plot!`, `thread_name`, `ENABLED`), `crates/core/Cargo.toml` (`tracy` feature), workspace `Cargo.toml` (`tracy-client`)
- Issues: none

## Context

Instrumented code runs every step, frame and FFB tick; profiling must cost
nothing in a normal build.

## Decision

- Off by default. Build with the `tracy` cargo feature
  (`cargo run --release -p apex-drive --features tracy -- preview 30`) and
  connect Tracy's profiler GUI to localhost.
- The profiler GUI's version and the client's features are pinned with
  `tracy-client` (`workspace/cargo-dependencies.md`).
- Without the feature every macro expands to nothing (a `()` binding, or
  an `if false` block that keeps its arguments type-checked but never
  evaluates them), so instrumented code compiles to exactly what it was
  without it.
- The macros are `#[macro_export]`ed from `apex_core`, and which version
  they expand to is decided by this crate's feature, so callers in other
  crates need no feature of their own: cargo unifies features, and
  building any crate with `apex-core/tracy` instruments the whole program.

## Consequences

A step's time
per phase without Tracy is `phase.rs` (`phase-step-timing.md`).
