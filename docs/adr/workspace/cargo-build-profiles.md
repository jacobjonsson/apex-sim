# Dev builds optimise dependencies fully, and release keeps line tables for profilers

- Status: accepted
- Code: `Cargo.toml` (`[profile.dev]`, `[profile.dev.package."*"]`, `[profile.release]`)
- Issues: none named

## Context

Physics code is unusably slow unoptimised. A dev build still has to be
debuggable in our own crates. Release builds are what profilers (Tracy,
VTune, perf) look at.

## Decision

- `[profile.dev]` builds our own crates at `opt-level = 1`, so they stay
  debuggable, and every dependency at `opt-level = 3`
  (`[profile.dev.package."*"]`), so they run at full speed.
- `[profile.release]` keeps `debug = "line-tables-only"` beside
  `lto = "thin"` and `codegen-units = 1`, so profilers can map samples
  to source lines.

(`fast-release` is described in README.md, "Builds for agents".)

## Consequences

A dev build is slower to compile than a plain one, since dependencies
are optimised, but usable to run the physics. Release binaries are a
little larger for their line tables.
