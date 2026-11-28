# Tracy is pinned to the 0.19 client, triple_buffer is taken under MPL-2.0, and libm's results are part of the reference

- Status: accepted
- Code: `Cargo.toml` (`[workspace.dependencies]`: `tracy-client`, `triple_buffer`, `libm`)
- Issues: APE-395, APE-487

## Context

Two workspace dependencies carry terms a reader cannot see from the
version line alone: which profiler GUI the client speaks to, and the
licence a dependency comes under.

## Decision

- `tracy-client = "0.19"` with `default-features = false` and the
  features `enable`, `ondemand`, `only-localhost`. It sits behind
  apex-core's `tracy` feature. 0.19 (with `tracy-client-sys` 0.30)
  bundles Tracy 0.14.1, so the
  profiler GUI must be a 0.14.x one. `ondemand` collects only while a
  profiler is connected; `only-localhost` listens on localhost only.
- `triple_buffer = "9.0.1"` gives the latest-value buffers between
  threads (`apex_core::latest`, APE-395). It is MPL-2.0.
- `libm = "0.2.16"` with `default-features = false` gives the
  simulation's transcendental functions (`apex_core::fmath`, APE-487;
  core/fmath-portable-transcendentals.md). It is MIT.

## Consequences

Moving `tracy-client` to another minor version changes the Tracy
protocol: the GUI version has to move with it. A replacement for
`triple_buffer` has to fit the project's licence terms as MPL-2.0 does.
`Cargo.lock` holds `libm` to one version: a new one may round a function
differently, so updating it is a change to the car's numbers, judged by
the FF1600 envelope (and re-saved, listed in its issue) like any other.
