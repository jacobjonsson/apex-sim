# Physics step phases are timed exclusively, in every build, off by default

- Status: accepted
- Code: `crates/core/src/phase.rs` (`Phase`, `enter`, `begin_step`, `end_step`, `record_on_this_thread`, `PhaseTimes`, `bucket`)
- Issues: APE-318

## Context

The Tracy zones show a step's split only with the `tracy` feature and the
profiler attached. `drive preview` and `drive lap` need the split in
every build, reported as p50 / p95 / p99 per phase in their `--summary`.

## Decision

- Times are exclusive: entering a phase pauses the one it is nested in
  (the ground queries inside the car's step are charged to `Surface`, not
  to `Car` as well), and time no phase claims is `Other`. A step's phases
  add up to the whole step.
- Off (the default on every thread) `enter` reads one thread-local flag
  and returns a guard that does nothing, so the car's step costs the same
  in tests and tools that never turn it on. On, each phase boundary reads
  the clock once (`Instant::now`, ~25 ns on Windows); a step of the FF1600
  crosses about 20 of them. `APEX_PHASE_TIMES=0` turns it off, to measure
  that cost.
- The clock is wall time and only ever read into `PhaseTimes`: physics
  never sees it, so stepping is the same with it on or off
  (CONVENTIONS, "Time").
- The per-thread state is fixed-size `Cell`s, and `PhaseTimes` holds fixed
  histograms allocated once (~50 kB), so timing a step allocates nothing.
- The histogram is log-linear: exact below 64 ns, then 32 buckets per
  power of two (each ~3 % wide) up to 2^40 ns (~18 min). Means are exact;
  percentiles are a bucket's middle, within ~1.5 %.

## Consequences

Allocation counts per phase need the counting allocator installed by the
binary (`apex_platform::alloc_count`); this crate cannot install one.
