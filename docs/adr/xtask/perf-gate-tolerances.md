# The perf gate's tolerances come from the spread measured between runs on an unchanged tree

- Status: accepted
- Code: `tools/xtask/src/perf.rs` (`spec`, `run_metrics`, `BENCH_SECONDS`, `PERF_SECONDS`, `BUSY_SHARE`, `OFF_CPU_MS`, `PROBE_SLOWER`, `excuses`), `crates/platform/src/cpu_load.rs` (`CpuClock`, `ThreadCycles`), `tools/drive/src/app/render_loop.rs` (`FrameSplit`, `cpu_probe_ms`), `crates/render/src/d3d12.rs` (`FrameWaits`)
- Issues: APE-318, APE-320, APE-326, APE-332, APE-386, APE-401, APE-481, APE-483

## Context

Timing is noisy: other agents build and render on the same machine.
Baselines live in `data/perf/baseline.toml`, one per machine (GPU, CPU and
its threads) and track, checked in so every worktree gates against the
same numbers and a new baseline shows in review (docs/VERIFICATION.md).

## Decision

The perf preview runs several times and its medians count. Each metric's
tolerance is about twice the spread measured between runs on an unchanged
tree, with an absolute floor for the small ones.

The spread, three `--only bench,perf` runs on an unchanged tree (RTX 5070
Ti, other agents building and rendering alongside), as (max - min) /
median of the three runs' numbers:

- perf previews (medians of 3): fps 0.1 % (vsync-capped at 240), GPU frame
  mean 0.3 % and p99 0.3 %, `set_torque -> write` p99 0.9 %, input ->
  force p99 0.9 %, physics busy p50 1.4 % but p99 50 % (71 to 108 us; one
  run's 479), render thread p50 16 %, no underruns.
- bench (one run per preset, triple screens): GPU frame mean up to 1.1 %,
  p99 up to 4.5 %, passes up to 4 % (smaller ones less than 0.01 ms
  apart), `set_torque -> write` p99 up to 15 %; fps 5 to 29 % (the cold
  first run), input -> force p99 up to 106 %.

So the tolerances are those asked for (FFB p99 +15 %, GPU +10 %, fps
-10 %) where the spread allows, wider where it does not (GPU frame p99
+15 %, the bench's FFB p99 +25 %, render thread p50 +30 %), and the
physics p99 (+100 %, floor 50 us) only catches a doubling; its p50
(+15 %) catches the rest.

The bench runs once per preset, cold for the first, on triple screens and
no sound: its GPU times hold to a few per cent and its `set_torque ->
write` p99 to 15 %, but its fps (vsync-capped, 171 to 240 cold), input ->
force p99 (3.3 to 7.0 ms) and physics loop (p99 200 to 700 us) do not, so
only the perf previews' medians gate those.

APE-320 added what the CPU asks of the GPU and the physics step by phase
(APE-318). Their spread over three runs (2026-11-18, one car):

- bench, per preset: draws, shadow draws, triangles and upload bytes per
  frame 0.0-0.1 % (the robot's path is the same each run: low 1269 draws,
  509 into the shadow map, 4.21 M triangles, 182 kB), render thread p99
  1.6-4.8 %.
- perf previews: physics busy p50 8.5 % that day (42.6 to 46.4 us); the
  step's phases per step much less: step p50 0.0 %, p99 3.6 %, each
  phase's p50 0-2.5 % (percentiles fall in ~3 % buckets,
  `apex_core::phase`); 1 steady allocation (the robot's learning at the
  line).

So draws, shadow draws and triangles get +1 %, uploads +5 %, the render
thread p99 +15 %, each phase's p50 and the step's +15 % (at least 1 and
5 us), the step's p99 +30 % (at least 20 us), and steady allocations at
most 5 more: a step that allocates makes thousands. A scenery change that
doubles the draws fails on the draws before the GPU time moves.

APE-401 added the render thread's allocations in a steady frame (after the
first second, screenshot and video frames apart; `FrameMeter` in
`tools/drive/src/app/step_meter.rs`), in the perf previews and each bench
preset: 0 in every run since APE-326 (2,643 preview frames; 1,680 per
preset), 34 in the first second. At most 5 more, like the physics step's:
a frame that allocates makes ~2,000 in a bench preset and ~2,600 in a perf
preview. The bench reads it too: triple screens and two mirrors reach the
per-view lists the preview's one screen does not.

A GPU pass's mean gets +10 % with a 0.03 ms floor (small numbers).

APE-481: the bench's render thread p99 failed its +15 % on unchanged
code one night (0.84-0.92 ms against 0.68-0.74) and passed the next
afternoon. Per-frame times from 10 benches each (Zandvoort, june, 1,920
frames a preset at 240 fps, 2026-11-27):

- quiet machine, two batches: p99 0.648-0.737 ms over the presets (7-10 %
  between runs, the worst +4 % over the median), p95 2-4 %, p50 and mean
  about 2 %. The slowest 1 % of frames are spread over the whole run, not
  the first second.
- a cargo build alongside (`-j 16` or `-j 4`): every statistic moves
  together, p99 0.70 -> 0.85 ms (+22 %), p95 0.62 -> 0.79 ms (+27 %),
  p50 +3 %. The render thread's own cycles (`QueryThreadCycleTime`,
  preemption left out) move as much, p99 0.70 -> 0.81 ms (+16 %): the
  build costs shared cache and SMT siblings, not only time slices.

So no statistic of the render thread survives a busy machine, and on a
quiet one the p99 and its +15 % hold. The drive records the share of the
machine's CPU time other processes used during each timed run
(`other_processes_cpu`: system busy time less its own process's, over
wall time times logical CPUs). Quiet runs read 8-12 % (the GPU driver
and compositor serving our 240 fps), a cargo build 18-36 %, a run beside
an xtask build 30-44 % with p99 0.98-1.16 ms. Over `BUSY_SHARE` (15 %)
a timing over its tolerance needs review, not a fail, with the shares
in the report; counts (draws, triangles, uploads, allocations) are
judged however busy. A pass on a busy machine stays a pass.

APE-483: on 2026-11-27 at 16:15 UTC the bench's render p99 read 0.85-0.95
ms on main with other processes at 8-12 % (counted quiet), and an hour
later 0.63-0.64 ms. In those failing runs the p50 (0.55-0.58 ms) and the
GPU frame times (within 1 % of the quiet runs) had not moved: only the
tail had. Ten quiet benches the same evening (with the wheel software,
a Tauri app and two Claude sessions open, 0.6 of a core between them),
each frame split by where its time went:

- waiting on the GPU's frame fence: p99 0.001 ms; in `Present`: p99
  0.15-0.19 ms, the same beside a second D3D12 process at 15 % of the
  GPU. The rest is the thread's own work.
- that work on the CPU (`QueryThreadCycleTime` over the TSC's rate,
  4.68 GHz) p99 0.66-0.75 ms; off it (runnable or preempted) p99 0-0.10
  ms. The slowest frames are slow on the CPU, some at the same frame in
  every run (the bench's own periodic work).
- a fixed integer chain timed on the render thread before and after each
  run (`cpu_probe_ms`, best of 9): 0.535-0.541 ms in every run (the clock
  held at 110 % of nominal); a 1 MB table walk in its place varied
  0.68-1.10 ms, so the probe measures the core's clock, not its caches.
- render p99 0.677-0.838 ms per run (sd 3.2-3.7 %), medians +10 % (low),
  -3 % (medium), +8 % (high) over the 2026-11-18 baseline; none of the
  ten over the gate. A wakeup storm (4 threads, 100 us every 2 ms), a
  memory stream (256 MB, half of one thread) and a second GPU process
  each moved it under 6 %.

The 16:15 state was not reproduced. Whatever it was showed in no CPU
share, so the gate now also counts as not quiet a run whose render thread
was off the CPU more than `OFF_CPU_MS` (0.15 ms) at p99, or whose probe
ran more than `PROBE_SLOWER` (3 %) slower than the probe saved with the
baseline (a clock that dropped: power plan, heat, an SMT sibling). The
probe is saved with the baseline and never judged as a timing. A timing
over its tolerance on a run that was not quiet needs review, with the
reason in the report; every run's summary carries the split
(`cpu_render_gpu_wait_p99_ms`, `_present_p99_ms`, `_on_cpu_p99_ms`,
`_off_cpu_p99_ms`, `cpu_probe_ms`), so the next slow tail says whether
it was the GPU, the compositor, preemption, the clock or the work.

The perf preview is 12 s with one car (practice only, APE-386); the bench
is 8 s a preset under one sky.

## Consequences

The tolerances are governed (`perf_tolerances` in
`data/verify/references.toml`). A change to the machine, the car count or
the scenes needs the spread measured again before the tolerances move.

`BUSY_SHARE`, `OFF_CPU_MS` and `PROBE_SLOWER` are governed with them. It is set for this machine: one
whose quiet runs read near 15 % (more screens, another GPU driver) needs
the share measured again. A baseline saved over it says so in the
review; save it with nothing else running.
