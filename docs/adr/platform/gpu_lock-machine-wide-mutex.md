# GPU-measuring runs take turns through a Windows named mutex; drive never waits

- Status: accepted
- Code: `crates/platform/src/gpu_lock.rs` (`acquire`, `acquire_with`, `GpuLock`, `DriveLive`, `Names`, `Holder`)
- Issues: none

## Context

Several agents (and Jacob) work on one machine at once. Two `drive
preview` or `bench` runs, or two `cargo test` runs of the renderer's GPU
tests, sharing the one GPU skew each other's timings.

## Decision

- `acquire` queues them on a machine-wide (`Global\`) Windows named
  mutex, waited on until the holder lets go. A holder that crashes or is
  killed releases it as it dies (the next waiter sees it abandoned and
  says so), so a dead run never leaves the GPU locked.
- The holder writes who it is (PID, label, command line, start time,
  directory) to `%TEMP%/apex-sim-gpu.holder.txt`; a waiter prints it. The
  file is removed before the mutex is released: the next holder writes
  its own after taking it.
- `drive`, a person at the wheel, never waits: the person comes first. It
  holds a second named object (`DriveLive`) instead, and a lock holder
  watches for it every 250 ms, so a preview or bench that ran beside
  `drive` says its timings are unreliable.
- `APEX_GPU_LOCK=0` skips the lock (the run still notes `drive`);
  `APEX_GPU_LOCK_TIMEOUT=SECONDS` gives up after that long with an error
  naming the holder.
- The lock is per thread as well as per process (each `acquire` opens its
  own handle), so GPU tests on the harness's threads take turns too.
  Taking it again on a thread that holds it returns at once (`bench`
  holding it over its previews). A guard is not `Send`: a Windows mutex
  belongs to the thread that took it.

## Consequences

Tests use their own lock names, so they run beside real previews and
benches without waiting on them.
