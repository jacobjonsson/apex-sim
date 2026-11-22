# The drive binary checks its whole command line before it opens any device

- Status: accepted
- Code: `tools/drive/src/main.rs` (`parse`, `Cli`, `run`, the counting `#[global_allocator]`, `DriveLive::hold`)
- Issues: APE-158, APE-318, APE-352, APE-148

## Context

`drive` drives a direct-drive wheel with force feedback. A stray argument
used to be dropped, so `drive drive menu` drove, force feedback live
(APE-158). The tools are also run as `cargo run -p apex-drive -- ...`,
where a doubled `drive` is an easy slip.

## Decision

- The command line is parsed and checked in full before anything opens a
  device, a window or a thread: an unknown command or option, a stray
  argument, or an option's missing or bad value is an error, printed with
  the usage. A slip never falls through to driving.
- A first argument `drive` is an error (`-- drive menu` is a slip for
  `-- menu`), never a drive.
- The front end's window is closed, and the wheel it read buttons from
  let go, before driving opens its own. The menu sets up the practice
  session; the command line's flags stand where the menu was left alone.
- A person driving (`drive`, `menu`) never waits for the machine-wide GPU
  lock; it holds a "driving live" mark instead, which tells a preview or
  bench beside it that its timings are off.
- The binary installs a counting system allocator: the preview and lap
  report the physics thread's allocations per step, and the tests check a
  steady step makes none (APE-318).
- `--repeatable` (APE-148) and `--video` (APE-352) step the physics in
  lockstep with the frames (4 ms of simulated time per frame, 250 a
  simulated second) instead of keeping up with the clock, so every shot or
  video frame lands at a fixed simulated time; their latency figures mean
  nothing.
- Only `drive` publishes the wheel dash's shared memory and starts the
  stand-in `acs.exe`, never the preview, lap or replay modes.

## Consequences

Every new option goes through `parse` and its checks. Threads, allocation
and determinism follow docs/ARCHITECTURE.md and docs/CONVENTIONS.md.
