# The event trace is a per-thread sink, off by default, that only reads and never allocates per step

- Status: accepted
- Code: `tools/drive/src/trace.rs` (`on`, `start`, `tick`, `finish`, `emit`, `level`, `What`, `Sink`, `DEBOUNCE`)
- Issues: APE-397

## Context

`drive scenario` needs a line per decision (recoveries, barrier episodes,
the marshal, laps, spins). The hooks sit in physics and robot code that
runs every step in `drive` and the preview too.

## Decision

- The sink is per thread and off by default: every hook asks `on` (one
  thread-local read) and does nothing more when it is off. A scenario
  steps its car inline on one thread (`start` there, `tick` once a step,
  `finish` at the end); `drive` and the preview report nothing.
- Tracing only reads: the robot and the physics come out bit-identical
  with it on or off (`drive lap 3` and its replay were checked byte for
  byte).
- With it on, a step allocates nothing either (APE-397): events are typed
  records of numbers and static words (`What`), turned into text when the
  trace is written, and the sink's buffers are sized at `start`.
- States that last are reported as they begin and as they end; an end
  counts once the state has been gone `DEBOUNCE` (0.25 s), so a state
  flickering at its threshold does not fill the trace. Ends are stamped
  when they ended, and the events are stable-sorted by time, so equal
  times keep their order.
- Barrier hits are episodes: from the first step the car touches a
  barrier to the first step it does not, with the impulse, peak force,
  deepest overlap and the capsule that touched.

## Consequences

A new event is a `What` variant of numbers and static strings; text built
per step would break the no-allocation rule.
