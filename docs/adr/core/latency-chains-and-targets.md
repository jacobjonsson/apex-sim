# Latency is measured as two stamped chains against fixed budgets

- Status: accepted
- Code: `crates/core/src/latency.rs` (`stamp`, `NO_STAMP`, `Histogram`, `Target`, `INPUT_TO_FORCE`, `SET_TO_FORCE`, `INPUT_TO_PRESENT`, `input_to_vblank`, `PresentLog`, `RefreshEstimate`)
- Issues: APE-12

## Context

The tools (drive loop, FFB thread, render thread) need to know how old the
inputs are when force and photons leave. This is measurement plumbing:
nothing in physics reads these clocks.

## Decision

Two chains are measured:

```text
  input to force:  wheel poll (FFB thread) / pedal poll (physics)
                   -> physics step -> set_torque -> FFB thread write returns
  input to photon: same inputs -> physics snapshot -> render thread reads it
                   -> Present returns -> vblank that shows the frame (DXGI)
```

- A stamp is nanoseconds since a process-wide epoch, plus one, so 0 can
  mean "no stamp".
- Histograms are lock-free: 10 us buckets up to 100 ms, longer samples in
  the last bucket (still counted in `max`).
- Budgets:
  - input -> force write: p50 3 ms, p99 5 ms. A wheel sample up to 1 ms
    old when physics reads it, a 0.5 ms physics loop, up to one 1 ms FFB
    tick until the target is picked up and a ~1 ms blocking write: about
    2-3.5 ms.
  - set_torque -> write (the FFB thread's share): p50 2 ms, p99 3 ms.
  - input -> Present returning: p50 3 ms, p99 6 ms. The snapshot is at
    most ~1 ms old when the render thread takes it after the swapchain's
    waitable fires.
  - input -> vblank: 3 ms plus one refresh at p50, plus two at p99,
    because Present waits for the next vblank and the 99th percentile may
    miss one.
- DXGI's frame statistics report the present count and vblank time of
  only the most recent frame shown, so each poll matches at most one
  frame; frames shown between polls, or replaced before being shown, are
  dropped.
- Present and refresh counts wrap at u32: they are compared by signed
  difference. A counter or clock that goes backwards (a mode change)
  restarts the refresh estimate rather than dividing by a wrapped count.

## Consequences

The vblank chain samples some frames, not all. The budgets are the pass
lines the tools print and check.
