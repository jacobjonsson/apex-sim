# The step meter times one physics step in seven and counts allocations every step

- Status: accepted
- Code: `tools/drive/src/app/step_meter.rs` (`StepMeter`, `TIMED_EVERY`, `WARMUP_STEPS`, `FrameMeter`)
- Issues: APE-318, APE-326

## Context

The preview's and the lap's `--summary` report what each physics step costs, by phase (`apex_core::phase`), and its heap allocations (`apex_platform::alloc_count`, the drive binary's global allocator). The preview's `physics_busy_us` is the whole loop (several steps when it catches up, the snapshot to the renderer); the step meter is per step, split by phase. The clock itself costs: a timed step crosses ~30 phase boundaries at a clock read each, ~2 us of a ~50 us step, and timing every step showed in the preview's busy time (+2.3 us at p50).

## Decision

- The phase clock times every `TIMED_EVERY`th step, 7: prime to the sound tap's 5-step period and the like, so no stage is always or never in the timed steps. 12 s of preview still gives ~1700 timed steps. Untimed steps leave the clock stopped: their phases cost a flag read each.
- Allocations are counted every step (two thread-local reads); which phase made them is known in the timed steps only.
- The first `WARMUP_STEPS` = 1000 steps (the first second) are reported apart: buffers grow to their size then (the robot's plan, the lap timer's first lap, the tape's first block). The render thread's `FrameMeter` keeps its first second, the frame that laid the track's maps, and screenshot and video frames apart the same way.
- `APEX_PHASE_TIMES=0` turns the phase clock off, to measure what it costs (compare the busy time, or the lap's real-time factor).

## Consequences

Phase times are a sample, not every step; a stage with a period that shares a factor with 7 would bias them.
