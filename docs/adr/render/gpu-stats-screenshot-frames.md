# GPU frame statistics count screenshot frames apart

- Status: accepted
- Code: `crates/render/src/gpu_stats.rs` (`FrameStats::add`, `GpuTimes::screenshot_frames`)
- Issues: APE-132

## Context

A screenshot frame is drawn from its own camera, copied out to the CPU (0.9 ms more in
the post span on triple screens) and never presented, so it is not a frame the rig
shows.

## Decision

Screenshot frames are counted apart from the frames shown (APE-132). With
`drive preview --shots` their ~22 frames were 1.8 % of a 10 s run, the slowest 1.8 %:
the frame p99 read 2.12 ms against 1.52 ms for the frames shown.

The frames just after a shot need no such care: measured on 5760x1080, the first five
after a shot average 1.28-1.32 ms against 1.30 ms for the rest, and leaving them out
too moved the p99 by 0.001 ms.

## Consequences

The percentiles and means are over the frames shown; screenshot frames report their own
count, mean and longest.
