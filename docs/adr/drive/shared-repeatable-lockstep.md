# Under --repeatable the preview's physics steps in lockstep with the frames, four 1 ms steps a frame

- Status: accepted
- Code: `tools/drive/src/app/shared.rs` (`Lockstep`, `REPEATABLE_FRAME_STEPS`, `REPEATABLE_FPS`, `lockstep_steps`, `wanted_steps`, `wait_for_steps`), `tools/drive/src/app/render_loop.rs` (`render_loop`), `tools/drive/src/app/preview.rs`
- Issues: APE-148, APE-352

## Context

A normal preview keeps up with the wall clock, so which physics state a frame shows depends on how the threads happen to be timed, and two runs give different screenshots. Screenshot references and videos need the same states, bit for bit, every run. Wheel spin and the smoothed acceleration integrate from snapshot to snapshot, so the cadence of snapshots counts too.

## Decision

- Instead of keeping up with the clock, the preview's physics steps to where the render loop asks for each frame: frame k always shows the car after k * `REPEATABLE_FRAME_STEPS` steps, and the loop's clock is simulated time. The shots (timed on it) and everything that moves with time (the spokes' blur, the spray, rain, the exposure adapting) come out the same every run, however the threads are timed.
- `REPEATABLE_FRAME_STEPS` = 4 (1 ms steps): 250 frames a simulated second, near the rig's 240 Hz, so the spray, the spokes' blur and the exposure's adapting look as in a normal run.
- A recording (`--video`, `--frames`) runs in lockstep at its own rate (60 frames a simulated second unless `--fps`): frame k shows the nearest physics step to k / fps,

  ```text
  steps(k) = (k * PHYSICS_HZ + fps / 2) / fps     (integer division)
  ```

  16 or 17 steps a frame at 60, exactly 4 at 250.
- In lockstep the first frame waits for the track's ground and rubber maps. Laid a few frames in, by when they were ready, they lit those frames differently from run to run, and the exposure carried it on.

## Consequences

A lockstep run is as slow as the slower of physics and rendering, so it says nothing about real-time performance. Anything new that moves with time must run on the loop's clock, or lockstep runs stop repeating.
