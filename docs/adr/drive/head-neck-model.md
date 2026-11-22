# The driver's head is a stiff, well-damped mass on a spring, pushed by the specific force, on the display only

- Status: accepted
- Code: `tools/drive/src/head.rs` (`Head`, `Head::update`, `GAIN`, `MAX_OFFSET`, `TILT_PER_METRE`, `NECK_HZ`, `MAX_STEP`, `MAX_GAP`)

## Context

With `[display] head_movement` (or `--head-movement`; off by default) the driver's eye moves and tilts a little with the acceleration the driver feels, as a head on a neck would. It must never shake the view or make it uncomfortable, and replays must show the same motion.

## Decision

- The head is a mass on a spring (the neck) in each direction of the body frame, pushed by the specific force (`Snapshot::acceleration`, gravity's 1 g taken out): on the brakes it goes forward and nods down, in a left-hand corner it goes right and leans with it, over a crest it floats up.
- The neck is stiff and well damped: 1.6 Hz, 0.8 of critical. The eye settles in a third of a second, and the buzz of kerbs and the engine never reaches it (a 1 g buzz at 25 Hz moves it well under a millimetre).
- Small: 15 mm forward and sideways and 10 mm up per g, never more than 40 mm each way; it tilts 2 deg at the largest offset (0.7 deg per g), nodding forward as it goes forward and leaning as it goes sideways.
- Integrated by semi-implicit Euler in steps of at most 1/480 s: stable and the same at any frame rate. It follows simulated time; a jump beyond 0.25 s (a reset, a replay seek) puts the head where the acceleration then holds it, at rest.
- Display only: it moves the cockpit camera, and nothing at all when off. The physics and replays never see it.

## Consequences

The motion is the same at 60 and 240 frames per second and in a replay. Larger gains would need the sight-line checks (cowl, dash, mirrors) run again.
