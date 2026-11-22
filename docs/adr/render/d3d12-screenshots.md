# A screenshot frame is copied, never presented; a video capture frame is presented

- Status: accepted
- Code: `crates/render/src/d3d12.rs` (`request_screenshot`, `request_capture`, `take_screenshot`, `resize`, `spare_readback`)
- Issues: APE-95, APE-352

## Context

`drive preview --shots` draws each shot from its own camera (around the car, above it).
Presented, that one frame flashed on screen and the car seemed to jump for a split
second (APE-95).

## Decision

- A screenshot frame is copied but not presented: the back buffer stays current and
  the next frame draws over it, and the window keeps the last frame shown. Nothing
  went to the swapchain, so the latency waitable will not signal for it: the next
  frame must not wait on it again (that would stall up to its 1 s timeout a frame).
- Its reflections are not history for the next frame: it is often from another camera,
  and the frames after it go on from the one before.
- A video frame (`drive preview --video`, APE-352) is presented and the next one goes
  on from it (the reflections' history), so a run of captures is the view as shown.
  Its GPU time is counted apart, with the copy.
- A pending screenshot readback survives a resize: it is its own buffer, not tied to
  the swapchain, and the resize's wait finished its copy. Dropping it lost that shot
  and left the caller waiting for a frame that never came.
- The readback buffer is kept for the next shot while it is big enough (25 MB on
  triple screens), not made again for every shot.

## Consequences

GPU statistics count screenshot frames apart (`gpu_stats.rs`).
