# The caller waits on the swapchain's latency waitable before sampling the state to draw

- Status: accepted
- Code: `crates/render/src/d3d12.rs` (`wait_for_frame`, `SWAPCHAIN_FLAGS`, `present_timing`, `last_present_id`)
- Issues: none named

## Context

A sim must show the newest physics state. A queue of frames sampled earlier adds a
refresh of latency each.

## Decision

- Flip-model swapchain with a frame-latency waitable object and maximum latency 1.
- `wait_for_frame` blocks until the swapchain wants a new frame. Call it before
  sampling the state to draw, so the frame shows the newest state rather than one
  sampled a refresh earlier; `render` calls it itself if the caller has not. This is
  what keeps latency at one frame instead of a queue of stale ones.
- `present_timing` reads DXGI's frame statistics. DXGI has none in some composed
  windowed modes, or right after a mode change: then it is None.

## Consequences

The caller's loop is wait, sample, render. A frame that is not presented (a
screenshot) must not leave a wait behind it (`d3d12-screenshots.md`).
