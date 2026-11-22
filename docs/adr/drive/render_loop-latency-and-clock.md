# The render loop takes the newest physics state after the swapchain wait, times shots on its own clock, and measures input to photon with DXGI's frame statistics

- Status: accepted
- Code: `tools/drive/src/app/render_loop.rs` (`render_loop`, `PhotonMeter`)
- Issues: APE-93, APE-112

## Context

The render thread draws the latest physics snapshot. When it takes that snapshot, which clock the preview's events run on, and how far the latency measurement can reach all decide what the numbers mean.

## Decision

- Wait for the swapchain first, then take the newest physics state (`render/d3d12-presentation-latency.md`). Taken before the wait, the state was up to a refresh old by the time the frame was drawn: input -> present was 5.0 ms at 240 Hz in `drive preview`, and is 1.3 ms in this order.
- Input to photon is measured on the render thread: each frame carries the input stamp of the physics snapshot it drew, and DXGI's frame statistics say at which vblank each presented frame was shown. What happens after the vblank (scanout down to a given row, the monitor's own processing, pixel response) needs a camera or a photodiode and is not measured. A screenshot frame is copied, not shown, and gives no photon sample.
- The preview's start sequence (a second in) and its switch to the chase camera (half way) run on this loop's clock, the one the shots are timed on. The physics clock starts about a second earlier (the scenery and track maps build in between), so a switch timed on it beat the cockpit shot due just before it (APE-112).
- The photo-scanned texture sets are decoded and mipped on a thread while the renderer starts and the scenery is built: about 1.5 s for the four sets, which held up startup when done in line (APE-93).

## Consequences

The photon numbers are a lower bound on the real chain. Moving the snapshot read before the swapchain wait adds up to a refresh of latency.
