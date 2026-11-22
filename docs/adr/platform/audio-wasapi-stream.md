# Audio goes out through an event-driven WASAPI shared-mode stream on its own thread

- Status: accepted
- Code: `crates/platform/src/audio.rs` (`AudioOutput::start`, `BUFFER_DURATION`, the audio thread)
- Issues: none

## Context

The synth renders car sound continuously; a late buffer is an audible
click, and the renderer must never block the physics.

## Decision

- A WASAPI shared-mode stream, event driven (~10 ms periods, a requested
  20 ms device buffer). The audio thread asks the render callback for
  interleaved stereo `f32` samples whenever the device's buffer has room.
- The stream format is always 48 kHz-ish stereo float as requested:
  Windows converts to the device's mix format.
- The callback runs on the audio thread at "Pro Audio" MMCSS priority
  (best effort). It must not block: it takes shared state from a
  latest-value buffer (`apex_core::latest`) or atomics.
- The buffer is primed whole before the stream starts. A wake-up that
  finds the device buffer already empty is counted as an underrun.

## Consequences

Underruns are the measure of audio health in `verify --perf`.
