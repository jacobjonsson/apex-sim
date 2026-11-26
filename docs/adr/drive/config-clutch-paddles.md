# The clutch is the largest of a pedal, a master paddle and a bite paddle scaled to the bite point, read from the rim through the FFB thread

- Status: accepted
- Code: `tools/drive/src/app/config.rs` (`ControlsConfig::read_clutch`, `clutch_source`, `clutch_line`), `tools/drive/src/app/session.rs`, `tools/drive/src/menu/calibrate.rs` (`Pedal::ClutchPaddle`, `Pedal::BitePaddle`, `Kind::Clutch`, `ClutchChoice`), `tools/drive/src/menu/settings.rs` (`Field::BitePoint`), `crates/platform/src/ffb.rs` (`WheelSample`, `ForceFeedback::wheel_axes`)
- Issues: APE-466, APE-473

## Context

A rim with two analog clutch paddles is the usual single-seater launch
setup. One paddle (the master) frees the clutch fully. The other (the
bite paddle) is held during the launch at the point where the clutch just
takes up drive. The driver lets the master go, the clutch stops at the
bite, and then lets the bite paddle go. Before APE-466 the clutch could
only be an axis on the pedal set, and the rim was read only for steering
and buttons.

## Decision

- **Three optional sources** in `config/controls.toml`: `[clutch]` (the
  pedal, as before), `[clutch_paddle]` (the master) and `[clutch_bite]`,
  each an axis with its released and pressed readings. `clutch_bite_point`
  is a top-level key (default 0.6), set in Settings under CLUTCH. A config
  written before has none of the new keys and reads exactly as before:
  with no source anywhere the clutch is automatic.
- **The clutch is the largest of the sources:** pedal, master, and bite
  paddle x bite point. The bite point is in the same units as the clutch
  input (0 engaged, 1 pressed, the car file's `pedal_travel` maps it to
  engagement). The bite paddle is scaled, not clamped: pulled fully it
  holds exactly the bite point, and part way it gives proportionally less,
  so the whole paddle stays usable.
- **The rim's axes come through the FFB thread.** It already owns the
  wheel device and polls it every tick, so it stores all eight axes in
  atomics beside the position and buttons. The physics loop copies them
  only when a paddle is configured: eight loads, no lock, no allocation
  (docs/ARCHITECTURE.md). Opening the wheel a second time from the physics
  thread would need a second DirectInput handle to a device the FFB thread
  holds exclusively.
- **Calibration** is the Controls screen's own Clutch row (APE-473), not
  steps of Pedals: it first asks for a foot pedal, paddles on the wheel or
  none, and saving writes that one source and removes the others, so a
  config never mixes a pedal and paddles from the menu. A foot pedal is
  found on the configured pedal set only, on an axis the throttle and
  brake do not use (so the pedals are calibrated first); paddles on the
  wheel device only (never its steering axis or an axis already taken),
  the master and then an optional bite paddle. Pedals finds throttle and
  brake and leaves the clutch tables alone. The console
  `drive calibrate` still finds pedals only and keeps any paddles already
  in the config.
- The physics sees one `Controls.clutch`, so replays record the combined
  value with no format change.

## Consequences

- Paddles on a third device (a button box) are not read; they would need
  their own device handle, as the H-pattern shifter has.
- A digital (button) clutch paddle is not supported; only analog axes.
