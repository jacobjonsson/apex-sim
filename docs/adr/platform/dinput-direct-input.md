# Force feedback is one infinite constant-force effect on DirectInput 8

- Status: accepted
- Code: `crates/platform/src/dinput.rs` (`Device::start_constant_force`, `Device::set_force`, `Access`, `HiddenWindow`, `diprop`, `RawState`, `set_data_format`, `BUTTON_COUNT`)
- Issues: none

## Context

Wheelbases implement force feedback through DirectInput. The force must be
shaped by the sim, not by the driver.

## Decision

- FFB is a single, infinitely long constant-force effect on the X
  (steering) axis whose magnitude is rewritten every tick. All the force
  shaping (rack force, damping, kerbs) happens in our code; the wheelbase
  is only asked to output a torque. This is the approach the serious sims
  take and it keeps the feel under our control, not the driver's.
- Positive force pushes towards positive X (normally clockwise, right).
- The wheel's built-in centering spring is turned off before `Acquire`:
  all forces must come from us.
- Force feedback needs exclusive access; it works in the background (no
  window focus). Reading input alone uses shared access.
- DirectInput needs a top-level window for cooperative levels even with
  no visible UI, so a hidden one is made.
- Every axis is asked for a symmetric range -32767..=32767. Devices that
  refuse it are read in whatever range they report, and clamped.
- 128 buttons (DIJOYSTATE2's maximum): the Alpha EVO reports 116, and
  paddles are not necessarily among the first 32.
- DirectInput's predefined property IDs are small integers smuggled
  through a `*const GUID` (`MAKEDIPROP`). The `windows` crate exposes them
  as GUID values, so taking their address would pass the wrong thing:
  `diprop` builds the pointer from the integer.
- `RawState`'s layout (8 axes, 128 buttons, then the first hat) must match
  the object table built in `set_data_format`.

## Consequences

The driver's own effects (spring, damper) are unused.
