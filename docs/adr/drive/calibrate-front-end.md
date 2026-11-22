# Front-end calibration sees only device polls and takes buttons on a press

- Status: accepted
- Code: `tools/drive/src/menu/calibrate.rs` (`Calibration`, `DeviceSample`, `Calibration::write_into`, `listens_to_buttons`)
- Issues: APE-200

## Context

The Controls screen calibrates the wheel, pedals, buttons, an H-pattern
shifter and the menus' buttons. It must be testable without devices, and
it must not disturb the rest of config/controls.toml.

## Decision

- It sees only numbers: `DeviceSample`s (a poll of each device: product
  name, axes, buttons, hat), the time and the menu's inputs. The tests
  drive it with made-up devices and `drive menu-preview --shots` with
  scripted ones; the front end feeds it the real devices, read shared,
  never with force feedback.
- Buttons are taken on a press (released to pressed), so a button held
  when a step starts (the one that chose it) does not count until it is
  pressed again.
- While a step waits for a button the menu does not read the wheel's
  buttons itself (`listens_to_buttons`): any of them may be the one asked
  for.
- What it found is written into config/controls.toml in place
  (`write_into`), as the settings screen does (settings-config-in-place.md):
  only the keys calibrated change, and the result is read back before it
  is kept.

## Consequences

A new calibration step is a state of the same machine and is tested the
same way, with made-up devices.
