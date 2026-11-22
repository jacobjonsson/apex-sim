# The front end opens every game controller shared, never for force feedback, and drops the devices before DirectInput

- Status: accepted
- Code: `tools/drive/src/app/front_end.rs` (`InputDevices`, `front_end`)
- Issues: APE-200

## Context

The menus are driven by the wheel's buttons and hat, and the controls screen calibrates the wheel, pedals and shifter. A direct drive wheel can spin hard if force feedback runs while nobody holds it (CLAUDE.md "Rules").

## Decision

- `InputDevices` opens every game controller (wheel, pedals, shifter, button box) with shared access: buttons and axes only, never force feedback.
- Its field order is load-bearing: `open` (the devices) comes before `di` (the DirectInput object), so the devices drop first. Rust drops fields in declaration order.
- A device that does not answer (unplugged) is left out of a poll until it answers again.

## Consequences

The front end can never move the wheel. Reordering the struct's fields would release DirectInput before its devices.
