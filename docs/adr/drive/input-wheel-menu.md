# A DirectInput hat reads hundredths of a degree and is centred at 0xFFFF in its low word

- Status: accepted
- Code: `tools/drive/src/menu/input.rs` (`hat_direction`, `WheelNav`)
- Issues: APE-200

## Context

The wheel's hat (the D-pad on many rims) drives the menus. DirectInput
reports a POV hat in its own encoding.

## Decision

`hat_direction` reads the hat as DirectInput gives it: hundredths of a
degree clockwise from up, centred when the low word reads 0xFFFF (not a
negative angle). Diagonals go to the nearer axis, up and down winning a
tie.

## Consequences

A hat reported any other way (another API) needs its own conversion before
`WheelNav`.
