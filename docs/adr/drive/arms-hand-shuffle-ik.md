# The driver's arms are two-bone IK to hands that shuffle round the rim as a function of the steering angle alone

- Status: accepted
- Code: `tools/drive/src/arms.rs` (`pose`, `hand`, `grip`, `REGRIP_STEP`, `REACH_UP`, `REGRIP_BLEND`, `MAX_REACH`, `ELBOW_DOWN`)

## Context

The cockpit view shows the driver's arms and gloves on the steering wheel, from the shoulders on the torso (`car_model::DRIVER`) to the rim, hands at a quarter to three. The wheel turns through 200 deg of lock either way, more than hands can follow without letting go, and replays and posed screenshots must show what the driving did. Rendering only.

## Decision

- Each arm is two bones of fixed length (shoulder to elbow 0.30 m, elbow to the middle of the grip 0.33 m) solved by two-bone inverse kinematics (law of cosines for the angle at the shoulder), the elbow bending out and down (`ELBOW_DOWN` 0.6 rad below the horizontal), rising only as far as it must to clear the cockpit's side. The grip is at most `MAX_REACH` (0.99) of the two bones' length from the shoulder; out of reach, the shoulder comes forward to it, as a driver's does, by at most a few centimetres.
- The hands shuffle (push-pull): each holds the rim while it stays in its own stretch of it, on its own side of the wheel, from `REACH_UP` (60 deg) above a quarter to three to `REGRIP_STEP - REACH_UP` below it, and past either end takes hold again `REGRIP_STEP` (100 deg) further back round the rim, sliding there over `REGRIP_BLEND` (0.12 rad) of the wheel's turn centred on the angle where it lets go. A hand that has just taken hold is then at least 30 deg from the top, clear of the dash.
- Where each hand is follows from the steering-wheel angle alone, with no state: a replay or a posed shot shows what the driving did, and since a sliding hand stays on the rim, a wheel held still at any angle (even mid-slide) has both hands on it.
- The right hand is the left mirrored (the right at angle a is the left at -a). The two hands take hold again at different angles, so one always holds on and the arms never cross.

## Consequences

The hands' positions are not a record of what a real driver did, only a plausible one for each angle. The tests hold the sight lines: the road over the cowl, every shift light and the whole dash stay visible past the arms up to a sixth of a turn.
