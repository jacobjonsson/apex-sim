# The driver's arms are two-bone IK to hands that shuffle round a round rim, or hold a wheel's grips, as a function of the steering angle alone

- Status: accepted
- Code: `tools/drive/src/arms.rs` (`pose`, `on_rim`, `hand`, `grip`, `REGRIP_STEP`, `REACH_UP`, `REGRIP_BLEND`, `MAX_REACH`, `ELBOW_DOWN`), `tools/drive/src/body.rs` (`Hold`, `[cockpit] grips_deg`)
- Issues: APE-518

## Context

The cockpit view shows the driver's arms and gloves on the steering wheel, from the shoulders on the torso (`car_model::DRIVER`) to the rim, hands at a quarter to three. The wheel turns through 200 deg of lock either way, more than hands can follow without letting go, and replays and posed screenshots must show what the driving did. Rendering only.

## Decision

- Each arm is two bones of fixed length (shoulder to elbow 0.30 m, elbow to the middle of the grip 0.33 m) solved by two-bone inverse kinematics (law of cosines for the angle at the shoulder), the elbow bending out and down (`ELBOW_DOWN` 0.6 rad below the horizontal), rising only as far as it must to clear the cockpit's side. The grip is at most `MAX_REACH` (0.99) of the two bones' length from the shoulder; out of reach, the shoulder comes forward to it, as a driver's does, by at most a few centimetres.
- The hands shuffle (push-pull): each holds the rim while it stays in its own stretch of it, on its own side of the wheel, from `REACH_UP` (60 deg) above a quarter to three to `REGRIP_STEP - REACH_UP` below it, and past either end takes hold again `REGRIP_STEP` (100 deg) further back round the rim, sliding there over `REGRIP_BLEND` (0.12 rad) of the wheel's turn centred on the angle where it lets go. A hand that has just taken hold is then at least 30 deg from the top, clear of the dash.
- Where each hand is follows from the steering-wheel angle alone, with no state: a replay or a posed shot shows what the driving did, and since a sliding hand stays on the rim, a wheel held still at any angle (even mid-slide) has both hands on it.
- **What the hands hold is the cockpit kit's, in the body file** (APE-518). A round rim that is all grip (the FF1600's `dash` kit; no `grips_deg`) takes the shuffle above. A wheel with grips (the F4's `display` kit: `[cockpit] grips_deg = [48, 132]`, each grip's ends in degrees off the rim's top) has its grips drawn from those numbers, and each hand holds the middle of its grip at every steering angle and never lets go, turning with the wheel: a driver of such a wheel keeps hold of the grips through a hairpin and crosses the arms past half a turn, since there is nothing else to hold. The kit and the hold are checked together when the body is read: the dash kit refuses grips, the display kit needs them. So the hands are wherever the drawn wheel has its grips, whichever wheel it is.
- The right hand is the left mirrored (the right at angle a is the left at -a). The two hands take hold again at different angles, so one always holds on and the arms never cross.

## Consequences

The hands' positions are not a record of what a real driver did, only a plausible one for each angle. The tests hold the sight lines: the road over the cowl, every shift light and the whole dash stay visible past the arms up to a sixth of a turn.

On a wheel with grips the arms cross past about 150 deg of lock; the tests hold them clear of the helmet and the cockpit's sides to 270 deg either way, but not clear of each other. A wheel with grips at other places (a butterfly wheel, grips off the rim's circle) needs the grips' path as data, not only an arc of the rim.
