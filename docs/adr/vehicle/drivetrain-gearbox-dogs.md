# Dog engagements are plastic impacts that bounce or ratchet above an energy limit, and flat shifts go through the closed clutch

- Status: accepted
- Code: `crates/vehicle/src/drivetrain.rs` (`Drivetrain::engage_dogs`, `Drivetrain::can_engage`, `Drivetrain::shift_up`, `Drivetrain::set_lever`, `GearboxParams`, `BarrelParams`, `ShiftMode`, `DOG_MATCH_RPM`, `SEQUENTIAL_LOCKOUT_SPEED`), `tools/drive/src/app/config.rs` (`shifter_for_car`), `tools/drive/src/cockpit.rs` (`ShiftControls`)
- Issues: APE-230, APE-247, APE-503

## Context

A dog box (FF1600 Hewland, no synchromesh) engages only with the speeds
across the dogs matched or the clutch free. A sequential box with a shift
barrel flat shifts with the clutch closed. Mismatched engagements must kick
the driveline as real ones do, and a too-hard one must not silently go in.

## Decision

**Gear selection.** Gears are `i32`: -1 reverse, 0 neutral, 1.. forward.

- Sequential: R, N, 1, 2, ... with an ignition cut on upshifts and a
  throttle blip on downshifts, `gearbox.shift_time` in neutral. With a
  barrel it flat shifts: the clutch stays closed, the cut or blip unloads
  the dogs, and the barrel pushes the new gear's dogs at their faces after
  `shift_time`; the clutch takes up whatever speed the engine still has to
  lose or gain, slipping at its capacity if it must. A barrel downshift's
  blip is rev-matched (an auto-blipper: full throttle until ~200 rpm short
  of the lower gear's speed) and the barrel waits up to `blip_wait` for it;
  without a barrel the blip is half throttle. Without a barrel the box opens
  the clutch at each engagement and ramps it back in over `engage_time` (an
  aided mode). Down from first and into reverse only when nearly stopped.
  One shift at a time, not until the last has fully bitten.
- H-pattern: the lever position each step. Leaving a slot pulls the gear
  out. The new gear goes in only if the clutch is disengaged or the speeds
  across the dogs already match (within `DOG_MATCH_RPM`); until then it
  grinds in neutral. Reverse (a sliding idler) only goes in nearly stopped.
- Which one the driver gets is the car's (APE-503): `gearbox.shift` is
  `"sequential"` (paddles and arrows only; the rig's calibrated `[shifter]`
  is ignored and the cockpit draws paddles on the wheel, not a lever; it
  needs a `[gearbox.barrel]`, since a paddle-shift box flat shifts),
  `"h-pattern"` (the shifter; without one the paddles stand in, as they
  must for the robot, which only shifts sequentially) or `"either"` (the
  default and the FF1600's: the shifter when one is calibrated, else the
  paddles). The choice is made once when a session starts
  (`config::shifter_for_car`), so the physics has no mode of its own: a
  lever set each step is the H-pattern, no lever is the sequential box.

**Engagement.** When the dogs go in, the input shaft is snapped to the new
gear's speed by an exact momentum exchange with the gear node:

```text
  wg' = (Ig wg + G Ii wi) / (Ig + G^2 Ii)
  E   = mu (wi - G wg)^2 / 2,   mu = Ii Ig / (Ig + G^2 Ii)
```

a plastic impact losing `E` (the two inertias in series at the input
shaft). Above what the dog faces can take (`dog_bounce_energy`) the dogs
bounce out: they pass only the impulse of an engagement at the limit,
`sqrt(2 mu E_max)`, the box is back in neutral and the lever knocked out of
its slot until it leaves and comes back. Through a barrel the limit is
`barrel.ratchet_energy`: the dogs ratchet over the faces with the impulse
at the limit and the barrel's spring pushes them at the next faces on the
next step, the cut or blip held on, so a sequential shift never ends in
neutral. With the clutch pressed the input shaft keeps its own speed
(spinning down on its drag): a blip does nothing for the dogs then.

**Flat upshift peak** (APE-247). The shaft torque peak is physical, set by
the clutch. The cut only unloads the dogs: on its friction alone the engine
loses ~130 rpm in a 50 ms cut, not the ~1900 rpm down to the new gear. The
rest comes off through the closed clutch slipping at its capacity, so the
driveline takes `max_torque G` at once, plus the input side's momentum
shared with the light gear node by the dogs' impact. The FF1600's 1 -> 2
peaks at ~1.45x `max_torque G eta` (2446 N m against 1680); it scales with
`max_torque`, and a longer cut barely moves it. Holding the cut until the
revs match would take ~0.7 s, so real flat shifts don't do it either: cuts
run ~60-80 ms.

## Consequences

- Coarser steps damp the ~30 Hz ring and read a lower peak (360 Hz:
  2182 N m; 1 kHz is within ~6 % of the converged 4 kHz value, 2603 N m).
- Without a barrel the sequential shifts always go in (`dog_energy` still
  reports what they take).
