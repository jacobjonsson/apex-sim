# A stuck clutch holds to its sticking capacity, and a slipping one passes its sliding capacity at its slip speed

- Status: accepted
- Code: `crates/vehicle/src/drivetrain.rs` (`ClutchFrictionParams`, `ClutchParams::friction_ratio`, `Drivetrain::step`, `STUCK_SLIP`)
- Issues: APE-465

## Context

Before APE-465 the clutch had one friction level: the lock torque (the
torque that brings the slip to zero by the step's end) clamped to one
capacity. A lining grips more stuck than sliding, which gives the bite
felt as it locks. Its sliding friction also changes with slip speed: when
it falls as the slip speed rises, the clutch adds negative damping to the
driveline and a slow, slipped launch judders.

## Decision

`[clutch.friction]` gives `static_ratio` and `sliding_by_slip_rpm`
(ratio against |slip| in rpm, interpolated, held at the ends). Both scale
the clamp `max_torque x fade x engagement x ramp`:

```text
  slide = clamp x sliding(|slip at the step's start|)
  hold  = clamp x (static_ratio if stuck, else sliding(...))
  T     = lock            if |lock| <= hold
          slide x sign(lock) otherwise
```

- **Stuck** is the state the step ends in: |slip| under `STUCK_SLIP`
  (1e-3 rad/s). The lock solve brings a held clutch's slip to ~1e-6 rad/s;
  a sliding one passes through that band only at a real zero crossing.
- **Break-away passes the sliding torque, not the sticking one.** The
  sticking capacity only decides whether the clutch lets go. Passing it for
  the break-away step would put a one-step spike in the driveline whose
  impulse grows with the step (2.8 ms at 360 Hz against 1 ms at 1 kHz).
- The slip speed is the one at the step's start (explicit). A falling curve
  then feeds energy into the clutch-side mode as a real lining does, and
  the tests find it at the mode's frequency at both step sizes.
- Without `[clutch.friction]` hold = slide = clamp, which is the clamp as
  before, bit for bit.

**Measured** (unit tests, flat curve, sticking 1.2): a stuck clutch held
to 1.2x the sliding capacity before it let go and slid at exactly the
sliding one. It broke away within one 360 Hz step at 1 kHz and 360 Hz. It
then stick-slips on a rising load, as a spring and block do. With a
sliding curve falling 1.0 -> 0.7 over 0-300 rpm, on a speed-held engine
and a slowly closing slip, the shaft torque judders at 22.9 Hz (1 kHz)
and 22.5 Hz (360 Hz), against the 23.7 Hz clutch-side mode
(sqrt(k (1/(I_driveline + g^2 I_input) + 1/(2 I_wheel))) / 2 pi). The
flat curve slides to lock-up with under 0.01 N m rms over the same slip.

**FF1600** (`est`): `static_ratio` 1.15 (organic facing, ~0.40 static
against ~0.35 sliding) and a flat sliding curve (a healthy facing does
not judder). It holds the flat upshifts' kick up to ~308 N m where the
clutch slipped at 280 before, and locks the automatic launch a little
sooner. Default lap 120.149 -> 120.150 s, kerb line 119.572 -> 119.670 s
(+0.097 s, all in sector 2, every lap); 0-100 km/h unchanged.

## Consequences

- The clutch-side mode needs about 15 steps a period at 360 Hz; a stiffer
  driveline (a higher mode) would judder at a frequency the step size
  starts to move.
- The sliding friction does not yet depend on temperature beyond the fade
  factor, which scales both levels alike (vehicle/drivetrain-clutch-heat.md).
- The FF1600's static ratio and curve are estimates; a measured facing's
  curve goes straight into the car file.
