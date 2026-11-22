# The validation manoeuvres stand in for driver, ABS and standard tests the sim cannot run as published

- Status: accepted
- Code: `crates/vehicle/src/validation.rs` (`launched_acceleration`, `on_centre`, `swa_for_03g`, `sine_with_dwell`, `SineWithDwell`, `FadeTest::standard`, `TRANSVERSE_SHAFTS`, `layout_variant`)
- Issues: APE-75, APE-188, APE-218, APE-264

## Context

Published figures come from tests made by drivers, with ABS, or to a
standard's procedure. The headless manoeuvres must measure the same thing
the same way every time.

## Decision

- **Launched 0-100 km/h.** The throttle is held where the driven tires are
  near their peak slip, as a driver or traction control does: full while
  the fastest driven wheel slips less than 12 % (plus 0.5 m/s at walking
  pace, where a slip ratio means little), closing by 4 per unit of slip
  past it (shut at 37 %).
- **On-centre feel.** A slow ramp steer (2 deg/s at the steering wheel) at
  100 km/h, the speed held, to 0.1 g: the torque's build-up about the
  straight ahead, a quasi-static stand-in for the ISO 13674-1 weave.
- **Sine with dwell (APE-264).** FMVSS 126's test: from 80 km/h, coasting,
  a 0.7 Hz sine of the steering wheel to the left, held 0.5 s at its
  second peak. Its unit amplitude is the steering-wheel angle that gives
  0.3 g at 80 km/h on a slowly increasing steer (13.5 deg/s, FMVSS 126's),
  the speed held. FMVSS 126's limits: the yaw rate 1.00 s and 1.75 s after
  the steering ends at most 35 % and 20 % of its peak after the reversal;
  the lateral displacement 1.07 s after the steering begins at least
  1.83 m for a car this heavy.
- **Fade test (APE-188).** From 80 % of the car's top speed on the
  limiter, with the pedal where the brakes give 1 g of torque at their
  window's friction (`m g r / max_torque`: below the tires' limit, so no
  wheel locks and the stop is the brakes'), 5 s at that speed between
  stops (far less cooling than a lap gives), 20 stops.
- **Front-drive and AWD variants (APE-218).** A driven front runs on a
  transverse engine's unequal half-shafts with the differential to the
  left, APE-75's lengths: 0.40 m left, 0.70 m right.

## Consequences

The bands these are judged against are in docs/VALIDATION.md. A change to
a method moves its measured value without any change to the car.
