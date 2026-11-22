# A contact's kick on a front wheel joins the kingpin moments, its rim torque capped

- Status: accepted
- Code: `crates/vehicle/src/car.rs` (`Car::set_kingpin_kick`, `CarOutput::kick_torque`)
- Issues: APE-30, APE-275, APE-277

## Context

A front wheel hitting a barrier must reach the steering wheel, but a big
hit must not spin a direct-drive wheel hard.

## Decision

Moments from outside the tires about the front kingpins (FL and FR, ISO:
positive turns the wheel left) are set for the next step and used once.
They join the tires' kingpin moments, so the rack's torque, the power
steering and the steering's compliance all answer them in the same step.
Their torque at the rim (through each wheel's gear) is held to `max_rim`
[N m], both scaled together; what reaches the rim is
`CarOutput::kick_torque`. With power steering the rim never carries more
than the rack's unassisted torque (kick included) nor torque against it.

## Consequences

- No kick leaves the step bit for bit as without.
- The cap is a safety limit for the wheel, not a physical property.
