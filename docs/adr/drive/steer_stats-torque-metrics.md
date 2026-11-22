# drive lap judges the rim torque faded in as the FFB thread does, and counts a 5 N m change in 10 ms as a spike

- Status: accepted
- Code: `tools/drive/src/app/steer_stats.rs` (`SteeringWatch`, `WINDOW`, `SPIKE_STEP_NM`)
- Issues: APE-371

## Context

`drive lap` gives the FF1600's force-feedback baseline without a device. The FFB thread's gain, soft lock and column feel are device-side and not in a headless lap; what the wheel gets from the car is the physics' rim torque at 1 kHz (`CarOutput::steering_torque`, N m).

## Decision

- The signal is the rim torque, faded in over the FFB thread's ramp-in after the session starts as the thread does (`FfbConfig::ramp_in`, 0.5 s). A device never gets the step from nothing to the car's settled torque as it drops onto the grid (8.3 N m in 10 ms without it), so the lap's numbers must not either.
- Per lap: the peak, 99th percentile and mean of |T|; the slew rate |dT/dt| between steps, its peak and 99th percentile; the largest change of T over any 10 ms (`WINDOW` = 10 steps); and the spikes. The same again over only the steps a front wheel's contact patch is on a kerb, so a kerb strike can be told from a fault.
- A spike is a 10 ms change rising past `SPIKE_STEP_NM` = 5.0 N m: half the FF1600's steady ramp-steer peak (9.6 N m, chassis-rig), a step a driver's hands feel as a knock rather than a load building up.
- The signal runs on across laps: the slew and the 10 ms window at a lap's start look back into the last.

## Consequences

The spike threshold is tied to the FF1600's ramp-steer peak; a car with a much heavier or lighter wheel would want it scaled.
