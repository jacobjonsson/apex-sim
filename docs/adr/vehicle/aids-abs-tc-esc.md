# Driver aids are a sampled control unit and a rate-limited hydraulic modulator, not ideal slip controllers

- Status: accepted
- Code: `crates/vehicle/src/aids.rs` (`AidsParams::step`, `abs_sample`, `AbsParams`, `TractionParams`, `StabilityParams`, `REFERENCE_MARGIN_G`, `SENSOR_FILTER`, `STALL_GUARD`)
- Issues: APE-264, APE-399

## Context

A road car's ABS, traction control (ASR) and stability control (ESC) are a
control unit sampling its sensors at a fixed rate and a hydraulic modulator
with valves and a pump that can only move the pressure so fast. The wheels
cycle round the tire's peak, as a real system's do. No maker publishes its
thresholds.

## Decision

**The hydraulic unit (`[brakes.abs]`).** Between the master cylinder and
each caliper an inlet valve (normally open) and an outlet valve (normally
closed, to a low-pressure accumulator the return pump empties). At rest the
wheel has the driver's pressure. The controller can

- hold: close the inlet, the wheel keeps its pressure;
- dump: open the outlet, the pressure falls at `dump_bar_per_s`;
- build: open the inlet again, the pressure rises towards the driver's at
  `build_bar_per_s`, in pulses (`step_ms`: open, then held) once a wheel has
  been under control: the stepped rebuild of the Bosch cycle, which keeps
  the pressure near the lock point for longer.

With ESC or traction control braking a wheel on its own (no pedal) the
return pump and the switching valves build the pressure, at
`pump_bar_per_s`. Pressures are carried as a share of the axle's line
pressure at full pedal (`BrakeParams::line_pressure`), which is what the
brake torque scales with, so the unit needs the hardware form of
`[brakes]`.

**ABS control cycle**, per wheel, after the Bosch Automotive Handbook's
description of the cycle on a high-friction surface (a threshold `-a` on
the wheel's circumferential deceleration and `lambda1` on its slip):

```text
  follow (driver's pressure) --wheel decel past -a--> hold
  follow, hold or build --slip past lambda1--> dump
  hold --decel gone--> build
  dump --decel back under -a--> recover (hold while the wheel spins up)
  recover --slip back under lambda1--> stepped build
  stepped build --decel past -a--> hold
  stepped build --pressure back at the driver's--> follow
```

Two departures from the handbook's cycle, both measured on the Golf:

- Only the slip dumps: a deceleration past `-a` alone holds. As the
  pressure steps up the tire's force builds over its relaxation length, and
  until it has the wheel decelerates at several g; dumping on that (as the
  handbook's cycle does after its first) dumped every step.
- The rebuild starts once the wheel is back under `lambda1`, not when its
  acceleration has fallen below a `+a`: waiting let the wheel run up to ~2 %
  slip each cycle, 1 m longer from 100 km/h.

**Yaw moment build-up delay** (`yaw_moment_bar_per_s`, the handbook's
GMA): from the first dump on a front wheel in a stop, the front wheel with
the higher pressure is held to the other's plus an allowance that grows at
that rate. On a split-friction road the low side's wheel is dumped first
and deepest, so the yaw moment of the unequal braking builds slowly enough
for a driver to steer against it; on an even road the two fronts cycle
together and it hardly bites.

**Reference speed.** The slip is against a reference speed the unit builds
from the wheel speeds (no ground-speed sensor): the fastest wheel, moving
no faster than the ESC sensor cluster's longitudinal accelerometer reads
plus `REFERENCE_MARGIN_G` (0.1 g [est]: the sensor's error and the slope it
cannot tell from braking), not rising at all while the brakes are on (a
wheel spinning up past the car as it recovers, or ringing through the
driveline, would lift it), and never falling faster than
`reference_decel_g`. A wheel slips when it is `slip_threshold` of the
reference plus `slip_speed` slower: at walking pace a slip ratio means
little, and the wheels' speeds ring through the driveline. The wheel speeds
are each wheel's spin times its tire's rolling radius at the static load
(the sensors' calibration). The rear wheels are controlled together on the
lower of the two ("select low"), which keeps the rear stable on a
split-friction road. Below `min_speed_kmh` the ABS lets the wheels lock.
The wheel-speed signals pass a first-order filter first, `SENSOR_FILTER`
= 15 ms [est]: the ECU's input filtering, which keeps a tire's carcass
ringing against its rim (strongest at walking pace) out of the reference
and the slip.

**Traction control (`[traction_control]`).** The driven wheels' slip
against the undriven ones' speed (all-wheel drive: the slowest wheel), with
`slip_speed` added at walking pace. Past `target_slip` the engine's torque
is cut (`cut_gain`, ignition retard and the throttle: what the engine may
give is capped), and it comes back at `recover_per_s` below it; the cap
reaches the engine through `response_ms`. Below `STALL_GUARD` (1.5 [est])
times the idle speed the engine has all it asks for: the engine's
controller does not cut torque the engine needs to keep running. With
`brake_gain` a driven wheel spinning faster than the other on its axle is
braked by the pump (the "electronic differential lock") below
`brake_max_kmh`.

**Stability control (`[stability_control]`).** A linear bicycle model gives
the yaw rate the driver asks for,

```text
  r_ref = v delta / (L + K v^2),   |r_ref| <= a_max / v
```

with `delta` the steering wheel over the ratio, `K` the car's understeer
gradient and `a_max` its grip (`max_lateral_g`), lagged by
`reference_lag_ms`: the car's own yaw response, so a car turning in as fast
as it can is not taken for one that understeers. Past a deadband, more yaw
than that (oversteer) brakes the outside front wheel, less (understeer) the
inside rear, each in proportion to the error and through the pump. With the
driver braking, oversteer also takes pressure off the inside wheels, down
to the outside ones' less the same share: on a split-friction stop that is
what holds the car straight.

## Consequences

- Every number in the tables is an estimate ([est] in the car files). They
  are set so the wheels cycle at the 4-10 Hz the handbook gives for ABS on
  a dry road.
- The tables are read-only on the car's model (APE-399); the state they
  step is an `AidsState` the car keeps.
