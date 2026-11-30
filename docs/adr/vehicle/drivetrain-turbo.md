# A turbo is one lumped boost state that lags an exhaust-flow target, capped by the wastegate at the torque curve's full boost

- Status: accepted
- Code: `crates/vehicle/src/drivetrain.rs` (`TurboParams`, `TurboState`, `TurboParams::step`, `TurboParams::torque_share`, `MIN_EXHAUST_FLOW`, `Drivetrain::step` indicated torque and firing intake, `Drivetrain::turbo`, `DrivetrainOutput::boost`, `wastegate`)
- Issues: APE-510

## Context

A turbocharged engine reaches its torque curve only once the turbine has
spun the compressor up: a few tenths of a second after the throttle opens
at mid revs, longer just above the speed where the exhaust starts to make
boost, and not at all below it. A wastegate then bypasses exhaust to hold
the boost the engine is set up for. The F4 (a 1.4-1.6 l turbo four) needs
this lag; the FF1600 has no turbo and must stay bit-identical. The step
runs at 1 kHz, so the model must be a few multiplications and one
exponential, with no allocation, and its state plain data.

A turbine-and-compressor map model (shaft speed, compressor map, turbine
map, manifold volumes) needs maps nobody publishes for a made-up class
engine, and its time scales (manifold filling, ~10 ms) are below what the
driver feels. One lumped state carries what the driver feels: how much of
the full-boost torque is there, and how fast it comes.

## Decision

`[engine.turbo]` (optional) holds five numbers; the engine's
`torque_curve` stays the curve at full boost (the dyno's, wastegate
holding).

**Torque.** The boost state `b` runs 0 (none) .. 1 (full boost). The
engine makes

```text
indicated = throttle * (curve(rpm) * share(b) + friction)
share(b)  = na_share + (1 - na_share) * b
```

`na_share` is the full-boost brake torque's share made with no boost at
all (atmospheric intake through a turbo engine's low compression ratio
and the compressor's restriction; ~1 / pressure ratio, 0.5-0.6 for 0.8-1
bar of boost, est). The torque reads the boost at the start of the step;
the boost then steps on.

**Target.** The turbine's drive is the exhaust flow, relative to that at
`full_boost_rpm` at full load:

```text
flow   = rpm / full_boost_rpm * throttle * share(b)
e0     = na_share * threshold_rpm / full_boost_rpm
target = clamp((flow - e0) / (1 - e0), 0, 1)
```

So at full throttle the exhaust makes no boost below `threshold_rpm`
(where `flow` = `e0` with `b` = 0) and just reaches full boost at
`full_boost_rpm`; part throttle needs more revs for the same boost. The
flow grows with the boost it makes (`share(b)`): the spool-up feeds on
itself, the "kick" of a turbo coming on. Above 1 the wastegate caps the
target at full boost; its state is the exhaust share it bypasses,
`wastegate = 1 - 1 / flow` (0 when shut), what the turbine would have had
over what holds full boost.

**Lag.** The boost follows the target as a first-order lag, stepped
exactly (`b += (target - b) (1 - exp(-dt / tau))`, one `exp_m1` per step):

```text
rising:  tau = spool_time / max(flow, MIN_EXHAUST_FLOW)
falling: tau = decay_time
```

The turbine accelerates on the exhaust's energy, so the rise is faster
with more flow (more revs, more load); `spool_time` is the time constant
at `full_boost_rpm` at full load. On a lift or a cut the throttle shuts,
the target falls to 0 and the shaft spins down on its own inertia and
bearing drag (`decay_time`), so a quick lift and re-apply keeps most of
the boost. `MIN_EXHAUST_FLOW` = 0.05 bounds the rise's time constant at
idle (20 `spool_time`).

**Firing pulses.** With `[engine.compression]` the cylinders' intake
pressure at full throttle is `1 bar + (intake_pressure - 1 bar) * b`
(`CompressionParams::intake`), so the pulses and the peak cylinder
pressure grow with the boost; `intake_pressure` is the full boost's
absolute pressure. Without a turbo the share stays the curve's torque
over its peak, as before (drivetrain-firing-pulses.md).

**State and digest.** `TurboState { boost, wastegate }` is `Copy` in the
`Drivetrain`; `Drivetrain::turbo()` and `DrivetrainOutput::{boost,
wastegate}` give it to the engine sound (APE-512) and the telemetry
(`boost`, `wastegate`, share 0..1, in `session.csv`). A car without the
section prints its digest text without `turbo` (car-state-digest.md), and
its step takes the old path: the FF1600 is bit-identical.

**For the F4** (spec sheet: 1.4-1.6 l turbo four, ~240 N m from 3000 to
5000 rpm; est, no source): `na_share = 0.55`, `threshold_rpm = 2400`,
`full_boost_rpm = 3000`, `spool_time = 0.18`, `decay_time = 0.8`. At
full throttle from no boost that gives 90 % of full boost in 0.44 s at
4000 rpm, 0.64 s at 3500, 0.26 s at 6000, ~0.1 boost held at 2500 rpm
and none below 2400 (`turbo_boost_lags_a_throttle_step_less_at_higher_rpm`
checks these); with `[engine.compression]`, `intake_pressure` ~1.8-2.0
bar for a 0.55 share.

## Consequences

- One state: no compressor surge, blow-off or overboost overshoot, and no
  boost before the throttle on a closed plate (the boost is the shaft's,
  the throttle scales the torque after it). Anti-lag and boost by gear
  would be extra rules on the target.
- `full_throttle_torque` and everything planned from it (the robot's
  shift points, the power figures) still read the full-boost curve: the
  robot does not anticipate the lag.
- The ambient air does not change the boost or the full-boost torque.
