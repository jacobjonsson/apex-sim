# Manoeuvre suite (APE-337)

```bash
cargo run --release -p apex-chassis-rig -- manoeuvres [CAR] [OUT_DIR] [--summary FILE]
```

This runs the car through a fixed set of vehicle-dynamics manoeuvres,
headless at 1 kHz, and judges each result against a band with a stated
basis and source. It takes about 3 s with the release build. It writes:

- `report.md`: the table (metric, value, band, basis, source) and the plots
- one SVG plot per manoeuvre (`steady_state`, `load_transfer`, `step_steer`,
  `sweep_gain`, `sweep_phase`, `braking`, `acceleration`, `tire_lateral`,
  `tire_longitudinal`), with the bands drawn in grey
- the traces as CSV (`steady_state`, `step_steer`, `braking`,
  `acceleration`, `sweep`, `tire_lateral`, `tire_longitudinal`)

The default output folder is `out/chassis-rig/manoeuvres/`. The run exits
non-zero when a banded metric is out of its band. `--summary FILE` writes
every metric as `manoeuvres.<key>` in the rig summary JSON
(`apex_core::rig_summary`), a banded one with its band, basis and source.

The FF1600 reference envelope runs the suite as its `manoeuvres` case
(`cargo xtask envelope --only manoeuvres`, APE-467): a metric out of its
band fails, and any metric that moves from the reference, banded or not,
needs review. The band file is one of the envelope's frozen inputs.

The measurements live in `crates/vehicle/src/manoeuvre.rs`;
`chassis-rig` only prints and plots them. `cargo test -p apex-vehicle
manoeuvre` runs the suite twice. It fails if the two runs differ in any
bit, if any metric is not finite, or if the FF1600 leaves a band.

## Bands

Bands live in `data/targets/manoeuvres/<car>.toml`. For the FF1600 that is
`data/targets/manoeuvres/ff1600.toml`, which is governed: a change needs
review (`data/verify/references.toml`). Each band has a `basis` from
the provenance kinds (reg, pub, inf, est, feel) and a one-line `source`.
The bands come from three places:

- **The band file itself.** Physics identities are tagged `inf`, so a
  miss there points at the model or the measurement. Estimates are tagged
  `est`. Their reasoning was written down before the suite first ran,
  and they were not tuned to the car.
- **`from_validation`.** These keys reuse a validation target
  (`data/targets/validation/<car>.toml`, docs/VALIDATION.md) as it stands, so the band lives
  in one place.
- **The tire files' `[targets]`.** Peak μ is judged at the target load
  nearest the static corner load, as value ± tolerance.

A metric with no band is still printed and written, but not judged.
No measured manoeuvre data for a real FF1600 has been found, so apart
from the `inf` identities the bands are estimates (see "What would close
the gap").

## Conventions

These follow docs/CONVENTIONS.md: the car frame is x forward, y left,
z up. Positive steering-wheel angle turns left, so yaw rate and lateral
acceleration are positive in a left turn. All tests turn left.

- Lateral acceleration `ay` and longitudinal `ax` are the body's
  acceleration (`CarOutput::acceleration`) in g.
- Roll is the angle of the body's y axis above the ground plane. It is
  positive when the left side rises, which is the body rolling out of a
  left turn. Pitch is the angle of the x axis above the ground plane,
  positive nose up. Both are taken relative to the start of the run.
- Sideslip is the CG's `atan2(vy, vx)`. In a left turn it is negative:
  the nose points inside the path.
- Road-wheel angle is the rack's angle (`SteeringParams::rack_angle_deg`)
  over the on-centre ratio, as in the validation's understeer gradient.
- Load transfer of an axle is `(Fz outer - Fz inner) / 2`, using the
  tire normal loads.
- Phase lag is positive when the response trails the steering wheel.

## Manoeuvres

All transient tests run at **80 km/h** (`TEST_SPEED`, ISO 7401's usual
speed). Speed is held by a PI loop on throttle and brake, after straight
running until the speed has settled: at least 1 s, then until it is within
0.01 m/s of 80 km/h and changing by less than 0.01 m/s^2 (at most 30 s).
A 1 s settle left a turbo car still gaining speed as its boost built
(APE-519): the F4's yaw rate crept up with the speed for the whole step,
so its peak read 3.3 s.

| Manoeuvre | Set-up | Metrics |
|---|---|---|
| Steady-state cornering (ISO 4138, constant speed) | Steering-wheel ramp at 4 deg/s from straight until the lateral acceleration falls 10 % from its best or the car slides at more than 3 m/s, held at 80 km/h. Gradients are least-squares slopes over 0.1-0.4 g | max lateral g; understeer gradient (road-wheel angle less the kinematic `L ay / v^2`); steering-wheel gradient; CG sideslip gradient; roll gradient |
| Lateral load transfer | From the same run, each axle's transfer against `ay` over 0.1-1.0 g (slopes) | total `(dFf tf + dFr tr) / (m h)` against Newton's 1; front share (LLTD), and that share less the static front weight |
| Step steer (ISO 7401) | Steering-wheel ramp at 400 deg/s to the angle that gives 0.4 g steady (read off the steady-state run), held for 3.5 s | yaw-rate response time and peak time, both from 50 % of the steering input; yaw overshoot; lateral-acceleration response time; steady yaw gain |
| Frequency response (stepped sine) | A sine on the steering wheel with the step's amplitude, at 14 frequencies from 0.2 to 4 Hz (`SWEEP_HZ`). Each frequency is a separate run: settle for 2 periods (at least 2 s), then fit gain and phase over at least 3 whole periods (at least 3 s) by correlation with sin and cos | yaw gain at 0.2 Hz; yaw gain peak over the 0.2 Hz gain, and its frequency; yaw and lateral phase lag at 1 Hz; lateral -3 dB bandwidth |
| Braking | 100-0 km/h at the best constant pedal (`validation::threshold_braking`: the shortest stop over pedal 0.30-1.00). The trace is that pedal from 100 km/h | stopping distance; mean deceleration 90-20 km/h; front load gain over 90-30 km/h against `m ax h / L` (ratio of the means); nose-down pitch per g |
| Acceleration | Full throttle from rest, upshift 300 rpm short of the limiter (`validation::upshift_rpm`: 6500 rpm on the FF1600), to 100 km/h | 0-100 km/h (`validation::acceleration`); rear load gain against `m ax h / L` (ratio of the means, while accelerating faster than 0.05 g after 0.3 s); nose-up pitch per g |
| Tire slip curves | The car's brush tires in steady state (`Brush::steady_state`) at each tire file's target load: Fy/Fz over 0-15 deg of slip angle, Fx/Fz over -40 to +40 % slip ratio | peak μy and μx per axle (`targets::brush_peak`) |

The longitudinal transfers take each axle's downforce out of its
measured tire load at every sample (APE-514), against the loads at
sample 0: at rest for the run, and for the stop one step after the car
is set to 100 km/h from rest, before the suspension has taken up the
downforce. With aero the identity then holds as without (F4: braking
0.967, traction 1.031; before, 1.044 and 1.261).

The step and sweep use a stepped sine rather than one continuous chirp.
Each frequency runs to a steady state of its own, so a gain or phase
does not depend on the sweep rate.

## FF1600 results (2026-11-25)

`chassis-rig manoeuvres`, `cars/ff1600_placeholder.toml`. Step and sweep
amplitude: 10.6 deg at the wheel. Threshold braking pedal: 0.85.

| Metric | Value | Band [basis] |
|---|---|---|
| max steady lateral | 1.311 g | 1.2-1.5 [est, validation] |
| understeer gradient (0.1-0.4 g) | +0.458 deg/g | 0-1.5 [est, validation] |
| steering-wheel gradient | 25.9 deg/g | - |
| CG sideslip gradient | -0.585 deg/g | - |
| roll gradient | 0.805 deg/g | 0.5-2.0 [est] |
| lateral load transfer / m ay h | 0.999 | 0.95-1.05 [inf] |
| front share of lateral load transfer (LLTD) | 48.3 % (static front weight + 8.3 points) | +0 to +12 points [est] |
| braking load transfer / m ax h / L | 0.977 | 0.95-1.05 [inf] |
| braking pitch, nose down | 0.191 deg/g | - |
| 100-0 km/h, best constant pedal | 27.5 m | 26-36 m [est, validation] |
| mean decel 90-20 km/h | 1.44 g | 1.1-1.55 [est, validation] |
| traction load transfer / m ax h / L | 1.024 | 0.95-1.05 [inf] |
| acceleration pitch, nose up | 0.284 deg/g | - |
| 0-100 km/h | 5.24 s | 4.8-6.5 s [pub, validation] |
| step: yaw response time | 60 ms | 30-150 ms [est] |
| step: yaw peak time | 111 ms | 60-300 ms [est] |
| step: yaw overshoot | 5.9 % | 0-30 % [est] |
| step: lateral response time | 131 ms | 40-250 ms [est] |
| steady yaw gain | 0.963 (deg/s)/deg | - |
| yaw gain peak / 0.2 Hz gain | 1.046, at 2.5 Hz | 1.0-1.5 [est] |
| yaw phase lag at 1 Hz | 9.9 deg | 0-45 deg [est] |
| lateral phase lag at 1 Hz | 18.2 deg | 0-60 deg [est] |
| lateral -3 dB bandwidth | 2.57 Hz | - |
| tire peak μy front / rear (750 / 1000 N) | 1.566 / 1.571 | tire targets ± 0.04 [est] |
| tire peak μx front / rear (750 / 1000 N) | 1.612 / 1.614 | tire targets ± 0.04 [est] |

Where these differ from docs/VALIDATION.md, it is because the tests
differ. The validation's step steer is a 3 deg road-wheel step at
90 km/h, timed from the step (overshoot 12.6 %). This one is ISO 7401's
0.4 g at 80 km/h, ramped at 400 deg/s and timed from 50 % of the input.
The validation's ramp runs at 8 deg/s at 72 km/h; this one at 4 deg/s
at 80 km/h is closer to steady state.

The car's yaw mode is well damped: the gain rises only 4.6 % to its peak
at 2.5 Hz, and the step overshoots 5.9 %. Lateral load transfer matches
Newton within 0.1 %. Braking transfers 2.3 % less than `m ax h / L` and
driving 2.4 % more, within what pitch and the wheels' spin-up and
spin-down move.

## What would close the gap

The `est` bands stand in for data that has not been found: a
data-logger file (GPS and IMU, such as AiM or MoTeC) from a real FF1600
on a skidpad, in step steers and in steering sweeps. Its understeer and
roll gradients, response times and frequency response would replace
them, as docs/VALIDATION.md says for the validation targets. Real tire
data (a flat-track test of the Avon ACB10) would replace the tire files'
targets, which are estimates as well.
