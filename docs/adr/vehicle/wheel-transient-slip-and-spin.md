# The wheel couples spin to the tire through a carcass-deflection transient, integrated exactly, with Coulomb clamps for brake and rolling resistance

- Status: accepted
- Code: `crates/vehicle/src/wheel.rs` (`Wheels`, `Wheels::contact`, `Wheels::spin`, `Wheels::patch_twist`, `Wheels::legacy_debug`, `MAX_SLIP_RATIO`, `MAX_FORCE_SLIP_RATIO`, `STANDSTILL_SLIDING_FACTOR`, `TWIST_RATE_FILTER`, `relax`, `low_speed_weight`), `crates/vehicle/src/car.rs` (`Car::state_digest`)
- Issues: APE-168, APE-207, APE-208, APE-227, APE-383, APE-392, APE-393

## Context

The textbook slip ratio `(omega * r - v) / |v|` is singular at standstill.
A tire must hold a parked car, lock cleanly under braking, spin up without
storing metres of carcass wind-up, and heat from the work its slip does,
at 1 kHz and at 360 Hz alike.

## Decision

**Transient slip.** The contact patch is connected to the rim by a spring
(the carcass). Slip velocity deflects it, and rolling relaxes it:

```text
du/dt = Vsx - |vx| / sigma_x * u        kappa'     = u / sigma_x
dv/dt = -vy - |vx| / sigma_y * v        tan alpha' = v / sigma_y
```

At speed this reproduces the relaxation-length lag (steady state gives
back the textbook slip). At standstill the deflection integrates slip
velocity, so the tire acts as a spring that holds the car still. The
relaxation lengths come from the tire (slip stiffness / carcass
stiffness), so they vary with load. The ODEs are linear with constant
coefficients over a step, so they are integrated exactly (stable at any
step size). Below `low_speed_threshold` carcass damping fades in
(half-cosine) to kill the undamped spring oscillation that would ring at
standstill. The damper acts on the deflection rate (in parallel with the
carcass spring), so it vanishes once the patch slides and can never push
past the friction limit; the elastic rate it sees is zero while the
deflection is clamped, so cap changes never masquerade as carcass motion.

**Slip caps.** At standstill nothing relaxes the carcass, so its
deflection is limited by friction: past full sliding the patch slips
rather than deflecting further. Brush theory puts full sliding at
3 x (peak force / carcass stiffness) (`STANDSTILL_SLIDING_FACTOR`).
Without this a low-speed spin wound the carcass up by metres and released
it seconds later as a jolt (seen on hardware). At speed the caps sit far
past the force peak (`MAX_SLIP_RATIO` 1.5). While a cap holds and the
wheel moves, the force is evaluated at the true slip ratio, up to
`MAX_FORCE_SLIP_RATIO` (50: beyond it the MF longitudinal force is within
~0.5 % of its sliding limit, and the combined-slip weighting stays
finite), faded out towards standstill where it is singular. Evaluating at
the cap overstated deep wheelspin: with the rear placeholder tire at
1700 N, Fx is 1647 N at kappa 1.5 but 1490 N at 10 (first gear at the
limiter, 2 m/s) and 1461 N fully sliding.

**Spin.** `I domega/dt = T_drive - Fx * R_loaded - T_rolling - T_brake`.
The brake and the rolling resistance are Coulomb friction, applied as an
implicit clamp: if they can stop the wheel within this step it is held at
exactly zero. Rolling resistance is the same torque at any speed, so a
tire at rest needs `Crr Fz R` to start rolling (break-away, APE-227); a
parked car does not creep on leftover carcass wind-up. That gives clean
lock-up and a chatter-free held wheel at any step size. The brake's
friction power is its share of the spin energy the clamp took,
`I (omega_free^2 - omega^2) / (2 dt)` (zero on a wheel already held). The
update is semi-implicit: deflection and forces from the current state,
then spin from those forces; the fastest mode (spin inertia on the carcass
spring, ~30 Hz for a 13" wheel) is stable well below 360 Hz.

**Bore torque.** Turning the wheel against the ground twists the contact
patch, a damped torsional spring up to the friction limit, after which the
patch rotates on the spot. Rolling relaxes the twist within a few cm
(`Tire::twist_relaxation_length`), so it is the weight of parking-speed
steering and fades once moving. The twist rate comes from differencing a
quantised wheel position at 1 kHz, so it is smoothed (5 ms) so the damper
does not add grain.

**Heat.** The patch's friction power is `|Fx Vsx| + |Fy Vy|` with true slip
velocities, so a burnout heats the tire too, for both force models: the
brush's bristles are elastic, so what the slip puts into them and they do
not store is friction at the road (APE-208). The carcass's rolling loss
works on the horizontal forces too (APE-383): the tire's rolling-resistance
coefficient grows by their share, so the drag on the spin carries the heat
it makes. A soft surface's extra drag works the ground, not the tire. The
surface temperature and the gas pressure scale the grip (MF lambda_mu, on
top of the surface's) from the state at the start of the step.

**Brush model.** With `TireModel::Brush` the carcass deflection and Magic
Formula are replaced by `apex_tire::brush` on the same carcass springs,
the low-speed dampers as carcass damping. Its transient comes from the
brush and carcass themselves (relaxation length 2a/3 + C/k), and at
standstill the bristles hold the car by static friction, so no slip caps
are needed. A brush with a rubber friction law (APE-168) takes the surface
temperature itself and so drops the thermal window from its grip factor
(only the pressure factor stays); the road cools the tread through the
adhering part of the patch.

**Replay digest.** `Car::state_digest` hashes each wheel lane as `{:?}`
printed a wheel when it owned its tire (before APE-392), through
`legacy_debug`, so a replay recorded then still checks.

## Consequences

The tire holds a parked car without creep and releases no stored
wind-up. The state digest's wheel format is frozen; changing it breaks
older replays.
