# A running engine's firing pulses swing about the torque curve's mean, and the ECU reads the mean speed

- Status: accepted
- Code: `crates/vehicle/src/drivetrain.rs` (`CompressionParams::firing_ripple`, `burnt`, `burn_integral`, `burn_work`, `BURN_ANGLE`, `WIEBE_A`, `WIEBE_M`, `Sweeps`, `Drivetrain::mean_rpm`, `DrivetrainOutput::mean_rpm`, `Drivetrain::step` crank sweep)
- Issues: APE-230, APE-245, APE-253

## Context

The cylinders' gas forces shake the engine against the driveline at the
firing frequency (twice a revolution on a four: ~33 Hz at a 1000 rpm idle).
The torque curve must remain the mean, the pulses must cost no drive at
360 Hz, where a step sweeps up to half a firing interval, and control logic
must not chase the swing.

## Decision

With `[engine.compression]` (unless `firing_pulses = false`) each cylinder
compresses its charge at the intake's pressure (from ~0.25 bar on a closed
throttle to `intake_pressure` wide open, 1 bar unboosted; no loss net, the
hot engine gets it back) and burns it from the spark (`spark_advance`,
default 15 degrees before top dead centre: about the best timing, half the
charge burnt ~8 degrees after top dead centre) along a Wiebe curve over
`BURN_ANGLE` = 45 degrees [est: 10-90 % takes ~25 degrees, typical of a
fast-burning four-valve engine at load], `WIEBE_A` = 5 (99.3 % burnt at the
end) and `WIEBE_M` = 2, the usual spark-ignition values, normalised to burn it
all. `WIEBE_M` is an integer so the curve's powers are `powi`, plain
multiplications, rather than `pow` (APE-487: the portable `pow` costs
twice the C library's, and the burn is integrated every step).
`firing_ripple` integrates the whole burn once per call and reuses it for
every cylinder past its burn (`burn_work_given`): the same numbers, bit
for bit, as integrating it per cylinder.

Each bit burnt at volume `v` raises the pressure by `(n - 1) dQ / v` and
then follows the polytrope `p v^n` until the exhaust opens at bottom dead
centre, so

```text
  K(phi) = integral of burn_rate(theta) v(theta)^(n - 1) d theta   (spark to phi)
  p_comb(phi) = Q K(phi) / v(phi)^n
  work per unit heat = (burnt - K v^(1 - n)) / (n - 1)
```

(a bit burnt at `v0` does `(1 - (v0 / v)^(n - 1)) / (n - 1)` by volume
`v`). `K` is two eight-point Gauss-Legendre panels. The heat is whatever
makes the cycle's work the indicated torque (the curve plus friction and
pumping), so over a whole cycle the pulses add nothing and the mean is
exactly the curve's. The step applies the pulse averaged over the angle the
crank sweeps. Without `[engine.turbo]` a boosted engine's intake pressure
follows the curve's torque share of its peak; with one, the turbo's boost
state (APE-510, drivetrain-turbo.md).

**Crank angle.** Running, the crank's angle advances by its mean speed over
the step (the trapezoid of start and end), the angle its kinetic energy
takes the torque over. On the end-of-step speed the pulses lost energy,
~T^2 dt / 2 Ie (APE-253). Dead, it sweeps on its end speed: rocking on a
cylinder's compression the gas torque is a stiff spring, and only the end
speed (symplectic) keeps that from gaining energy.

**ECU speed** (APE-245). The crank's speed swings with the pulses (FF1600
+-17 rpm at idle), so anything that acts on the engine speed reads its mean
over the last firing interval (`mean_rpm`, what an ECU counts from the
crank trigger): the limiter, the idle governor, the robot's shift points
and shift lights. On the crank's own speed the swing picked the robot's
downshifts. `Sweeps` keeps the last 64 steps' swept angle and time (a
firing interval of a four at 1 kHz down to ~470 rpm).

## Consequences

- Peak cylinder pressure at full load on the FF1600 is ~60 bar ~18 degrees
  after top dead centre (`CompressionParams::firing_pressure`, chassis-rig).
- Combustion is the same in every cylinder and every cycle, with one burn
  shape and spark advance at all speeds and loads.
