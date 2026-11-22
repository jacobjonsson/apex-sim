# The whole driveline is solved in closed form each step, implicit in the shafts' springs

- Status: accepted
- Code: `crates/vehicle/src/drivetrain.rs` (`Drivetrain::step`, `Drivetrain::integrate_twist`, `DiffStep`, `WheelEnd`, `DiffClutch`, `at_capacity`, `DrivetrainParams::shunt_stiffness`, `AxleDrive::common_stiffness`, `shaft_share`, `CentreDiffParams`)
- Issues: APE-244, APE-249, APE-261, APE-262, APE-276

## Context

Engine, clutch, gearbox, compliant half-shafts, open or limited-slip
differentials and, for all-wheel drive, a centre differential form a stiff
coupled system with Coulomb clutches. It must be stable at any step size
(1 kHz and 360 Hz), free of chatter, and its lowest mode, the shunt, must
ring on the shafts' own damping only.

## Decision

**Layout.**

```text
  starter -- engine (Ie) -- clutch -- input shaft (Ii) -- dogs, ratio G,
      efficiency eta -- gear node (Ig) -- differential
      -- left / right half-shaft (k/2, c/2 each) -- wheels (Iw each)
```

Speeds are referred to the differential carrier: the gear node turns at
`wg`, the carrier at the mean wheel speed `wm = (wl + wr) / 2`. Each
half-shaft (with its CV joints; gearbox-shaft compliance lumped in) is a
torsional spring-damper from its side gear to its wheel, with its own
twist. The common-mode twist `theta = (theta_l + theta_r) / 2` carries the
shaft torque `Ts = k theta + c (wg - wm)` into the differential. The gear
node is the gearbox output, crown wheel, differential and the shafts' own
inertia.

**Unequal half-shafts and spider inertia.** With `K = kl + kr`,
`dK = kl - kr` (and `C`, `dC`), `theta_d = (theta_l - theta_r) / 2`:

```text
  T = Tl + Tr = K theta + C theta' + dK theta_d + dC theta_d'
  D = Tl - Tr = dK theta + dC theta' + K theta_d + C theta_d'
```

so unequal shafts couple the common and differential modes. The
differential mode obeys `Jd wd' = F - D`, `F` the limited-slip clutches'
torque on it (2x the transfer from right to left; 0 open); massless side
gears make it algebraic, `D = F`. `Jd` is the side and spider gears'
inertia in the differential mode, kinetic energy `Jd wd^2 / 2` when each
side gear turns at `+-wd` about the carrier:
`Jd = 2 I_side + n I_spider (z_side / z_spider)^2`. An open differential
with unequal shafts is the two in series in the common mode,
`4 kl kr / (kl + kr)`; a held one in parallel, `kl + kr`. A stiffness given
for both shafts together is split as `d^4 / L` (a solid or uniformly hollow
bar), equal halves without lengths; damping goes with the stiffness.

**All-wheel drive.** A massless centre differential: open, it puts
`s Tin` on the front output and `(1 - s) Tin` on the rear, its carrier at
`wg = s uf + (1 - s) ur` (power balance). A clutch pack
(`preload + ramp |Tin|`) and/or a viscous coupling (`viscous (ur - uf)`)
move a torque `X` to the slower axle: front `s Tin + X`, rear
`(1 - s) Tin - X`. `s = 0` with a coupling is an on-demand (Haldex-type)
car; `locked` is a solid centre. The front final drive can differ by
`front_ratio` so axles on different tire sizes turn together; the front's
speeds, torques and inertias are referred to the rear's carrier
(`u = rho u_front`, `T_front = rho T`, so `alpha` and `beta` scale by
`rho` and `rho^2`). With the wheels held the shunt rings on both axles'
springs: in parallel through a held centre, in series through an open
one, `1 / (s^2 / kf + (1 - s)^2 / kr)`, the front's as `k / rho^2`.

**Solving a step.** The clutch is a Coulomb coupling and the springs are
implicit, so the step's torques are linear in the end-of-step rates:

1. In gear the input shaft rides on the gear node (`Ig + G^2 Ii`). With the
   clutch torque `Tc` the only unknown, `Ts = A + B Gf Tc`, `Gf = G eta`
   when the engine drives and `G / eta` on the overrun. The direction is
   tried as last step's, then the other; if neither is consistent the
   clutch torque is ~0 and so is the loss.
2. The torque that makes the clutch slip exactly zero by the end of the
   step is then linear too:
   `s0/dt + Te/Ie + G (a + drag)/Ig = Tc [1/Ie + G gf (1 - b)/Ig]`. If the
   clutch can carry it, it locks; otherwise it slips at its capacity. In
   neutral it couples the engine to the free input shaft.
3. Each differential: a limited-slip one first holds its side gears; if
   the transfer that takes exceeds `preload + ramp |Ts|` it slips, and the
   transfer is iterated until it is the capacity at the slipping
   solution's own `Ts` (APE-244; at the held `Ts` it was 1.6-1.9 % off).
   The centre differential does the same with `Tin` (APE-249; at the held
   `Tin` it was up to 75 % off with the fronts locking under braking):
   `at_capacity` takes secant steps; the solution is piecewise linear in
   the transfer, so two to five solves. Massless outputs have no speed to
   overshoot, so the choice is exact each step.

The common mode (the shunt) is taken at the step's midpoint: torque at the
mean rate `r_bar = (r0 + r) / 2` and the twist half a step on,
`K (theta + dt r_bar / 2) + C r_bar`, and the twist advances on `r_bar`
(trapezoidal). The spring keeps its energy and only `C` damps the shunt
(APE-262: backward Euler damped it by `C + K dt`, 75 % more than the
shafts' own at 1 kHz and 200 % at 360 Hz). The differential mode stays on
backward Euler: with spider gears it rings far above what a step resolves,
which only that damps:

```text
  T = K theta_bar + C r_bar + dK (theta_d + dt r_d) + dC r_d
  D = dK theta_bar + dC r_bar + K (theta_d + dt r_d) + C r_d
```

**Wheels' friction** (APE-261, APE-276). Each wheel ends the step at
`w' = a + b T_wheel` under its road load and its Coulomb friction (brake,
rolling resistance), the same clamp `Wheel::integrate_spin` applies: held
at rest if the friction can stop it by the end of the step, else slipping
against it. With `T_wheel = (T +- D) / 2`:

```text
  wm' = a_bar + c_d T + c_t D,   hs' = a_half + c_t T + c_d D
  c_d = (b_l + b_r) / 4,   c_t = (b_l - b_r) / 4
```

Two wheels that end the step alike leave the modes apart; one held while
the other turns couples them. The solve classifies each wheel from the
solution and solves again until none changes, then the limited-slip
clutches. The twists are advanced afterwards from the wheels' actual new
speeds (`integrate_twist`).

**Losses.** A load-dependent mesh efficiency `eta` (the same fraction
either way) and a speed-dependent drag at the gear node, `a + b |wg|`,
present in neutral too. A free input shaft has its own small drag.

## Consequences

- The shunt (engine reflected through the gearbox, `(Ie + Ii) G^2`, on the
  driveline spring against road-held wheels) is ~5.5 Hz in first and
  ~14 Hz in fourth on the FF1600, and rings the same at 1 kHz and 360 Hz.
- Known simplifications: the input shaft's inertia in gear is reflected
  without mesh losses; no torque steer from shaft angles (shafts are only
  torsional); the centre differential has no inertia; the two wheels on an
  axle have equal inertia.
