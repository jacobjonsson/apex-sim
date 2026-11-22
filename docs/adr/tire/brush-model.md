# The physical tire is a discretised brush on a flexible carcass, stepped semi-Lagrangian

- Status: accepted
- Code: `crates/tire/src/brush.rs` (`Brush`, `Brush::step`, `Brush::advance`, `Brush::steady`, `Brush::steady_state`, `BrushState`, `Carcass`, `friction_return`, `evaluate`, `sample`)
- Issues: APE-167

## Context

The Magic Formula is an empirical steady-state curve. The physical tire
model needs transients, standstill holding and a friction limit per piece
of tread, at 360 Hz to 1 kHz with no allocation.

## Decision

The tread is a row of elastic bristles along the contact patch, from the
leading edge at x = +a to the trailing edge at x = -a (x forward, wheel
frame). Rolling carries tread material rearward through the patch at
V_r = omega r_e. A bristle enters undeflected at the leading edge; while
its tip sticks its deflection grows with the slip velocity between its
base and the road, and once its force reaches mu q_z(x) dx the tip slides
and the force stays on the limit. Summing the bristle forces gives Fx, Fy
and Mz.

Following a bristle (material derivative), while its tip adheres:

```text
  Du/Dt = V_sx - de_x/dt        V_sx = V_r - V_x  (> 0 driving)
  Dv/Dt = -V_y - de_y/dt
```

where e is the deflection of the brush base (the tread band) relative to
the rim. The bristle force on the tire is f = (c_px u, c_py v) dx, so
positive slip angle gives positive Fy and driving slip positive Fx.

Carcass: the base hangs from the rim on lumped longitudinal and lateral
springs k with dampers d (Romano et al. 2024, lumped form). The base is
massless, so k e + d de/dt = sum f. Its deflection is solved implicitly
with the bristles each step (Newton on the carcass balance; moving the
base by de takes de / dt off the slip of every cell for the time it spends
in the patch), starting from the last step's carcass motion. The
relaxation length is therefore not a parameter: it is the brush's 2a/3
(the mean delay of a rigid-carcass brush, reached fully after rolling one
contact length 2a) plus the carcass's C / k (series springs).

Discretisation: `elements` cells of equal length on a grid fixed in the
patch (scaled with a, at most 64). Each step is semi-Lagrangian: a cell's
new deflection is the old field at the point its material came from,
x + V_r dt (linear interpolation, zero at the leading edge), plus the slip
displacement over the time it spent in the patch (all of dt, or since it
entered). That is exact for any step length when the field is linear (full
adhesion), stable at any speed, and at standstill reduces to integrating
each bristle in place. A held car is held by the bristles' static
friction: every element is an elastic bristle with a Coulomb limit,
stepped with backward Euler (the Dahl/LuGre idea of Chrono's TMeasy, one
per element), so no separate low-speed state is needed.

Sliding is an implicit return to the friction limit: the closest point in
the bristle's energy norm (associative flow, maximum dissipation). The
limit is an ellipse (f_x / mu_x)^2 + (f_y / mu_y)^2 <= (q_z dx)^2, so the
tire can grip differently in x and y; in steady sliding the force points
along the slip velocity (Svendenius 2007, ch. 4). With
f = g / (1 + lambda k / mu^2) per axis, lambda solves one convex scalar
equation; Newton from below converges monotonically, and the result is put
exactly on the limit after. The Newton tangent of this return is exact
when x and y scale alike and close enough for Newton otherwise.

Pressure: q_z(x) proportional to 1 - |x / a|^n, n = 2 parabolic to ~4
trapezoidal, normalised on the cells themselves so full sliding gives
exactly mu Fz. The half-length is a = c sqrt(R0 delta)
(`Tire::brush_half_length`); Chrono uses c of about 1.0 - 1.2.

Steady state (`steady`): theoretical slip is kappa / (1 + kappa) and
tan(alpha) / (1 + kappa). With constant mu, one step long enough for every
cell to enter during it is exact in pure slip, and in combined slip when
the x and y friction and stiffness match. With a friction law (whose
sliding history needs the material carried through the patch) that step is
the start, then steps that move the material exactly one cell each (exact
transport) until the leading cell's material reaches the trailing edge.

## Consequences

Below about one cell of material per step the interpolation smears a slip
step's kink over a few cells (within 2.4 % on the way, steady by 1.3
contact lengths). There is no turn slip or bore torque in the brush: the
wheel keeps its own twist model.
