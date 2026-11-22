# The brush's base twists, stretches and bends so slip stiffness saturates with load

- Status: accepted
- Code: `crates/tire/src/brush.rs` (`BaseShape`, `BaseShape::moved`, `mode_jacobian`, `Brush::shape_compliance`, `Brush::effective_slip_stiffness`, `Brush::relaxation_lengths`, `Brush::camber_stiffness`, `Brush::camber_factor`)
- Issues: APE-195

## Context

A lumped carcass only translates the base, which changes no steady force:
on its own the slip stiffness stays 2 c_p a^2, linear in Fz since a^2
grows with the deflection. A real tire's slip stiffnesses saturate with
load because the carcass also deforms under the patch: part of the slip
goes into the carcass instead of the tread.

## Decision

The base has up to four shape modes, each optional (`None`: rigid) and on
its own stiffness:

- Twist psi (y) and stretch eps (x), linear along the patch:
  y_b = e_y + psi x, driven by the moment of the bristle forces about the
  patch centre, k_psi psi = sum x f_y (and k_eps eps = sum x f_x). The
  twist is the carcass yaw compliance of Pacejka's brush with a flexible
  carcass (*Tire and Vehicle Dynamics*, 3rd ed., ch. 3); the stretch is
  its in-plane counterpart. In adhesion C / (1 + beta_l), growing as a^3.
  Driven by the moment, which collapses as the trailing cells slide, it
  unwinds near the peak and sharpens the knee of the curve.
- Bending (x and y), parabolic: the tread band is a string on the
  sidewalls (Pacejka ch. 5, the stretched string). Pulled sideways by the
  force F in the patch, it returns to the wheel plane outside the patch
  over its relaxation length sigma_c, so inside it is curved,
  y_b = e_y - q x^2 / (2a), with edge slopes q = F / Lambda,
  Lambda = k sigma_c. In adhesion C / (1 + beta_b), growing as a^2. Driven
  by the force, it keeps growing to the peak and rounds the knee, more so
  at high load (as the MF's E does). Kinematic: q follows the force rather
  than a strain energy.

On the discrete cells (n cells, the sums exact):

```text
  beta_l = (2/3) c_p a^3 (1 - 1/n^2) / k_m
  beta_b = c_p a^2 (2/3 + 1/(3 n^2)) / Lambda
  C' = C / ((1 + beta_l) (1 + beta_b))
```

Rolling carries tread through the shaped base, so a steady mode acts like
extra slip (a steady psi adds psi V_r to Dv/Dt; the bending takes off
q x V_r / a). A mode's amplitude is taken to change linearly over the
step: at a cell's entry it was q_new - (q_new - q_old) lag; it is held in a
steady state. The modes are solved implicitly with the carcass
translation, one Newton on up to six unknowns built from each cell's
tangent D_i: a mode of kind k moves cell i by mode_i(k) per unit amplitude
where a slip s moves it by tau_i s, and a mode's balance weighs the cell's
force by x_i (linear) or one (bending), so the Jacobian needs sum D,
sum x D, sum D p_k and sum x D p_k with p_k = mode_i(k) / tau_i. Without
the modes the brush is exactly the APE-167 model.

Relaxation length in the linear range, with m_l = 1 / (1 + beta_l),
m_b = 1 / (1 + beta_b), derived to first order in the Laplace variable of
the rolled distance (continuous brush):

```text
  sigma = 2a/3 + C'/k - (1 - m_l) a (1 + 1/(3 m_l)) - 3/2 beta_b m_b m_l a
```

Both shape modes shorten it: a slip step first loads the leading edge,
whose moment turns the base into the slip, and the bending only grows with
the force, so the force rises sooner and settles back.

Camber bends the base too: a cambered ring pressed flat touches the road
along y_g(x) = x^2 sin(gamma) / (2 R0) (Pacejka ch. 3, camber thrust).
Bristles enter at the leading edge and stick, so in adhesion
v = eps_g sin(gamma) (a^2 - x^2) / (2 R0): thrust towards the lean,
symmetric, so no twist and no moment until the trailing cells slide.
eps_g (`camber_factor`) is the share of the ring's bending the base
follows; a car tire's flexible tread band follows far less than a rigid
ring (Pacejka's epsilon_gamma). Camber stiffness at zero slip:

```text
  dFy/dgamma = eps_g c_py a^3 (2/3 + 1/(3 n^2)) / R0 / (1 + beta_b)
```

The camber parabola follows the camber at once (no memory of its own),
and the patch's length and pressure do not change with camber.

## Consequences

The fit (`brush_fit-tuning-to-mf.md`) mixes the two kinds of mode to the
MF's Kx(Fz), Ky(Fz) and curve shapes. The modes set the relaxation length,
which is not a parameter of its own.
