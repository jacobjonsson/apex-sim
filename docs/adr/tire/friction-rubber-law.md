# Brush cells follow Persson's rubber friction law with flash heating and a sliding history

- Status: accepted
- Code: `crates/tire/src/friction.rs` (`FrictionLaw`, `FrictionLaw::log_shift`, `FrictionLaw::arrhenius_crossover`, `FrictionLaw::at`, `FrictionLaw::temperature_grip`, `FrictionStep`, `FrictionStep::hot_table`, `HotTable`, `GRIP_SPEED`, `FLASH_STEPS`, `FLASH_RELAXATION`)
- Issues: APE-168, APE-207

## Context

The brush's constant mu becomes a local friction coefficient that depends
on the sliding speed, the rubber temperature and how far the element has
slid (Persson 2006; Persson & Xu 2025).

## Decision

```text
  mu(v, T) = mu_scale [ w G_h(x(T)) + (1 - w) G_a(x(T + dT)) ],   x(T) = log10(a_T(T) v)
  G_h(x)   = exp(-(x - x_h)^2 / (2 s_h^2))          hysteresis (viscoelastic)
  G_a(x)   = exp(-c (x - x_a)^2)                     adhesion (Persson's log-Gaussian)
  log10 a_T(T) = -C (T - T_g) / (T_1 + T - T_g)     WLF, reference T_g, up to T_g + d_x
               = WLF(T_g + d_x) + b (1/T - 1/(T_g + d_x))   above (Arrhenius)
```

x is the sliding speed reduced to the glass transition temperature T_g: a
warmer compound behaves as if sliding slower. Both terms are bells in x,
so friction against temperature at a fixed speed is a window, and because
the WLF shift spends more decades per kelvin close to T_g, the window falls
off more steeply on the cold (glassy) side. T_g is the compound's knob: it
places the window. Above its peak the hysteresis falls to a glassy level
instead of to zero (glassy rubber still grips). Below T_g - T_1 / 2 the
shift is held (no rubber runs there).

Two temperatures (APE-207): hysteresis is the bulk rubber deformed by the
road's texture, down to about its size (0.1 to 1 mm); adhesion acts in the
asperity contacts. Flash heat diffuses only sqrt(D d / v) ~ 7 um into the
rubber in the time d / v a contact lasts (D ~ 1e-7 m^2/s, d ~ 1 mm,
v ~ 2 m/s), so the hysteresis sees the tread surface's temperature T and
the adhesion the flash temperature T + dT (Persson 2006: a few kelvin at
the largest scales, ~80 K at the asperity scale).

Shift far above T_g: the WLF holds from T_g to about T_g + 100 K (Ferry;
Persson & Xu 2025). The flash-heated contacts run well above that. With an
activation energy E_a the shift turns Arrhenius, b = E_a / (k_B ln 10),
from where its slope in temperature matches the WLF's:

```text
  C T_1 / (T_1 + d)^2 = b / (T_g + d)^2
```

(d ~ 96 K above T_g at 1 eV, Persson & Xu's friction activation energy),
so the shift and its slope are continuous. It falls with temperature
faster than the WLF's tail there, which lets the flash temperature lower
the friction at high sliding speed.

Flash heating: Persson's flash temperature of macroasperity contacts of
diameter d, with heat q = tau v made in them (tau = mu p / phi, the
pressure concentrated on a share phi of the nominal area, 10 to 30 %,
Persson 2010), interpolating the stationary and moving-source limits
(Persson & Xu 2025, eq. 26):

```text
  dT = q d / kappa / sqrt(1 + 0.39 J_d + J_h^2),  J_d = v d / D,  J_h = v h / D
```

with D = kappa / (rho C_V) and h ~ 1 nm. Rubber's real contact area grows
in proportion to the load (A / A_0 ~ 2 p / (xi |E|), Persson & Xu), so the
contacts' stress, and the flash temperature, need not follow the nominal
pressure: `flash_pressure_exponent` beta takes it as p_ref (p / p_ref)^beta
(0: the stress at p_ref everywhere; 1: the element's pressure).

History: an element entering the patch starts cold and reaches the hot
friction over its first few tenths of a millimetre of sliding (Persson &
Xu 2025, eq. 28; mu_cold has both terms at T):

```text
  mu = mu_hot + (mu_cold - mu_hot) exp(-s / s_0),   s_0 ~ 0.2 d
```

The hot friction's flash temperature is the one an element reaches over a
slide of ~1 mm from cold (Persson & Xu: "typically about 1 mm"): 8 explicit
steps of 0.7 s_0 (5.6 s_0, ~1.1 mm at s_0 = 0.2 mm) of

```text
  d(dT)/ds = (K mu(dT) - dT) / s_0,   K = flash p pf
```

Where the heat balance is stable that is the balance; where heating raises
the friction enough for it to have more than one root (glassy adhesion on
the cold side, the APE-168 jump), a finite slide stays continuous in the
conditions where the first root would jump.

The flash temperature grows with the sliding speed (~ sqrt(v)), so at a
locked wheel's slide (20 m/s) the adhesion runs far hotter, on the rubbery
side of its peak, than at the tire's peak force (2 to 3 m/s), and the
hysteresis a decade further onto its glassy side: friction falls with
sliding speed above the peak, as Persson's hot branch does. The load
sensitivity of peak friction comes from the footprint and a
(p / p_ref)^-n of the patch's mean pressure (of the mean, not each
element's: per element it would let the patch's near-zero-pressure edges
grip without bound).

Targets the FF1600's law is held to (APE-168): the peak force within 3 %
of its peak over a 25 - 30 K working range centred on the validated
optimum (Pirelli's definition), falling off more steeply on the cold side;
peak mu at the optimum the MF's; peak mu falling ~12 % per doubling of
load (the literature's, more than the MF placeholder's ~6 %).

Cost: the law is evaluated once per step and cell, not per Newton
iteration. The hot friction's flash temperature is found once per step at
the patch's mean pressure; with beta > 0 the hot curve is tabulated over 7
contact pressures (it is smooth in pressure) for the cells to interpolate.

`temperature_grip` (the hot curve at 2 m/s sliding, about the slide at the
peak force, at the reference pressure) is a cheap stand-in for the peak
force against temperature, for telemetry only: the forces don't use it.

## Consequences

The tire's temperature dependence comes from the law, not from the
thermal model's window (`thermal-lumped-nodes.md`).
