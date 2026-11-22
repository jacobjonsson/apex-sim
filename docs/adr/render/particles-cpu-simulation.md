# Particles are simulated on the CPU as clouds moving through still air with quadratic drag

- Status: accepted
- Code: `crates/render/src/particles.rs` (`ParticleKind::behaviour`, `Behaviour`, `ParticleSystem::step`, `spark_temperature`, `SPARK_EMISSIVITY`, `spark_glow`)
- Issues: APE-236

## Context

Spray and mist off a wet track, dust and grass off it, tire smoke, stones from a gravel
trap and sparks off a scraping plank. The emitters need the physics' state per wheel
(which surface, how fast, how hard it slides).

## Decision

- Simulated on the CPU and drawn by the renderer as lit, soft, camera-facing
  billboards. A few thousand particles step in microseconds, and a CPU simulation is
  deterministic and testable; the GPU's work is the drawing, where the cost is.
- Each particle stands for a cloud of what it is (a puff of droplets, of dust, of
  smoke), so it grows as it spreads and fades as it thins. It moves through still air:
  quadratic drag towards the air's speed over a length L that sets its terminal
  velocity, gravity less any buoyancy, and the ground it was thrown from, which stops
  (or swallows) it:

  ```text
  dv/dt = -|v| v / L + g_share * g
  v_t   = sqrt(g L)
  ```

  Gravity is applied first, then the drag solved implicitly (stable for any step):
  `v / (1 + |v| dt / L)`.
- Drag lengths from the size of what flies:
  - spray, ~1 mm droplets: v_t ~4 m/s (sqrt(9.81 x 1.5)), L = 1.5 m;
  - mist, ~0.1 mm droplets: they hang (0.5 m/s) and spread into a plume, L = 0.03 m;
  - grass, bits a centimetre or two across: they fly (~6 m/s terminal), L = 4 m;
  - sparks, a titanium grain ~0.3 mm across (4500 kg/m^3; a sphere's drag
    coefficient ~0.45): `v_t = sqrt(4 g d rho / (3 Cd rho_air))` ~5.6 m/s, so
    `L = v_t^2 / g` ~3.2 m. Thrown at tens of m/s it slows within a few metres.
    Burning titanium lasts a few tenths of a second [est];
  - stones ~1 cm across (2600 kg/m^3, drag coefficient ~0.45): v_t ~25 m/s,
    L ~64 m. They fly ballistically and land within the second.
- Sparks (APE-236) are the titanium a plank's skids lose, torn off as fine grains that
  burn in the air: one grain a particle, white hot as it leaves and cooling as it
  flies. Titanium burns at ~3000 K [est: its oxide's boiling point caps the flame];
  the grain cools through yellow and orange as it burns out. Emissivity 0.7 under its
  oxide [est]. It glows as a black body at its temperature (`blackbody::glow`), from a
  table every 25 K from 1500 to 3100 K built once (a few hundred sparks a frame would
  cost a few hundred spectral integrals), and is drawn as the streak it makes over a
  1/60 s exposure.

## Consequences

The [est] values are estimates; better data on burning titanium would replace them.
