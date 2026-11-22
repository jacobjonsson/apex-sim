# Rolling loss grows with speed squared and works on the horizontal forces too

- Status: accepted
- Code: `crates/tire/src/tire.rs` (`Structure::rolling_resistance_speed`, `Structure::hysteresis_force_share`, `Structure::rolling_resistance_at`, `Structure::hysteresis_load`, `HYSTERESIS_FADE_SPEED`)
- Issues: APE-383

## Context

The carcass is heated by rolling hysteresis (`thermal-lumped-nodes.md`),
which also drags the car.

## Decision

- The coefficient grows with speed:
  `rolling_resistance + rolling_resistance_speed v^2`, the form of Wong's
  fits to measured car tires.
- The loss works on `Fz + k (|Fx| + |Fy|)`, k = `hysteresis_force_share`:
  Kelly & Sharp's carcass damping heat; Tremlett & Limebeer use
  k1 = k2 = 0.1 x k3. The FF1600's files set k as a feel term (see the
  files' provenance).
- The horizontal part fades in over the first 1 m/s of rolling: a tire at
  rest cycles no rubber. Nothing off the ground.

## Consequences

Heat lands where the car works its tires, and counts as drag too.
