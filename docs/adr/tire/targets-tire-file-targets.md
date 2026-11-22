# A tire file states its targets, measured on the brush in steady pure slip

- Status: accepted
- Code: `crates/tire/src/targets.rs` (`Targets`, `TuningTire`, `report`, `brush_peak`, `warm_up`, `loss_per_doubling`, `survey`)
- Issues: APE-198, APE-207

## Context

What a tire is meant to do should live in its own file, with a source for
every value, so `tire-rig report` can check the brush and `tire-rig fit`
can tune it (`target_fit-sequential-fit.md`).

## Decision

The optional `[targets]` section lists steady-state properties, each with
the value wanted, a tolerance and a source note; every target is optional.

```toml
[targets]
provisional = true  # placeholders until sourced targets replace them
peak_mu_y = [       # one entry per load [N]
  { load = 750.0, value = 1.58, tolerance = 0.04, source = "..." },
  { load = 1500.0, value = 1.40, tolerance = 0.02, source = "..." },
]
mu_loss_per_doubling = { loads = [750.0, 3000.0], value = 0.12, tolerance = 0.02, source = "..." }
working_range_c = { value = [51.0, 79.0], tolerance = 2.0, source = "..." }
```

Per load: `peak_mu_y`, `peak_mu_x`; `peak_slip_angle_deg`,
`peak_slip_ratio` (on a plateau, where it starts); `cornering_stiffness`,
`slip_stiffness` at zero slip; `trail` at zero slip;
`relaxation_length_y` on the carcass of `[structure]` (`fit_carcass = true`
lets the fit set the lateral carcass stiffness, otherwise it suggests a
value); `camber_thrust_per_deg` from -2 to +2 deg; `locked_mu` at slip
ratio -1.

Single: `mu_loss_per_doubling`, 1 - (mu_hi / mu_lo)^(1 / log2(hi / lo));
`working_range_c`, where peak Fy is within 3 % of its peak (Pirelli's
definition); `warm_up_c`, where peak Fy, warming up, reaches 90 % of its
peak. The temperature targets are at the nominal load and need a friction
law: a constant-mu brush has no window and fails them.

Everything is measured in steady state, pure slip and no camber (but the
camber target), at the law's reference speed and surface temperature. A
target passes when |measured - value| <= tolerance, in the value's unit.

The report and the fit read a tire file through `TuningTire`, which needs
no Magic Formula: a tire can be defined by its patch geometry, its
targets and, optionally, a `[brush]` to start from or a
`[brush.friction]` alone. `Tire` itself keeps the MF mandatory: it is
every car's default model, and the wheel's transient, bore torque and
thermal paths read it whichever model drives.

## Consequences

A target-only file is checked as strictly as a full one (unknown keys
fail; one MF section makes it a full file that needs all of them).
