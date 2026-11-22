# Ground sky visibility is cosine-weighted, and skid marks start at 400 J/m

- Status: accepted
- Code: `tools/drive/src/surface.rs` (`ground_map`, `HORIZON_RANGE`, `SkidMarks`, `MARK_START`, `MARK_FULL`)
- Issues: none named

## Context

The ground map gives the renderer how much sky each point of the terrain
sees. Skid marks must appear where a tire slides hard, not where the robot
merely works its tires at the limit.

## Decision

- Sky visibility at a ground node is cos^2 of the horizon's elevation,
  averaged over directions (cosine-weighted sky light), with the horizon
  scanned `HORIZON_RANGE` (40 m) round the point at geometric distances
  from one cell out:

```text
sky = mean over directions of cos^2(horizon elevation)
```

- A sliding tire marks the surface from `MARK_START` (400 J/m) of
  friction energy per metre (`WheelState::skid`, `scene-render-snapshot.md`) and is fully dark at
  `MARK_FULL` (1500 J/m). For scale: the robot at its limit leaves about
  100 J/m (3 kW at 30 m/s); a locked wheel leaves its whole friction force,
  about 1.8 kN, i.e. 1800 J/m.

## Consequences

The robot driving at its limit lays no marks; a lock-up or a big slide
does.
