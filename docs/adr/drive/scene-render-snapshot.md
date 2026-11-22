# The render snapshot smooths the driver's specific force and measures skids in energy per metre

- Status: accepted
- Code: `tools/drive/src/scene.rs` (`Snapshot::of`, `WheelState::skid`, `ACCELERATION_SMOOTHING`, `surface_material`, `track_meshes`)
- Issues: APE-222

## Context

The render thread gets a snapshot of the car each frame; nothing in it
goes back into physics. Some of what it draws (head motion, skid marks,
the verges, shadows) needs a choice of what to read from physics and how.

## Decision

- **Specific force.** The physics' specific force rings with the tires
  and springs from step to step; a short low-pass (time constant
  `ACCELERATION_SMOOTHING`, 0.01 s) keeps the motion that moves the head
  and drops that ringing.
- **Skid.** A wheel's skid is the friction power in its contact patch over
  the patch's speed over the ground:

```text
skid = P_friction / v_patch   [W / (m/s) = J/m = N]
```

  the energy a sliding tire leaves on each metre of road, which its mark
  follows: a locked wheel marks as hard slowly as quickly.
- **Verges.** The verges are lit like the terrain they lead into (the
  ground map's normals, sky and dryness), or the two would meet in a
  visible seam.
- **Grass shadows.** The track's grass casts no shadow: the ground's
  coarse caster stands in for it in the cascades that need it
  (`horizon::ground_caster`).

## Consequences

The skid thresholds in `surface.rs` are in the same J/m
(surface-maps-and-skids.md).
