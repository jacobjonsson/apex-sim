# The render snapshot smooths the driver's specific force and measures skids in energy per metre

- Status: accepted
- Code: `tools/drive/src/scene.rs` (`Snapshot::of`, `WheelState::skid`, `ACCELERATION_SMOOTHING`, `surface_material`, `track_meshes`, `GROUND_TILE`)
- Issues: APE-222, APE-478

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
- **Grass in tiles** (APE-478). The grass (the track's verges and the
  ground round it, ~1 M triangles at Zandvoort since the ground is drawn
  finer near the track) is cut into square meshes `GROUND_TILE` = 128 m
  across by each triangle's centroid, so a view and each mirror draw
  only the tiles in their frustum. At Zandvoort's preview: 55 more draws
  a frame, triangles drawn 3.61 M -> 2.63 M, the mirrors 0.117 -> 0.070
  ms, the frame 0.484 -> 0.431 ms. The other surfaces stay one mesh each.

## Consequences

The skid thresholds in `surface.rs` are in the same J/m
(surface-maps-and-skids.md).
