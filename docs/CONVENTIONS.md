# Conventions

These rules apply across every crate. Changing one means changing it everywhere.

## Units

SI everywhere internally: metres, kilograms, seconds, newtons, radians, kelvin.
If a value is in another unit, its name says so (`slip_angle_deg`, `rpm`,
`pressure_kpa`). Telemetry channels always carry a unit string.

## Precision

`f64` for all simulation state. Tracks span kilometres while suspension and
tire deflections are sub-millimetre, and `f32` cannot hold both. The renderer
converts to camera-relative `f32` at the boundary.

## Axes (ISO 8855)

- Vehicle and wheel frames: **x forward, y left, z up** (right-handed).
- Positive yaw is counter-clockwise viewed from above (turning left).

## Tracks and surfaces

- World frame: x east, y north, z up. Off the track the ground is the
  track's terrain heightfield (`apex_track::Terrain`), which fades to z = 0
  far (260 m) from the track; `terrain = false` in a track file keeps the
  old flat z = 0. A `[heightmap]` gives measured ground instead, faded to
  z = 0 at its border. Nothing should lie below z = 0: the renderer draws
  a ground plane there. Imported tracks put x = y = 0 on the start/finish
  line and z = 0 at the lowest ground of their heightmap.
- Track width may change along the lap (a fifth value per point); the
  track limits follow it (`Track::edge_offset_at`).
- Track points are listed in driving order; the first is the start/finish
  line. Track distance `s` runs from 0 there to the lap length.
- Lateral offset from the centreline is positive to the left.
- Bank angle is positive when the **left** edge is higher, so a banked
  left-hander has a negative bank.
- Surface grip is relative to the surface the tire data was measured on
  (1.0 = dry racing asphalt) and scales peak forces only (MF lambda_mu).
  Wetness runs 0 (dry) .. 1 (fully wet, no standing water) and lowers it
  by material (`apex_track::wet_blend`) and by tire: the material's wet
  ratio is the FF1600 tire's, and a tire's `[wet] loss_scale` raises the
  grip it keeps to that power (`apex_tire::Wet`, 1 = the FF1600's).

## Tire slip

- Slip angle: `tan(alpha) = -v_y / |v_x|` (contact-patch velocities in the
  wheel frame). Positive alpha gives positive (leftward) Fy.
- Slip ratio: `kappa = (omega * r_e - v_x) / |v_x|`. Positive means driving,
  negative means braking, and -1 is a locked wheel.
- Inclination (camber) `gamma` is positive when the top of the wheel leans
  left (+y), following ISO.
- Aligning moment Mz is about +z (up). For positive alpha it is negative: it
  turns the wheel back toward its direction of travel.

## Time

Physics runs on a fixed step from `apex_core::clock::FixedStep`. Nothing in
physics reads wall-clock time. Same inputs give same outputs: avoid
`HashMap` iteration order, uninitialised data and thread races in sim code.
