# The robot measures its car before it plans, and plans its speeds from that car's grip, drive and drag

- Status: accepted
- Code: `tools/drive/src/autopilot.rs` (`CarFeel`, `CarFeel::of`, `drive_curve`, `scrub_curve`, `grip_fade`, `axles`, `hysteresis_drag`, `resistance_of`, `downforce_growth`, `Plan`, `Plan::limits`, `Plan::profile_at`, `Plan::fuel_per_lap`, `Autopilot::GRIP_SHARE`, `Autopilot::grip_of`, `CREST`)
- Issues: APE-20, APE-189, APE-215, APE-438, APE-442, APE-460, APE-520, APE-523

## Context

The robot was first tuned in the FF1600. To drive another car (or the FF1600 after a change) as hard as that car allows, its plan must come from the car it drives, not from constants (APE-215).

## Decision

- **What it measures** (`CarFeel::of`, once per car):
  - The understeer gradient: a slow ramp steer at 8 deg/s at the wheel at 20 m/s, the road-wheel angle above the kinematic one from 0.1 to 0.4 g, as `apex_vehicle::validation::ramp_steer` measures it.
  - The drive force at full throttle (APE-20): from rest on the flat, the robot shifting and holding the wheelspin, its acceleration through each whole m/s plus the robot's own drag and rolling resistance estimate, so the profile, taking that off again, gives the car's own acceleration with its shifts and driveline. Up to 60 s, or until it gains no whole m/s in 3 s; there it just holds the drag, and above, the drive falls as that power over speed. The plan used to take peak power less 10 %, which the car never reached: the robot was always behind its plan out of corners.
  - Downforce growth with speed, per axle: held at 60 m/s on the flat for 1.5 s, the aero map's coefficients over the last half second against the car file's:

    ```text
    downforce(v) = downforce_car_file * (1 + growth * v^2)
    ```

  - The front tires' peak slip angle at their static load.
  - Its grip [g]: the most lateral acceleration it holds on chassis-rig's slow ramp steer at 72 km/h, tires warm (the `max_lateral` validation target; APE-438, APE-442).
  - Its scrub (APE-460, APE-520): on the same ramp steer, now on to its grip, the axles' slip angles weighted by their weight share at each tenth of the grip (0, 0.1 .. 1), as `GripLimits::cornering_drag` takes it (`track/racing_line-min-curvature-speed-profile.md`): the slip at the share of the plan's lateral grip a corner uses, rescaled by pace over grip so a slower pace slips as little as the car does there, plus the tires' rolling loss under cornering force (`hysteresis_drag`: their rolling resistance, constant and with speed, times `hysteresis_force_share`, weighted by axle share). APE-460 took one slip, at 0.6 of the grip, for every corner. At grip:1 on lap 3 at Zandvoort, at full throttle, both cars then fell short of the plan's acceleration by 0.1-0.3 m/s^2 at 8-12 m/s^2 lateral, 0.4-0.5 at 12-16 and 0.8-0.9 at 16-20 (F4), the straights within 0.03: the slip grows faster than the lateral acceleration (FF1600: 0.022 rad at 0.5 of its grip, 0.041 at 0.8, 0.08 at 1), and the slicks' hysteresis loss takes another ~0.018 a_y at 45 m/s. With the curve and the rolling loss the shortfall is 0.03-0.2 m/s^2 up to 16 m/s^2. A single slip at 0.6 of the grip had matched the FF1600's losses only because they were compared with the straights' acceleration in the same gear (APE-460).
  - Its grip fade (`grip_fade`, APE-523): the same ramp steer at 30, 40, 50 and 60 m/s (`validation::ramp_steer_at`), the lateral acceleration held at each speed over that at 20 m/s, divided by what the plan's axles give for the same speeds (`AxleGrip::grip` on the weight plus downforce), at most 1. The plan's lateral grip at a speed is multiplied by it (`Fade`, `racing_line-min-curvature-speed-profile.md`), but only as far as the pace asks more than the car holds: the fade at a pace is `min(1, fade * grip / pace)`, so at the reference pace (0.832 of the grip) both cars plan as before. F4: 1, 0.991, 0.996, 0.990, 0.967; FF1600: 1, 0.999, 0.985, 0.968, 0.969 (its drive against drag takes rear grip at speed).
- Drag and rolling resistance (`resistance_of`, APE-520): air drag with the car file's `drag_area`, and the tires' rolling resistance at that speed (weighted by axle share) on the weight plus the downforce; it was a flat 0.015 g. The drive curve adds it and the profile takes it off again, so on the flat at the car file's weight it cancels; it matters for braking, fuel and a heavier car.
- **Grip limits** (`Plan::limits`): each axle's downforce per unit of the mass it carries, growing with speed, and its tires' load sensitivity at their static load; the weaker axle for its share sets the cornering limit (APE-215: a car's downforce split need not match its weight split). The pace is the grip at the car file's weight; for a heavier car (fuel aboard) the load sensitivity takes a little off:

  ```text
  mu = pace_g * g * (1 + (wf * s_front + (1 - wf) * s_rear) * (m / m_file - 1))
  ```

  Traction is the driven axles' static load (the profile adds the load transfer): rear drive mu (1 - wf), front drive mu wf, all-wheel drive mu. The speed cap is where the measured drive meets drag, but at least 60 m/s, the speed the FF1600 was always planned under.
- **Crests**: the robot plans for `CREST` = 1.15 times the unloading the vertical curvature gives. Over a crest the body's momentum lifts the car off its springs: a measured car came down to 0.32-0.35 of its weight against 0.38-0.42 planned (APE-215).
- **Fuel**: with a tank, a second profile at a full tank; the robot drives between the two by the fuel aboard. The fuel a flying lap burns (APE-189): wherever the profile needs drive, the engine makes that power through the driveline (0.9, as the profile's power limit) and overcomes its own friction and pumping at 85 % of the limiter (the robot shifts near it); on the brakes and the overrun it burns nothing; times the tank's indicated consumption (`CarParams::indicated_sfc`).
- **Pace**: `--pace grip[:SHARE]` plans at a share of the car's own grip. `GRIP_SHARE` = 0.832 is the reference pace's 1.1 g over the FF1600's 1.322 g ramp-steer limit, so the FF1600 as it is drives as before and a car with more or less grip plans for it (APE-438).
- **Learning ceiling** (APE-442): the factor the robot may learn is at most the root of the car's grip over the plan's pace (a factor f asks for about f^2 of the plan's grip, `learn-speed-factors.md`), and never past `learn::FACTOR_MAX`.

## Consequences

A change to the car's grip, aero, drive or tires moves the robot's plan and so its lap times; that is intended. The grip is the ramp steer's at 72 km/h, which already holds that speed's downforce, and the plan adds the downforce from zero: at speed it plans more than the car holds on a constant-speed ramp steer (F4 at 55 m/s: 19.1 planned, 17.5 m/s^2 held; FF1600 12.9 against 12.2, the drive for drag and scrub taking rear grip). A plan of the held grip was honest but slower: the F4's grip:1 lap 1:41.78 -> 1:42.62, the default pace 1:50.55 -> 1:51.95, because the robot never drives past its plan where the car has more (APE-520). So the plan keeps the ramp's grip at 20 m/s, as the robot holds it in slow corners, and only its growth with speed follows what the car holds (the fade, APE-523): at the full grip the F4's plan at Zandvoort 1:41.157 -> 1:41.311, the FF1600's 1:53.139 -> 1:53.217, the robot's laps not slower (with the late braking on straights, `autopilot-racing-controls.md`: F4 1:41.658, 0.35 s over its plan, was 0.63; FF1600 1:53.458, 0.24 s, was 0.34). A learning ceiling over the fade (the factor up to `sqrt(grip / (pace * fade))`) made the F4 0.2 s faster on lap 3 but put the FF1600 off on Hugenholtz; raising it only on the stations where the plan is corner-limited changed nothing in three laps. The 60 m/s floor on the speed cap and `GRIP_SHARE` are tied to the FF1600 and keep its laps unchanged.
