# The robot measures its car before it plans, and plans its speeds from that car's grip, drive and drag

- Status: accepted
- Code: `tools/drive/src/autopilot.rs` (`CarFeel`, `CarFeel::of`, `drive_curve`, `scrub_slip`, `SCRUB_SHARE`, `downforce_growth`, `Plan`, `Plan::limits`, `Plan::profile_at`, `Plan::fuel_per_lap`, `Autopilot::GRIP_SHARE`, `Autopilot::grip_of`, `CREST`)
- Issues: APE-20, APE-189, APE-215, APE-438, APE-442, APE-460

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
  - Its scrub (APE-460): on the same ramp steer as the understeer gradient, the axles' slip angles weighted by their weight share when the car reaches `SCRUB_SHARE` = 0.6 of its grip. A cornering tire's force leans back by its slip angle, so the profile takes `scrub * a_y` off the drive where the power limits it (`GripLimits::cornering_drag`); where grip limits it, the friction circle already holds that force. The slip angles grow faster than the lateral acceleration, so `a_y * slip(a_y)` would be quadratic, but the FF1600 at full throttle on lap 3 at grip:1 lost 0.19, 0.34, 0.30, 0.30, 0.41 m/s^2 at 6-8, 8-10, 10-12, 12-14, 14+ m/s^2 against the straights' acceleration in the same gear: about linear, 0.027-0.038 of a_y. The slip at 0.6 of the grip, 0.027 rad for the FF1600, matches that across the range; the quadratic estimate gave twice the loss at 14 m/s^2.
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

A change to the car's grip, aero, drive or tires moves the robot's plan and so its lap times; that is intended. The 60 m/s floor on the speed cap and `GRIP_SHARE` are tied to the FF1600 and keep its laps unchanged.
