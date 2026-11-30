# The robot driver has a racing-line mode and a centreline mode, turns itself round after a spin, and learns its speeds lap to lap

- Status: accepted
- Code: `tools/drive/src/autopilot.rs` (`Autopilot`, `Autopilot::racing`, `Autopilot::new`, `Autopilot::recover`, `Recovery`, `RECOVER_*`, `STUCK_TIME`)
- Issues: APE-232, APE-233, APE-234, APE-386

## Context

The robot drives `drive preview`, `drive lap`, the bench and the scenarios: the sim's test driver, alone on the track (practice only, APE-386). It has two jobs that pull apart: drive the car near its limit (lap times, FFB baselines, thermal laps), and drive it gently over the whole surface (kerb, enveloping and near-limit tests).

## Decision

- **Racing line** (`Autopilot::racing`, the drive tool's default): a minimum-curvature line within the track width (less half the car's track and a margin), refined corner by corner towards minimum time for the car (APE-232, `RacingLine::minimum_time`), with a speed profile from the car's grip, power and drag (`apex_track::racing_line`). Steering follows the line's curvature with feedback on the lateral and heading error; the pedals follow the profile with feedforward braking (`autopilot-racing-controls.md`).
- **Centreline** (`Autopilot::new`, `--centreline`): pure pursuit on the centreline (or a fixed offset from it), slowing for bends well inside the car's limits, so a lap exercises the whole surface pipeline (elevation, banking, kerbs) without drama. The kerb, enveloping and near-limit tests depend on it.
- Both shift by rpm and press the starter when stalled.
- **Spin recovery** (APE-234): it begins when the car stands or crawls (under 4 m/s) facing more than 60 deg off the lap, or has stood still for 3 s with its foot on the throttle (against a barrier, beached). Then:
  - Turn: moves at a crawl (2 m/s) at 0.95 of full lock, forward and in reverse, each rotating it the same way (forward turning towards the lap, reverse with the opposite lock). A move ends where the track's edge (less 0.3 m) would be under its nose or tail (looked for 3 m ahead of or behind the car's centre), after 8 m, or where it has not moved for 1.5 s (a barrier). Stuck facing along the lap, it reverses one move straight out first.
  - Wait: facing within 35 deg of the lap, on the brake until it is in first; rolled 50 deg off again, it turns again.
  - Go: racing again, its line moved across to where the car is and eased back at the usual rate, so it rejoins from where it stands.
  - After 40 s (`RECOVER_GIVE_UP`) it stops trying and stands on the brake for its marshal (`crate::marshal`), which steps in only then.
- **Learning** (APE-233, `crate::learn`): a factor on the speed profile per 50 m (`learn-speed-factors.md`). It learns from a lap only once it has driven 1.5 laps' length (`LEARN_AFTER`), not from the first lap from rest.

## Consequences

Lap times from the racing robot move with every change to the car, its plan and its learning; the centreline robot's are a steadier reference for surface tests. The robot lap windows (`[[robot_lap]]` in each car's targets file) are judged against the racing robot.
