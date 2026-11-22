# Track replay drives the recorded line with a path follower, not the recorded steering

- Status: accepted
- Code: `tools/ffb-replay/src/track.rs` (`replay`, `MIN_SPEED`, `LOST_BY`, `QUIET`, `Compare`)
- Issues: none named

## Context

`ffb-replay track` compares the steering-torque rumble on kerbs with
point-contact and enveloping tyres on the track the session was driven
on. Replaying the recorded steering open loop leaves the road within
seconds on a track.

## Decision

- A path follower drives instead: pure pursuit on the recorded line
  (track distance and offset), the recorded speed through throttle and
  brake, and the recorded gear. The car rides the same kerbs as the
  driver did, but the steering angle is the follower's, so compare
  statistics, not samples.
- Spins, stops (under 4 m/s) and excursions past `--max-offset`
  (default 7 m) are not a line to follow. There, wherever the follower
  falls 3 m off the line for 0.5 s, and wherever the replayed car itself
  spins or stalls (under 4 m/s forward), the car is put back on the
  line at the next clean second of the recording, and the first 1.5 s
  after each restart are left out of the statistics.
- `--lines` compares unpainted lines (grip 1) with the track's
  painted-line grip, both enveloping; `--wet W` sets the wetness for
  both runs.

## Consequences

The rumble numbers describe the follower's line through the kerbs,
which is near but not equal to the driver's.
