# The soft lock and the column losses are rendered on the FFB thread

- Status: accepted
- Code: `crates/platform/src/ffb_policy.rs` (`SoftLock`, `SoftLock::new`, `SoftLock::at_car_lock`, `SOFT_LOCK_RAMP_DEG`, `ColumnFeel`, `ColumnFeel::at_rim`, `VELOCITY_FILTER_TAU`), `tools/ffb-replay/src/main.rs` (`HandsOff`, `PHYSICS_DELAY_MS`, `FFB_DELAY_MS`, `spin_down`, `Placement`), `tools/ffb-replay/src/end_stop.rs` (`Hand`, `Loop`, `hold`), `crates/platform/src/ffb.rs` (`OutputWindow`)
- Issues: APE-474

## Context

A stiff virtual wall is a stability problem. With loop delay `T`, a wall
of stiffness `K` needs damping above roughly `K * T / 2` or it bounces
(Colgate & Schenkel's passivity condition for sampled virtual walls).
Computed in physics, `T` was several ms plus a velocity filter, and the
wall chattered at ~10 Hz.

The column's friction and damping act on the wheel's speed too. Computed
in physics, they reach the rim through physics' whole delay (read, step,
hand over, write, device); computed on the FFB thread, through about one
tick. `ffb-replay hands-off` is the rig behind putting them on the FFB
thread: a simulated rim (its inertia only, no hands) driven by the rack
torque through physics' delay and by the column losses through either
thread's.

## Decision

- The end stop at the car's steering lock is rendered on the FFB thread
  from the freshest wheel position, so `T` is about one tick.
- Its damping time constant is 40 ms (`damping = 0.04 * stiffness`): about
  critically damped (zeta ~0.7) for a hands-off rim on a ~12 N m base, and
  ~20x the passivity minimum (stiffness * delay / 2 with ~4 ms effective
  delay).
- The wall reaches full force 12 degrees past the lock
  (`SOFT_LOCK_RAMP_DEG`; it was 10 until APE-474), a margin against a
  hand holding the rim on it (below).
- The wheel speed for the damping is low-passed with a 3 ms time constant:
  every ms of filter delay eats into the wall's stability margin.
- Column friction (Coulomb, built up over `friction_speed` by tanh) and
  viscous damping, the car's rack and column losses, are rendered there
  too: they depend only on the rim's own motion and want the freshest
  velocity. Friction changes sign with velocity, and with physics' several
  ms of delay and a 10 ms velocity filter it lagged the rim's reversals and
  fought it.
- Units: the wheel axis (-1..=1 of full rotation), axis units/s and
  output fractions.

**The hands-off rig** (`ffb-replay hands-off`):

- Default delays: physics about 12 ms with device filtering (as
  estimated for the old soft lock, which chattered at about 10 Hz); the
  FFB thread about one tick (2 ms). Physics steps at its own rate and
  its torque is held between steps; the FFB thread runs at 1 kHz.
- Stability: the losses' slope at rest is a delayed damper on the
  rim's inertia,

  ```text
  slope = friction / friction_speed + damping
  stable only while slope * delay / inertia < pi / 2
  ```

  so more delay leaves less room for a crisp (narrow tanh band)
  friction. On a free rim flicked at 3 rad/s a crisp friction makes a
  limit cycle computed in physics and a clean stop on the FFB thread.

**The end-stop rig** (`ffb-replay end-stop`, APE-474): the rim (its
inertia plus a hand's) held on the wall by a hand, a spring-damper
towards a point past the lock, with the car's rack torque through
physics' delay, in closed loop through `OutputPolicy::mix` at 1 kHz;
the position read 16-bit and optionally late, the output applied late.
Four hands (light, firm, stiff, loose grip), parked and at 40 km/h.

- At the FFB thread's delay (2 ms) every hand holds the rim still,
  with either ramp. A logged session's chatter at the lock (37 Hz in
  `ffb-replay signal`) is mostly the replay's prescribed rim, whose
  speed steps every 10 ms log row.
- The margin is the loop delay. Past it the wall chatters at 10 to
  20 Hz, near full scale. Damping trades against stiffness: a damper
  with delay `T` on inertia `J` wants `damping * T / J` well below
  pi / 2, and the spring with delay wants damping above about
  `stiffness * T`. So the margin grows with the root of
  `J / stiffness`, and the lightest rim with the loosest grip goes
  first.
- Output delay at which that worst case (0.025 kg m^2 with the hand,
  loose grip) starts to chatter, by position-read delay:

  | position read | 10 degree ramp | 12 degree ramp |
  | --- | --- | --- |
  | on time | 8 ms | 10 ms |
  | 4 ms late | 3 ms | 6 ms |

  With a 0.04 kg m^2 rim both ramps start at 16 ms (10 ms with a late
  read). Halving the damping instead (20 ms) also moves the onset to
  6 ms, but a flicked rim with no hand then rebounds four times
  (`soft_lock_settles_where_the_old_one_chattered` allows one), and
  damping only on the way in does no better than the wider ramp.
- `session.csv` logs what the FFB thread sent (`ffb_final` and its
  minimum and maximum over the row's 10 ms, `ffb_soft_lock_peak`)
  beside the physics command (`ffb_output`), so a session shows what
  the wall did, not only what physics asked for.

## Consequences

Both terms only dissipate, so they stay on when physics stalls (see
`ffb-safety.md`). The column's friction can be tuned crisper than
physics' delay would allow. Anything that adds delay on the FFB path
narrows that margin.

The wall gives 2 degrees more before it pushes back fully. If a rig still
chatters at the lock, its loop is slower than this rig assumes: look at
`ffb_final_min`/`ffb_final_max` in its session, then try `end-stop
--position-delay` and `--output-delay` to find the delay that matches.
