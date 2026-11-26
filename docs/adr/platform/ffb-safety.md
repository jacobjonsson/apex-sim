# The FFB thread owns the safety policy, so the wheel is safe even if physics hangs

- Status: accepted
- Code: `crates/platform/src/ffb_policy.rs` (`OutputPolicy::physics`, `OutputPolicy::ramp`, `OutputPolicy::mix`), `crates/platform/src/ffb.rs` (`FfbConfig::output_policy`, `FfbConfig::max_output`, `FfbConfig::stale_timeout`, `FfbConfig::ramp_in`, the thread loop), `crates/platform/src/dinput.rs` (`Device` drop), `crates/platform/src/console.rs` (`install_ctrl_c_handler`)
- Issues: none

## Context

A direct-drive wheel can spin hard and hurt someone. Physics may hang,
crash or stop calling `set_torque`, and the user may press Ctrl+C.

## Decision

- The policy runs on the FFB thread, not in physics. The physics target
  is clamped to -1..=1 and then scaled by `max_output` (so a target of 1
  reaches `max_output`, not full scale: raising it makes the rack force
  stronger, and physics clips at a target of 1 whatever it is). It is
  ramped in from 0 over `ramp_in` (default 500 ms) after start, and cut to
  zero if physics stops updating for `stale_timeout` (default 50 ms).
- The soft lock and column feel are added unscaled on top, and the sum is
  clamped to +-`max_output`, so `max_output` is also a hard cap.
- The end stop is local and safe on its own, so it stays active while
  physics is stale; the cap still applies. The column losses are local
  and dissipative, so they stay on too, but only on a fresh wheel speed:
  a speed frozen by a failed poll would hold a constant push on the rim,
  which is no longer dissipative.
- Before the device is released the effect is zeroed, stopped and
  unloaded, so a crash or early exit never leaves the wheel holding a
  force. Dropping the `ForceFeedback` handle stops the thread and zeroes
  the force.
- Ctrl+C and console close set a flag instead of killing the process, so
  FFB tools can zero the wheel force on the way out instead of being
  killed mid-effect.

## Consequences

A physics hang costs at most `stale_timeout` of the last force. The
policy is tested device-free; changing it needs no wheel. It is pure
(`ffb_policy.rs`), so `ffb-replay signal` runs the same code on a virtual
clock and checks its output (`ffb-replay/signal-virtual-wheel.md`).
