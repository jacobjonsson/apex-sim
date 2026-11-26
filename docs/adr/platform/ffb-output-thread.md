# The wheelbase is driven from its own 1 kHz thread through latest-value atomics

- Status: accepted
- Code: `crates/platform/src/ffb.rs` (`ForceFeedback`, `start_with`, `set_torque_stamped`, `wheel_position_stamped`, `SimulatedWheel`, the thread loop), `crates/platform/src/ffb_policy.rs` (`quantize_force`, `WheelSpeed`)
- Issues: APE-12, APE-251

## Context

Measured on the SIMAGIC Alpha EVO: every change of force magnitude blocks
the caller for ~1 ms (one USB frame). Physics must never wait on that.

## Decision

```text
  physics thread(s)                    FFB thread (time-critical priority)
  ----------------                     ----------------------------------
  set_torque(t) --> [atomic target] --> read target, apply safety policy
  wheel_position() <-- [atomic pos] <-- poll wheel, publish position
                                        write force if it changed (~1 ms)
                                        sleep to the next 1 kHz tick
```

- Only the latest value matters: there is no queue, so a slow consumer
  never builds up latency.
- The DirectInput device is created on the FFB thread and never leaves it
  (its COM objects are not `Send`). A `SimulatedWheel` is likewise made on
  the thread that uses it, so its sleeper's timer stays there.
- A write is skipped when the force quantizes to the same device value as
  the last one (`quantize_force`): two such values are indistinguishable
  at the wheel, and the write blocks.
- A late tick resyncs its deadline rather than bursting to catch up.
- Latency (APE-12): every wheel poll is stamped; physics hands back the
  stamp of the oldest input a torque depends on, and the thread records
  input-to-write-returned and set-to-write-returned. Only the first write
  carrying a given physics update counts (later writes for soft lock or
  column changes deliver nothing new), and a stale target carries none.
- An optional output tap pushes what the thread computed each tick into a
  live-telemetry lane after the write: a few atomic stores, never waits,
  drops the row when the ring is full, and changes none of the tick's
  values.
- `SimulatedWheel` runs the same thread against no device, its writes
  blocking ~1 ms like the Alpha EVO's, for device-free timing checks. The
  regression test drives it from a stand-in physics loop at `drive`'s
  time-critical priority until it has a fixed number of writes: at normal
  priority a loaded machine starved it (APE-251: 646 steps in 600 ms
  instead of ~1130, 354 writes).

## Consequences

The force reaching the wheel is at most about one tick plus one write old.
See `ffb-safety.md` for what the thread does to the target.
