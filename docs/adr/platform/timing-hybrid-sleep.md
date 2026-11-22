# kHz loops sleep on a high-resolution timer, then spin the last 250 us

- Status: accepted
- Code: `crates/platform/src/timing.rs` (`PreciseSleeper`, `SPIN_THRESHOLD`, `set_current_thread_time_critical`)
- Issues: none

## Context

`std::thread::sleep` on Windows has ~1 ms or coarser granularity, which is
useless at 1 kHz (physics, force feedback).

## Decision

Sleep on a high-resolution waitable timer until shortly before the
deadline, then spin the last stretch: below 250 us remaining the loop
spins instead of asking the OS. That gives microsecond-level wakeups
without burning a whole core.

## Consequences

Each kHz thread spins up to 250 us per tick.
