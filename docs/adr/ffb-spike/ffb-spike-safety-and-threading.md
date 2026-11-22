# The FFB spike caps its force, cuts out past 0.3 of lock and runs physics apart from the wheel's 1 kHz loop

- Status: accepted
- Code: `tools/ffb-spike/src/main.rs` (`MAX_ALLOWED`, `WATCHDOG_POSITION`, `spring`, `threaded`, `PHYSICS_HZ`)
- Issues: none named

## Context

`ffb-spike` proves a direct-drive wheelbase can be driven from Rust at
1 kHz and measures how well the loop holds its timing. Direct-drive
bases are strong enough to hurt someone.

## Decision

- `--max` is a fraction of the base's torque: default 0.10, capped at
  0.50 (`MAX_ALLOWED`). The force is zeroed on every exit path, and
  Ctrl+C stops at once.
- Watchdog: spring and damping both saturate, so past
  `WATCHDOG_POSITION` = 0.3 of full lock (135 deg each way on 900 deg)
  the spring is assumed to be pushing the wrong way and the force cuts
  out.
- `thread` mode has the production shape: physics on its own thread at
  360 Hz, deliberately not 1 kHz so the rates are decoupled, and the
  wheelbase on the FFB thread at about 1 kHz, connected only by atomics.

## Consequences

Only run with the wheel held (CLAUDE.md). A spring that should centre
the wheel but has its sign wrong stops at 0.3 of lock rather than
spinning the wheel to the stop.
