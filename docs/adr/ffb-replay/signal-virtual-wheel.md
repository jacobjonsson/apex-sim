# ffb-replay signal runs the FFB thread's own policy on a virtual clock and judges the output against injected faults

- Status: accepted
- Code: `crates/platform/src/ffb_policy.rs` (`OutputPolicy::mix`, `WheelSpeed`, `RimScale`, `quantize_force`), `tools/ffb-replay/src/virtual_wheel.rs` (`run`, `Fault`, `script_steering`), `tools/ffb-replay/src/signal.rs` (`analyse`, `Limits`, `oscillation`, `reproducibility`), `tools/ffb-replay/src/suite.rs` (`judge`, `expected_check`)
- Issues: APE-345

## Context

The force at the rim comes from the physics' command, then the FFB
thread's safety policy, soft lock and column feel (`platform/ffb-safety.md`,
`platform/ffb-soft-lock-and-column.md`). Agents and CI cannot hold a
wheel, and the real thread runs on wall-clock time, so its output is not
repeatable. A check of that output needs the same code on a clock that
does not depend on the machine, and proof that it finds the faults it is
meant to find.

## Decision

- The per-tick mixing (policy, ramp-in, stale cut, soft lock, column,
  caps) and the wheel-speed filter live in `ffb_policy.rs`, compiled on
  every platform. The FFB thread and the virtual wheel both call
  `OutputPolicy::mix`, so the analysed output is the thread's own. The
  virtual wheel opens no device: `ffb-replay` never builds a
  `ForceFeedback`.
- Clock: physics steps at 1 ms; the FFB tick reads the newest command
  half a step later (command age 0.5 ms). Writes are counted as the
  thread counts them, when the quantized force changes.
- The drive is a 10 s script at 100 km/h (weave 0.5 Hz 40 deg, a 60 deg
  step in 0.15 s, a chirp 0.5 -> 3 Hz 30 deg), every onset smoothstepped
  so the rim's speed never jumps: an instant change of rim speed makes
  the column's damping force jump, which is the script's fault, not the
  car's. A logged session can replace it (open loop, as the replay).
- Checks, on the output (device units, full scale 1):

  ```text
  unsafe output   non-finite or |output| > max_output       never excused
  non-finite      a non-finite command (the policy zeroes it)
  timing          tick interval > 1.5 periods; fresh command older than 5 ms
  stale           the policy cut the command (older than 50 ms)
  discontinuity   |output step| > 0.03 per tick              clean max 0.011
  clipping        |command| > 1 for 10 ms or more
  oscillation     a tonal peak above 8 Hz with amplitude > 0.01
  irreproducible  a second run differs in any bit
  ```

  Oscillation: 512-tick Hann windows every 128 ticks, linear trend
  removed, radix-2 FFT. A peak counts only when it is 4x the mean of the
  bins 3 to 12 away: a steering step is broadband and was flagged at
  0.044 near 10 Hz before this, a sine sits in two or three bins. The
  run's averaged spectrum is written beside the trace, with rms by band
  (0-2, 2-8, 8-30, 30-100, 100-500 Hz; Hann noise bandwidth 1.5 bins).
  Neighbouring flagged ticks within 50 ms merge into one time window.
- Faults (`--inject KIND@SECONDS[:SIZE]`) enter where the real fault
  would: spike, nan, osc, clip and drift on the command; gap stops
  physics updating it; late skips the FFB ticks. Drift alters only the
  second run. Each kind has the check that must find it; the run passes
  when every fault is found in its time span (plus one analysis window)
  and every finding lies within one window of a fault. Without faults it
  passes only with no findings.

## Consequences

The suite proves the checks and the policy, not the wheel: USB timing,
the device's own filtering and the rim's response are out of reach
without hardware. The rim follows the script, so oscillation that needs
the loop closed through the rim (a hands-off wobble) belongs to
`ffb-replay hands-off`. The limits were set from the clean script's
numbers; a car whose clean drive trips them needs its limits looked at
before they are moved.
