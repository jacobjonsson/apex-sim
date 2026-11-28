# The simulation takes sin, exp, powf and the other transcendental functions from libm, not the C library

- Status: accepted
- Code: `crates/core/src/fmath.rs` (`PortableMath`), `clippy.toml`
  (`disallowed-methods`), `#![deny(clippy::disallowed_methods)]` in
  apex-core, apex-tire, apex-track, apex-vehicle, apex-drive,
  apex-chassis-rig, apex-tire-rig, apex-ffb-replay, apex-props and
  `crates/platform/src/ffb_policy.rs`
- Issues: APE-487, APE-387

## Context

Rust's `f64::sin`, `exp`, `powf`, `atan2`, `hypot` and friends call the
platform's C maths library: the MSVC runtime on Windows, glibc on Linux,
Apple's libm on macOS. IEEE 754 only requires `+ - * /`, `sqrt` and
`fma` to be correctly rounded, so those libraries round some results
differently in the last bit. The physics is chaotic enough that a bit
grows: measured on CI (2026-11-28) Linux against Windows, the FF1600's
rigs parted by up to 6e-14 relative and a 120 s lap's steering slew by
1e-8, and five exact-digest tests could not pass off Windows. LLVM also
folds calls with constant arguments at compile time with the host's own
library.

## Decision

Every transcendental call in the crates that step, check or drive the
car goes through `apex_core::fmath::PortableMath`, an extension trait on
`f64` and `f32` whose methods (`psin`, `pcos`, `patan2`, `pexp`, `pln`,
`ppowf`, `phypot`, ...) call the pure-Rust `libm` crate (a port of musl's
maths library). Its results are a function of the input bits alone, the
same on every system and architecture. `default-features = false`
leaves out `libm`'s `arch` implementations, so no target-specific
instruction is picked; those only cover exactly rounded operations
anyway.

The method names differ from std's by the `p` (portable) prefix, as an
extension trait cannot shadow an inherent method. Clippy's
`disallowed_methods` lists the std forms; it is allowed workspace-wide
and denied crate by crate in the crates above, as `disallowed_types` is.
The renderer, the audio synth, the track importer and editor keep std's
functions: what they compute is not compared across systems.

`sqrt`, `mul_add`, `abs`, `floor`, `round`, `%` and `powi` stay std:
the first five are exactly rounded by IEEE 754 everywhere, and `powi` is
repeated multiplication (compiler-builtins on every target). Rust never
contracts `a * b + c` into a fused multiply-add on its own.

## Consequences

The FF1600 envelope, the exact-digest tests and `--twice` give the same
bits on Windows, Linux and macOS, x86-64 and arm64, so the Linux CI job
judges the full envelope and the reference can be saved on any system.
`libm` agrees with the MSVC runtime to an ulp and with glibc to 2 (the
test in `fmath.rs` allows 4);
the switch moved 281 of the reference's 547 values, at most 4.2e-8
relative (a front tire's thermal end temperature), the lap 3e-13 s.
`libm` is slower than the MSVC runtime for some functions (measured on
the PC, ns a call: `pow` 23 against 11, `hypot` 11 against 4, `exp` 5.5
against 2.8, `tanh` 9.6 against 5.5; `sin`, `cos` and `atan2` as fast or
faster). The step's hot `pow` calls were the engine's burn integral, now
`powi` and integrated once a step (vehicle/drivetrain-firing-pulses.md);
the physics step's p50 came out 6 % slower, within the perf gate.
A new std transcendental call in those crates fails clippy; a new crate
on the simulation path needs the `deny` line.
