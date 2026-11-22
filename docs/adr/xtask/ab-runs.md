# A/B runs alternate sides, fall back to printed numbers, and judge shots against the base's own noise

- Status: accepted
- Code: `tools/xtask/src/ab/mod.rs` (the run loop, `ShotDiff::beyond_noise`)
- Issues: none named

## Context

Timed runs share the machine with other agents; old bases predate
`--summary`; the preview runs in real time.

## Decision

- Repeats alternate, base then now, so a busy machine weighs on both
  sides alike.
- A base whose tool is older than `--summary` is run again without it,
  and what it prints is compared.
- With two or more base runs, the same shot's change between two base
  runs is the noise: a shot counts as changed only beyond it, since the
  preview runs in real time and a moving car's shot lands a frame apart.

## Consequences

Timed A/Bs need `--repeats` of at least 2 for the shot noise and the
alternation to mean anything.
