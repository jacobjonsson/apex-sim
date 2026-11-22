# barrier_hit_25 picks a tight bend that is not steeply banked

- Status: accepted
- Code: `tools/drive/src/scenario/list.rs` (`BARRIER_HIT_25`, its setup)
- Issues: none named

## Context

The scenario runs a car straight on at a bend into the barrier at 25 m/s
and checks that it stops, does not sit in the barrier and does not go
through.

## Decision

The site is a tight bend (radius under 50 m) whose banking is under
8 deg. On a steeply banked one (Zandvoort's Hugenholtzbocht, 10 deg) the
banking turns the car along before it reaches the barrier: a glancing
blow that keeps most of its speed, not the hit the scenario is for.

## Consequences

A track whose tight bends are all banked has no site for this scenario.
