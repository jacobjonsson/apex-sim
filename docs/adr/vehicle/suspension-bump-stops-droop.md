# Bump rubbers are progressive with rate-independent hysteresis and faded-in damping; the droop stop only pulls

- Status: accepted
- Code: `crates/vehicle/src/suspension.rs` (`BumpStop`, `BumpStop::force`, `BumpStop::hysteresis_force`, `BumpStop::damping_force`, `BUMP_STOP_MAX_RATE`, `HYSTERESIS_RATE`, `RUBBER_DAMPING_ONSET`, `DroopLimit`, `DROOP_STOP_RATE`)
- Issues: APE-237

## Context

Bump rubbers stiffen as they squash and lose energy, but a force that
jumps between loading and unloading curves chatters, and a loop that
depends on the step rate differs between 1 kHz and 360 Hz. The droop stop
must hold the wheel without exciting a mode the step cannot resolve.

## Decision

**Progressive rubber.** A bump rubber starts carrying load `gap` into bump,
its rate rising with the square of its compression, up to 10 x its touch
rate (the rubber goes solid), then straight on at that rate:

```text
rate(x) = rate (1 + (x / progression)^2),  capped at 10 rate
```

**Hysteresis.** With `hysteresis` the rubber pushes harder squashing than
recovering, like real rubber: a hysteresis force that follows the travel
at twice the rubber's rate and saturates at +-`hysteresis` x the elastic
force (a spring and a slider in series, rate-independent). Reversing walks
it smoothly from the loading curve to the unloading one over about
`hysteresis` x (force / rate) of travel, so a small vibration is elastic,
there is no step in force to chatter on, and the loop is the same at any
step rate. A full squash and release loses about 2 `hysteresis` of the
elastic energy.

**Damping.** With `damping` the rubber also loses more the faster it is
squashed: `damping` x its rate relative to where it touches (a
Kelvin-Voigt rubber: the damping stiffens with it), faded in over its
first 2 mm, so its face meets the stop gradually and the force has no step
at contact. The car adds it to the elastic and hysteresis forces and keeps
the sum >= 0: a rubber recovering faster than it can follow lets go, it
never pulls.

**Droop limit.** The damper at full extension (or a droop strap) holds the
wheel to the body below `droop` of rebound travel: a stiff, damped stop
that can only pull the wheel up, never push it away. Its rate is 5e5 N/m,
a stiff rebound rubber (2 mm under a 1000 N corner); its ~30 Hz mode
against a 14-16 kg wheel is resolved at 360 Hz too. Both stops act along
the travel, like the spring.

## Consequences

The rubber's energy loss does not depend on the step rate. A stiffer droop
stop would need its mode checked against the slowest step rate.
