# Ground queries pick the highest surface near the wheel, and height matches contact bit for bit

- Status: accepted
- Code: `crates/core/src/surface.rs` (`Surface::contact`, `Surface::height`, `Surface::contacts`)
- Issues: none

## Context

Tracks can overlap (a bridge over a road), and the tire envelope
(`apex_vehicle::envelope`) samples only heights along a patch, many per
step.

## Decision

- `contact(p)` returns the ground at the horizontal position of `p`.
  Where surfaces overlap, the highest one not far above `p` wins, so
  callers pass a point near the wheel, not high above it.
- `height(p)` equals `contact(p).point.z` bit for bit, without the normal
  and the material. An implementation may override it for speed, but not
  change its value.
- `contacts` takes the four wheels in order [FL, FR, RL, RR] in one call.

## Consequences

A ground whose `height` differs from its `contact` makes the envelope and
the contact disagree.
