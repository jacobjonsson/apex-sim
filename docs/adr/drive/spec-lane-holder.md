# A spec's lane holder adds an integral to pure pursuit, and the kerb lane stays on the asphalt before the kerb

- Status: accepted
- Code: `tools/drive/src/scenario/spec.rs` (`Timeline`, `LOOK_AHEAD`, `LANE_KI`, `LANE_I_MAX`, `KERB_BLEND`, `kerb_lane`)
- Issues: APE-333, APE-442

## Context

A spec's timeline can steer the car to hold a lane (the racing line, the
centreline, a kerb). Pure pursuit alone leaves the car wide of its lane by
the understeer's share of the steering: about a metre at 1.1 g on a 40 m
circle.

## Decision

- The lane holder is pure pursuit `LOOK_AHEAD` (15 m) ahead plus the
  integral of how far off the lane the car is, gain `LANE_KI` (0.02 rad of
  road wheel per m s), the integral's contribution capped at `LANE_I_MAX`
  (0.1 rad).
- The kerb lane follows the racing line, blends over `KERB_BLEND` (30 m)
  onto the kerb so the wheels on its side are `kerb_overlap` onto it, and
  is back on the line by the kerb's end (over its last 30 m, or half of
  it), so no wheel runs on beyond it onto the grass. Before the kerb starts
  there is grass past the edge, so there the lane takes the wheels only to
  the asphalt's edge (APE-442: with the wheels aimed 0.4 m past it from
  30 m out, a racing line nearer the edge at Tarzan's entry put a wheel on
  the grass for 0.3-0.6 s before the kerb on every seed).

## Consequences

ff1600_kerb's lane stays off the grass before the kerb, so its numbers are
the kerb's, not the verge's.
