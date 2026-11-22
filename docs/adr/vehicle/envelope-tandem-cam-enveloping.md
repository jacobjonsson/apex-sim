# The tire feels the road through Schmeitz's tandem elliptical cams on samples fixed to the ground

- Status: accepted
- Code: `crates/vehicle/src/envelope.rs` (`TireEnvelope`, `TireEnvelope::new`, `TireEnvelope::effective`, `TireEnvelope::contact`, `Cam`, `Effective`, `NEGLIGIBLE`), `crates/vehicle/src/model.rs` (`CarModel::envelopes`), `crates/vehicle/src/ground.rs` (`Ground`), `crates/tire/src/tire.rs` (`Enveloping`)
- Issues: APE-391

## Context

A tire rides over kerbs, seams and steps shorter than its contact patch:
it bridges them, and starts to rise before its centre reaches a step. A
single road point under the wheel centre gives a harsh, wrong input:
point contact felt every bump at full height and every step as an
instant jump in height (an impulse in the unsprung mass's velocity).

## Decision

The road is filtered over the patch with Schmeitz's tandem elliptical cams
(Pacejka, *Tire and Vehicle Dynamics*, ch. 10), in the wheel's plane:

- Two cams, `l_s` apart along the wheel's heading (`shift` x the contact
  length), centred on the contact point. Each is the lower half of a
  super-ellipse with half-length a_e, height b_e and exponent c_e,

  ```text
  (|x| / a_e)^c_e + (|z| / b_e)^c_e = 1
  ```

  and rests on the road: its lowest point sits at the highest
  `road(x) - drop(x - x_cam)`, where `drop(u)` is how far the cam's
  surface is above its lowest point at offset u.
- Effective height = mean of the two cams; effective slope = their
  difference over `l_s`. The effective plane replaces the point contact's
  (its lateral tilt is kept: the cams are 2-D, in the wheel's plane).

```text
drop(u) = b (1 - (1 - (|u| / a)^c)^(1/c))

d drop/du = (b/a) t^(c-1) (1 - t^c)^(1/c - 1),  t = |u|/a
offset where the slope is m, with w = t^c:
  (w / (1 - w))^((c-1)/c) = |m| a / b
```

The tire file's parameters (`Enveloping`) follow the dimensionless TNO
.tir `ELLIPS_*` keys (cam lengths relative to the unloaded radius). The
cams are fixed at the tire's static load (`CarModel` builds one envelope
per tire at load).

The road is sampled every ~2 cm along the heading, at points fixed on the
ground (multiples of the spacing along the heading line, not offsets from
the moving wheel), and taken as straight between samples. The sample
spacing is shrunk so both cam centres fall on a sample. Each cam's rest
height on that polyline is found exactly: the drop is convex, so on each
segment the gap is concave and peaks where the drop's slope matches the
segment's, in closed form. Rolling straight over an edge, the polyline
stays put and the cams move continuously; samples that moved with the
wheel would re-cut the edge every 2 cm and climb it in a staircase.

Heights are taken relative to the tangent plane under the contact point,
so a plane (any slope or bank) passes through unchanged: flat ground gives
exactly the point contact's results. Changes below `NEGLIGIBLE` (1e-9 m or
-) leave the point contact as it is, so planes stay bit-identical rather
than picking up rounding noise. This relies on every ground's height being
its contact's height, bit for bit (a test checks it for each `Ground`;
the rule is `core/surface-ground-queries.md`'s): the envelope samples
heights where the point contact takes whole contacts.

Each sample is asked from the same height above the plane as the centre
query, so overlapping surfaces resolve the same way. Road points that
could touch a cam only higher up than `max_step` are ignored: the samples
reach only as far as a road point `max_step` high could touch a cam, which
bounds the search length and the cost (at most `MAX_SAMPLES`, 40, per tire
per step).

## Consequences

Bumps shorter than about two sample spacings (~30 mm) are not resolved at
all; the track has no road detail that short. A 20 mm step starts to lift
the tire ~0.1 m before the contact point reaches it, with no overshoot.
The cams do not change with load. The default cam parameters are
estimates in the range used for car tires, not a fit to the FF1600 tires:
that needs cleat or step tests.
