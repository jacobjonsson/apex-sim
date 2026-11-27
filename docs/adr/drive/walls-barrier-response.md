# Barriers are hard, damped walls per material: concrete stays crushed, rails, tyres and fences spring back

- Status: accepted
- Code: `tools/drive/src/walls.rs` (`answer`, `*_UNLOAD`, `of_scenery`, `Barriers::before_step`, `Barriers::kingpin_kick`, `MAX_KICK`), `tools/drive/src/scenario/list.rs` (`BARRIER_HIT_25`)
- Issues: APE-29, APE-30, APE-191, APE-277, APE-357, APE-480

## Context

Every solid barrier of the scenery (mapped from OpenStreetMap and measured
in the LiDAR where the track has a scenery file, APE-357, plus the guard
rails, tyre walls, pit wall and catch fences placed from the track) is cut
into `apex_vehicle::contact::Wall`s, one per polyline segment. Each needs
a thickness, stiffness, damping, friction and unloading that make a hit
look and feel like what it is made of.

## Decision

Stiffness is per metre of overlap for one capsule against the slab, so it
sets how far a hit goes in and how hard it peaks: into concrete at 20 m/s,
~0.3 m and ~100 g; into tyres about twice as deep at two-thirds of the
peak (`contact.rs`' tests).

```text
kind          half [m]  k [N/m]  c [N s/m]  mu    unload
guard rail    0.15      1.0e6    4.0e3      0.35  0.15
tyre wall     0.6       2.0e5    3.0e3      0.6   0.25
wall          0.15      1.5e6    5.0e3      0.3   0.05
pit wall      0.2       1.5e6    5.0e3      0.3   0.05
fence         0.05      1.5e5    5.0e3      0.5   0.2
```

- Against concrete the overlap is the car crumpling, as car against car,
  and little comes back (it unloads at 5 %).
- A rail, tyres and a fence give themselves and spring back enough that a
  car is off them in 0.1-0.4 s, coming back at 0.03-0.22 of its speed
  (`contact.rs` scratch sweep, APE-191); a rail less than its share, as a
  hard hit bends it for good.
- Only what a car can reach is a wall (the barrier's `solid` flag,
  APE-357): a fence behind a rail, or one out in the dunes, is drawn but
  not hit.
- The contacts' moments about the front uprights (each force on a front
  wheel about the body's vertical through the wheel's centre) are taken in
  the pose the contacts were found in, before the step, and go into the
  step with the tires' kingpin moments (APE-30, APE-277); the kick's rim
  torque is capped at `MAX_KICK` (8 N m).
- With power steering, the torque for the force feedback is never more
  than the rack's (what the rim would carry unassisted, kick included) nor
  against it: the safety of a direct-drive wheel. Unassisted, the rim gets
  the rack's torque, kick included.

## Consequences

The trace names a wall's kind from these numbers (`kind_of`), so two kinds
must not share all five.

A hit's rebound is its speed back off the wall across it (the trace's
`away`, the body's velocity along the deepest contact's normal at the
hit's last step) over its closing speed into it; `barrier_hit_25`'s
`max_out` (0.35) bounds that, and the speed out must not exceed the speed
in (APE-480). Its total speed out against in would count what a glancing
hit keeps sliding along the wall: at 52 degrees into Zandvoort's tyres
(s 3460) the car comes back at 0.16 of its closing speed but keeps 0.36
of its speed.
