# Each brush cell's friction limit is set once per step, and its heat is the slip power

- Status: accepted
- Code: `crates/tire/src/brush.rs` (`Brush::advance`, the friction-limit setup before the carcass solve, `BrushState::slid`)
- Issues: APE-168, APE-207, APE-208

## Context

With a `[brush.friction]` section each cell's limit follows a rubber
friction law (`friction-rubber-law.md`) in the sliding speed, the surface
temperature, the flash temperature and its sliding history, with mu_x and
mu_y as its scale per axis. Evaluating the law per Newton iteration would
cost too much, and the cells' tangents must stay exact for the limits used.

## Decision

- A cell's limit is set once per step, before the carcass and shape solve,
  and held through its Newton. The speed is the base's slip speed at the
  solve's starting point (the shape modes change each cell's slip a little
  about it; the law is logarithmic in speed). The sliding distance is the
  one the material carried in plus the slide this step would make at the
  cold limit, so the history is that at the end of the step, as for the
  deflections, whatever the step length.
- Heat: the bristles are elastic, so all the work the slip does on them
  that they don't store is friction at the road. In a steady state the
  friction power is the slip power |Fx Vsx| + |Fy Vy|, which the wheel
  heats the tire with (APE-208). The cells' own force times slide is not
  a measure of it: at speed the material crosses much of the patch in one
  step, and the cells hold only the material in the patch at the end of
  the step, not what slid through the trailing part and left during it (on
  the tests' parabolic brush at 20 m/s and 2 deg that sum is 0.86 of the
  slip power at 10 kHz, 0.38 at 1 kHz and 0.14 at 360 Hz).

## Consequences

Stepping at 1 kHz or 360 Hz settles to the brush's steady state with a
friction law. The thermal model takes the slip power, not a per-cell sum.
