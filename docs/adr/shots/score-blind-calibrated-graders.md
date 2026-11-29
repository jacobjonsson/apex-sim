# Changed fixture pictures are judged by blind, calibrated graders, and no vote overrides a deterministic failure

- Status: accepted
- Code: `tools/shots/src/score/` (`packet::prepare`, `packet::deterministic_failures`, `packet::write_sequence`, `calibrate::perturb`, `calibrate::perturb_sequence`, `judge::calibrate`, `judge::Asked`, `judge::decide`, `grades::run`); `data/visual/scoring.toml`
- Issues: APE-341, APE-340, APE-339, APE-496

## Context

`shots fixtures` tells changed pixels from noise but not a regression
from an intended change. A model looking at the pictures can tell, but
a model also guesses, prefers whatever it thinks is new, and can miss a
defect or invent one. Its word must be checked before it is used, and
it must never turn a broken frame into a pass.

## Decision

- **Blind pairs.** A seeded coin decides whether the base is A or B;
  pairs get random ids and a shuffled order; the packet's README names
  no scene or side. The key lives outside the packet
  (`sealed/key.json`). A grader cannot favour the new picture it cannot
  identify.
- **Calibration inside the packet.** Eight known failures (one or more
  per still category: exposure, lost shadow, tint, shift, fireflies,
  black blocks, banding, tearing) and two invisible controls are made
  from the base's own pictures, using the object and shadow buffers to
  aim them, and mixed in under the same kind of ids. A grader that
  catches under 80 % of the failures, or calls a control a defect, is
  not counted. Catching means naming the perturbed side worse at
  severity 1 or more in any category: a shift is fairly geometry or
  artifacts, so the category is reported, not required.
- **Sequences are items of their own** (APE-496). A fixture's
  `frame_NN` pictures that changed past the noise become one sequence
  item, asked only the contract's `applies = "sequences"` categories
  (`temporal`): its stills are already a pair, and a fault visible in
  one frame is theirs to catch. The item shows each side's frames as a
  labelled grid and at full size, each side's frame-to-frame heat maps
  (the camera moves, so motion is everywhere; a fault is what moves in
  one side and not the other) and A against B per frame. When the base
  has a sequence, the calibration adds three temporal failures made from
  it (every frame after the first shifted 1 or 2 px at random; one
  object, from the still's object buffer, 1.45x brighter on every other
  frame; each frame blended 45 % with the one before, a ghost trail)
  and one control (the dither on every frame). The deterministic checks
  run on every frame, named by frame; one bad frame fails the sequence
  whatever the votes. A grader blind to motion misses three of eleven
  failures and is not counted.
- **Agreement or a person.** At least two calibrated graders must vote.
  Any call under confidence 0.6, a split on whether it regressed, a
  spread of 2 severity steps, or opposite sides named worse in one
  category is needs review. Unanimous severity 2+ fails; unanimous
  severity 1 needs review (minor calls are where models are least
  reliable); unanimous no-worse passes.
- **Deterministic first.** A size change, a blank frame, a growth of
  pure black pixels past 0.5 % (the mark of NaNs or a missing draw) or a
  missing scene fails the scene before any grader is asked. Graders
  still see such pairs, so their votes on them are on record (and test
  them), but the decision is the deterministic one.
- **Graders are commands or files.** A command grader runs in the
  packet directory and writes `grades/NAME.json` or prints the JSON; an
  agent's subagents or a person write the same file. The judge does not
  care which.

## Consequences

- Each run costs the graders' time: about a dozen pairs of 1920x1080
  pictures each, most of them calibration.
- Calibration perturbations are synthetic: a grader calibrated on them
  may still miss a subtler real fault, which is why minor calls and
  disagreement go to a person.
- A sequence item costs about ten times a pair: 2 x 8 frames at
  1280x720 plus the grids, ~23 MB on disk, and a grader's time to step
  through them. The temporal faults are synthetic and coarse; the
  flicker's mask is the still's object buffer, so it drifts off its
  object as the camera moves.
- The thresholds are first estimates in a governed file; tightening or
  loosening them needs review like any other reference.
