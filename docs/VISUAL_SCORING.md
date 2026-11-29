# Visual scoring (APE-341)

`shots fixtures` says whether a picture changed and where. It cannot say
whether the change is a regression: a new time of day, a better shadow
filter and a lost shadow all move pixels. `shots score` asks independent
graders (models, or a person) to judge the pictures that changed, blind,
and checks the graders before it trusts them.

```bash
cargo run --release -p apex-drive -- fixtures all --twice --out out/fixtures/base   # on the base commit
cargo run --release -p apex-drive -- fixtures all --out out/fixtures/now            # on the change
cargo run --release -p apex-shots -- score out/fixtures/base out/fixtures/now out/score \
    --noise out/fixtures/base/twice --grader claude-opus --grader claude-sonnet
cargo xtask report out/score
```

Exit 0 pass, 1 fail, 3 needs review. `OUT/report.md` for people,
`OUT/result.json` in the shared result schema (docs/VERIFICATION.md).

## Steps

1. **Deterministic comparison** (`shots fixtures`, into `OUT/compare/`):
   each scene's picture is identical, within the noise of the base's own
   rerun, or changed. Identical and within-noise scenes pass without a
   grader.
2. **Deterministic checks** on every changed picture: its size changed,
   it is blank (luma spans under 4 of 255 while the base's does not),
   pure black pixels (what a NaN or a missing draw leaves) grew by more
   than 0.5 % of the picture, or the scene is missing from the current
   run. Any of these fails the scene, **whatever the graders say**: their
   votes are recorded beside it and never override it.
3. **Packet** (`OUT/packet/`): every changed picture as a pair, A and B,
   which is the base decided by a seeded coin, mixed and shuffled with
   ten calibration pairs (below) under random ids. Per pair `a.png`,
   `b.png`, `diff.png` (a heat map of where they differ, over A) and
   `zoom.png` (the changed area of both, enlarged, when it is under 40 %
   of the picture). Every changed **sequence** (below) is one item of
   its own. `README.md` tells a grader what to do; it names no scene
   and no side, and `items.json` lists each item's kind, files and the
   categories it asks. The key is in `OUT/sealed/key.json`, which no
   grader may read.
4. **Grading**: each grader writes `OUT/grades/NAME.json`: per item and
   category, which side is worse (`a`, `b`, `neither`), the severity
   (0 none, 1 minor, 2 clear, 3 severe) and its confidence (0..1).
5. **Judging**: the key unblinds each call to base or now; each grader
   is calibrated; each scene is decided.

## The contract

`data/visual/scoring.toml` (governed: `visual_scoring` in
`data/verify/references.toml`) holds the categories, the policy and the
command graders.

| Category | Asks about |
|---|---|
| geometry | shapes missing, moved, misaligned, cut; seams, holes, z-fighting |
| materials | colour, texture, roughness, reflections, wetness |
| lighting | exposure, sun and sky light, shadows, AO, fog |
| temporal | flicker, swimming, ghosting, popping (frame sequences only) |
| artifacts | fireflies, NaN blocks, banding, tearing, noise, aliasing |

The first four are asked of pairs (`applies = "stills"`), `temporal` of
sequences (`applies = "sequences"`).

## Sequences (APE-496)

A still cannot show a shadow that shimmers or a fence that crawls from
frame to frame. A fixture with a `sequence` (`data/visual/fixtures.toml`)
also shoots a few frames in a row with the camera moving at a fixed
clock, after its stills:

```toml
sequence = { frames = 8, dt = 0.032, speed = 15 }
```

`frames` 2 .. 24; `dt` the seconds between them, a whole number of the
repeatable clock's 4 ms frames; `speed` (m/s) moves a track camera and
its target along the lap, `turn_deg_s` turns an orbit camera round the
car. Every render frame from 8 before the first to the last draws from
the moving camera, so whatever keeps a history sees the camera's real
path. They are `frame_00.png` .. in the scene's directory, files in the
manifest like any buffer (`buffer` `frame_NN`, with `t_s` and
`render_frame`), so `--twice` checks them bit for bit and `shots
fixtures` compares them frame by frame; when only the frames changed,
the suspect is `frames` (a history, a clock or the camera's path).
`zandvoort_straight_pan` is the first: 8 frames 32 ms apart, 1280x720,
a camera low on the main straight's verge at 15 m/s past the
grandstand's poles, the guardrail posts and the catch fence.

`roll = { speed, steer_deg, run_up }` in a sequence rolls the car
(APE-499): right after the stills (the car parked) it is set going at
`speed` m/s, the steering wheel at `steer_deg`, its throttle and brake
holding that speed, for `run_up` seconds (2 by default) before the
first warm-up frame, so spray, dust and turning wheels are under way.
An orbit camera rides along. The inputs are scripted, so `--twice`
agrees bit for bit. `ff1600_wet_rolling` (30 m/s on the wet main
straight, from behind on the left: spray, mist, the rain light, rain)
and `ff1600_dusk_rolling` (25 m/s at dusk, side on: the wheels in low
light) are the first. The renderer has no motion blur to shoot.

In `shots score` a sequence whose frames changed past the noise is one
item, asked only `temporal`. Per item: `a.png` and `b.png` (each side's
frames as a labelled grid), `frames/a_00.png` .. and `frames/b_00.png`
.. (at most 960 px wide), `a_steps.png` and `b_steps.png` (heat maps of what moved
from each frame to the next within one side), `diff.png` (A against B,
frame by frame) and `zoom.png` (the changed area of every frame, A above
B, when small enough). The deterministic checks run on every frame: one
blank or NaN-black frame, or a frame missing from the current run,
fails the sequence (`score.sequence.<scene>`) whatever the votes. A
sequence item is about 23 MB on disk at 1280x720.

## Calibration

Every packet carries known answers, made from the base's own pictures
(`tools/shots/src/score/calibrate.rs`):

| Perturbation | Category | What |
|---|---|---|
| `lighting.exposure` | lighting | the picture 30 % darker |
| `lighting.lost_shadow` | lighting | shadowed pixels (the shadow buffer, not the sky) 1.7x brighter |
| `materials.tint` | materials | one object (the object buffer) tinted magenta |
| `geometry.shift` | geometry | one object's region shifted sideways |
| `artifacts.fireflies` | artifacts | bright 2x2 specks |
| `artifacts.black_blocks` | artifacts | black blocks, as a spread NaN leaves |
| `artifacts.banding` | artifacts | the top 40 % quantized to steps of 24 |
| `artifacts.tear` | artifacts | a band of rows shifted sideways |
| `control.dither` (x2) | none | 2 % of pixels moved by 1 of 255: invisible |

When the base run has a sequence, four more items are made from one
(`calibrate::perturb_sequence`), each leaving the first frame as it was:

| Perturbation | Category | What |
|---|---|---|
| `temporal.jitter` | temporal | every later frame shifted by up to 2 px at random |
| `temporal.flicker` | temporal | one object (the still's object buffer) 1.45x brighter on every other frame |
| `temporal.ghost` | temporal | each frame blended 45 % with the one before: a trail |
| `control.dither` (x1) | none | the dither on every frame: invisible |

A grader's votes count only when it named the perturbed side worse in at
least 80 % of the failures and called none of the controls a defect: a
grader blind to motion misses the three temporal ones of eleven and is
not counted.
The right category is reported but not required: a shifted region is
fairly called geometry or artifacts.

## Decisions

Per changed scene, over the calibrated graders' votes:

- **needs review** when fewer than 2 calibrated graders voted, a grader
  skipped it, any call has confidence under 0.6, the graders disagree
  whether it regressed or by 2 or more severity steps, or name opposite
  sides worse in one category; and when they all agree on a minor
  (severity 1) regression: a person decides those
- **fail** when every grader names the current picture worse at
  severity 2 or more
- **pass** when every grader finds it no worse
- a deterministic failure is a fail in every case

## Graders

A command grader (`[[grader]]` in the contract) runs in the packet
directory with the prompt; it writes its file or answers with the JSON
on standard output. `claude-opus`, `claude-sonnet` and `claude-haiku`
run the Claude Code CLI (`claude -p`, read-only tools).

An agent session can grade without the CLI: `shots score prepare BASE
NOW OUT`, then give each of two or more subagents only the packet's
README and the file to write (`OUT/grades/NAME.json`), then `shots score
judge OUT`. A person can grade the same way, by hand.

`--seed N` changes the coin flips, the ids and the calibration's scenes;
`--no-calibration` leaves the calibration out (nothing can then pass).
