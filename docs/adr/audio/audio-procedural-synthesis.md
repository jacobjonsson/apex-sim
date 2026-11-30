# The car's sound is synthesised from physics state, not sampled

- Status: accepted
- Code: `crates/audio/src/lib.rs` (`AudioFrame`, `TireFrame`, `Synth`, `Synth::render`, `Synth::events`, `Synth::contact`, `Synth::plank`, the constants)
- Issues: APE-30, APE-236

## Context

The physics thread fills an `AudioFrame` every step; the audio thread
renders blocks of stereo samples with a `Synth`, interpolating between
the frames it sees. Blocks are longer than a physics step, so a short
event can fall between two blocks.

## Decision

The sound is procedural: every part follows the physics directly.

- Engine (its numbers per car in the car file's `[sound]`:
  audio-engine-voice.md): a four-stroke fires each cylinder once every
  two revolutions (a four twice per revolution). Each
  firing is a pressure pulse, strong under load and weak on the overrun,
  that rings a fixed bank of exhaust resonances (the FF1600's 130, 390,
  1050, 2500 Hz), so the pitch follows rpm while the timbre stays put.
  Cylinders differ by a few percent (the FF1600's trim 1.0, 0.92, 1.07,
  0.96: the half-order rumble of a real four), the limiter cuts firings, the overrun pops, the
  starter whines while cranking. A dead engine puffs at each compression's
  top dead centre as the physics' crank angle passes it (every pi on a
  four), so cranking is as lumpy as the crank's speed, the starter
  labouring (louder) on each compression. Intake roar rises with throttle
  and rpm.
- Gearbox: straight-cut whine at the input shaft's mesh frequency, louder
  under driveline torque; a clunk when the dogs go in, a rasp while they
  grind, a bright clack when they bounce out or ratchet.
- Tires: squeal from each tire's contact-patch friction power, pitched up
  with slip; rolling noise with speed; kerb rumble at the ridge-passing
  frequency; a swish on grass; gravel crunch; a thump on sharp load
  spikes. Left tires pan left, right tires right.
- Wind: filtered noise, quadratic in speed (open cockpit).
- Contact (APE-30): a barrier hit is a crunch as loud as its impulse; a
  slide along a barrier scrapes with its friction power.
- Plank (APE-236): the skids scraping the road, as loud as their friction
  power: a gritty hiss whose brightness follows the sliding speed over the
  road's stones, the floor's panels ringing, and a thud through the tub.

Frame contract:

- Events shorter than a block (a gear going in, a load spike, a barrier
  impulse, the plank's friction energy) reach the audio thread as running
  totals in the frame, so none is lost between blocks. The plank's
  touchdown lasts a few steps, so the synth takes its power from the
  energy over each block.
- `load` is engine torque over its peak (~1 at full throttle, negative on
  the overrun); `shaft_load` is driveline torque over its full-throttle
  first-gear value.
- `crank_angle` runs 0..4 pi, 0 at cylinder 1's compression top dead
  centre. `compression` is the cylinders' gas torque on a dead engine,
  negative while compressing.
- `Synth::KERB_RIDGE_LENGTH` (0.5 m) must match apex-track's kerbs.

Determinism: the plank and the contact sounds draw noise only while they
sound, the plank from its own generator, so the rest of the car's sound is
the same sample for sample with or without them.

Levels and their sources:

- Squeal starts at `SQUEAL_START` 3 kW per tire and is full at 15 kW.
  The robot at the limit (1.1 g) runs 3.4 kW at p99 of steps; a real slide
  runs 15-55 kW (`drive audio` prints the spread).
- The plank scrape is heard from 500 W and full at 30 kW, amplitude by
  the square root of power between (sound power a share of friction
  power), faded in over the lightest touches. A light touch at 60 m/s
  with 0.4 friction is ~1 kW per 40 N.
- Road stones under a skid are 10 mm apart [est: 6-14 mm surfacing
  aggregate]: the scrape's brightness is the sliding speed over them.
- A dog impulse of ~2 N m s is a firm shift; the level is clamped so a
  money shift is loud, not painful. A barrier impulse of ~2 kN s is half
  scale; a crash is full.
- Gravel ticks: a tread ~0.2 m long over ~1.5 cm stones strikes some
  hundreds a second at speed, so the tick rate is `30 + 18 v` per second.

## Consequences

The same frames give the same samples. A new sound that needs randomness
takes its own `Noise` (or draws only while it sounds) to keep the others
unchanged.
