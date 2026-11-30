# Each car's engine voice is data in its car file, read once into fixed arrays

- Status: accepted
- Code: `crates/audio/src/voice.rs` (`EngineVoice`, `TurboVoice`), `crates/audio/src/lib.rs` (`Synth::new`, `Synth::engine`, `Tone`, `TurboSound`, `TurboFrame`, `AudioFrame::ignition_cut`), `tools/drive/src/sound.rs` (`SoundTap::update`), `crates/vehicle/src/params.rs` (`CarParams::sound`), `crates/vehicle/src/drivetrain.rs` (`DrivetrainOutput::ignition_cut`)
- Issues: APE-512, APE-510, APE-30

## Context

The synth was tuned on the FF1600's Kent: an evenly fired inline four,
its exhaust resonances, overrun pops and intake roar were constants in
the audio crate, so every car sounded like the Kent. The F4 is a turbo
four with a sequential box that cuts the ignition on flat upshifts; later
cars have other engines.

## Decision

- A car file's `[sound]` table is required: the voice is a property of
  the car, so no car falls back to another car's sound. Its type,
  `apex_audio::EngineVoice`, lives in the audio crate (serde only) and
  `CarParams` holds it, so the vehicle crate checks it with the rest of
  the car (`sound.cylinders` must match `engine.compression.cylinders`)
  and the provenance audit covers its numbers (`feel`: tuned by ear).
- The FF1600's `[sound]` holds the old constants exactly. The synth's
  arithmetic is unchanged in order and value for it: a firing rate of
  `rpm / 60 * (cylinders / 2)` (2.0 for four), each firing interval
  divided by its share (1.0), the dead engine's top dead centres every
  `4 pi / cylinders` (pi for four, exact in f64), the limiter's cut
  pattern in groups of `cylinders`. Its `drive audio` WAV is the same
  bytes as before the change.
- `Synth::new(sample_rate, &voice)` copies the voice into fixed arrays
  (`Tone`, at most `MAX_CYLINDERS` 16 cylinders, `FORMANTS` 4 exhaust
  resonances), so rendering a buffer still allocates nothing and takes
  no lock. A voice is chosen when the synth is made: the live session,
  replay window and `drive audio` each make theirs from the venue's car.
- Uneven firing (a crossplane V8, a big-bang four) is
  `firing_intervals`: the share of the mean interval after each cylinder
  fires, averaging 1. The half orders it adds are the lumpiness.
- Ignition-cut crackle: `DrivetrainOutput::ignition_cut` is the
  drivetrain's cut while a sequential upshift is under way (the barrel's
  flat shift); the synth weakens those firings to the limiter's level and
  bangs on a share `pops.cut_crackle` of them. The FF1600's robot does
  flat upshifts in `drive audio`, so its `cut_crackle = 0` keeps its cut
  as it sounded. The crackle draws from its own noise generator, so a
  car's other sounds do not move when it is turned on.
- Turbo: `AudioFrame::turbo` (`TurboFrame`: boost 0..1, shaft speed
  share, wastegate open share, a running count of blow-offs) feeds an
  optional `[sound.turbo]`. A car without it makes no turbo sound
  whatever the frame says; one with it draws its own noise. The physics
  model (APE-510, `[engine.turbo]`) is lumped: boost and the wastegate's
  bypassed exhaust share, no shaft speed. The tap takes the shaft speed
  share as sqrt(boost) (a compressor's pressure rise goes with its speed
  squared) and counts a blow-off, as large as the boost, when the
  throttle falls under 0.2 after being over 0.6 with more than 0.3 of
  full boost. The whistle is a sine at `whistle_hz` x shaft share, its
  level with the shaft share squared and the boost; a hiss band at half
  its pitch; the wastegate's flutter a noise band at 900 Hz tapped at
  `flutter_hz` (faster with the shaft); a blow-off a noise burst at
  2.8 kHz decaying to -26 dB in `blow_off_s`.

## Consequences

Every new car file needs a `[sound]` (the parse fails without it), and
its provenance an entry for it. Changing the FF1600's `[sound]` changes
its frozen car file, so the envelope needs review. The turbo's sound is
only as good as the lumped model: a real shaft speed (APE-510's model has
none) would replace the sqrt(boost) stand-in. Formants are four and fixed
in count; the third and fourth brighten with load.
