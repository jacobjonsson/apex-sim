# The synth's DSP blocks are deterministic f32 parts chosen to sweep without clicks

- Status: accepted
- Code: `crates/audio/src/dsp.rs` (`Noise::new`, `Bandpass`, `Bandpass::set`, `DcBlock`, `Phase::saw`)
- Issues: APE-450

## Context

The car's sound is rendered from physics frames on the audio thread, and
the same frames must give the same samples. Its filters are retuned every
block as rpm, speed and slip change.

## Decision

- Noise is xorshift64*. Zero is a fixed point of xorshift, so the seed is
  mixed and forced odd: `seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1`.
- The band-pass is the RBJ biquad with 0 dB peak gain, in transposed
  direct form II. Its b1 is zero, so the feed-forward term drops out:

  ```text
  z2 = b2 x - a2 y
  ```

- Retuning a band-pass (`set`) changes only its coefficients and keeps
  its state, so sweeping its centre is click-free.
- The output's DC blocker is a one-pole high-pass at about 10 Hz.
- The sawtooth (the starter's whine, the gear grind's modulation) is
  band-limited with a two-sample PolyBLEP: `Phase` keeps the step of its
  last `advance`, and `saw` subtracts the residual of a band-limited step
  across the wrap. A plain `2 t - 1` folds its partials above Nyquist back
  into the audible band. At 48 kHz (`saw_is_band_limited`) the folded
  power below 4 kHz falls from -36 to -66 dB of the harmonics at 70 Hz and
  from -23 to -74 dB at 1230 Hz; over the whole band it falls by 16 dB
  (the rest sits near Nyquist). A higher-order BLEP or oversampling would
  cost more per sample for little that the starter's 900 Hz low-pass lets
  through.

## Consequences

The blocks hold no heap state and draw no randomness but their own seeded
noise, so a render is reproducible bit for bit.
