# The synth's DSP blocks are deterministic f32 parts chosen to sweep without clicks

- Status: accepted
- Code: `crates/audio/src/dsp.rs` (`Noise::new`, `Bandpass`, `Bandpass::set`, `DcBlock`)
- Issues: none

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

## Consequences

The blocks hold no heap state and draw no randomness but their own seeded
noise, so a render is reproducible bit for bit.
