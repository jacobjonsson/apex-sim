# Hot surfaces glow by Planck's law, not by a tuned colour ramp

- Status: accepted
- Code: `crates/render/src/blackbody.rs` (`glow`, `black_body_xyz`, `cie`, `WHITE_CARD_CD_M2`)
- Issues: APE-222

## Context

Thermal glow (APE-222): what a hot surface emits in visible light, as an emissive
colour in the renderer's units.

## Decision

- The renderer's emissive 1 is a sunlit white card's luminance:
  ~100 klx / pi = 31.8 kcd/m^2 (`WHITE_CARD_CD_M2`).
- Planck's law times the surface's emissivity (grey: the same at every wavelength),
  weighted by the CIE 1931 2-degree colour matching functions (Wyman, Sloan and
  Shirley's multi-lobe fit, 2013), integrated over 360 to 830 nm in 1 nm steps (the
  functions are smooth on that scale) and turned into linear sRGB. Out-of-gamut deep
  red is clipped at 0.
- Nothing is tuned to look hot: a black body at 525 degC (the Draper point) is a dull
  red just visible in the dark (~0.008 cd/m^2), at 700 degC 1.4 cd/m^2 (a red glow at
  dusk, lost in daylight), at 1000 degC 440 cd/m^2 (orange, seen in a wheel's shade).
- Below 600 K (327 degC) the glow is under 1e-12 of a white card: the sum is skipped.
  Below a billionth of a white card (3e-5 cd/m^2) nothing shows at any exposure the
  renderer uses, so it is dropped to 0.

## Consequences

The glow is a physical quantity in the same units as everything lit, so exposure and
tone mapping treat it like any light. Callers that need many a frame (sparks) table it
(`particles::spark_glow`).
