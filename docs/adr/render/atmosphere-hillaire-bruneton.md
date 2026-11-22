# The sky and the haze come from a physically based atmosphere evaluated on the CPU, in tables the shaders read with the same formulas

- Status: accepted
- Code: `crates/render/src/atmosphere.rs` (`Atmosphere`, `with_visibility`, `optical_depth`, `TransmittanceTable`, `MultipleScattering`, `SkyView`, `AerialPerspective`, `march`, `march_above_ground`, `sky_direction`, `sky_coordinates`, `CLEAR_MIE_EXTINCTION`, `MIE_ALBEDO`), `crates/render/src/shaders.hlsl` (`optical_depth`, `sun_azimuth`, `clear_sky`, `inscatter`, `aerial`, `sky_view_tex`, `aerial_tex`)
- Issues: none named

## Context

The sky, the light it gives and the haze in front of distant things must agree. The
sky is drawn per pixel on the GPU and also worked out on the CPU (`atmosphere.rs`,
`sky.rs`) for lighting. The observer is at the bottom of the atmosphere (the track):
altitude differences of a circuit are tens of metres, against a haze scale height of
1.2 km.

## Decision

The model (CPU):

- Rayleigh scattering by air, Mie scattering by aerosols (haze) and ozone absorption
  over a spherical Earth, with Bruneton's (2017) clear-sky coefficients at three
  wavelengths standing in for red, green and blue (680, 550 and 440 nm), and
  Hillaire's (2020) method: single scattering ray-marched through the medium, every
  higher order folded into one isotropic term per altitude and sun angle (the
  multiple-scattering table, Hillaire 2020 section 5.5).
- Multiple scattering: the mean over stratified uniform directions (the uniform phase
  times the sphere's solid angle is 1 / count), then the geometric series of every
  further order.
- The aerosols' phase function is Cornette-Shanks; `mie_g` sets how strongly they
  scatter forwards (the glow round the sun).
- Transmittance to the top of the atmosphere is tabled in Bruneton's parametrisation
  (rays that miss the ground only).
- Visibility: Bruneton's clear atmosphere has a meteorological visibility of ~270 km
  (`CLEAR_MIE_EXTINCTION` 4.44e-6 1/m; aerosol single-scattering albedo
  3.996 / 4.44). `with_visibility` adds or removes aerosols until the visibility at
  ground level is the one asked for, by Koschmieder: 2 % contrast at
  3.912 / extinction, in green light.
- The march integrates each step exactly for a constant source:

  ```text
  light += throughput * source * (1 - exp(-ext * dt)) / ext
  ```

- Units: radiance per unit irradiance at the top of the atmosphere; the sky module
  scales by the sun's.

What the shaders read, by the same formulas (`Atmosphere::optical_depth` and the
tables' coordinates):

- The clear sky is a table of radiance over the hemisphere (`SkyView`, 256 x 128
  texels; `sky_view_tex`, looked up by `clear_sky`): `u` the azimuth from the sun's
  over 0 .. pi (the sky is symmetric about the sun's vertical plane), `v` the
  elevation as `v^2 * pi / 2` (fine near the horizon). The shaders compute the same
  coordinates (`sun_azimuth`, `clear_sky`):

  ```text
  sky_view_tex: x = azimuth from the sun, y = sqrt(elevation / 90 deg)
  ```

- Between the eye and every surface the haze dims it (the atmosphere's transmittance,
  worked out in the shader from `optical_depth`) and adds its own light (the aerial
  perspective table, by direction and distance: `aerial_tex`, read by `inscatter` and
  `aerial`). Its coordinates: azimuth from the sun's (0 .. pi), elevation as
  `0.5 + 0.5 sign(s) sqrt(|s|)` of its sine s, distance as the square root of
  distance over `AERIAL_RANGE` (32 km):

  ```text
  aerial_tex: azimuth from the sun, elevation, sqrt(distance / range)
  ```

  A ray below the horizon is not stopped by the ground (`march_above_ground`): it ends
  at a surface on a hillside or in a dip, which the atmosphere's bottom (the eye's
  altitude) does not know about. Its altitude is taken flat over a few kilometres,
  like the transmittance the shaders work out from `optical_depth`.
- Optical depth over a few kilometres uses a flat, exponential atmosphere (Rayleigh
  and Mie; the ozone is far above), exact for what a camera on the ground sees within
  a few tens of kilometres. The shaders' `optical_depth` is the same formula:

  ```text
  tau = distance * (beta_R * f(rise / H_R) + beta_M * f(rise / H_M))
  f(x) = (1 - exp(-x)) / x      (1 - x / 2 when |x| < 1e-4; 1 for a level path)
  ```

The clouds the sky pass draws over this are in `sky-environment-and-clouds.md`.

## Consequences

The tables cost a few hundred ms of CPU when the sky is set, on any thread. A change to
the sky model or a table's parametrisation in Rust must change the shaders' formulas
and lookup with it; the GPU test `tests/sky.rs` catches a mismatch.
