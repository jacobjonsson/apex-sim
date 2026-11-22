# The sky lights the scene through a prefiltered cubemap and SH9, and its clouds are a model the shaders repeat

- Status: accepted
- Code: `crates/render/src/sky.rs` (`Sky::new`, `toa_irradiance`, `SUN_WHITE`, `CloudMap`, `Clouds`, `Clouds::new`, `Clouds::light`, `Clouds::shade`, `layer_distance`, `EnvMap::build`, `prefilter`, `irradiance_sh`), `crates/render/src/shaders.hlsl` (`cloud_density`, `cloud_light`, `shade_clouds`, `cloud_shadow`)
- Issues: none named

## Context

The sky is a background and a light source. The sky drawn behind the cars, the light it
gives and the sun's shadows must agree.

## Decision

- Built on the CPU when it is set, from `SkySettings` (where the sun is, how much
  cloud, how hazy): the sun's light at the ground (the atmosphere reddens and dims
  it), the clear sky over the hemisphere and the haze (`atmosphere.rs`), and the
  clouds.
- Image-based lighting: a cubemap whose mip `k` is the sky prefiltered for GGX
  roughness `k / (mips - 1)` (split-sum, Karis 2013; importance-sampled, weighted by
  N.L, the view along the normal); reflections pick the mip by roughness. And nine
  spherical-harmonic coefficients of the irradiance (Ramamoorthi and Hanrahan 2001),
  divided by pi:

  ```text
  a Lambertian surface of albedo a, normal n reflects a * sum(c_i Y_i(n)) of sky light
  clamped-cosine convolution: A_l = pi, 2 pi / 3, pi / 4, then / pi
  ```

- The sun disc is not in the map: it is the directional light the shaders evaluate
  (and shadow) analytically, and the sky pass draws it.
- Units: radiance relative to a white Lambertian surface square to the midday sun
  (`SkySettings::default`), which is 1: the sun's irradiance there is pi. The sun at
  the top of the atmosphere is white balanced so that the default sun, through the
  default haze, reaches the ground as `SUN_WHITE * pi` (the colour the scene was tuned
  in, a camera set to daylight). It is fixed whatever the settings: lower suns and
  hazier air make it dimmer and warmer from there.
- Clouds: a layer of fair-weather cumulus 1.5 km up, a periodic fractal noise map
  (6 octaves of value noise, quintic) shared by the CPU and the GPU's cloud texture,
  stretched over the layer; where it passes a threshold, cloud. The sky pass shades
  them per pixel by the CPU's model, which also casts their shadows: the shaders
  repeat `Clouds::density`, `Clouds::light`, `Clouds::shade` and
  `Clouds::sun_transmittance` exactly (`cloud_density`, `cloud_light`,
  `shade_clouds`, `cloud_shadow`). The steepest slant counted
  through the layer is 1 / 0.3: cumulus are about as tall as they are wide.
- The cloud map is shifted so its clearest spot is where the sun's ray from the world
  origin crosses the layer: the test scenes and the start line keep their sunshine,
  the rest of a circuit gets shadows.
- The distance to the cloud layer (`layer_distance`, a spherical Earth: finite at the
  horizon) is written without the difference of two near-equal squares, so the
  shaders get it right in f32 too.

## Consequences

A change to the cloud model changes its shader twin in the same commit; the GPU test
`tests/sky.rs` compares the two.
