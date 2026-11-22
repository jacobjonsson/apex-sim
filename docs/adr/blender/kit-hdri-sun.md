# The track scene turns the HDRI by its measured sun position

- Status: accepted
- Code: `tools/blender/kit.py` (`track_scene`, `sun_az`)
- Issues: none named

## Context

The track scene lights the car with one HDRI
(`zwartkops_start_morning_8k.hdr`, Poly Haven). The `--sun` option sets
where the sun stands relative to the camera, so the code has to know
where the sun is in the image.

## Decision

The sun is at u 0.600, v 0.552 in the image (its brightest texel). With
Cycles' equirectangular mapping

```text
u = 0.5 - azimuth / 360 deg
```

that is azimuth -36.1 deg, 9.3 deg up. The environment is turned by

```text
turn = radians(-36.1) - (cam_az + radians(sun_deg))
```

so the sun stands `sun_deg` round from the camera (positive: to the
camera's right, seen from behind it).

## Consequences

Another HDRI needs its own sun position measured the same way; the
-36.1 deg belongs to this image only.
