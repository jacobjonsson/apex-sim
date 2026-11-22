# Liveries are invented two-colour schemes painted in the car's own coordinates

- Status: accepted
- Code: `tools/drive/src/livery.rs` (`PALETTE`, `Livery::of`, `rgb`, `lin`, `car_textures`, `MAIN_SPONSORS`, `TIRE_MAKER`)
- Issues: APE-25, APE-183

## Context

Each car number needs its own colours, its number on roundels and some
lettering, and the sim must not carry real teams, sponsors, tyre makers
or liveries.

## Decision

- Plain two-colour schemes (body, centre stripe, helmet) from an original
  palette of 24, chosen to tell cars apart at a glance: no two neighbours
  in the palette share a body colour, and the common motorsport colour
  pairs that belong to famous teams are left out. Sponsor and tyre-maker
  names are invented for this sim.
- Number 1 wears the car's original colours (dark blue, white stripe,
  yellow helmet), so a car alone looks as it did.
- Every car has its own colour image (a layer of the renderer's texture
  arrays); the seams, fasteners, lettering, roughness (orm) and relief
  (normals) are the same on all cars, one layer each.
- Everything is placed in the car's own coordinates, on the points each
  texel shows (`skin::bake`), never by hand in the image.
- The palette is written as sRGB bytes and converted to linear in a
  `const fn`. A `const fn` has no `powf`, so the curve is approximated:

```text
(c/255)^2.2 ~ x^2 * (0.8 + 0.2 x),  x = c/255
```

  exact at 0 and 1, within 0.01 between (a few per cent over the range
  used).

## Consequences

The palette stays a compile-time table. A colour that must match an exact
sRGB value would need the exact curve at run time.
