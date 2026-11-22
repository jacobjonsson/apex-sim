# Measured far land is a drawn-only grid file on its source's datum, shared by a venue's layouts

- Status: accepted
- Code: `crates/track/src/far.rs` (`FarFile`, `FarRef`, `FarLand`, `LandUse`, `FarBuilding`, `Road`, `BUILDING_BYTES`, `SAMPLE_BYTES`, `encode`, `encode_buildings`)
- Issues: APE-130, APE-154, APE-160, APE-355, APE-418

## Context

The ground, canopy and land use kilometres round a circuit, and its
hedges, villages and roads, come from coarse LiDAR or a surface model and
OpenStreetMap, built by the importer (`track-editor build --apply`) from
a recipe's `[far]` table, for `horizon` to draw in place of its made-up
land.

## Decision

**Frame.** A far file (`<venue>.far.toml`, with its samples in
`<venue>.far`) is on its terrain source's grid with heights above its
datum: the British National Grid and Ordnance Datum; RD New and NAP for
AHN4's (APE-355); elsewhere Copernicus GLO-30 on the track's UTM zone,
moved onto the track's datum (APE-418). So the layouts of one venue share
it; each layout's scenery file names it and says where its own frame is
(`[far]` in `<track>.scenery.toml`, `FarRef`).

**Drawn only.** It is not part of the track's data digest, and nothing
the physics touches comes from it.

**Samples.** A grid, row by row from the south-west (x east, then y
north), four bytes each:

```text
ground: i16 little-endian, x scale m above the datum
canopy: u8, x canopy_scale m (zero where no trees stand)
land:   u8, use in the low four bits (LandUse), a tone in the high four
        (the same over one mapped area, so each field reads as one)
```

From GLO-30 (APE-418) the canopy is the mapped woods' alone and the file
says `woods_only` (`track-import/far-surface-model.md`).

**Buildings** (APE-154): after the samples, `buildings` records of
`BUILDING_BYTES` = 12 each, one block per mapped footprint:

```text
x, y               u16, 0.2 m from the far file's origin
half length, width u16, 0.05 m
angle              u16, pi / 65536
height             u8, 0.25 m
flags              u8, 1 = measured (LiDAR), else guessed from its size
```

A building that does not fit (off the grid, or 3 km long or more) is
left out.

**Roads** are lines in the far file (`Road`), a bridge's with its deck's
heights (APE-160). **The sea** (APE-355): where the grid reaches it, the
far file gives its level (`sea`), and its samples are water at that level
(`FarLand::is_sea`); `horizon` runs it on beyond the grid
(`horizon-far-land-model.md`).

## Consequences

The record units bound a building's size and position
(`building_fits`). Changing the far land changes only what is drawn,
never the physics or a replay's digest.
