# The painted line is found by luma contrast and width measured in PDOK's photo

- Status: accepted
- Code: `tools/track-editor/src/trace.rs` (`LINE_CONTRAST`, `LINE_WIDTH`, `find_line`)
- Issues: APE-421

## Context

`track-editor trace --line` finds the painted edge line on each
cross-section of the photo. The thresholds must tell a line from the
asphalt, the grass and a kerb's white blocks.

## Decision

- `LINE_CONTRAST` = 30 (luma, 0-255) over the ground on both sides:
  asphalt reads about 130-160 in PDOK's photo, grass about 110, the paint
  200-255.
- `LINE_WIDTH` = 0.05 to 1.6 m at half its contrast: from a thin line to a
  narrow kerb. The striped kerb in Zandvoort's T10 reads 1.0-1.2 m and is
  the edge as much as a line is; a 2 m white block is not a line.
- The band is where the luma stays over halfway up from the darker of the
  ground 0.3-0.9 m either side of the peak, so a dip in a kerb's white does
  not split it.

## Consequences

The levels are PDOK's photo's; another photo service may need others.
