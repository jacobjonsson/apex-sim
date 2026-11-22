# shots holds its output to 2,000 px on the long side

- Status: accepted
- Code: `tools/shots/src/main.rs` (`DEFAULT_MAX_SIDE`, `zoom_note`); `tools/shots/src/image.rs` (`grid`)
- Issues: none named

## Context

`shots` exists so an agent can look at screenshots: each command writes
one PNG, read with the Read tool.

## Decision

The Read tool shows images up to 2,000 px on the long side unshrunk, so
the output's longest side is held to 2,000 px by default (`--max N`
changes it, `--max 0` lifts it). A zoom that would pass the cap is
reduced, and the zoom used is printed.

## Consequences

If the tool that views the images changes its limit, the default should
follow it.
