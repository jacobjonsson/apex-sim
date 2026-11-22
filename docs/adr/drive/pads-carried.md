# Only the driver's own sessions write the brake pads they end with

- Status: accepted
- Code: `tools/drive/src/pads.rs` (`PADS_PATH`, `load`, `save`, `update`)
- Issues: APE-238

## Context

Brake pads wear. A driver can carry their pads from one session to the
next, but robot runs and headless tools must not wear the driver's pads.

## Decision

`drive` (the driving mode) writes the pads it ends a session with to
`out/drive/brakes.toml`, one entry per car file, rounded to micrometres
(so a lap's wear shows). A session started with carried pads (`--pads
carried`, or "Carried over" on the track screen) begins with them; with
new pads (the default) it begins with the car file's thickness and still
writes what it ends with. Only the driver's car carries them: the robots
always start on new pads, and headless modes (`lap`, `preview`, ...) read
the file but never write it.

## Consequences

Deleting an entry, or the file, forgets a car's pads.
