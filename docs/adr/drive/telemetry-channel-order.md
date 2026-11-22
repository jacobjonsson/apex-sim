# New telemetry channels are appended, and no new name starts like a column a reader finds by prefix

- Status: accepted
- Code: `tools/drive/src/app/telemetry.rs` (`telemetry_channels`, `telemetry_row`), `tools/drive/src/app/tests.rs` (`aero_channels_reach_the_session_log`)
- Issues: APE-212

## Context

The session log (`out/drive/session.csv`) and the live stream carry the same channels. Older logs are replayed and analysed by tools that read columns by position, and `ffb-replay` finds some columns by name prefix (`time`, `steering_wheel`, `throttle`, `brake`; its track mode's `speed`, `gear`, `track_*`).

## Decision

- Channels are only ever appended to the end of `telemetry_channels`, so older logs keep their column positions.
- No new channel name may start like a column the readers find by prefix.
- A test writes the car at speed as `drive` logs it and reads it back by name, and the channel count is asserted.

## Consequences

The channel order is history, not grouping: related channels (the brakes, the driveline, the fuel) are spread over the row in the order they were added.
