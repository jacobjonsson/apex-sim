# Evidence formats UTC dates with Howard Hinnant's days-to-civil algorithm

- Status: accepted
- Code: `tools/evidence/src/lib.rs` (`utc`, `utc_now`)
- Issues: APE-330

## Context

Reports carry their start time as ISO 8601 UTC (`2026-11-17T01:05:00Z`).
The crate turns seconds since 1970 into a date itself.

## Decision

Days since 1970 go to a civil date by Howard Hinnant's algorithm: the
day count is shifted by 719 468 (to an era starting 0000-03-01), then
split into 400-year eras, the year of the era, the day of the year and
the month.

## Consequences

Correct for the proleptic Gregorian calendar; no leap seconds.
