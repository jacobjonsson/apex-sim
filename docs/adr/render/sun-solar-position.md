# The sun's position comes from the Astronomical Almanac's formula and a fixed table of time zones

- Status: accepted
- Code: `crates/render/src/sun.rs` (`sun_position`, `refraction`, `TimeZone`, `Dst`, `ZONES`, `offset_minutes`)
- Issues: APE-419

## Context

The sky needs the sun's elevation and bearing from a date, a local time and a place on
Earth.

## Decision

- The solar position is the Astronomical Almanac's low-precision formula (mean
  longitude and anomaly, ecliptic longitude, obliquity, then right ascension and
  declination against the local sidereal time): good to about 0.01 deg between 1950
  and 2050, far finer than anyone sees a shadow.
- Near the horizon the atmosphere lifts the sun a little; Sæmundsson's (1986)
  refraction formula, from the true elevation at standard pressure and temperature,
  adds that (half a degree at sunset).
- Local time goes to UTC by the place's time zone (APE-419): a fixed table of IANA
  zones, those of the circuits in Europe, the Americas, Japan and East Asia, Australia
  and New Zealand, the Middle East and South Africa, with their standard offsets and
  summer time rules as they stand today. No tz database and no history: a date before
  a rule changed is taken by today's rule. Transitions are in UTC or in local standard
  time, as each law puts them.
- Local times in the hour that does not exist or repeats fall either side; it does not
  matter for the sun.

## Consequences

A circuit in a zone not in `ZONES` needs its zone added; the tests check every zone's
noon at one of its circuits.
