# Downloads go through the system curl with a generic User-Agent, retried on busy answers and checked before they land

- Status: accepted
- Code: `tools/track-import/src/fetch.rs` (`run`, `classify`, `check`, `with_backoff`, `curl_args`, `USER_AGENT`, `FAR_CAP`, `ATTEMPTS`)
- Issues: APE-130, APE-154, APE-355, APE-418

## Context

A recipe's inputs come from public services (WCS, WMS, Overpass, S3,
survey catalogues) that are often busy and sometimes answer an error
with HTTP 200.

## Decision

- Downloads run the system `curl` (part of Windows 10 and later), with
  the User-Agent `track-import/0.1`: deliberately generic, it says what
  kind of client this is, nothing more.
- The plan (each file's name, URL and estimated size) is printed and
  confirmed before anything downloads; `--dry-run` only prints. Files
  already on disk are kept unless `--force`.
- Busy answers (HTTP 429, 502-504), network errors (curl exits 5-7, 28,
  52, 55, 56) and an Overpass runtime error are retried with exponential
  backoff (`ATTEMPTS`, the wait doubling). Overpass reports a runtime
  error (a timeout under load) as HTTP 200 with a `remark`, so the
  answer's JSON is checked for one.
- Each answer is checked (a readable GeoTIFF on the expected grid,
  Overpass JSON with elements, a JPEG tile) before it replaces the file.
- The far land's scaled grids, buildings and roads are capped at
  `FAR_CAP` (3) times their estimate (`curl --max-filesize`), so a
  server that ignored the scaling and sent the full 1 m grid is cut off.

## Consequences

The importer needs `curl` (and `tar` for the intensity zips) on the
path. A stuck service fails after its attempts rather than hanging.
