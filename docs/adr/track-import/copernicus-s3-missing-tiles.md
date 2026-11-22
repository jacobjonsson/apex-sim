# A Copernicus file that S3 answers 403 for is open sea, as one it answers 404 for

- Status: accepted
- Code: `tools/track-import/src/copernicus.rs` (`range`, `Cells::on_row`)
- Issues: APE-416, APE-418

## Context

Copernicus GLO-30 is read by HTTP Range from the AWS open-data bucket,
one file per 1 x 1 degree cell. Open sea has no file. S3 answers 403,
not 404, for a key that is not there: anonymous clients have no listing
rights.

## Decision

`range` takes HTTP 403 and 404 alike as "no file": the cell is open sea,
its heights 0. Every other answer goes through the download's usual
retry and checks (`fetch-downloads.md`), and a ranged answer must be
HTTP 206.

## Consequences

A real permission error on the bucket would read as sea, not as a
failure. A box over a coast fetches without error.
