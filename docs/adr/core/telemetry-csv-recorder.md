# The real-time CSV log never waits, and allocates only when its writer starves

- Status: accepted
- Code: `crates/core/src/telemetry.rs` (`CsvRecorder`, `ChunkWriter`, `mapped_chunk`, `POOL_DEPTH`, `FULL_DEPTH`, `BACKLOG_CHUNKS`, `WRITER_POLL`)
- Issues: APE-396, APE-400

## Context

docs/ARCHITECTURE.md describes the column chunks and the pool. A real-time
thread's log must still neither wait nor allocate when the disk or the
writer thread stalls.

## Decision

- `record` only `try_recv`s and `try_send`s on bounded channels, and the
  writer only polls them (every 100 ms), so no thread is ever parked on
  them for the recording thread to wake.
- The pool keeps 2 empty chunks (~10 s of `drive`'s 100 Hz log each). If
  it is ever dry (the writer starved for ~20 s), the recorder allocates
  the chunk itself and counts it (`pool_misses`): one allocation in that
  step, rather than a gap in the log.
- Full chunks the writer has no room for wait in a backlog with room for
  360 chunks (an hour of `drive`'s log), held without allocating.
- New chunks are written on every page when made (`mapped_chunk`), so the
  recording thread's first touch maps nothing (a zeroed allocation's
  pages are mapped on first write).
- The writer keeps taking and recycling chunks after a write error, so
  the recording thread is never held up; `finish` returns the first error.
- The bytes are `Recorder::write_csv`'s for the same rows. A crash loses
  only the rows of the chunk being filled (up to 10 s).

## Consequences

Memory stays at a few chunks however long the session.
