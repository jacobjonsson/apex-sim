# Live telemetry goes over localhost UDP from lock-free per-lane rings

- Status: accepted
- Code: `crates/core/src/telemetry/stream.rs` (`Ring`, `Streamer`, `Producer`, `Lane`, `encode_schema_lane`, `encode_rows_lane`, `decode`, `Receiver::poll`)
- Issues: none

## Context

A running sim streams rows to a plotter (`tools/telemetry-plot`). The sim
side must never wait on it.

## Decision

- A real-time thread pushes each row into a fixed-size single-producer
  ring with atomic stores only: no lock, no allocation, no system call.
  When the ring is full the row is dropped and counted. A background
  `telemetry` thread drains the rings and sends datagrams; a slow or
  missing listener only ever costs that thread.
- Every row carries the producer's sequence number, counting dropped rows
  too, so a receiver sees both kinds of loss (ring overflow and UDP) as
  gaps.
- One stream carries several lanes: independent row sets with their own
  channels, rate and producer thread (physics at 1 kHz on lane 0, the FFB
  thread's output per tick on lane 1). Each lane has its own ring, so
  producers share nothing.
- The sender reads `closed` before draining, so rows pushed before the
  close are all sent.
- Wire format, little endian, one message per datagram (at most 8192
  bytes, well under the UDP limit):

  ```text
  header   "APXT" | version u8 = 2 | kind u8 | lane u16 | session u32
  kind 0   schema: rate_hz f64 | n u16 | n x (name: len u8 + utf-8,
           unit: len u8 + utf-8)          (resent every second)
  kind 1   rows:   n u16 | rows u16 | rows x (seq u64 | n x f64)
  ```

  Version 1 had a reserved zero where `lane` is; it still decodes, as
  lane 0. `session` changes each time a sim starts, so a plotter can tell
  a restarted sim from a gap. The schema is resent every second so a
  plotter can join at any time.
- On Windows a UDP receive can report an earlier ICMP "port unreachable"
  as `ConnectionReset`; the receiver skips it.

## Consequences

The default port is 47474. A format change bumps the version and keeps
decoding the old ones.
