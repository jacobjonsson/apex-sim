# Shared-memory dash telemetry is written unsynchronised; formats carry a packet counter

- Status: accepted
- Code: `crates/platform/src/shared_memory.rs` (`SharedMemory::create`, `SharedMemory::write`)
- Issues: none

## Context

The drive tool publishes dash telemetry in a named page-file-backed
mapping (`tools/drive/src/dash.rs`) that wheel and dash software (SimPro
Manager, SimHub) open by name and read. Those readers take no lock of
ours.

## Decision

`write` copies the bytes into the block with no synchronisation. Readers
in other processes may see a write half done; the formats we publish
carry a packet counter for that.

## Consequences

A new format published this way needs its own counter or another way to
detect a torn read.
