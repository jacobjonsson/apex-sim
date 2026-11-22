# The command line prints through outln!, which ends quietly when stdout is a closed pipe

- Status: accepted
- Code: `tools/track-editor/src/main.rs` (`outln!`), `tools/track-editor/src/util.rs` (`out_line`, `quit_on`)
- Issues: APE-412

## Context

Agents pipe the editor's output into other tools (`track-editor kerbs
zandvoort | head`). `println!` panics when the pipe closes.

## Decision

Every command prints through `outln!`. When stdout is a closed pipe the
process ends quietly with success (exit 0); another write error ends it
with a message (exit 1).

## Consequences

New output must go through `outln!`, not `println!`.
