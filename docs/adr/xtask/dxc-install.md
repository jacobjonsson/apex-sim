# The pinned DXC is unpacked beside its place and renamed in when complete

- Status: accepted
- Code: `tools/xtask/src/dxc.rs` (`fetch`)
- Issues: APE-404

## Context

apex-render's build looks for the pinned compiler in
`%LOCALAPPDATA%\apex-sim\dxc\<version>` (or `APEX_DXC_DIR`), shared by
every checkout and worktree, possibly while `cargo xtask dxc fetch` is
unpacking it.

## Decision

The archive is unpacked into `<version>.unpacking` beside the target and
then renamed into place, so a half-unpacked compiler is never found by the
build.

## Consequences

An interrupted fetch leaves only the `.unpacking` folder, which the build
ignores.
