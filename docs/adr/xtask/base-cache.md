# An A/B base is a plain copy of the commit in one machine-wide cache, written through a private index

- Status: accepted
- Code: `tools/xtask/src/ab/base.rs` (`cache_root`, `materialize`, `cached`, `link_untracked`, `stale`)
- Issues: none named

## Context

`cargo xtask ab` builds and runs a base commit beside the working tree.
Many agents in many worktrees compare against the same `main`; the
repository's index, branches and worktree list must not change; and
Windows' 260-character path limit bit agent worktrees nested under
`.claude/worktrees/`.

## Decision

- Each base is a plain copy of the commit's files (no `.git`), written
  with git's own `read-tree` / `checkout-index` through a private index,
  so the repository's index, branches and worktree list are never touched.
- It lives outside every checkout, in one cache per machine:
  `%LOCALAPPDATA%\apex-sim\ab\<sha10>` (or `APEX_AB_DIR`;
  `~/.cache/apex-sim/ab` elsewhere), shared by all worktrees, so `main` is
  built once however many agents compare against it, and the paths stay
  short. Its build goes to its own `target/` beside the tree.
- A tree is written into a temporary directory and renamed into place
  when complete, so another run sharing the cache never sees half a tree;
  if another run wrote it meanwhile, theirs is used.
- `.ab/` holds the markers: `sha` (the tree is complete),
  `built-<profile>.json` (the binaries, once built) and `last-used`. A tree
  never changes once written, so a built marker whose binaries still exist
  means up to date: no cargo at all on a cached run.
- Untracked data the working tree reads (`data/raw`: textures, HDRIs) is
  linked into the base as a directory junction (no admin rights or
  developer mode needed), so both sides render with the same files.
- `--clean` removes every cached base; otherwise bases unused for two days
  are removed when more than four are cached, never the one in use.

## Consequences

Removing a base removes its data link first and never what it points to.
