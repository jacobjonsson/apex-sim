# The note watcher runs headless Claude Code with a dollar cap, a time limit and no way to apply

- Status: accepted
- Code: `tools/track-editor/src/watch.rs` (`DEFAULT_COMMAND`, `PROMPT`, `Config`, `work`, `Lock`, `NO_APPLY`), `tools/track-editor/src/notes.rs` (`Note::waiting`, `hold`, `pictures`), `tools/track-editor/src/import.rs` (`build`)
- Issues: APE-426, APE-415

## Context

A note pinned in the editor waits until someone starts an agent
session and tells it to work the notes. The watcher starts one per note
by itself, at night too, so whatever it starts must be bounded in cost
and time, must never write the track into `data/` (the FF1600
envelope's frozen inputs), and must leave a trail Jacob can read in the
note without opening a terminal.

## Decision

- **Headless Claude Code, not the Agent SDK.** `claude -p` already loads
  the repository's CLAUDE.md and the track-editor skill, which hold the
  whole loop (look, edit, preview, laps, reply); the SDK would need that
  loop written again in a second program. The command is a template
  (`--command`), so tests run a stub script and another agent can be
  swapped in.
- **Limits.** `--max-budget-usd` (5 USD a note by default) is the cost
  cap claude itself enforces; the watcher also kills the process after
  `--timeout` (30 min). This claude has no turn limit flag, so none is
  passed.
- **Permissions.** `--allowedTools` lets the agent read anything, edit
  only `data/tracks/edits/**` and run only the editor's own command
  line; in print mode anything else is refused, not asked.
  `APEX_TRACK_EDITOR_NO_APPLY=1` in its environment makes `track-editor
  build --apply` fail, and the watcher compares the track's `data/`
  files' times before and after and warns in the trail.
- **Which note.** A note is waiting when it is open, not held, and its
  last message is by neither `agent` nor `watcher`. The watcher takes
  the oldest, one at a time, under a lock file per track. Its own
  messages are by `watcher`, which never reopens a note, so an agent
  that fails or does not answer leaves the watcher's message last and
  the note is not retried in a loop; a person's next message makes it
  waiting again. Notes already waiting when the watcher starts are left
  alone unless `--all`, so starting it does not spend on a backlog.
- **Trail.** Two messages: picked up (command, limits, log), then what
  happened (time, exit, turns and cost from claude's JSON, reply or not,
  edits changed by id, findings current -> preview, robot laps, and the
  preview's before/after pictures copied beside the log, because the
  next preview overwrites them).

## Consequences

The watcher spends money only on notes written after it starts, at most
the budget each. A note the agent cannot fix comes back answered with
its reason, or open with the watcher's "did not reply". Killing on
timeout stops claude, not every child it started (a cargo build may run
on). Turn counts and cost in the trail need `--output-format json`; a
custom command without it still gets the rest of the trail.
