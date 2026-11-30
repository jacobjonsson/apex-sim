# A job's files are its own, its summary decides its status, and its event goes out before its state

- Status: accepted
- Code: `tools/track-editor/src/api.rs` (`Server::lap_spec`), `tools/track-editor/src/jobs.rs` (`lap_args`, `JOB`, `Jobs::start`, the job's end)
- Issues: APE-412

## Context

The editor runs builds, fetches and `drive lap` as child processes, and
several can run at once (one per track, on the current build and on the
preview of the same track). The browser and the command line follow a job
through server-sent events and through `wait`.

## Decision

- Robot laps on the current build name the track by its file relative to
  `data/`, so `drive` finds it in the library and the cars' robot lap windows;
  a preview build is named by its absolute path.
- A lap job's replay path carries the `{job}` placeholder (`JOB`),
  replaced by the job's start time and id (`20261118T210405-j3`) when it
  starts, so laps never overwrite each other's replay.
- On Windows a child starts with `CREATE_NO_WINDOW` (`0x0800_0000`), so
  no console flashes up.
- A summary that says it failed (`ok = false`) fails the job whatever the
  exit status, and its `error` is the job's error: it says why better than
  an exit status does.
- When a job ends, its event is sent first, then its state is stored:
  whoever waits on the job sees it finished only after its event went out.

## Consequences

A client that sees a job finished through `wait` has already been sent
its final event. A tool that writes `ok = false` and exits 0 still fails
its job.
