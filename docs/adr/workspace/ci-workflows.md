# CI checks the sim on every pull request, on two Windows runners, and leaves the slow suites to a nightly run

- Status: accepted
- Code: `.github/workflows/ci.yml`, `.github/workflows/nightly.yml`, `.github/scripts/check.sh`
- Issues: APE-389, APE-214, APE-387

## Context

Changes reach `main` through GitHub pull requests. CI used to run only
`cargo test` and clippy, so a PR could move the FF1600's numbers, break a
scenario or a physics property and still look green. The repository is
private: GitHub's standard Windows runners have 2 vCPUs and their minutes
bill at twice the Linux rate. The tools build only on Windows (DirectInput,
Direct3D 12; Linux is APE-387).

Measured on PR #1 (2026-11-18): the test job took 20.7-21.6 min (the
build ~7 min, the test binaries ~11.5 min, `apex-drive`'s unit tests
alone 312 s); the envelope 3.7-4.5 min, the scenarios at 4 seeds 23 s,
the properties 55 s, clippy 2.3 min. The runners reproduced the PC's
envelope bit for bit. One PR cost about 29 Windows minutes, about 58
billed.

## Decision

- Two jobs on two runners, side by side: the tests, and clippy plus the
  sim checks (envelope, `scenario all --seeds 4`, `apex-props run all`).
  They can't usefully share one runner: cargo locks the target
  directory. Clippy rides with the sim checks, which finish well before
  the tests.
- Each check goes through `check.sh`, which keeps the command's exit
  code (0 pass, 1 fail, 3 needs review), writes `cargo xtask report` of
  its result to the run's summary page and marks a needs-review result
  as an error that says so. Needs review fails the check: it is not a
  pass until Jacob approves the change.
- The sim steps run even when an earlier one failed (`!cancelled()`), so
  one red run shows everything that broke.
- Checkout fetches the full history (`fetch-depth: 0`): xtask judges
  references as approved at the merge base with `main`, falling back to
  `origin/main` (`apex_evidence::provenance`).
- The toolchain stays pinned (APE-214), and the DXC is cached by its pin
  (`crates/render/dxc.toml`), since `apex-render`'s build needs it.
- The long-run scenario suite, `envelope --twice` and 400 property cases
  run nightly, only when `main` moved in the last 25 hours (checked on a
  Linux runner, the cheapest minute), and on demand.
- No preview shots, bench or perf gate in CI: they need a GPU and a fixed
  machine. `cargo xtask verify` on the PC runs them.
- No comments in the workflow files and the script (CLAUDE.md): this
  record holds the reasons.

## Consequences

A PR's slowest check is the test job, about 20 min. Each PR and each push
to `main` costs about 58 billed Windows minutes; a night with changes adds
the long and deep jobs. Splitting `apex-drive`'s tests into a third job
would roughly halve the wait for one more runner's minutes. Branch
protection needs a paid GitHub plan for a private repository, so the
checks are advisory: whoever merges reads them. Shell scripts are checked
out with LF line endings (`.gitattributes`), or bash on Windows reads the
CR as part of each command.
