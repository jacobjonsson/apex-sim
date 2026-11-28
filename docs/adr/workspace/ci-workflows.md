# CI checks the sim on every pull request, on two Windows runners and a Linux one, and leaves the slow suites to the PC

- Status: accepted
- Code: `.github/workflows/ci.yml`, `.github/scripts/check.sh`
- Issues: APE-389, APE-463, APE-214, APE-387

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
  are not in CI: they run on the PC (`verify --long`, `envelope
  --twice`). In CI they cost about 33 Windows minutes (66 billed) a run
  (measured 2026-11-25), so they are left out to save the minutes.
- No preview shots, bench or perf gate in CI: they need a GPU and a fixed
  machine. `cargo xtask verify` on the PC runs them.
- A third job runs the headless tools on Linux (APE-387): clippy, the
  tests, `drive lap 3`, `scenario all --seeds 4` and the envelope judged
  by its bands (`--bands-only`). Linux doesn't reproduce the Windows
  numbers bit for bit (glibc and the MSVC runtime round `sin`, `exp`,
  `powf` differently; measured 2026-11-28: rigs within 6e-14 relative,
  lap steering slew within 1e-8, nothing out of band), so the exact
  "moved" check stays with the Windows job, which the reference was
  saved on; APE-487 is to make the numbers the same everywhere. It
  keeps the build off Windows from rotting, so cloud agents and a Mac
  can check physics work; Linux minutes bill at a third of the Windows
  rate. It needs no DXC: `apex-render`'s build skips the shaders off
  Windows.
- No comments in the workflow files and the script (CLAUDE.md): this
  record holds the reasons.

## Consequences

A PR's slowest check is the test job, about 20 min. Each PR and each push
to `main` costs about 76 billed Windows minutes. Splitting `apex-drive`'s tests into a third job
would roughly halve the wait for one more runner's minutes. Branch
protection needs a paid GitHub plan for a private repository, so the
checks are advisory: whoever merges reads them. Shell scripts are checked
out with LF line endings (`.gitattributes`), or bash on Windows reads the
CR as part of each command.
