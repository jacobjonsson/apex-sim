# CLAUDE.md

Working rules for Claude sessions in apex-sim, a physics-first racing
simulator in Rust. Start with [README.md](README.md) for the crate layout.

## Read first

- The APE projects in Linear (see below): the plan, what is next. Each
  project's "Roadmap history" document records finished work and its
  measurements.
- [docs/CONVENTIONS.md](docs/CONVENTIONS.md): units, axes and sign rules.
  Follow them in all physics code.
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md): the data-oriented rules
  (layout by how data is read, parameters apart from state, no `dyn`,
  locks or allocation per step, frame or audio buffer). Follow them in
  all code that runs every step, frame or buffer.
- [docs/adr/README.md](docs/adr/README.md): the decision records, the
  reasons the code cannot show. Read the ones for the module you change.

## Tracking work in Linear

We track the project in Linear, team **APE**
(<https://linear.app/apex-sim/team/APE/overview>). Use the Linear tools.

- **Start new work from an issue.** Before starting a task, find its
  issue in APE. If it has none, create one first (see "File new work"
  below), then work from it. Keep its status current: In Progress when you start, Done
  when it lands.
- **File new work when you find it.** If you spot a bug, a follow-up or
  missing work that is outside the current task, create an APE issue for it
  (`save_issue`, team APE) rather than fixing it in passing or only
  mentioning it. Check for an existing issue first (`list_issues` with 2
  or 3 key words, Done issues too) so you don't add a duplicate. House
  style: one of the APE projects; a title that is one plain sentence of
  the symptom or goal, with the car, track and numbers that pin it down;
  a short description for Jacob (what happens, a device-free command to
  reproduce it, "Wanted:" bullets, where it was found, related issue
  IDs), with file lists, logs and plans in a collapsible `+++ Agent
  notes` section at the end; one label of Bug, Feature or Improvement;
  no priority unless the user gives one.
- **Only file issues an agent can do.** Every issue must be work Claude
  can finish and verify itself, with the device-free tools below. Never
  file a hardware test ("Rig test", "try it on the wheel", "measure on
  the rig"), and don't use the **Rig** label. When a change needs Jacob
  on the wheel, pedals or screens, ask him in chat instead: say what to
  try and what to look for, in a few bullets, at the end of your report
  (and in the closing comment when landing). Don't wait on it; finish
  and verify the rest headless.
- Mention the issue ID (for example `APE-12`) in commit messages.
- **Record results in Linear, not in markdown files.** When an issue is
  done, put what was built and measured (numbers, before -> after) in a
  closing comment on the issue, and add a line to its project's "Roadmap
  history" document. Don't add a roadmap or status file to the repo.
- Areas: Vehicle dynamics, Tires, Force feedback and latency, Graphics,
  Tracks, Audio, Foundations and tooling, Local racing.

## Rules

- **Commit only when asked.** Leave changes uncommitted unless the user says
  to commit.
- **Never run force feedback while nobody is holding the wheel.** A direct
  drive wheel can spin hard and hurt someone or damage itself. Do not run
  `drive` (the driving mode), `drive calibrate*` or `ffb-spike` yourself.
  Test with tools that touch no devices:
  - `cargo run --release -p apex-drive -- preview [SECONDS]`: renderer
    check, a robot drives
  - `cargo run --release -p apex-drive -- bench [SECONDS]`: the preview
    on triple screens (5760x1080), once per quality preset; GPU per pass
    against the budget, `out/drive/bench.csv`
  - `preview`, `bench`, `menu-preview` and the GPU tests queue on a
    machine-wide GPU lock (it prints who holds it and how long it waited;
    `APEX_GPU_LOCK=0` skips it, `APEX_GPU_LOCK_TIMEOUT=S` bounds the wait)
  - `cargo run --release -p apex-drive -- lap [LAPS]`: headless robot laps
    (any of these take `--track ID`, e.g. `--track zandvoort`)
  - `cargo run --release -p apex-ffb-replay`: replays a logged session
    (`out/drive/session.csv`) and splits steering torque by source;
    `ffb-replay parking [--car FILE] [--brake B] [--cycles N]` sweeps the wheel at
    standstill and prints rim torque, body rise and contact-patch motion
    (`--cycles N`: then lock to lock N times, how far the car walks).
    `ffb-replay signal [SESSION] [--inject KIND@S[:SIZE]]... [--summary FILE]`
    runs the FFB thread's own safety policy, soft lock and column on a
    virtual wheel (no device) over a scripted drive or a session, twice,
    and checks the output: timing, stale, discontinuities, clipping,
    oscillation (spectra, `out/ffb-replay/signal/`), non-finite, over the
    cap and bit-for-bit reproducibility, each as time windows. Injected
    faults (spike, nan, gap, late, osc, clip, drift) must each be found
    at their time and nothing else; a clean run must find nothing.
    `ffb-replay end-stop [--rim-inertia J] [--position-delay MS]
    [--output-delay MS] [--lock-ramp DEG] [--lock-damping S]` holds a
    simulated rim on the soft lock with a hand (spring-damper past the
    lock) and the car's rack torque, in closed loop through the FFB
    thread's policy, and says for each hand, speed and loop delay
    whether it holds still or chatters (and at what frequency)
  - `cargo run --release -p apex-drive -- fixtures NAME|all|list
    [--twice] [--out DIR]`: the visual regression fixtures
    (`data/visual/fixtures.toml`): the FF1600 and Zandvoort scenes at a
    fixed camera, clock, weather, settings and size, the car parked (or rolling in a sequence),
    to `out/fixtures/<name>/` (the picture and its diagnostic buffers:
    depth, normals, albedo, material, shadow, occlusion, object) with
    `manifest.json` (settings, GPU and driver, SHA-256 per file);
    `--twice` checks two runs agree. `apex-shots -- fixtures BASE NOW
    OUT [--noise BASE/twice]` compares two runs: per image identical,
    within noise or changed, base | now | heat map, mask, PSNR, SSIM,
    and the suspected render pass; `cargo xtask ab main fixtures` does
    both sides. `apex-shots -- score BASE NOW OUT [--noise BASE/twice]
    [--grader NAME]...` judges the pictures that changed: blind A/B
    pairs mixed with calibration pairs of known faults in
    `OUT/packet/`, graded by two or more graders (`claude -p` command
    graders in `data/visual/scoring.toml`, or `score prepare`, then your
    subagents write `OUT/grades/NAME.json`, then `score judge OUT`);
    disagreement or low confidence needs review, a deterministic
    failure fails whatever the votes (docs/VISUAL_SCORING.md)
  - `cargo run --release -p apex-drive -- audio [SECONDS]`: the car's
    sound to `out/audio/robot.wav` (or `audio FILE` for a replay)
  - `cargo run --release -p apex-drive -- scenario NAME|all|list
    [--seeds N] [--jobs N] [--trace PATH] [--set KEY=VALUE] [--car FILE]`: named
    headless scenarios (barrier_hit_25, spin_recovery, and the TOML specs
    in `data/scenarios/`: ff1600_launch, ff1600_braking, ff1600_skidpad,
    ff1600_kerb; docs/SCENARIOS.md), each checked, scenarios x seeds on
    every core; a table, `out/scenario/summary.txt` and `summary.jsonl`,
    and a trace per run in `out/scenario/<name>/<seed>.trace`: one line
    per robot decision (recover and why, its moves...), barrier episode,
    marshal, spin, off, lap. Grep the trace rather than adding debug
    prints; add events in `trace.rs` where a decision is made (hooks read
    only: tracing must not change the car). `--set` tries a scenario's
    number or `contact.*` without editing
    code (`scenario list` lists the keys; a spec takes any number in its
    file by its path, `--set start.speed=20`). A new situation to check
    is a spec file (start, input timeline, weather, assertions with their
    band's source), not code; `--file PATH` runs one from anywhere.
    `drive scenario long` (or `cargo xtask verify --long`) runs the
    long-run suite, ~2 min: laps, rests, resets, barrier strikes, wet
    and dry, each run twice and compared; a failing run
    leaves `<seed>.min.trace`
  - `cargo run --release -p apex-drive -- campaign NAME|all|list
    [--seeds N] [--car FILE]`: seeded sweeps of a scenario over `--set` values
    (`data/campaigns/`, docs/SCENARIOS.md): per cell the incidents, laps
    and peak slip, the limit along the first sweep, and a `drive
    scenario ... --set` line for every run that was not clean, in
    `out/campaign/<name>/`; `campaign compare BASE NOW` lists the cells
    that moved
  - `cargo run --release -p apex-drive -- tracks`: lists the track
    library (`data/tracks/library.toml`) and exits; touches no devices.
    `cargo test` checks every library track (loads, no self-overlap,
    centreline on asphalt, 3 valid robot laps with lap 2 inside the
    car's robot lap window and lap 3 no slower, as the robot learns); a
    new track needs a `[[robot_lap]]` window in the targets file
    (`data/targets/<car>.toml`) of every car that has windows
  - `cargo run --release -p apex-drive -- textures`: lists the
    photo-scanned texture sets (`data/textures/manifest.toml`) and
    whether they are in `data/raw/textures`; `textures standin` writes
    stand-ins to `out/textures/standin` (try them with `preview
    --textures out/textures/standin`). `textures fetch --dry-run` lists
    the downloads; run `fetch` without it only after the user has OKed
    them in chat
  - `cargo run --release -p apex-shots -- crop|side|diff|sheet`: look at
    screenshots (`--shots DIR`) without Python, one PNG out (at most
    2,000 px). `crop IN OUT --rect x,y,w,h [--zoom N]`; `side OUT IN1 IN2
    [--rect R] [--labels a,b]` (before / after of one detail); `diff A B
    OUT [--side]` (heat map; mean / max difference, share changed, bbox);
    `sheet DIR OUT`; `fixtures BASE NOW OUT` (two `drive fixtures`
    runs). Rects in pixels or fractions (`0.4,0.3,0.2,0.2`,
    `0,0,1,1`; `px` forces pixels)
  - `cargo run --release -p apex-props -- run all [--cases N] [--car FILE]`: property
    and metamorphic tests of the car's physics (docs/PROPERTIES.md):
    seeded random cases on the flat proving ground, the invariants every
    step (finite state, physical bounds), mirror, translation, rotation,
    coasting, braking, free fall, standstill; a failing case shrinks to a
    minimal repro in `out/props/<property>/<seed>.toml`. Every
    `drive scenario` run checks the same invariants on every car, every
    step (`--inject nan@1500` shows a break caught)
  - `chassis-rig`, `tire-rig`, `track-info`: headless rigs.
    `chassis-rig manoeuvres` runs the FF1600's manoeuvre suite against
    its bands (`data/targets/manoeuvres/ff1600.toml`, governed) and
    writes plots and `report.md` to `out/chassis-rig/manoeuvres/`
    (docs/MANOEUVRES.md)
  - The track editor is the one way to import a track (`apex-track-import`
    is its library). `cargo run --release -p apex-track-editor -- build
    TRACK` (an id or a recipe's path) rebuilds a track from its recipe and
    the files in `data/raw/` as a preview into
    `out/track-editor/<id>/preview/` (`--out DIR` elsewhere; `--no-edits`,
    `--edits FILE`, `--summary FILE`), its overlays, `scenery.png`,
    `profile.svg` and `report.txt` (checklist) in `diagnostics/` there;
    look at the overlays (Read the PNGs) before trusting an import.
    `build TRACK --apply` writes into `data/`: the track, `.scenery.toml`,
    the far land and its entry in `data/tracks/library.toml` (a new entry
    still needs a robot lap window per car from `drive lap 3`), diagnostics in
    `out/track-import/<track>/`. Never `--apply` without Jacob's OK: it
    changes the FF1600 envelope's frozen track inputs (Zandvoort), and the
    other tracks' edits files hold proposals for him
  - `track-editor fetch TRACK --dry-run`: lists the files a recipe would
    download (name, URL, size) without fetching. Run `fetch` without
    `--dry-run` (it asks; `--yes` after the OK) only after the user has
    OKed those downloads in chat. `--far`: only the far land's
  - `track-editor new search|raceways|sources|recipe ...`: a new circuit
    from the command line, the browser wizard's steps (`track-editor new
    help`): find it, its laps, the terrain sources, then write
    `data/tracks/import/<id>.toml` (the far land too); then `fetch`,
    `build`, `build --apply` and `drive lap 3`
  - `cargo run --release -p apex-track-editor -- render|sheet|notes|note|findings|validate|at|where|kerbs|edits|preview|lap|geometry TRACK ...`:
    the track editor's command line (docs/TRACK_EDITOR.md; the
    `track-editor` skill has the loop for Jacob's notes): `render` a
    picture of the map (Read it), `sheet` crops all along the lap,
    `findings` suspicious places, `validate` the mesh and surface
    checks (folds, cracks, drawn against felt heights), `at S` / `where E,N` lap distance and
    grid point, `kerbs` the kerb list and straightened strip, `notes` his
    notes with a picture each, `note TRACK reply NID "..." --edits e3`,
    `preview` a build of the edits into `out/` with before/after
    pictures, `lap` robot laps on it. `report TRACK` runs every located
    check (findings, geometry, start/grid/pit placement, boundaries, the
    terrain edge, barriers on the asphalt, the robot's racing line) into
    one result (`out/track-editor/<id>/report/`: `map.png`, a picture per
    problem, `coverage.txt`, `result.json` for `cargo xtask report`),
    each problem with its s, grid E,N and a command that reruns just that
    check on that stretch (`--check ID --from S --to S`)
    `serve` is the browser editor (local only). Hand fixes go in
    `data/tracks/edits/<id>.edits.toml`; never apply them to `data/`
    (the editor's Apply, `build --apply`) without Jacob's OK: it changes
    the FF1600 envelope's frozen track inputs
- **No comments in code.** Not `//`, `///`, `//!`, `/* */`, nor `#` in
  scripts and config (data files under `data/` keep theirs). Make the code
  say it: names, types, small functions, tests. A decision the code cannot
  show goes into an ADR in `docs/adr/` (the template is in its README); a
  shortcut that needs fixing goes into an APE issue. The only exception is
  `// SAFETY:` before `unsafe`. `cargo xtask comments check` (verify's
  `comments` step) holds every file to its budget in
  `data/verify/comment_budget.toml`, which only goes down: after deleting
  comments run `cargo xtask comments ratchet`. The `/delete-comment`
  skill sweeps the comments that are left.
- **`unsafe` only in `crates/platform` and `crates/render`.** The workspace
  denies `unsafe_code`; only those two FFI crates opt back in. Keep their
  unsafe surface small. Put everything else in safe code.

## Build and test

```bash
cargo xtask test
```

(`cargo test --workspace` with the test binaries side by side, about
45 s against 97 s; `-p PKG`, `-- FILTER`. Plain `cargo test` for one
package or test.)

```bash
cargo clippy --workspace --all-targets
```

The project targets Windows (DirectInput, Direct3D 12). The physics,
the robot, the rigs and `cargo xtask verify` (without the preview and
`--perf`) also run on Linux and macOS: README.md, "Working without the
PC".

`apex-render`'s build compiles the shaders to DXIL with a pinned DXC
(`crates/render/dxc.toml`; nothing is compiled at startup, there is no
shader cache). If the build says DXC is missing, `cargo xtask dxc fetch
--dry-run` lists the download; run `cargo xtask dxc fetch` only after
the user has OKed it in chat. A `shaders.hlsl` edit rebuilds the crate
(all 38 entry points at 4 sample counts, about 2.5 s); DXC's errors
point at the line. `APEX_DXC_FLAGS` adds flags to every job: a second
build with `APEX_DXC_FLAGS=-Gis CARGO_TARGET_DIR=target/gis` (strict
IEEE rounding) shows which parts of the picture swing with the
compiler's rounding (compare repeatable preview shots).

While iterating, build and run the tools with `--profile fast-release`
in place of `--release` (rebuilds in ~5 s instead of ~40 s, same
physics). Use `--release` for performance numbers (`bench`, FFB timing).
See README.md, "Builds for agents", for this, the opt-in sccache and the
measurements.

In a worktree, the shell already starts in the worktree. Don't prefix
commands with `cd <worktree> &&`, and run git commands plain, one per
call (no `git -C`, no git inside loops or `$(...)`). Claude Code's
worktree isolation refuses commands it cannot verify, and no permission
rule overrides that. Put longer scripts in a file in the scratchpad and
run that file.

## Verify a change

```bash
cargo xtask verify
```

Runs the comment ban (`comments`), clippy (`-D warnings`), the tests, `drive lap 3` and `drive preview
10 --shots out/verify/shots` in order, then prints a table. It exits 0
on pass, 1 on a failure and 3 on needs review (a reference missing or
changed: not a pass, say so). Use it (in the foreground, it returns when
done) instead of starting `preview`, `bench` or `lap` in the background
and polling their output. Results are in `out/verify/summary.json`, in
the shared result schema (docs/VERIFICATION.md): a check per step and
per failing test, with status, metrics (unit, threshold, the threshold's
source), evidence, failure excerpt and the command that reruns just that
check. Each run is also bundled in `out/evidence/<id>/` (manifest,
copies of every log, summary, shot and trace with SHA-256, and the
uncommitted changes as a diff), enough to rebuild the tree and rerun any
failed check. `cargo xtask report [PATH|latest]` prints any result or
bundle (also `out/scenario/result.json` from `drive scenario`); `drive
preview|bench|lap --summary FILE` writes a single run's raw JSON.

Changes reach `main` by a local merge, not a pull request (Jacob's
call, 2026-11-25): work on a branch, commit each verified issue, then
merge it into `main` in the main checkout (`git merge --no-ff BRANCH`,
or a fast-forward for one commit) once `cargo xtask verify` (with
`--perf`, `--long` or `--envelope` where they apply) has passed on the
PC. Don't open PRs, and push only when Jacob asks. CI (README.md, "CI")
still runs the tests, clippy, the FF1600 envelope, `drive scenario all
--seeds 4` and `apex-props run all` on each push to `main`, but local
verify is the gate: it also runs the preview shots, bench, perf gate,
long-run suite and `envelope --twice`, which CI does not.

- `--perf` for anything touching physics, FFB, rendering or audio: also
  a short `drive bench` and three `preview 12` runs, their
  medians gated against this machine's baseline in
  `data/perf/baseline.toml` (FFB and physics p99, GPU ms per frame and
  pass, fps, audio underruns). And a `preview 10` at the Nürburgring
  (`hills`: far land of wooded hills), judged only against the GPU
  budget per pass. A timing over its tolerance while other
  processes used over 15 % of the CPU (another session's cargo build)
  needs review, not a fail: rerun `--only bench,perf --perf` with
  nothing else running. So does one whose render thread was preempted
  (off the CPU over 0.15 ms at p99) or whose CPU ran over 3 % slower
  than when the baseline was saved (`cpu_probe_ms`); each run's summary
  splits the render thread's time (GPU wait, Present, on and off the
  CPU) to say which. `--save-baseline` writes this machine's
  baseline into the working tree: only when a change is meant to cost
  time (or there is none yet), in a commit of its own that says so.
- Baselines and thresholds are governed (`data/verify/references.toml`):
  verify judges against them as approved on `main`, never the branch's
  copy, and its `refs` check marks any change a branch makes to them
  needs review, classified (tightened, loosened, shifted, added,
  removed). Jacob approves such changes when they land. Never loosen a
  reference to make a check pass, and report needs review as such.
- `--long`: also the long-run scenario suite (`drive scenario long`,
  ~2 min) as a step, each run a check in the report. For changes to
  physics, the robot, contacts or the scenario world.
- `--quick` (no tests; under a minute with the release build warm, about
  two after a change to drive): comments, clippy, `lap 1`, `preview 5`, for
  iterating. Run the full verify before committing. `--only
  STEP[,STEP]`, `--track ID`.

### The reference envelope, per car

```bash
cargo xtask envelope [--car ID]
```

Runs a car's frozen validation cases headless (default the FF1600; `ID`
is the car file's name without `_placeholder`; chassis-rig, its
manoeuvre suite, tire-rig front and rear, ffb-replay hands-off and parking, `drive lap 3`
at its track in fixed conditions, the same laps on a line that uses the
kerbs (`--kerbs 0.4`), its scenarios: the FF1600's `ff1600_*`), about 2.5
minutes, and checks every named metric (~550 for the FF1600) against
`data/reference/<ID>_v1.toml` as approved on main (its header names the
car file, track and scenarios; results in `out/envelope/<ID>/`): out of its band
fails, a value that moved or a changed frozen input (car, tire, wheel,
track, spec files by SHA-256) needs review. `--twice` also checks the
two runs agree bit for bit; `--save` rewrites the reference. Agents may
re-save it themselves (on any system: the numbers are the same bits
on Windows, Linux and macOS, APE-487) when a change is meant to move the car (early in
development, Jacob's call): nothing out of band, and every move listed,
before -> after, in the issue's closing comment, in a commit
of its own that says so; `--only CASE`. A car with no reference yet
needs review, and `--car ID --save` writes its first (at Zandvoort, with
the quick scenarios `data/scenarios/<ID>_*.toml` whose `car` names it;
add the file to `data/verify/references.toml`, a test checks). `--list`
prints the cars that have one. `cargo xtask
verify --envelope` runs every car's as a step (CI too): use it for changes to a car's
physics, tires, FFB or the robot. A car's validation targets are
`data/targets/validation/<ID>.toml` (governed), its manoeuvre bands
`data/targets/manoeuvres/<ID>.toml`. The rigs' own `--summary FILE`
(chassis-rig, tire-rig, ffb-replay hands-off|parking) write the named
metrics as JSON (`apex_core::rig_summary`).

### Which parameters matter

```bash
cargo xtask sensitivity [--car ID]
```

Scales each numeric car, tire and wheel parameter of a car (default the
FF1600) by -/+10 %
(`--step`), one at a time, reruns `chassis-rig --validation-only` (~2 s)
and `drive lap 3 --pace grip` at its track (Zandvoort), and ranks the
parameters by the elasticity of the lap time and the validation targets,
each with its provenance kind (APE-436). The robot plans that lap at
0.832 of the car's own ramp-steer limit (1.1 g as the FF1600 is), so a
grip change moves its pace and the lap (APE-438); `lap-fixed` adds the
envelope's fixed 1.1 g lap beside it for comparison. The robot moves the
lap in discrete steps of up to ~0.045 s, so a lap response is ranked
only when both sides pass `--lap-noise` (0.05 s) in opposite
directions; the rest are listed as noise or not monotone.
Parameters set to zero are moved by the absolute step given for them in
`data/sensitivity/<ID>_zero_steps.toml` and ranked in a table of their
own, per step in each metric's units (APE-437); zeros not listed there
stay skipped.
`out/sensitivity/<ID>/sensitivity.md` and `.json`;
`--cases chassis,lap,lap-fixed`, `--kinds est,...|all` (default all but `model`),
`--only TEXT` (file path or short name, `tire.f:lateral`), `--jobs N`.
A full run is ~25 min. Use it to decide which estimates are worth
better data, and before tuning one.

### What is validated

```bash
cargo xtask validation [--car ID]
```

A car's model-validation and uncertainty report (APE-338,
docs/VALIDATION.md; default the FF1600): every number of its last `cargo xtask envelope` run
(`--envelope` runs it first, `--reference` takes the approved one) and a
lap at full grip against the published lap band, each as failing,
validated, weakly sourced, plausible only (inside an estimate's band:
not validated), behaviour check or unvalidated, with band, confidence,
margin and its sources traced to the registry; and the model's
behaviours (`data/validation/<ID>.toml`) with the gaps and what would
close them. `out/validation/<ID>/report.md`. Quote its status words: don't
call a car inside an `est` band validated.

### Before -> after numbers

```bash
cargo xtask ab main lap preview
```

Runs the same commands on a base commit (`main`, `HEAD` for your
uncommitted changes alone, any ref) and on the working tree, and writes
the before -> after tables to `out/ab/<id>/ab.md`, Markdown to paste into
the issue's closing comment (`ab.json` beside it). Runs: `lap[:N]`,
`preview[:S]` (each shot pair as one PNG, base | now | heat map, most
changed first), `bench[:S]`, `perf` (verify's perf previews),
`scenario[:NAMES]`, `chassis-rig`, `tire-rig`, `parking`,
`fixtures[:NAMES]` (the visual fixtures and their diagnostic
buffers, judged against the base's own rerun, with the suspected render
pass), `trajectory[:LAPS]` (both sides replay the base's robot tape, the same
inputs step for step, and the step-by-step trajectories are compared:
the first step any channel differs, the first beyond its tolerance, and
every channel's delta there; `cargo xtask trajectory A.traj B.traj`
compares two files from `drive replay FILE --headless --trajectory
OUT`); arguments after
`--` go to every run (`-- --track zandvoort`). Lap, scenario and
rig numbers are deterministic, so any change is flagged; timing is flagged
beyond the perf gate's tolerances, so give timed runs `--repeats 3`
(alternating base and now). The base is built once per commit into a
shared cache (`%LOCALAPPDATA%\apex-sim\ab`, outside every checkout; it
never touches your branches or index) and reused; `--clean` empties it.
`cargo xtask ab --help` for the rest.
