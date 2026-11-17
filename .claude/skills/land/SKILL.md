---
name: land
description: Land a finished APE issue. Merges its branch (--no-ff), runs cargo xtask verify, posts the closing comment, sets the issue Done and appends one line to the project's Roadmap history. Use when the user asks to land, merge or close APE issues ("/land APE-123 [branch]").
argument-hint: "APE-123 [APE-124 ...] [branch]"
---

# Land an APE issue

Arguments: `$ARGUMENTS`. Every `APE-N` is an issue to land; anything else
is the branch to merge. Several issues on one branch land in one merge.
Landing means the user asked for the merge commit. Never push.

## Safety

- Never run `drive` (the driving mode), `drive menu`, `drive calibrate*`,
  `cargo drive`, `make drive` or `ffb-spike`. A direct drive wheel can
  spin hard with nobody holding it. `cargo xtask verify` and `cargo xtask
  ab` run only the device-free modes.
- Hardware checks are for Jacob on the wheel. Never run them and never
  file them as issues. List them under "Try on the rig" in the closing
  comment and the summary, as a few bullets of what to try and what to
  look for.

## Steps

Stop at any failed step. Report what happened and what is left. Do not
set the issue Done.

1. **Read.** For each issue, call `get_issue` (fields: title,
   description, status, project, labels, gitBranchName, uuid, url) and
   `list_comments`. Note the acceptance criteria ("Wanted"), any results
   comment the implementer already posted, and any hardware checks to
   ask Jacob for.
2. **Find the branch** (skip if a branch was given):
   - A local branch named like the issue: `git branch --format='%(refname:short)' | grep -iE 'ape-N([^0-9]|$)'`,
     or the issue's `gitBranchName`.
   - Otherwise, use the commits that name the issue:
     `git log --branches --not HEAD --no-merges -E --grep='APE-N([^0-9]|$)' --format='%h %s'`.
     Of the branches that contain the oldest of them
     (`git branch --contains <sha>`), take the one with the fewest
     commits in `git rev-list --count HEAD..<branch>`. Other branches
     were built on top of it.
   - Check `git log --oneline HEAD..<branch>`. Every commit should
     belong to these issues. If several branches qualify, or the commits
     are mixed, list them and ask.
   - If the branch is checked out in a worktree (`git worktree list`),
     run `git -C <path> status --short` there. If anything is
     uncommitted, stop: that work is not on the branch.
3. **Merge without committing.** The current checkout must be clean
   (`git status --short`), and it must not be the issue branch. Record
   `BASE=$(git rev-parse HEAD)`. Run
   `git merge --no-ff --no-commit <branch>`.
   - On conflicts, list the files and `git merge --abort`. Exception:
     resolve conflicts that are only additive (both sides appended to a
     docs list, a README table row, `library.toml` entries). Keep both
     sides and say so in the summary.
4. **Verify** the merged tree: `cargo xtask verify`. Add `--perf` if
   `git diff --name-only $BASE` touches a hot path (see below). Results
   go to `out/verify/summary.json` (`cargo xtask report` prints them).
   On failure (exit 1), `git merge --abort` and report the failed step
   with its excerpt. On needs review (exit 3) it is not a pass:
   - `verify.refs` lists references the branch changed (baselines, lap
     windows, budgets, targets, tolerances; docs/VERIFICATION.md). Do
     not commit the merge: `git merge --abort`, show Jacob each change
     with its class (tightened, loosened, ...) and ask him to approve
     them in chat. Land only on his explicit yes, and quote it in the
     closing comment. Never edit a reference to make verify pass.
   - A missing reference (no approved perf baseline for this machine and
     track, no lap window): nothing to compare with. The land may go on,
     but say "needs review: <reason>" in the closing comment and the
     summary, never "verify passed".
5. **Commit the merge.** Use `git commit -m "Merge <what> (APE-N[, APE-M])"`.
   `<what>` is a short lower-case phrase, like
   `Merge progressive steering rack for the Golf (APE-274)` (see
   `git log --merges --oneline -10`). End the message with the
   Co-Authored-By line from the session's attribution reminder. In a
   multi-issue run, land and commit each issue before the next one.
6. **Measure, if it changes behaviour** (physics, FFB, rendering, audio,
   robot): `cargo xtask ab $BASE <runs>` (below). Use its
   `out/ab/<run-id>/ab.md` numbers in the comment. Skip this for tooling
   or docs, or when the implementer's comment already has before/after
   numbers against this base.
7. **Closing comment** (`save_comment`, issueId), in the house style of
   [reference.md](reference.md):
   - No results comment yet: post the full one.
   - A results comment exists: post only a short landing note. Give the
     merge SHA and target branch, the verify line (steps passed, perf
     gate), the ab table if you ran one, and anything that changed in
     the merge. Do not repeat the results.
8. **Done:** `save_issue` with `id` APE-N and `state` "Done".
9. **Roadmap history: one line.** Find the document with
   `list_documents` (projectId: the issue's project, query "Roadmap
   history"). One project calls it "Roadmap history: robot driver".
   Check the intro: a document can send a topic to another project's
   history ("The steering column model is in the Vehicle dynamics
   history"). Before writing, check that the issue's line is not there
   yet (`label="APE-N"`; big documents spill to a file, so grep it).
   Write with `save_document` (`id`, `patch`). Never send `content`, and
   never rewrite the document.
   - `op: "append"`, text `"\n* <line>"`, when the last section fits.
   - Otherwise `op: "insert_after"`. The anchor is the unique tail of
     the right section's last bullet.
   The line format and examples are in [reference.md](reference.md).
   If the project has no history document, say so and do not create
   one.
10. **New work found on the way** goes to a new APE issue (house style
    in CLAUDE.md). If filing fails
    (issue limit), list it under "Follow-ups" in the closing comment.
11. **Clean up, always.** Once the merge is committed and the issue is
    Done, remove the branch's worktree and then the branch:
    `git worktree remove <path>` (only if `git -C <path> status --short`
    is empty; otherwise stop and report what is left there), then
    `git branch -d <branch>`. Use `-d`, never `-D`: it refuses a branch
    that is not merged, which means something went wrong. Skip a
    worktree you are running in, and say so.

Hot paths that need `verify --perf`: `crates/vehicle`, `crates/tire`,
`crates/core`, `crates/track/src`, `crates/render` (also `shaders.hlsl`),
`crates/audio`, `crates/platform/src/{ffb,timing,audio}.rs`,
`data/cars`, `data/tires`, and in `tools/drive/src`: `app/render_loop.rs`,
`app/session.rs`, `app/racing.rs`, `field/`, `scene.rs`, `scenery.rs`,
`car_model.rs`, `cockpit.rs`, `effects.rs`, `hud.rs`, `sound.rs`,
`horizon.rs`, `villages.rs`, `quality.rs`, `textures.rs`. If unsure, run
it. If the gate reports "no baseline for this machine", say so. Do not
save a baseline unless the user asks.

## A/B runs (`cargo xtask ab`)

`cargo xtask ab <BASE_REF> [RUN ...] [--repeats N] [-- ARGS]` builds
BASE_REF (cached, shared by all worktrees) and the working tree, runs
each RUN on both and writes `out/ab/<run-id>/ab.md` (`out/ab/latest`
names the newest). Use `$BASE` (the target before the merge) as
BASE_REF. The runs are `lap[:N]`, `preview[:S]`, `bench[:S]`, `perf`,
`scenario[:NAMES]`, `chassis-rig`, `tire-rig` and `parking` (ffb-replay's
standstill sweep). Choose them by the diff:

- vehicle, tire: `lap chassis-rig`, plus `tire-rig` for tires
- steering or FFB: `parking lap`
- render: `preview bench --repeats 3`
- robot or field: `lap scenario`

Deterministic numbers (laps, scenarios, rigs) are flagged on any change;
timing only beyond the perf tolerances, so use `--repeats 3` for timing.
Preview shots of moving cars differ between any two runs; trust a shot
change only when it is beyond the base-vs-base change (`--repeats 2`).
Paste the flagged rows from `ab.md` with its run id.

## Summary

End with a few lines covering: each issue landed (merge SHA, branch
merged, target branch), verify (pass, perf gate result or "not run: no
hot path"), the ab run id, the comment and Roadmap line written (which
document), conflicts resolved, the worktree and branch removed, and
follow-ups, and what to try on the rig. Nothing pushed.
