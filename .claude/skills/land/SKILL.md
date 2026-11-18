---
name: land
description: Land a finished APE issue through a GitHub pull request. Pushes its branch, opens the PR, waits for CI, runs cargo xtask verify where the machine can, merges the PR with a merge commit, updates local main, posts the closing comment, sets the issue Done and appends one line to the project's Roadmap history. Use when the user asks to land, merge or close APE issues ("/land APE-123 [branch]").
argument-hint: "APE-123 [APE-124 ...] [branch]"
---

# Land an APE issue

Arguments: `$ARGUMENTS`. Every `APE-N` is an issue to land; anything else
is the branch to merge. Several issues on one branch land in one PR.
Landing means the user asked for the push, the PR and the merge.

Changes reach `main` only through a pull request on GitHub
(`jacobjonsson/apex-sim`, APE-389). CI (`.github/workflows/ci.yml`) runs
clippy, the tests, the references check, the FF1600 envelope, `drive
scenario all` and the property tests on every PR. Never push to `main`,
never force-push, never merge into `main` locally.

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

0. **GitHub CLI.** `gh auth status` must succeed. If `gh` is missing or
   not logged in, stop and ask Jacob to install it (`winget install
   GitHub.cli`) and run `gh auth login`. Never ask for a token in chat.
1. **Read.** For each issue, call `get_issue` (fields: title,
   description, status, project, labels, gitBranchName, uuid, url) and
   `list_comments`. Note the acceptance criteria ("Wanted"), any results
   comment the implementer already posted, and any hardware checks to
   ask Jacob for.
2. **Find the branch** (skip if a branch was given):
   - A local branch named like the issue: `git branch --format='%(refname:short)' | grep -iE 'ape-N([^0-9]|$)'`,
     or the issue's `gitBranchName`. An open PR may already name it:
     `gh pr list --search "APE-N" --state open`.
   - Otherwise, use the commits that name the issue:
     `git log --branches --not main --no-merges -E --grep='APE-N([^0-9]|$)' --format='%h %s'`.
     Of the branches that contain the oldest of them
     (`git branch --contains <sha>`), take the one with the fewest
     commits in `git rev-list --count main..<branch>`. Other branches
     were built on top of it.
   - Check `git log --oneline origin/main..<branch>`. Every commit
     should belong to these issues. If several branches qualify, or the
     commits are mixed, list them and ask.
   - If the branch is checked out in a worktree (`git worktree list`),
     run `git status --short` there. If anything is uncommitted, stop:
     that work is not on the branch.
3. **Bring the branch up to date**, in its worktree (make one with
   `git worktree add` if it has none): `git fetch origin`, then, if
   `git rev-list --count <branch>..origin/main` is not 0,
   `git merge origin/main` (a merge, never a rebase: the branch may be
   pushed already, and force-pushing is off limits).
   - On conflicts, list the files and `git merge --abort`. Exception:
     resolve conflicts that are only additive (both sides appended to a
     docs list, a README table row, `library.toml` entries). Keep both
     sides, commit the merge and say so in the summary.
4. **Verify locally, where this machine can.** CI can't run the preview
   shots or the perf gate (no GPU, no fixed machine). On Windows with a
   GPU (Jacob's PC), run `cargo xtask verify` in the branch's worktree,
   with `--perf` if `git diff --name-only origin/main...<branch>`
   touches a hot path (see below). Elsewhere (a cloud session, Linux,
   macOS), skip it and write "preview and perf not run: no Windows GPU
   here" in the comment and the summary; for rendering changes, also ask
   Jacob to look at a preview when he is back at the PC.
   - Fail (exit 1): stop and report the failed step with its excerpt.
   - Needs review (exit 3): see step 6. It is not a pass.
5. **Push and open the PR.** `git push -u origin <branch>` (never
   `--force`, never to `main`). Find an open PR for the branch
   (`gh pr view <branch> --json number,url,state`) or open one:
   `gh pr create --base main --head <branch> --title "<Issue title> (APE-N)" --body-file <file>`.
   The body: two to five lines on what changed, the issue link(s), the
   local verify line from step 4, "Try on the rig" bullets if any, and
   the PR attribution line from the session's attribution reminder.
   If the host has a tool to link pull requests to the session, link
   the PR.
6. **Wait for CI.** If the host offers a pull-request watch tool, watch
   the PR with it and end the turn; carry on from here when it reports.
   Otherwise `gh pr checks <number> --watch`. Then
   `gh pr checks <number>`:
   - All pass: go on.
   - A check failed: read it (`gh run view <run-id> --log-failed`; the
     run's summary page has the report). A line with "needs review" is a
     changed or missing reference, not a failure; anything else is a
     failure: stop, report it with the excerpt, and leave the PR open.
   - Needs review, from CI or from step 4: `verify.refs` or the
     envelope lists references the branch changed (baselines, lap
     windows, budgets, targets, tolerances, the envelope;
     docs/VERIFICATION.md). Show Jacob each change with its class
     (tightened, loosened, ...) and ask him to approve them in chat.
     Merge only on his explicit yes, and quote it in the closing comment.
     Never edit a reference to make a check pass. A missing reference
     (no approved perf baseline for this machine and track, no lap
     window): nothing to compare with. The land may go on, but say
     "needs review: <reason>" in the closing comment and the summary,
     never "verify passed".
7. **Merge the PR**, with a merge commit (like `--no-ff`):
   `gh pr view <number> --json mergeable,mergeStateStatus` must say
   `MERGEABLE` (else go back to step 3). Then
   `gh pr merge <number> --merge --subject "Merge <what> (APE-N[, APE-M])" --body "<Co-Authored-By line>"`.
   `<what>` is a short lower-case phrase, like
   `Merge progressive steering rack for the Golf (APE-274)` (see
   `git log --merges --oneline -10`). The body is the Co-Authored-By
   line from the session's attribution reminder. In a multi-issue run,
   land each issue before the next one.
8. **Update local `main`.** `git fetch origin`. In the main checkout
   (the parent of `git rev-parse --path-format=absolute --git-common-dir`),
   which must be clean and on `main`, run `git merge --ff-only
   origin/main`. If it can't fast-forward (local `main` has commits that
   are not on GitHub), stop and report them: never push them from here.
   Record `MERGE=$(git rev-parse origin/main)` and `BASE=$MERGE^1`.
9. **Measure, if it changes behaviour** (physics, FFB, rendering, audio,
   robot): `cargo xtask ab $BASE <runs>` (below), in the main checkout.
   Use its `out/ab/<run-id>/ab.md` numbers in the comment. Skip this for
   tooling or docs, or when the implementer's comment already has
   before/after numbers against this base.
10. **Closing comment** (`save_comment`, issueId), in the house style of
   [reference.md](reference.md):
   - No results comment yet: post the full one.
   - A results comment exists: post only a short landing note. Give the
     merge SHA, the PR link, the CI result and the local verify line
     (steps passed, perf gate, or why not run), the ab table if you ran
     one, and anything that changed in the merge. Do not repeat the
     results.
11. **Done:** `save_issue` with `id` APE-N and `state` "Done".
12. **Roadmap history: one line.** Find the document with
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
13. **New work found on the way** goes to a new APE issue (house style
    in CLAUDE.md). If filing fails
    (issue limit), list it under "Follow-ups" in the closing comment.
14. **Clean up, always.** Once the PR is merged, local `main` is up to
    date and the issue is Done, remove the branch's worktree and then
    the branch: `git worktree remove <path>` (only if `git status
    --short` there is empty; otherwise stop and report what is left
    there), then `git branch -d <branch>` and `git push origin --delete
    <branch>`. Use `-d`, never `-D`: it refuses a branch that is not
    merged, which means something went wrong. Skip a worktree you are
    running in, and say so.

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
names the newest). Use `$BASE` (`main` before the merge) as BASE_REF.
The runs are `lap[:N]`, `preview[:S]`, `bench[:S]`, `perf`,
`scenario[:NAMES]`, `chassis-rig`, `tire-rig` and `parking` (ffb-replay's
standstill sweep). Choose them by the diff:

- vehicle, tire: `lap chassis-rig`, plus `tire-rig` for tires
- steering or FFB: `parking lap`
- render: `preview bench --repeats 3` (Windows with a GPU only)
- robot or field: `lap scenario`

Deterministic numbers (laps, scenarios, rigs) are flagged on any change;
timing only beyond the perf tolerances, so use `--repeats 3` for timing.
Preview shots of moving cars differ between any two runs; trust a shot
change only when it is beyond the base-vs-base change (`--repeats 2`).
Paste the flagged rows from `ab.md` with its run id.

## Summary

End with a few lines covering: each issue landed (PR link, merge SHA,
branch merged), CI (each check's result), local verify (pass, perf gate
result, or why not run), the ab run id, the comment and Roadmap line
written (which document), conflicts resolved, local `main` updated, the
worktree and branches (local and remote) removed, follow-ups, and what
to try on the rig.
