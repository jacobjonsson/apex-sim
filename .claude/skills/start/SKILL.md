---
name: start
description: Start work on an APE issue. Reads the issue and its comments, sets it In Progress, makes a worktree and a claude/ape-N-slug branch from GitHub's main (origin/main), restates the acceptance criteria and the verification plan, then begins. Use when the user asks to start, pick up or work on an APE issue ("/start APE-123"), or to start the next issue.
argument-hint: "[APE-123]"
---

# Start an APE issue

Issue: `$ARGUMENTS`. If it is empty, pick one (step 0).

## Safety

- Never run `drive` (the driving mode), `drive menu`, `drive calibrate*`,
  `cargo drive`, `make drive` or `ffb-spike`. A direct drive wheel can
  spin hard with nobody holding it. Test with the device-free modes in
  CLAUDE.md (`preview`, `bench`, `lap`, `scenario`, `audio`, the rigs,
  `ffb-replay`), or with `cargo xtask verify` and `cargo xtask ab`.
- Hardware checks are for Jacob on the wheel. Never start an old Rig
  issue, and never file a new one. When the work needs a hardware check,
  plan to ask Jacob in chat at the end (what to try, what to look for).

## Steps

0. **No issue given:** list the APE issues in Todo, then the Backlog of
   the In Progress projects (`list_issues`, team APE). Leave out Rig
   issues and anything already In Progress. Pick the one with the
   highest priority. On a tie, take the oldest that no other open issue
   blocks. If that leaves more than one real choice, show the top three
   in a line each and ask.
1. **Read** the issue: `get_issue` (fields: title, description, status,
   project, labels, relations, gitBranchName) and `list_comments`. Read
   the issues it names, and the docs it points to (docs/CONVENTIONS.md
   for physics code, docs/VALIDATION.md for car data). Stop and say so
   if the issue is labelled Rig, is Done, or another session has it In
   Progress.
2. **In Progress:** `save_issue` with `id` APE-N and `state` "In Progress".
   Do not comment yet.
3. **Branch from GitHub's `main`** (not from the current checkout's
   branch). Changes land through pull requests (APE-389), so
   `origin/main` is the truth: run `git fetch origin` first (offline,
   use local `main` and say so). Name it `claude/ape-N-<slug>`, where the slug is 2 to 5
   words of the title in kebab case.
   - If this session already runs in a fresh worktree made for this
     task (for example a T3 thread), with a clean `git status --short`
     and no commits of its own, run `git switch -c claude/ape-N-<slug> origin/main`
     in it.
   - Otherwise run `git worktree add <main repo>/.claude/worktrees/ape-N-<slug> -b claude/ape-N-<slug> origin/main`
     and work there (the repo's usual place for worktrees; gitignored).
     The main repo is the parent of
     `git rev-parse --path-format=absolute --git-common-dir`.
   - Check the base: `git log -1 --oneline` must show the same commit as
     `git log -1 --oneline origin/main`.
   - If the issue needs work that is not on main yet (an unlanded issue
     or a named branch), ask which base to use before going on.
4. **Restate the task**, in at most 10 lines for the user:
   - **Acceptance:** the issue's "Wanted" items as checks.
   - **Verification plan:** `cargo xtask verify` (with `--perf` for a
     hot path, the list is in `.claude/skills/land/SKILL.md`). Name the
     `cargo xtask ab <base> <runs>` runs that will show before -> after
     (`lap`, `chassis-rig`, `tire-rig`, `ffb-replay parking`, `preview`,
     `bench`, `perf`, `scenario:NAME`), plus new tests or a
     `drive scenario`. Name the numbers to record.
   - **Out of scope:** anything you will leave as a follow-up, and any
     hardware check you will ask Jacob to try.
5. **Begin.** Commit only when the user asks. Name the issue in commit
   messages (`... (APE-N)`). Work found outside the task goes to a
   new APE issue (house style in CLAUDE.md), not into this branch. When it is done and verified,
   say it is ready for `/land APE-N`.
