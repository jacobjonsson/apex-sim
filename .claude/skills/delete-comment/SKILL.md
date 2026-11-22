---
name: delete-comment
description: Sweep code comments out of apex-sim. Classify each comment as tautology, stale, excuse or decision record, move the decision records into ADRs (docs/adr), file APE issues for the excuses, delete every comment and lower the comment budget. Use when Jacob asks to delete or sweep comments ("/delete-comment crates/tire", "clean the comments out of drive"), when `cargo xtask comments check` fails, or when a file you touch still has comments in its budget.
---

# Deleting comments

The code carries no comments (CLAUDE.md, "Rules"; APE-443). What a
comment said goes into one of three places: nowhere (the code says it,
or it is no longer true), an ADR in `docs/adr/` (a decision the code
cannot show), or an APE issue (a shortcut that needs fixing). Then the
comment goes. `data/verify/comment_budget.toml` holds each file's
remaining comment lines, and the budget only goes down.

The argument is a path (file or directory) from the workspace root. With
none, take the files with the most comments: `cargo xtask comments count`.
Run everything from the repository. It touches no devices.

## 1. List

```bash
cargo xtask comments count PATH
cargo xtask comments list PATH --out out/comment-audit/listing/NAME.md --prefix NAME-
```

Each block: `## <id> <file>:<lines> <kind>`, the text, then `=>` the code
it sits on. `// SAFETY:` blocks before `unsafe` are exempt and not listed.
Over ~1,500 blocks, split the path and run one agent per part, as the
first sweep did. Each agent classifies its listing and writes ADRs; it
never edits source.

## 2. Classify every block

Write `out/comment-audit/ledger/NAME.tsv`, one line per block:
`<id>\t<T|S|E|D>\t<note>`.

- **T, tautology**: says what the code shows: a restated name, type or
  next line, "Returns the X", a section banner, SI units that
  docs/CONVENTIONS.md already sets, anything already in `docs/*.md`.
  Delete it.
- **S, stale**: names code, files, cars, tracks or numbers that are no
  longer so (grep to check), or is history ("was X", "before APE-n").
  Delete it. If it contradicts the code, look at the code: a real bug is
  an APE issue.
- **E, excuse**: lets a hack stand: "for now", "until", "not yet",
  "TODO", "crude", a factor tuned until it worked, a case ignored. Delete
  it and file the fix (step 4).
- **D, decision record**: an important, non-obvious decision: the model
  or method chosen and why, equations, where a constant comes from,
  orderings and invariants the types do not enforce, a platform quirk
  handled on purpose. Move it into an ADR (step 3), then delete it.

A mixed block takes its most valuable part: any decision makes it D.
Most field and function docs are T.

## 3. ADRs

`docs/adr/<crate or tool>/<module>-<topic>.md`, from the template in
`docs/adr/README.md`. Before you write one, read the records already in
that directory and extend the one on the same topic rather than add a
second. Keep equations, numbers, units, sources and APE ids verbatim, and
invent no reasons. Then rebuild the index:

```bash
cargo xtask comments adr-index
```

## 4. Excuses into Linear

One APE issue per module (source file) with excuses, in CLAUDE.md's
house style. Title: the shortcut as a plain sentence, naming the module.
Description: each hack with `file:line`, what is wrong, "Wanted:" what a
proper fix does. Label Improvement, or Bug when the result is wrong. Put
it in the project the module belongs to, and relate it to the sweep's
issue. Search first (`list_issues` with two or three key words, Done
included): when an issue already covers a hack, add a comment to it
rather than filing a new one.

## 5. Delete, prove nothing else changed, lower the budget

```bash
cargo xtask comments strip PATH
cargo xtask comments same-code HEAD
cargo xtask comments ratchet
cargo xtask comments check
```

`strip` deletes every comment in PATH (not `// SAFETY:`) and the blank
lines they leave. `same-code` must report no code changes: the diff is
comments and whitespace only. A doc comment that was a doctest (a
` ``` ` fence with Rust in it) is a lost test, so turn it into a unit
test first. `ratchet` lowers the budget, and `check` passes when every
file is at or under its budget.

Then `cargo xtask verify` (its `comments` and `refs` steps included).
Comment-only changes do not move physics, so lap and envelope numbers
stay bit for bit.

## Report

Per category, the blocks and lines; the ADRs written; the issues filed;
the lines shed (`count` before and after); anything `same-code` or verify
flagged. Put the numbers in the closing comment of the issue you worked
from.
