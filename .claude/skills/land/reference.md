# House style for landing an issue

## Closing comment

This is plain markdown. Write short sentences in the same terms as the
issue. Use the sections that apply, in this order:

- **First line:** `Landed in merge <sha> on main through PR #<n> (<PR url>; branch <name>, commit <sha>). CI: <checks> passed.`
- **Built:** bullets. What changed and where (types, files, config
  keys), and what stays the same for other cars or tracks.
- **Sources:** where the real-world data came from, if any. Mark
  estimates `[est]`.
- **Measured, before → after:** a table, one row per metric, with
  before and after columns and units. Bold the headline numbers. Name
  the car, track and mode (`drive lap 3` on Zandvoort, `ffb-replay
  parking`, `bench` preset). Say which outputs were bit-identical.
  Include the `xtask ab` run id when the numbers came from it.
- **Checks:** the PR's CI checks, `cargo xtask verify` passed (with
  `--perf`, and the gate's result, or why it was not run), plus the new
  tests by name.
- **Left out / follow-ups:** each one with its issue ID.
- **Try on the rig:** hardware checks for Jacob, as bullets of what to
  try and what to look for (never filed as issues). Leave it out if
  there are none.
  If an issue could not be filed, add "(not filed: issue limit)".
- **Files:** the files that changed, compactly, e.g.
  `crates/vehicle/src/{steering,car}.rs`.

A short landing note goes under an existing results comment. Example:

> Merged as `94e4e70` on main through PR #12 (branch
> `claude/ape-360-abs-360hz`, commit `bc09b0f`). CI: tests and
> references, clippy, envelope, scenarios, properties passed. `cargo xtask
> verify --perf`: clippy, test, build, lap, preview, bench, perf passed;
> perf gate within baseline. Nothing changed in the merge.

## Roadmap history line

Each document is a short intro, then `##` sections, then one bullet per
finished piece of work. Land the line at the end of the last section,
unless an earlier section fits better. A bullet is a single paragraph
with no line breaks, usually 400 to 1,200 characters:

```
* <Short title> (<issue mention>, commit <sha>): <what was built, clauses joined by ";">. <Car/track>: <metric> <before> -> <after>, ...; <what stayed unchanged>. <Follow-ups as issue mentions>
```

- **Title:** a noun phrase in sentence case ("Progressive rack", "Per-track tests").
- **Commit:** the branch's work commit, not the merge. If there are
  several, write `commits f7289ea, bc09b0f`. Several issues go in one
  bullet as `(<mention> 26e2345, <mention> f3aad2e)`.
- **Arrows:** use ASCII `->` for before -> after. Units go after the
  numbers. Mark estimates `[est]`.
- **Unchanged results:** say so ("robot laps unchanged", "FF1600 and
  AV-21 bit-identical", "validation 10/10 unchanged", "all tests pass").
- **Issue mention:** use the form the documents hold, built from the
  `get_issue` uuid and url:
  `<issue id="<uuid>" label="APE-N" href="<url>" />`. A plain
  `https://linear.app/apex-sim/issue/APE-N` link also works.
- **Escapes:** the documents read back with `\[` and `\~` escapes. Write
  plain `[est]` and `~`. Linear escapes them itself.

Example (Vehicle dynamics, APE-274; the mentions are shortened here):

```
* Progressive rack (<issue id="073aa7b1-…" label="APE-274" href="https://linear.app/apex-sim/issue/APE-274/…" />, commit d5699ab): optional `[steering.progressive]` gear against steering-wheel angle from the on-centre ratio (variable tooth pitch), for rack and ratio-steered cars; column torque stays the kingpin moments' virtual work through the current gear, load checks on centre and at the stops; robot, validation, chassis-rig, ffb-replay and the soft lock convert through it. Golf (VW: 2.1 turns vs 2.75 standard; curve [est] 14.0 to ±40 deg, 11.0 from 220 deg): 448 -> 380 deg at lock, 2.49 -> 2.11 turns; on-centre unchanged; parking driver's share at lock 3.48 -> 4.06 N m (boost retune <issue … label="APE-278" … />); validation 10/10 unchanged, laps unchanged. FF1600 and AV-21 bit-identical
```

Example (Tracks, APE-98):

```
* Track files stay LF (<issue … label="APE-98" … />): `.gitattributes` keeps `data/tracks/**/*.toml` LF on checkout and the track data digest hashes CRLF as LF, so rebuilds with unchanged content leave git clean and Windows and Unix checkouts agree on the digest. Laps unchanged; 373 tests pass
```

To append it, call `save_document` with `id` and
`patch: [{ op: "append", text: "\n* Progressive rack (…): …" }]`. Never
pass `content`.

Where each kind of work goes:

| Project | Its history document |
|---|---|
| Vehicle dynamics | "Roadmap history". It also takes steering, column and rack work, even when the issue sits in Force feedback and latency (that project is Completed, and its intro points here) |
| Force feedback and latency | "Roadmap history": FFB thread, latency, wheel dash |
| Tires, Graphics, Tracks, Foundations and tooling | "Roadmap history" |
| Local racing | "Roadmap history: robot driver" |

There is no Audio project. Audio work lands in the issue's own project.
