# The A/B matches printed numbers by their line's template and reads old bases as they were

- Status: accepted
- Code: `tools/xtask/src/ab/compare.rs` (`split_numbers`, `wall_clock`, `text_entries`, `lap_entries`, `render_entries`, `scenario_entries`)
- Issues: APE-386

## Context

The A/B compares runs whose tools may print text rather than JSON, and a
base may be an old commit whose tools and summaries differ from today's.

## Decision

- Every number a run printed is matched to the other side's by its line's
  template (each number replaced by `#`) and that template's occurrence;
  lines only one side printed are listed apart. Exact for deterministic
  tools, Info for timed runs.
- A number starts at a digit (or a sign or point before one) that does not
  continue a word: `p99`, `c0`, `APE-218` and `ff1600` have none,
  `0-100 km/h` has 0 and 100, `-8.57` is negative. After a hyphen, `0-100`
  is two numbers and `APE-218` a name; after a point, `v1.2` continues a
  name and `20..114` is a range.
- A number that is wall-clock time (`simulated in 5.26 s`, `planned in
  405 ms`, `33x real time`, `wall 3.1 s`) is shown, never flagged; the
  line's other numbers still count. A bare `in 50 ms` is simulated time in
  the rigs and is compared.
- The bench's fps is Info: it swings 5 to 29 % between runs (perf.rs).
- A lap summary has one session; a base from before APE-386 may have had
  qualifying first. A scenario summary from such a base may carry
  car-to-car contacts.

## Consequences

Changing a tool's printed line changes its template, so its numbers show
as only on one side for that A/B.
