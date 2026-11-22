# Every data-file leaf resolves to the most specific provenance key pattern, and inline tags must agree

- Status: accepted
- Code: `crates/vehicle/src/provenance.rs` (`audit`, `leaves`, `inline_tags`, `specificity`, `first_tag`, `Provenance::path_for`)
- Issues: APE-370

## Context

Every numeric parameter of a car's car, tire and wheel files needs a kind
(docs/VALIDATION.md lists the kinds), and the data files also carry inline
tags like `# ... [est]`. The audit must decide what a parameter is, which
entry covers it, and which inline comments count as tags.

## Decision

A car's provenance file lives at `data/provenance/<car file's name>`, not
in `data/cars`, where every file is a car.

**Leaves.** A parameter is every number, boolean or array of them; each
array is one leaf (arrays of inline tables, the tire's targets, included).
Strings are paths and labels, not parameters.

**Resolution.** Key patterns are dotted paths whose segments match a table
or key name, or any one with `*`; a pattern matches a leaf when it matches
the leaf's leading segments, so `brakes.*.pad` covers every key under both
axles' pads. The most segments wins, then the fewest wildcards. The audit
reports a leaf no entry covers, an entry that resolves no leaf in a file it
names, two equally specific entries for one leaf, a regulation, published
or inferred entry that cites no known source, and an inline tag that
disagrees with the provenance file.

**Inline tags.** A tag is the first `[kind` (then `]`, `:`, `,` or a space)
in a line's comment, for any kind the provenance file knows. On a
parameter's line it covers that key, and every key of an inline table; on
a table header it covers that table's own keys, not its sub-tables.
Comment-only lines are prose about the next lines and are not read.

## Consequences

`cargo test` runs the audit on every car file with a provenance file, and
every car file must have one. A comment-only line can say `[est]` freely
without the audit reading it.
