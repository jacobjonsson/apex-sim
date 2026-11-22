# The envelope hashes frozen inputs with committed line endings and compares references without the trailing newline

- Status: accepted
- Code: `tools/xtask/src/envelope.rs` (`input_digests`, `normalized`, the reference check)
- Issues: APE-372, APE-332

## Context

The FF1600 envelope pins its frozen inputs (car, tires, wheel, track,
scenario specs) by SHA-256, and compares the working tree's reference with
the one approved on `main`. Checkouts on Windows may have CRLF line
endings, and `git show` trims a file's trailing newline.

## Decision

- Text files are hashed with CRLF turned into LF (binary files unchanged),
  so the hash is of the line endings as committed and a checkout's CRLF
  does not count as a change.
- The working tree's reference and the approved one are compared with
  their trailing whitespace trimmed, since `git show` drops the trailing
  newline.

## Consequences

A frozen input's digest is the same on every checkout of a commit.
