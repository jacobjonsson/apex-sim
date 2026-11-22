# The settings screen edits config/controls.toml as text, line by line

- Status: accepted
- Code: `tools/drive/src/menu/settings.rs` (`Settings::write_into`, `set_value`, `remove_key`, `remove_table`)
- Issues: APE-200

## Context

config/controls.toml is written by `drive calibrate` and then edited by
hand: it has comments, an order and keys this screen does not know.
Re-serialising it from a parsed table would lose all of that.

## Decision

Writing edits the file's text in place: only the lines of the values that
changed are rewritten (indent and a trailing comment kept), a missing key
is added after its table's last key, and a missing table is appended.
Everything else stays as it was. Every edit is read back before it is
kept. A new quality preset also drops `[display]`'s own MSAA, shadow and
AO overrides, as `--quality` does, so the preset is what is drawn.

## Consequences

The line parser handles what the config uses (tables, `key = value`,
quoted keys, `#` outside strings, multi-line arrays); a TOML construct
outside that would need the parser to learn it.
