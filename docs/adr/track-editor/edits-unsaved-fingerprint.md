# The edits' unsaved state is compared on their wire form with sorted keys

- Status: accepted
- Code: `tools/track-editor/web/edits.js` (`fingerprint`, `toWire`)
- Issues: APE-414

## Context

The browser shows whether the edits differ from the file. The server
answers its keys in alphabetical order; the editor builds them in its own
order.

## Decision

The edits' identity is their wire form (`toWire`) as JSON with the keys
sorted, so the same edits compare equal whichever side built them.

## Consequences

Comparing without sorting would show freshly loaded edits as unsaved.
