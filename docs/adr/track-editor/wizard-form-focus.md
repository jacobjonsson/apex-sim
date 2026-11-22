# The wizard's recipe form is drawn once and updated in place while typing

- Status: accepted
- Code: `tools/track-editor/web/wizard.js` (`recipePage`, `recipeLive`, the sources page's `set`)
- Issues: APE-427

## Context

The recipe is checked by the server half a second after typing stops.
Redrawing the form when a check came back lost the focus and what was
being typed.

## Decision

- The recipe form is drawn once; typing updates only what depends on it
  (the paths, the id's hint, the check), so focus and the text being typed
  stay put while a check comes back.
- On the sources page a choice redraws the page (it changes what else can
  be chosen); a number does not, so Tab goes on to the next field.

## Consequences

New fields on these pages must update in place rather than redraw.
