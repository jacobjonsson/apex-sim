# Strip charts draw each pixel column as the min-max bar of its samples

- Status: accepted
- Code: `tools/telemetry-plot/src/plot.rs` (`draw`); `tools/telemetry-plot/src/store.rs` (`Store::bins`)
- Issues: none named

## Context

A strip covers seconds of channels arriving at up to 1 kHz, so thousands
of samples share one pixel column. Decimating or averaging them would
hide a one-sample spike, which is often what one is looking for.

## Decision

Each channel is binned into one column per pixel over the window
(`Store::bins`): each column holds the finite (min, max) of its samples,
or None where it has none. The plot draws each column as a bar from its
minimum to its maximum, joined to the previous column so steep edges
stay continuous. A one-sample spike is never lost however many samples
share a pixel.

## Consequences

Each strip costs one or two rectangles per column; apex-render draws at
most 16 384 overlay rectangles, which a test checks for 30 channels at
1 kHz on a 2560 x 1440 window.
