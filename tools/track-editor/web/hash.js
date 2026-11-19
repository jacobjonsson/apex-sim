// The view in the location hash, so a reload or a shared link restores it:
//   #track=zandvoort&build=current&at=97408.90,489403.05&zoom=1.50
//    &tiles=photo:100,hillshade:60&show=edges,kerbs,...
// `at` is the view centre on the source grid (stable across builds whose
// frames differ), `zoom` is log2 of CSS pixels a metre. Pure: no DOM.

/** Parses a hash ("#a=b&c=d" or "a=b&c=d") into the view state; unknown keys are kept in `extra`. */
export function parseHash(text) {
  const out = { extra: {} };
  const body = String(text || '').replace(/^#/, '');
  for (const part of body.split('&')) {
    if (!part) continue;
    const eq = part.indexOf('=');
    const k = decodeURIComponent(eq < 0 ? part : part.slice(0, eq));
    const v = eq < 0 ? '' : decodeURIComponent(part.slice(eq + 1));
    switch (k) {
      case 'track': out.track = v; break;
      case 'build': if (v === 'current' || v === 'preview') out.build = v; break;
      case 'at': {
        const p = v.split(',').map(Number);
        if (p.length === 2 && p.every(Number.isFinite)) out.at = p;
        break;
      }
      case 'zoom': if (v !== '' && Number.isFinite(Number(v))) out.zoom = Number(v); break;
      case 'tiles': {
        out.tiles = {};
        for (const t of v.split(',').filter(Boolean)) {
          const [name, op] = t.split(':');
          const o = Number(op);
          out.tiles[name] = Number.isFinite(o) && op !== undefined && op !== '' ? Math.max(0, Math.min(100, o)) / 100 : 1;
        }
        break;
      }
      case 'show': out.show = v.split(',').filter(Boolean); break;
      default: out.extra[k] = v;
    }
  }
  return out;
}

/** The hash for a view state (as parseHash reads it). */
export function formatHash(st) {
  const parts = [];
  if (st.track) parts.push(`track=${encodeURIComponent(st.track)}`);
  if (st.build) parts.push(`build=${st.build}`);
  if (st.at) parts.push(`at=${st.at[0].toFixed(2)},${st.at[1].toFixed(2)}`);
  if (st.zoom != null) parts.push(`zoom=${st.zoom.toFixed(2)}`);
  if (st.tiles) {
    const t = Object.entries(st.tiles).map(([k, op]) => `${k}:${Math.round(op * 100)}`);
    parts.push(`tiles=${t.join(',')}`);
  }
  if (st.show) parts.push(`show=${st.show.join(',')}`);
  return `#${parts.join('&')}`;
}
