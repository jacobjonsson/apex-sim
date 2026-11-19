// Small DOM helpers and the shared colours of the map, the profiles and
// the panels (the CSS custom properties carry the same values).

/** Creates an element: h('div', {class: 'x', onclick}, child, 'text', ...). */
export function h(tag, props, ...children) {
  const el = document.createElement(tag);
  if (props) {
    for (const [k, v] of Object.entries(props)) {
      if (v === undefined || v === null || v === false) continue;
      if (k.startsWith('on') && typeof v === 'function') el.addEventListener(k.slice(2), v);
      else if (k === 'class') el.className = v;
      else if (k === 'style' && typeof v === 'object') Object.assign(el.style, v);
      else if (k === 'value' || k === 'checked' || k === 'disabled' || k === 'selected' || k === 'hidden') el[k] = v;
      else if (k === 'dataset') Object.assign(el.dataset, v);
      else el.setAttribute(k, v === true ? '' : v);
    }
  }
  append(el, children);
  return el;
}

function append(el, children) {
  for (const c of children) {
    if (c === null || c === undefined || c === false) continue;
    if (Array.isArray(c)) append(el, c);
    else el.append(c instanceof Node ? c : document.createTextNode(String(c)));
  }
}

/** Replaces an element's children. */
export function fill(el, ...children) {
  el.replaceChildren();
  append(el, children);
  return el;
}

/** A number with fixed decimals, or a dash. */
export function num(v, d = 1) {
  return v === null || v === undefined || !Number.isFinite(v) ? '–' : v.toFixed(d);
}

/** A number with a sign. */
export function signed(v, d = 1) {
  if (!Number.isFinite(v)) return '–';
  return (v >= 0 ? '+' : '−') + Math.abs(v).toFixed(d);
}

/** A <span class="mono"> number. */
export function mono(text) {
  return h('span', { class: 'mono' }, text);
}

/** localStorage, wrapped (it may throw or be empty). */
export const store = {
  get(key, fallback) {
    try {
      const v = localStorage.getItem(`track-editor.${key}`);
      return v === null ? fallback : JSON.parse(v);
    } catch {
      return fallback;
    }
  },
  set(key, value) {
    try { localStorage.setItem(`track-editor.${key}`, JSON.stringify(value)); } catch { /* private window */ }
  },
};

/** Colours that carry information (map, profiles, legends). */
export const C = {
  left: '#4fc1c9',
  right: '#c48fe0',
  centre: 'rgba(235, 238, 242, 0.55)',
  raised: '#d4473d',
  raisedStripe: '#f2f2f2',
  flat: '#e0882c',
  gravel: '#b59b67',
  paved: '#8d97a3',
  pit: '#b8bec6',
  start: '#ffffff',
  sector: '#d9c86a',
  tick: 'rgba(235, 238, 242, 0.8)',
  barrier: {
    wall: '#e9e9e9',
    pit_wall: '#ffffff',
    guard_rail: '#9cc3e4',
    tyre_wall: '#7fcf8a',
    catch_fence: '#d9cf6c',
    fence: '#a5a5a5',
  },
  building: '#b9bec5',
  grandstand: '#9fb0f0',
  tree: 'rgba(110, 170, 110, 0.55)',
  cursor: '#f4f4f4',
  accent: '#7f9fc4',
  edit: {
    centreline: '#f0f0f0',
    edge: null, // the side's colour
    kerb: null, // the kerb kind's colour
    runoff: null, // the surface's colour
    barrier: null, // the barrier kind's colour
    stand: '#9fb0f0',
    start: '#ffffff',
    pit_lane: '#b8bec6',
    elevation: '#e59ac4',
  },
  del: '#e06a5f',
  note: { open: '#d9aa3c', answered: '#5fa3dc', resolved: '#7d9c82' },
  agent: '#5fa3dc',
  diffPos: '#4fc1c9',
  diffNeg: '#c48fe0',
};

/** The colour of an edit on the map. */
export function editColour(kind, e) {
  switch (kind) {
    case 'edge': return e.side === 'right' ? C.right : C.left;
    case 'kerb': return e.action === 'delete' ? C.del : e.kind === 'flat' ? C.flat : C.raised;
    case 'runoff': return e.action === 'delete' ? C.del : e.surface === 'asphalt' ? C.paved : C.gravel;
    case 'barrier': return e.action === 'delete' ? C.del : C.barrier[e.kind] || '#ddd';
    default: return C.edit[kind] || '#ddd';
  }
}

/** A modal dialog: resolves with the clicked action's value (or null on Escape). */
export function modal(title, body, actions) {
  const root = document.getElementById('modal');
  document.getElementById('modal-title').textContent = title;
  fill(document.getElementById('modal-body'), body);
  const bar = document.getElementById('modal-actions');
  return new Promise((resolve) => {
    const done = (v) => {
      root.hidden = true;
      document.removeEventListener('keydown', onKey, true);
      resolve(v);
    };
    const onKey = (e) => {
      if (e.key === 'Escape') { e.preventDefault(); e.stopPropagation(); done(null); }
    };
    document.addEventListener('keydown', onKey, true);
    fill(bar, actions.map((a) => h('button', { class: a.class || '', onclick: () => done(typeof a.value === 'function' ? a.value() : a.value) }, a.label)));
    root.hidden = false;
    const first = root.querySelector('textarea, input');
    // Never the destructive action by default: the input, else the first button.
    (first || bar.firstChild).focus();
  });
}
