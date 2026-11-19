// The hand-edits object (the serde form of tools/track-import/src/edits.rs:
// field names as in the TOML) and its history. Pure: no DOM.

import { problems as elevationProblems } from './elevation.js';

/** The list kinds, their id prefixes, labels and the field holding their points. */
export const KINDS = [
  { key: 'centreline', prefix: 'c', label: 'Centreline', points: 'points', min: 2 },
  { key: 'edge', prefix: 'e', label: 'Edge', points: 'points', min: 2 },
  { key: 'kerb', prefix: 'k', label: 'Kerb', points: null, min: 0 },
  { key: 'runoff', prefix: 'r', label: 'Run-off', points: null, min: 0 },
  { key: 'barrier', prefix: 'b', label: 'Barrier', points: 'points', min: 2 },
  { key: 'stand', prefix: 's', label: 'Stand', points: 'corners', min: 3 },
  // Points [E, N, value] along the lap (APE-424).
  { key: 'elevation', prefix: 'z', label: 'Elevation', points: 'points', min: 1 },
];

export const KIND = Object.fromEntries(KINDS.map((k) => [k.key, k]));

export const KERB_KINDS = ['raised', 'flat'];
export const RUNOFF_SURFACES = ['gravel', 'asphalt'];
export const BARRIER_KINDS = ['guard_rail', 'tyre_wall', 'wall', 'pit_wall', 'catch_fence', 'fence'];
export const STAND_KINDS = ['open', 'block'];
export const KERB_WIDTH = [0.3, 4.0];
export const RUNOFF_DEPTH = [1, 200];

/** An edits object with every list present (as the server may omit them). */
export function normalize(e) {
  const out = e && typeof e === 'object' ? structuredClone(e) : {};
  for (const k of KINDS) if (!Array.isArray(out[k.key])) out[k.key] = [];
  for (const k of KINDS) for (const x of out[k.key]) if (x.enabled === undefined) x.enabled = true;
  if (out.start == null) delete out.start;
  if (out.pit_lane == null) delete out.pit_lane;
  return out;
}

/** The object to send: optional fields left out when empty (the server denies unknown ones). */
export function toWire(e) {
  const out = {};
  if (e.start) out.start = clean({ at: e.start.at, note: e.start.note });
  for (const k of KINDS) out[k.key] = (e[k.key] || []).map((x) => clean({ ...x }));
  if (e.pit_lane) out.pit_lane = clean({ ...e.pit_lane });
  // Corner names ([[corner]]: no id, not drawn) pass through untouched.
  if (Array.isArray(e.corner) && e.corner.length) out.corner = e.corner.map((x) => clean({ ...x }));
  return out;
}

/**
 * The edits' identity for "unsaved?": their wire form as JSON with the
 * keys sorted (the server answers its keys in alphabetical order, the
 * editor builds them in its own).
 */
export function fingerprint(e) {
  const sort = (v) => (Array.isArray(v) ? v.map(sort) : v && typeof v === 'object'
    ? Object.fromEntries(Object.keys(v).sort().map((k) => [k, sort(v[k])])) : v);
  return JSON.stringify(sort(toWire(normalize(e))));
}

function clean(o) {
  for (const key of Object.keys(o)) {
    const v = o[key];
    if (v === undefined || v === null || (key === 'note' && v === '')) delete o[key];
  }
  if (o.roof === false) delete o.roof;
  return o;
}

/** Every id, in file order. */
export function ids(e) {
  const out = [];
  for (const k of KINDS) for (const x of e[k.key] || []) out.push(x.id);
  return out;
}

/** A new id with this prefix not yet used: `e1`, `e2` ... (as Edits::next_id). */
export function nextId(e, prefix) {
  const used = new Set(ids(e));
  for (let k = 1; ; k++) if (!used.has(prefix + k)) return prefix + k;
}

/** Every list edit: [{kind, id, index, edit}], in file order. */
export function list(e) {
  const out = [];
  for (const k of KINDS) (e[k.key] || []).forEach((edit, index) => out.push({ kind: k.key, id: edit.id, index, edit }));
  return out;
}

/** An edit by id: {kind, index, edit}, or null. `start` and `pit_lane` are their own ids. */
export function find(e, id) {
  if (id === 'start') return e.start ? { kind: 'start', index: 0, edit: e.start } : null;
  if (id === 'pit_lane') return e.pit_lane ? { kind: 'pit_lane', index: 0, edit: e.pit_lane } : null;
  for (const k of KINDS) {
    const index = (e[k.key] || []).findIndex((x) => x.id === id);
    if (index >= 0) return { kind: k.key, index, edit: e[k.key][index] };
  }
  return null;
}

/** Removes an edit by id; whether it was there. */
export function remove(e, id) {
  if (id === 'start') { const had = !!e.start; delete e.start; return had; }
  if (id === 'pit_lane') { const had = !!e.pit_lane; delete e.pit_lane; return had; }
  const f = find(e, id);
  if (!f) return false;
  e[f.kind].splice(f.index, 1);
  return true;
}

/** Adds a list edit with a fresh id; returns it. */
export function add(e, kind, fields) {
  const edit = { id: nextId(e, KIND[kind].prefix), enabled: true, ...fields };
  e[kind].push(edit);
  return edit;
}

/**
 * The editable points of an edit, as {key, index} handles: polylines'
 * points, a stand's corners, a stretch's from and to, the start's at.
 */
export function handles(kind, edit) {
  if (kind === 'start') return [{ key: 'at', index: -1 }];
  if (kind === 'kerb' || kind === 'runoff') return [{ key: 'from', index: -1 }, { key: 'to', index: -1 }];
  if (kind === 'pit_lane') return (edit.points || []).map((_, index) => ({ key: 'points', index }));
  const field = KIND[kind] && KIND[kind].points;
  if (!field) return [];
  return (edit[field] || []).map((_, index) => ({ key: field, index }));
}

/** A handle's point [E, N]. */
export function handlePoint(edit, h) {
  return h.index < 0 ? edit[h.key] : edit[h.key][h.index];
}

/** Moves a handle's point (an elevation point keeps its value). */
export function setHandlePoint(edit, h, p) {
  if (h.index < 0) edit[h.key] = p;
  else {
    const old = edit[h.key][h.index];
    edit[h.key][h.index] = Array.isArray(old) && old.length > 2 ? [p[0], p[1], ...old.slice(2)] : p;
  }
}

/** The fewest points an edit's polyline can have. */
export function minPoints(kind, edit) {
  if (kind === 'barrier' && edit.action === 'delete') return 1;
  if (kind === 'pit_lane') return 2;
  return KIND[kind] ? KIND[kind].min : 0;
}

/** Problems that would make the server refuse the edits (as Edits::check), as strings. */
export function problems(e) {
  const out = [];
  const seen = new Set();
  for (const id of ids(e)) {
    if (!/^[A-Za-z0-9_-]+$/.test(id || '')) out.push(`edit id ${JSON.stringify(id)}: use letters, digits, - and _`);
    if (seen.has(id)) out.push(`edit id ${id} is used twice`);
    seen.add(id);
  }
  for (const x of e.centreline) if (x.points.length < 2) out.push(`centreline ${x.id}: needs two or more points`);
  for (const x of e.edge) {
    if (x.points.length < 2) out.push(`edge ${x.id}: needs two or more points`);
    if (x.side !== 'left' && x.side !== 'right') out.push(`edge ${x.id}: side is left or right`);
  }
  for (const x of e.kerb) {
    if (x.kind != null && !KERB_KINDS.includes(x.kind)) out.push(`kerb ${x.id}: kind is raised or flat`);
    if (x.width != null && !(x.width >= KERB_WIDTH[0] && x.width <= KERB_WIDTH[1])) out.push(`kerb ${x.id}: width ${x.width} m is outside ${KERB_WIDTH[0]} .. ${KERB_WIDTH[1]} m`);
  }
  for (const x of e.runoff) {
    if (x.action !== 'set') continue;
    if (!RUNOFF_SURFACES.includes(x.surface)) out.push(`runoff ${x.id}: surface is gravel or asphalt`);
    if (!(x.depth >= RUNOFF_DEPTH[0] && x.depth <= RUNOFF_DEPTH[1])) out.push(`runoff ${x.id}: depth must be 1 .. 200 m`);
  }
  for (const x of e.barrier) {
    if (x.action === 'add' && x.points.length < 2) out.push(`barrier ${x.id}: add needs two or more points`);
    if (x.action === 'add' && !BARRIER_KINDS.includes(x.kind)) out.push(`barrier ${x.id}: kind is one of ${BARRIER_KINDS.join(', ')}`);
    if (!x.points.length) out.push(`barrier ${x.id}: needs a point`);
  }
  for (const x of e.stand) {
    if (x.corners.length < 3) out.push(`stand ${x.id}: needs three or more corners`);
    if (x.kind != null && !STAND_KINDS.includes(x.kind)) out.push(`stand ${x.id}: kind is open or block`);
  }
  for (const x of e.elevation || []) out.push(...elevationProblems(x));
  if (e.pit_lane) {
    const p = e.pit_lane;
    if (p.points && p.points.length < 2) out.push('pit_lane: points needs two or more points');
    if (p.width != null && !(p.width >= 3 && p.width <= 30)) out.push('pit_lane: width must be 3 .. 30 m');
  }
  return out;
}

/**
 * One line about an edit for lists: its action, side and where on the lap
 * (`sOf` maps a grid point to s, or null).
 */
export function describe(kind, edit, sOf) {
  const s = (p) => {
    const v = p && sOf ? sOf(p) : null;
    return v == null ? '?' : v.toFixed(0);
  };
  const range = (a, b) => `s ${s(a)}–${s(b)}`;
  switch (kind) {
    case 'centreline': return `${edit.points.length} pts, ${range(edit.points[0], edit.points[edit.points.length - 1])}`;
    case 'edge': return `${edit.side}, ${edit.points.length} pts, ${range(edit.points[0], edit.points[edit.points.length - 1])}`;
    case 'kerb': return `${edit.action} ${edit.side}${edit.action === 'set' ? `, ${edit.kind || 'raised'}${edit.width != null ? ` ${edit.width} m` : ''}` : ''}, ${range(edit.from, edit.to)}`;
    case 'runoff': return `${edit.action} ${edit.side}${edit.action === 'set' ? `, ${edit.surface} ${edit.depth} m` : ''}, ${range(edit.from, edit.to)}`;
    case 'barrier': return edit.action === 'add' ? `add ${edit.kind}, ${edit.points.length} pts, near s ${s(edit.points[0])}` : `delete near s ${s(edit.points[0])}`;
    case 'stand': return `${edit.name || 'stand'}, ${edit.kind || 'open'}${edit.height != null ? ` ${edit.height} m` : ''}, near s ${s(edit.corners[0])}`;
    case 'start': return `start at s ${s(edit.at)}`;
    case 'pit_lane': return `pit lane${edit.width != null ? ` ${edit.width} m` : ''}${edit.points ? `, ${edit.points.length} pts` : ''}`;
    case 'elevation': {
      const n = edit.points.length;
      const unit = edit.what === 'bank' ? '°' : ' m';
      const vals = edit.points.slice(0, 3).map((p) => `${edit.mode === 'shift' && p[2] >= 0 ? '+' : ''}${(+p[2]).toFixed(edit.what === 'bank' ? 1 : 2)}`).join(', ');
      return `${edit.what} ${edit.mode}, ${vals}${n > 3 ? ', …' : ''}${unit}, ${n > 1 ? range(edit.points[0], edit.points[n - 1]) : `s ${s(edit.points[0])}`}`;
    }
    default: return '';
  }
}

/**
 * Undo and redo over snapshots (JSON text) of the edits object. `record`
 * stores the state before a change; undo and redo trade the current state
 * for the stored one.
 */
export class History {
  constructor(limit = 200) {
    this.limit = limit;
    this.past = [];
    this.future = [];
  }
  record(state) {
    const snap = JSON.stringify(state);
    if (this.past.length && this.past[this.past.length - 1] === snap) return;
    this.past.push(snap);
    if (this.past.length > this.limit) this.past.shift();
    this.future = [];
  }
  canUndo() { return this.past.length > 0; }
  canRedo() { return this.future.length > 0; }
  undo(current) {
    if (!this.past.length) return null;
    this.future.push(JSON.stringify(current));
    return JSON.parse(this.past.pop());
  }
  redo(current) {
    if (!this.future.length) return null;
    this.past.push(JSON.stringify(current));
    return JSON.parse(this.future.pop());
  }
  clear() { this.past = []; this.future = []; }
}

/** Edit ids mentioned in a note's text that exist in the edits (whole words). */
export function mentionedIds(text, e) {
  const known = new Set(ids(e));
  const out = [];
  for (const m of String(text || '').matchAll(/[A-Za-z0-9_-]+/g)) if (known.has(m[0]) && !out.includes(m[0])) out.push(m[0]);
  return out;
}
