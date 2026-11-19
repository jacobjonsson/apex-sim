// The editor server's HTTP API (docs/TRACK_EDITOR.md). Every call throws an
// ApiError with the status and the server's message; `missing` is true for
// a 404 (an endpoint this server does not have yet), so callers can hide
// what depends on it.

export class ApiError extends Error {
  constructor(status, message, body) {
    super(message);
    this.status = status;
    this.body = body;
  }
  get missing() {
    return this.status === 404 || this.status === 405 || this.status === 501;
  }
}

async function call(method, path, body, signal) {
  let res;
  try {
    res = await fetch(path, {
      method,
      signal,
      headers: body !== undefined ? { 'Content-Type': 'application/json' } : undefined,
      body: body !== undefined ? JSON.stringify(body) : undefined,
    });
  } catch (e) {
    if (e.name === 'AbortError') throw e;
    throw new ApiError(0, `the server does not answer (${e.message})`);
  }
  const type = res.headers.get('content-type') || '';
  let data = null;
  if (type.includes('json')) data = await res.json().catch(() => null);
  else data = await res.text();
  if (!res.ok) {
    const msg = data && typeof data === 'object' && data.error ? data.error : `${res.status} ${res.statusText}`;
    throw new ApiError(res.status, msg, data);
  }
  return data;
}

const t = (id) => `/api/track/${encodeURIComponent(id)}`;

export const api = {
  tracks: () => call('GET', '/api/tracks'),
  geometry: (id, build, signal) => call('GET', `${t(id)}/geometry?build=${build}`, undefined, signal),
  layers: (id) => call('GET', `${t(id)}/layers`),
  summary: (id, target) => call('GET', `${t(id)}/summary?target=${target}`),
  tileUrl: (id, layer, z, x, y, build, stamp = '') => `${t(id)}/tile/${layer}/${z}/${x}/${y}.png?build=${build}${stamp ? `&v=${stamp}` : ''}`,
  edits: (id) => call('GET', `${t(id)}/edits`),
  saveEdits: (id, edits, baseMtime) => call('PUT', `${t(id)}/edits`, { edits, base_mtime: baseMtime }),
  notes: (id) => call('GET', `${t(id)}/notes`),
  addNote: (id, note) => call('POST', `${t(id)}/notes`, note),
  reply: (id, nid, body) => call('POST', `${t(id)}/notes/${encodeURIComponent(nid)}/reply`, body),
  noteStatus: (id, nid, status) => call('POST', `${t(id)}/notes/${encodeURIComponent(nid)}/status`, { status }),
  build: (id, body) => call('POST', `${t(id)}/build`, body),
  lap: (id, body) => call('POST', `${t(id)}/lap`, body),
  jobs: (id) => call('GET', `/api/jobs?track=${encodeURIComponent(id)}`),
  job: (jid) => call('GET', `/api/jobs/${encodeURIComponent(jid)}`),
  diagnostics: (id, build) => call('GET', `${t(id)}/diagnostics?build=${build}`),
  diagnosticUrl: (id, file, build) => `${t(id)}/diagnostics/${file.split('/').map(encodeURIComponent).join('/')}?build=${build}`,
  findings: (id, build) => call('GET', `${t(id)}/findings?build=${build}`),
  section: (id, build, s, half) => call('GET', `${t(id)}/section?build=${build}&s=${s.toFixed(2)}&half=${half}`),
  diagnosticText: (id, file, build) => call('GET', `${t(id)}/diagnostics/${file.split('/').map(encodeURIComponent).join('/')}?build=${build}`),
};

/**
 * The server's events (`/api/events`). Calls `onEvent(obj)` per event and
 * `onState('open' | 'down' | 'missing')`; 'missing' when it never opened
 * (no endpoint), after which callers poll instead.
 */
export function connectEvents(onEvent, onState) {
  if (typeof EventSource === 'undefined') { onState('missing'); return () => {}; }
  let opened = false, closed = false, es = null, retry = 0;
  const open = () => {
    es = new EventSource('/api/events');
    es.onopen = () => { opened = true; retry = 0; onState('open'); };
    es.onmessage = (m) => {
      try { onEvent(JSON.parse(m.data)); } catch { /* not JSON: ignore */ }
    };
    es.onerror = () => {
      es.close();
      if (closed) return;
      if (!opened) { onState('missing'); return; }
      onState('down');
      retry = Math.min(retry + 1, 6);
      setTimeout(() => { if (!closed) open(); }, 500 * 2 ** retry);
    };
  };
  open();
  return () => { closed = true; if (es) es.close(); };
}
