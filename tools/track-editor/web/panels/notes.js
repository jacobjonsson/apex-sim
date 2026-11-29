import { h, fill, num } from '../dom.js';
import * as E from '../edits.js';
import { viewer } from './diagnostics.js';

export function notesPanel(app, el) {
  let showResolved = app.store.get('showResolved', true);
  let draft = '';

  const render = () => draw();

  function linked(text) {
    const known = new Set(E.ids(app.edits));
    const out = [];
    let last = 0;
    for (const m of String(text || '').matchAll(/[A-Za-z0-9_-]+/g)) {
      if (!known.has(m[0])) continue;
      out.push(text.slice(last, m.index));
      out.push(h('button', { class: 'idlink', onclick: () => app.select(m[0], true) }, m[0]));
      last = m.index + m[0].length;
    }
    out.push(String(text || '').slice(last));
    return out;
  }

  function when(t) {
    if (!t) return '';
    const d = new Date(typeof t === 'number' ? (t < 1e12 ? t * 1000 : t) : t);
    return Number.isNaN(d.getTime()) ? String(t) : d.toLocaleString(undefined, { month: 'short', day: 'numeric', hour: '2-digit', minute: '2-digit' });
  }

  function thread(n) {
    const me = (app.author || '').toLowerCase();
    const msgs = (n.thread || []).map((m) => {
      const mine = (m.author || '').toLowerCase() === me;
      const ids = Array.isArray(m.edits) ? m.edits : [];
      const pics = Array.isArray(m.pictures) ? m.pictures : [];
      return h('div', { class: `msg ${mine ? 'me' : 'agent'}${m.author === 'watcher' ? ' watcher' : ''}` },
        h('div', { class: 'head' }, h('span', { class: 'who' }, m.author || '?'), h('span', { class: 'mono' }, when(m.time))),
        h('div', { class: 'text' }, linked(m.text)),
        ids.length ? h('div', { class: 'head', style: { marginTop: '4px' } }, 'Edits:', ids.map((id) => h('button', { class: 'idlink', onclick: () => app.select(id, true) }, id))) : null,
        pics.length ? h('div', { class: 'head', style: { marginTop: '4px' } }, 'Pictures:', pics.map((p) => h('button', { class: 'idlink', title: p, onclick: () => viewer(app.api.pictureUrl(app.track.id, p), p) }, p.split('/').pop().replace(/\.png$/, '')))) : null);
    });
    const resolved = n.status === 'resolved';
    const hold = async (on) => {
      try {
        await app.api.noteHold(app.track.id, n.id, on);
        await app.loadNotes();
      } catch (e) { app.error('Hold failed', e); }
    };
    const box = h('textarea', { rows: 3, placeholder: 'Reply', oninput: (ev) => { draft = ev.target.value; } }, draft);
    const send = async (status) => {
      const text = box.value.trim();
      if (!text && !status) return;
      try {
        if (text) await app.api.reply(app.track.id, n.id, { text, author: app.author, ...(status ? { status } : {}) });
        else await app.api.noteStatus(app.track.id, n.id, status);
        draft = '';
        await app.loadNotes();
      } catch (e) { app.error('Reply failed', e); }
    };
    return [
      h('div', { class: 'toolrow' },
        h('span', { class: `dot st-${n.status}` }), h('b', { style: { flex: '1', minWidth: '0' } }, n.title || 'Note'),
        h('button', { class: 'small', onclick: () => app.zoomToNote(n) }, 'Go to'),
        h('button', { class: `small${n.hold ? ' on' : ''}`, title: 'Held: track-editor watch leaves this note for a person or a session started by hand', onclick: () => hold(!n.hold) }, n.hold ? 'Held' : 'Hold'),
        h('button', { class: 'small', onclick: () => send(resolved ? 'open' : 'resolved') }, resolved ? 'Reopen' : 'Resolve')),
      h('p', { class: 'muted mono', style: { fontSize: '11px' } }, `${n.id} · ${n.status}${n.hold ? ' · held' : ''} · s ${num(n.s, 0)} · E ${num(n.at && n.at[0], 1)} N ${num(n.at && n.at[1], 1)} · ${when(n.created)}`),
      h('div', { class: 'thread' }, msgs),
      box,
      h('div', { class: 'toolrow' },
        h('button', { class: 'primary', onclick: () => send(null) }, 'Reply'),
        resolved ? null : h('button', { onclick: () => send('resolved') }, 'Reply and resolve'),
        h('span', { class: 'spacer' }),
        h('span', { class: 'muted' }, `as ${app.author}`)),
    ];
  }

  function draw() {
    if (!app.track) { fill(el); return; }
    if (!app.notesAvailable) {
      fill(el, h('p', { class: 'muted' }, app.notesError || 'Notes are not available on this server (no /notes endpoint yet).'));
      return;
    }
    const notes = app.notes.filter((n) => showResolved || n.status !== 'resolved' || n.id === app.selectedNote);
    const counts = { open: 0, answered: 0, resolved: 0 };
    for (const n of app.notes) counts[n.status] = (counts[n.status] || 0) + 1;
    const sel = app.notes.find((n) => n.id === app.selectedNote);
    fill(el,
      h('div', { class: 'toolrow' },
        h('button', { class: app.tools.tool === 'note' ? 'on' : '', onclick: () => app.tools.setTool('note'), title: 'Then click on the map (N)' }, 'Pin a note'),
        h('span', { class: 'spacer' }),
        h('label', { class: 'muted' }, h('input', { type: 'checkbox', checked: showResolved, onchange: (ev) => { showResolved = ev.target.checked; app.store.set('showResolved', showResolved); draw(); } }), 'Resolved')),
      h('p', { class: 'muted mono', style: { fontSize: '11px' } }, `${counts.open} open · ${counts.answered} answered · ${counts.resolved} resolved`),
      notes.length ? h('div', null, notes.map((n) => h('div', {
        class: `note-row${n.id === app.selectedNote ? ' selected' : ''}`,
        onclick: () => app.selectNote(n.id === app.selectedNote ? null : n.id),
      },
      h('span', { class: `dot st-${n.status}` }),
      h('span', null, n.title || (n.thread && n.thread[0] && n.thread[0].text) || n.id),
      h('span', { class: 'mono muted' }, `${n.hold ? 'held · ' : ''}s ${num(n.s, 0)} · ${(n.thread || []).length}`)))) : h('p', { class: 'muted' }, 'No notes. Pin one on the map where something is wrong; an agent answers in its thread.'),
      sel ? h('div', { style: { marginTop: '10px', borderTop: '1px solid var(--line)', paddingTop: '8px' } }, thread(sel)) : null,
    );
  }

  return { render };
}
