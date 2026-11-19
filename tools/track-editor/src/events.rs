//! Server-sent events (`GET /api/events`): every open browser hears when a
//! track's edits or notes file changes on disk (from the editor, the
//! command line or another agent), when a build's files change, and how a
//! job is going. One watcher thread polls the files' modification times;
//! each client has a channel the hub sends to.

use crate::util::mtime_ms;
use crate::workspace::{Build, TrackInfo, Workspace};
use serde_json::{Value, json};
use std::collections::HashMap;
use std::io::Write;
use std::path::PathBuf;
use std::sync::Mutex;
use std::sync::mpsc::{Receiver, RecvTimeoutError, Sender, channel};
use std::time::{Duration, Instant};

/// How often the watcher looks at the files.
pub const POLL: Duration = Duration::from_millis(500);
/// A comment line this often keeps the connection open through proxies
/// and lets a gone client be noticed.
pub const HEARTBEAT: Duration = Duration::from_secs(15);

/// The clients listening.
#[derive(Debug, Default)]
pub struct Hub {
    clients: Mutex<Vec<Sender<String>>>,
}

impl Hub {
    pub fn subscribe(&self) -> Receiver<String> {
        let (tx, rx) = channel();
        self.clients.lock().unwrap_or_else(std::sync::PoisonError::into_inner).push(tx);
        rx
    }

    /// Send an event to every client (dropping those gone).
    pub fn send(&self, event: &Value) {
        let text = event.to_string();
        self.clients.lock().unwrap_or_else(std::sync::PoisonError::into_inner).retain(|c| c.send(text.clone()).is_ok());
    }

    #[cfg(test)]
    pub fn clients(&self) -> usize {
        self.clients.lock().map(|c| c.len()).unwrap_or(0)
    }
}

/// Write events from `rx` to a client until it goes: `data: {...}`
/// lines, a `: heartbeat` comment every HEARTBEAT.
pub fn stream(rx: &Receiver<String>, w: &mut dyn Write) {
    let mut hello = || -> std::io::Result<()> {
        w.write_all(b"retry: 2000\n\n")?;
        w.write_all(format!("data: {}\n\n", json!({ "type": "hello" })).as_bytes())?;
        w.flush()
    };
    if hello().is_err() {
        return;
    }
    loop {
        let out = match rx.recv_timeout(HEARTBEAT) {
            Ok(msg) => format!("data: {msg}\n\n"),
            Err(RecvTimeoutError::Timeout) => ": heartbeat\n\n".to_string(),
            Err(RecvTimeoutError::Disconnected) => return,
        };
        if w.write_all(out.as_bytes()).and_then(|()| w.flush()).is_err() {
            return;
        }
    }
}

/// What the watcher last saw of one track.
#[derive(Debug, Default, Clone, PartialEq)]
struct Seen {
    edits: Option<u64>,
    notes: Option<u64>,
    current: Vec<Option<u64>>,
    preview: Vec<Option<u64>>,
}

/// The files of a build whose change is a new build: the track file, its
/// heightmap, scenery and ground.
pub fn build_files(ws: &Workspace, t: &TrackInfo, build: Build) -> Vec<PathBuf> {
    let (dir, file) = ws.build_files(t, build);
    let track = dir.join(&file);
    let stem = track.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
    ["toml", "height", "scenery.toml", "ground"].iter().map(|ext| track.with_file_name(format!("{stem}.{ext}"))).collect()
}

fn look(ws: &Workspace, t: &TrackInfo) -> Seen {
    let stamp = |files: Vec<PathBuf>| files.iter().map(|p| mtime_ms(p)).collect();
    Seen {
        edits: ws.edits_path(t).and_then(|p| mtime_ms(&p)),
        notes: ws.notes_path(t).and_then(|p| mtime_ms(&p)),
        current: stamp(build_files(ws, t, Build::Current)),
        preview: stamp(build_files(ws, t, Build::Preview)),
    }
}

/// The events between what was last sent for a track and a new look,
/// and what has then been sent. Edits and notes are written whole (one
/// event each); a build writes several files over a second or two, so it
/// is sent once its files have stood still for one poll (`prev`, the look
/// before this one, agrees).
fn changes(id: &str, sent: &Seen, prev: &Seen, now: &Seen) -> (Vec<Value>, Seen) {
    let mut out = Vec::new();
    let mut next = sent.clone();
    if sent.edits != now.edits {
        out.push(json!({ "type": "edits", "track": id }));
        next.edits = now.edits;
    }
    if sent.notes != now.notes {
        out.push(json!({ "type": "notes", "track": id }));
        next.notes = now.notes;
    }
    if sent.current != now.current && prev.current == now.current {
        out.push(json!({ "type": "build", "track": id, "build": "current" }));
        next.current.clone_from(&now.current);
    }
    if sent.preview != now.preview && prev.preview == now.preview {
        out.push(json!({ "type": "build", "track": id, "build": "preview" }));
        next.preview.clone_from(&now.preview);
    }
    (out, next)
}

/// Poll the tracks' files forever, sending what changed. The track list
/// is read again every few seconds (a new recipe shows up).
pub fn watch(ws: &Workspace, hub: &Hub) {
    // Per track: what the events sent so far say, and the last look.
    let mut seen: HashMap<String, (Seen, Seen)> = HashMap::new();
    let mut tracks = ws.tracks();
    let mut listed = Instant::now();
    for t in &tracks {
        let now = look(ws, t);
        seen.insert(t.id.clone(), (now.clone(), now));
    }
    loop {
        std::thread::sleep(POLL);
        if listed.elapsed() > Duration::from_secs(5) {
            tracks = ws.tracks();
            listed = Instant::now();
        }
        for t in &tracks {
            let now = look(ws, t);
            let (sent, prev) = seen.remove(&t.id).unwrap_or_else(|| (now.clone(), now.clone()));
            let (events, sent) = changes(&t.id, &sent, &prev, &now);
            for e in events {
                hub.send(&e);
            }
            seen.insert(t.id.clone(), (sent, now));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A change to the edits or notes is its event at once; a build's
    /// once its files stand still for a poll; nothing changed, none.
    #[test]
    fn changes_become_events() {
        let a = Seen { edits: Some(1), notes: None, current: vec![Some(1), Some(2)], preview: vec![None] };
        assert!(changes("z", &a, &a, &a).0.is_empty());
        let b = Seen { edits: Some(2), notes: Some(5), current: vec![Some(1), Some(3)], preview: vec![Some(1)] };
        let kinds = |v: &[Value]| v.iter().map(|e| format!("{}:{}", e["type"].as_str().unwrap(), e["build"].as_str().unwrap_or(""))).collect::<Vec<_>>();
        let (ev, sent) = changes("z", &a, &a, &b);
        assert_eq!(kinds(&ev), ["edits:", "notes:"]);
        // The next poll sees the same files: the builds are done.
        let (ev, sent) = changes("z", &sent, &b, &b);
        assert_eq!(kinds(&ev), ["build:current", "build:preview"]);
        assert!(changes("z", &sent, &b, &b).0.is_empty());
    }

    /// Events reach a subscriber; a gone one is dropped.
    #[test]
    fn the_hub_sends_to_its_clients() {
        let hub = Hub::default();
        let rx = hub.subscribe();
        let gone = hub.subscribe();
        drop(gone);
        hub.send(&json!({ "type": "notes", "track": "z" }));
        assert_eq!(rx.recv().unwrap(), r#"{"track":"z","type":"notes"}"#);
        assert_eq!(hub.clients(), 1);
        let mut out = Vec::new();
        hub.send(&json!({ "type": "x" }));
        drop(hub);
        stream(&rx, &mut out);
        let text = String::from_utf8(out).unwrap();
        assert!(text.contains("data: {\"type\":\"hello\"}\n\n") && text.ends_with("data: {\"type\":\"x\"}\n\n"), "{text}");
    }
}
