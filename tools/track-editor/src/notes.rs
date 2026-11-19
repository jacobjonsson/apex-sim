//! Notes pinned on the map (APE-415): Jacob writes what is wrong at a
//! place, an agent answers (naming the edits it made), either resolves.
//!
//! The file is `data/tracks/edits/<recipe stem>.notes.toml`, beside the
//! edits file. A note is pinned at a point on the source grid (like the
//! edits: it stays put when the start line moves) and remembers the lap
//! distance on the build it was made on:
//!
//! ```toml
//! [[note]]
//! id = "n1"
//! at = [97520.40, 489611.25]        # easting, northing on the source grid [m]
//! s = 312.4                         # lap distance when made [m] (optional)
//! status = "open"                   # open | answered | resolved
//! created = "2026-11-18T21:04:05Z"  # UTC
//! title = "Kerb missing on the exit of Tarzan"
//!
//! [[note.thread]]
//! author = "jacob"
//! time = "2026-11-18T21:04:05Z"
//! text = "Kerb missing on the exit of Tarzan"
//!
//! [[note.thread]]
//! author = "agent"
//! time = "2026-11-18T21:10:00Z"
//! text = "Added k1 (raised, 1.2 m)."
//! edits = ["k1"]
//! ```

use crate::util::{now_iso, write_atomic};
use serde::{Deserialize, Serialize};
use std::fmt::Write as _;
use std::path::Path;

/// Where a note stands.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Status {
    Open,
    Answered,
    Resolved,
}

impl Status {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s {
            "open" => Ok(Self::Open),
            "answered" => Ok(Self::Answered),
            "resolved" => Ok(Self::Resolved),
            other => Err(format!("status {other:?} is open, answered or resolved")),
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Open => "open",
            Self::Answered => "answered",
            Self::Resolved => "resolved",
        }
    }
}

/// One message in a note's thread.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Message {
    pub author: String,
    pub time: String,
    pub text: String,
    /// The edits (ids in the edits file) this message made or refers to.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub edits: Vec<String>,
}

/// A note pinned at a grid point.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Note {
    pub id: String,
    /// Easting, northing on the source grid [m].
    pub at: [f64; 2],
    /// Lap distance on the build it was made on [m].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub s: Option<f64>,
    pub status: Status,
    pub created: String,
    pub title: String,
    #[serde(default)]
    pub thread: Vec<Message>,
}

/// A notes file.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Notes {
    #[serde(default, rename = "note")]
    pub notes: Vec<Note>,
}

/// The longest title made from a note's first message [chars].
const TITLE_CHARS: usize = 80;

impl Notes {
    /// Read a notes file; a missing file is no notes.
    pub fn load(path: &Path) -> Result<Self, String> {
        match std::fs::read_to_string(path) {
            Ok(text) => Self::parse(&text).map_err(|e| format!("{}: {e}", path.display())),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(Self::default()),
            Err(e) => Err(format!("{}: {e}", path.display())),
        }
    }

    pub fn parse(text: &str) -> Result<Self, String> {
        let n: Self = toml::from_str(text).map_err(|e| e.to_string())?;
        for (k, note) in n.notes.iter().enumerate() {
            if n.notes[..k].iter().any(|o| o.id == note.id) {
                return Err(format!("note id {:?} is used twice", note.id));
            }
        }
        Ok(n)
    }

    /// Write the file (atomically).
    pub fn save(&self, path: &Path) -> Result<(), String> {
        write_atomic(path, self.to_toml().as_bytes())
    }

    pub fn get(&self, id: &str) -> Option<&Note> {
        self.notes.iter().find(|n| n.id == id)
    }

    fn get_mut(&mut self, id: &str) -> Result<&mut Note, String> {
        self.notes.iter_mut().find(|n| n.id == id).ok_or_else(|| format!("no note {id:?}"))
    }

    /// A new note's id: `n` and one more than the highest number used.
    pub fn next_id(&self) -> String {
        let top = self.notes.iter().filter_map(|n| n.id.strip_prefix('n')?.parse::<u32>().ok()).max().unwrap_or(0);
        format!("n{}", top + 1)
    }

    /// Add a note with its first message; returns its id.
    pub fn add(&mut self, at: [f64; 2], s: Option<f64>, text: &str, author: &str, title: Option<&str>) -> Result<String, String> {
        check_text(text, author)?;
        if !at.iter().all(|v| v.is_finite()) || s.is_some_and(|s| !s.is_finite()) {
            return Err("at and s must be numbers".into());
        }
        let id = self.next_id();
        let time = now_iso();
        let title = title.map(str::to_string).filter(|t| !t.trim().is_empty()).unwrap_or_else(|| title_of(text));
        self.notes.push(Note {
            id: id.clone(),
            at,
            s,
            status: Status::Open,
            created: time.clone(),
            title,
            thread: vec![Message { author: author.into(), time, text: text.into(), edits: Vec::new() }],
        });
        Ok(id)
    }

    /// Answer a note; without `status`, an agent's reply answers an open
    /// note and anyone else's reopens an answered one, else it stays.
    pub fn reply(&mut self, id: &str, text: &str, author: &str, edits: Vec<String>, status: Option<Status>) -> Result<(), String> {
        check_text(text, author)?;
        if let Some(e) = edits.iter().find(|e| e.is_empty() || !e.chars().all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')) {
            return Err(format!("edit id {e:?}: use letters, digits, - and _"));
        }
        let note = self.get_mut(id)?;
        note.thread.push(Message { author: author.into(), time: now_iso(), text: text.into(), edits });
        if let Some(s) = status {
            note.status = s;
        } else if author == "agent" && note.status == Status::Open {
            note.status = Status::Answered;
        } else if author != "agent" && note.status == Status::Answered {
            // Jacob answers back: the note is the agent's to look at again.
            note.status = Status::Open;
        }
        Ok(())
    }

    pub fn set_status(&mut self, id: &str, status: Status) -> Result<(), String> {
        self.get_mut(id)?.status = status;
        Ok(())
    }

    /// The file's text: a fixed layout, so saves diff cleanly.
    pub fn to_toml(&self) -> String {
        let mut t = String::new();
        let _ = writeln!(t, "# Notes pinned on the map (track-editor; see tools/track-editor/src/notes.rs).");
        let _ = writeln!(t, "# `at` is on the recipe's source grid: [easting, northing] in metres; times UTC.");
        for n in &self.notes {
            let _ = writeln!(t, "\n[[note]]");
            let _ = writeln!(t, "id = {}", quote(&n.id));
            let _ = writeln!(t, "at = [{:.2}, {:.2}]", n.at[0], n.at[1]);
            if let Some(s) = n.s {
                let _ = writeln!(t, "s = {s:.1}");
            }
            let _ = writeln!(t, "status = {}", quote(n.status.name()));
            let _ = writeln!(t, "created = {}", quote(&n.created));
            let _ = writeln!(t, "title = {}", quote(&n.title));
            for m in &n.thread {
                let _ = writeln!(t, "\n[[note.thread]]");
                let _ = writeln!(t, "author = {}", quote(&m.author));
                let _ = writeln!(t, "time = {}", quote(&m.time));
                let _ = writeln!(t, "text = {}", quote(&m.text));
                if !m.edits.is_empty() {
                    let _ = writeln!(t, "edits = [{}]", m.edits.iter().map(|e| quote(e)).collect::<Vec<_>>().join(", "));
                }
            }
        }
        t
    }
}

fn check_text(text: &str, author: &str) -> Result<(), String> {
    if text.trim().is_empty() {
        return Err("the text is empty".into());
    }
    if author.trim().is_empty() {
        return Err("the author is empty".into());
    }
    Ok(())
}

/// A title from a message: its first line, cut at TITLE_CHARS.
fn title_of(text: &str) -> String {
    let line = text.lines().map(str::trim).find(|l| !l.is_empty()).unwrap_or("");
    if line.chars().count() <= TITLE_CHARS {
        return line.to_string();
    }
    let mut cut: String = line.chars().take(TITLE_CHARS - 3).collect();
    cut.push_str("...");
    cut
}

/// A TOML basic string.
fn quote(s: &str) -> String {
    let mut q = String::with_capacity(s.len() + 2);
    q.push('"');
    for c in s.chars() {
        match c {
            '"' => q.push_str("\\\""),
            '\\' => q.push_str("\\\\"),
            '\n' => q.push_str("\\n"),
            '\r' => q.push_str("\\r"),
            '\t' => q.push_str("\\t"),
            c if c.is_control() => {
                let _ = write!(q, "\\u{:04x}", c as u32);
            }
            c => q.push(c),
        }
    }
    q.push('"');
    q
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A file with a thread, quotes and new lines reads back as written.
    #[test]
    fn notes_round_trip_through_their_file() {
        let mut n = Notes::default();
        let id = n.add([97520.4, 489611.25], Some(312.4), "Kerb \"missing\" here\nsee the photo", "jacob", None).unwrap();
        assert_eq!(id, "n1");
        n.reply("n1", "Added k1.", "agent", vec!["k1".into()], None).unwrap();
        let id2 = n.add([1.0, 2.0], None, "second", "jacob", Some("A title")).unwrap();
        assert_eq!(id2, "n2");
        n.set_status("n2", Status::Resolved).unwrap();
        let text = n.to_toml();
        let back = Notes::parse(&text).unwrap();
        assert_eq!(back, n, "{text}");
        assert_eq!(back.notes[0].title, "Kerb \"missing\" here");
        assert_eq!(back.notes[0].status, Status::Answered, "an agent's reply answers an open note");
        assert_eq!(back.notes[0].thread[1].edits, ["k1"]);
        assert_eq!(back.notes[1].title, "A title");
        assert_eq!(Notes::parse("").unwrap(), Notes::default());
        assert!(n.reply("n9", "x", "agent", vec![], None).unwrap_err().contains("no note"));
        // Jacob answers back: open again; resolved stays resolved.
        n.reply("n1", "Still too short.", "jacob", vec![], None).unwrap();
        assert_eq!(n.notes[0].status, Status::Open);
        n.reply("n2", "Thanks.", "jacob", vec![], None).unwrap();
        assert_eq!(n.notes[1].status, Status::Resolved);
        assert!(n.add([0.0, 0.0], None, "  ", "jacob", None).is_err());
        assert!(Notes::parse("[[note]]\nid = \"n1\"\nat = [0.0, 0.0]\nstatus = \"open\"\ncreated = \"\"\ntitle = \"\"\n[[note]]\nid = \"n1\"\nat = [0.0, 0.0]\nstatus = \"open\"\ncreated = \"\"\ntitle = \"\"\n").unwrap_err().contains("twice"));
        assert!(Status::parse("closed").is_err());
    }

    #[test]
    fn long_titles_are_cut() {
        let t = title_of(&"x".repeat(200));
        assert_eq!(t.chars().count(), TITLE_CHARS);
        assert!(t.ends_with("..."));
    }
}
