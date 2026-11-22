use std::collections::BTreeSet;

pub const FORM_KEYS: [&str; 25] = [
    "name", "output", "bbox", "raw", "terrain", "dtm", "dsm", "ways", "start_node", "layout", "start", "photo", "intensity", "width", "despike", "kerbs",
    "barriers", "runoff_zones", "kerb_width", "verge_width", "grid_offset", "margin", "cell", "notes", "pit_lane",
];

pub const WIZARD_NOTE: &str = "start line placed by hand";

#[derive(Debug, Clone)]
struct Item {
    pre: String,
    stmt: String,
    key: String,
}

#[derive(Debug, Clone)]
struct Section {
    lead: String,
    header: String,
    name: String,
    array: bool,
    items: Vec<Item>,
    tail: String,
}

#[derive(Debug, Clone, Default)]
struct Doc {
    root: Vec<Item>,
    root_tail: String,
    sections: Vec<Section>,
}

impl Doc {
    fn render(&self) -> String {
        let mut t = String::new();
        for it in &self.root {
            t.push_str(&it.pre);
            t.push_str(&it.stmt);
        }
        t.push_str(&self.root_tail);
        for s in &self.sections {
            t.push_str(&s.lead);
            t.push_str(&s.header);
            for it in &s.items {
                t.push_str(&it.pre);
                t.push_str(&it.stmt);
            }
            t.push_str(&s.tail);
        }
        t
    }
}

fn statement_end(text: &str, start: usize) -> usize {
    let b = text.as_bytes();
    let (mut i, mut depth) = (start, 0i32);
    while i < b.len() {
        let rest = &text[i..];
        if rest.starts_with("\"\"\"") || rest.starts_with("'''") {
            let close = &rest[..3];
            i += 3 + rest[3..].find(close).map_or(rest.len() - 3, |k| k + 3);
            continue;
        }
        match b[i] {
            b'"' => {
                i += 1;
                while i < b.len() && b[i] != b'"' && b[i] != b'\n' {
                    i += if b[i] == b'\\' { 2 } else { 1 };
                }
                i += 1;
            }
            b'\'' => {
                i += 1 + text[i + 1..].find(['\'', '\n']).map_or(text.len() - i - 1, |k| k + 1);
            }
            b'#' => i += text[i..].find('\n').unwrap_or(text.len() - i),
            b'[' | b'{' => {
                depth += 1;
                i += 1;
            }
            b']' | b'}' => {
                depth -= 1;
                i += 1;
            }
            b'\n' if depth <= 0 => return i + 1,
            _ => i += 1,
        }
    }
    b.len()
}

fn key_of(stmt: &str) -> String {
    let mut quote = None;
    for (k, c) in stmt.char_indices() {
        match (quote, c) {
            (None, '"' | '\'') => quote = Some(c),
            (Some(q), c) if c == q => quote = None,
            (None, '=') => return stmt[..k].trim().to_string(),
            _ => {}
        }
    }
    stmt.trim().to_string()
}

fn first_name(key: &str) -> String {
    key.split('.').next().unwrap_or("").trim().trim_matches(['"', '\'']).to_string()
}

fn split_comments(text: &str) -> (&str, &str) {
    let lines: Vec<&str> = text.split_inclusive('\n').collect();
    let n = lines.iter().rev().take_while(|l| l.trim_start().starts_with('#')).count();
    let cut: usize = lines[..lines.len() - n].iter().map(|l| l.len()).sum();
    text.split_at(cut)
}

fn parse(text: &str) -> Doc {
    let mut doc = Doc::default();
    let mut pending = String::new();
    let mut i = 0;
    while i < text.len() {
        let line_end = text[i..].find('\n').map_or(text.len(), |k| i + k + 1);
        let line = &text[i..line_end];
        let t = line.trim_start();
        if t.trim().is_empty() || t.starts_with('#') {
            pending.push_str(line);
            i = line_end;
        } else if t.starts_with('[') {
            let (before, lead) = split_comments(&pending);
            match doc.sections.last_mut() {
                Some(s) => s.tail.push_str(before),
                None => doc.root_tail.push_str(before),
            }
            let array = t.starts_with("[[");
            let inner = t.trim_start_matches('[').split(']').next().unwrap_or("");
            doc.sections.push(Section { lead: lead.to_string(), header: line.to_string(), name: first_name(inner), array, items: Vec::new(), tail: String::new() });
            pending.clear();
            i = line_end;
        } else {
            let end = statement_end(text, i);
            let stmt = &text[i..end];
            let item = Item { pre: std::mem::take(&mut pending), stmt: stmt.to_string(), key: key_of(stmt) };
            match doc.sections.last_mut() {
                Some(s) => s.items.push(item),
                None => doc.root.push(item),
            }
            i = end;
        }
    }
    match doc.sections.last_mut() {
        Some(s) => s.tail.push_str(&pending),
        None => doc.root_tail.push_str(&pending),
    }
    doc
}

fn kept_item(it: &Item) -> Item {
    Item { pre: split_comments(&it.pre).1.to_string(), ..it.clone() }
}

fn wizard_note(old: &toml::Table) -> bool {
    old.get("library").and_then(|l| l.get("note")).and_then(toml::Value::as_str) == Some(WIZARD_NOTE)
}

fn leaves(prefix: &str, t: &toml::Table, out: &mut Vec<(String, toml::Value)>) {
    for (k, v) in t {
        let path = if prefix.is_empty() { k.clone() } else { format!("{prefix}.{k}") };
        match v {
            toml::Value::Table(sub) => leaves(&path, sub, out),
            v => out.push((path, v.clone())),
        }
    }
}

fn get<'a>(t: &'a toml::Table, path: &str) -> Option<&'a toml::Value> {
    let mut parts = path.split('.');
    let mut v = t.get(parts.next()?)?;
    for p in parts {
        v = v.as_table()?.get(p)?;
    }
    Some(v)
}

fn must_keep(old: &toml::Table, new: &toml::Table) -> Vec<(String, toml::Value)> {
    let mut all = Vec::new();
    leaves("", old, &mut all);
    let wizards = wizard_note(old);
    all.into_iter()
        .filter(|(p, _)| {
            let first = p.split('.').next().unwrap_or("");
            !FORM_KEYS.contains(&first) && get(new, p).is_none() && !(wizards && p == "library.note")
        })
        .collect()
}

pub fn merge(old_text: &str, new_text: &str) -> Result<(String, Vec<String>), String> {
    let old_t: toml::Table = toml::from_str(old_text).map_err(|e| format!("the recipe there does not parse: {e}"))?;
    let new_t: toml::Table = toml::from_str(new_text).map_err(|e| format!("the form's recipe does not parse: {e}"))?;
    let keep = must_keep(&old_t, &new_t);
    let old = parse(old_text);
    let mut new = parse(new_text);
    let mut kept = Vec::new();
    let written: BTreeSet<String> = new.root.iter().map(|it| first_name(&it.key)).chain(new.sections.iter().map(|s| s.name.clone())).collect();
    let drop_note = wizard_note(&old_t);
    for it in &old.root {
        let name = first_name(&it.key);
        if FORM_KEYS.contains(&name.as_str()) || written.contains(&name) {
            continue;
        }
        let mut item = kept_item(it);
        if kept.is_empty() {
            item.pre.insert(0, '\n');
        }
        new.root.push(item);
        kept.push(it.key.clone());
    }
    for s in &old.sections {
        if FORM_KEYS.contains(&s.name.as_str()) {
            continue;
        }
        let same = (!s.array).then(|| new.sections.iter_mut().find(|n| !n.array && n.header.trim() == s.header.trim())).flatten();
        match same {
            Some(n) => {
                for it in &s.items {
                    let gone = s.name == "library" && it.key == "note" && drop_note;
                    if gone || n.items.iter().any(|x| x.key == it.key) {
                        continue;
                    }
                    n.items.push(kept_item(it));
                    kept.push(format!("{}.{}", s.name, it.key));
                }
            }
            None => {
                let at = new.sections.iter().position(|n| !n.array && n.name == "library").unwrap_or(new.sections.len());
                new.sections.insert(at, Section { tail: "\n".into(), ..s.clone() });
                kept.push(if s.array { format!("[[{}]]", s.name) } else { format!("[{}]", s.name) });
            }
        }
    }
    let text = new.render();
    let merged: toml::Table = toml::from_str(&text).map_err(|e| format!("keeping the recipe's own tables and keys, it does not parse: {e}"))?;
    let lost: Vec<String> = keep.iter().filter(|(p, v)| get(&merged, p) != Some(v)).map(|(p, _)| p.clone()).collect();
    if !lost.is_empty() {
        return Err(format!("writing it again would lose {} (not in the form): edit the recipe by hand, or write it under another id", lost.join(", ")));
    }
    kept.dedup();
    Ok((text, kept))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn splits_and_renders_back() {
        for f in ["zandvoort", "magny_cours", "nurburgring_gp", "paul_ricard"] {
            let text = std::fs::read_to_string(format!("../../data/tracks/import/{f}.toml")).unwrap().replace("\r\n", "\n");
            let d = parse(&text);
            assert_eq!(d.render(), text, "{f}");
            assert!(d.sections.iter().any(|s| s.name == "far") && d.sections.iter().any(|s| s.name == "library"), "{f}");
            assert!(d.root.iter().any(|i| i.key == "notes" && i.stmt.lines().count() > 3), "{f}");
        }
        let d = parse("a = \"x # [y]\" # c\nb = [\n  1, # one\n  2,\n]\nc = { d = '=', e = \"\"\"\nq]\"\"\" }\n[t]\nk = 1\n");
        assert_eq!(d.root.iter().map(|i| i.key.as_str()).collect::<Vec<_>>(), ["a", "b", "c"]);
        assert_eq!(d.sections[0].items[0].key, "k");
    }
}
