pub(crate) mod lex;

use apex_evidence::provenance::git;
use lex::{Kind, Lang, Span};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::fs;
use std::process::ExitCode;

pub(crate) const BUDGET: &str = "data/verify/comment_budget.toml";

const USAGE: &str = "\
cargo xtask comments count [PATH...]
  comment lines per area and per file, and the lines the code would shed
  without them.

cargo xtask comments check
  the comment ban: every file at or under its budget in
  data/verify/comment_budget.toml (as approved on main; a branch can only
  lower it). `cargo xtask verify` runs it as the `comments` step.

cargo xtask comments ratchet
  lowers the budget to the counts now; never raises it.

cargo xtask comments list PATH... [--out FILE] [--prefix P]
  every comment block (id, file:lines, kind, text, the code it sits on)
  for review.

cargo xtask comments strip PATH...
  deletes every comment in the files (`// SAFETY:` blocks stay), with the
  blank lines they leave.

cargo xtask comments adr-index
  rewrites the index at the end of docs/adr/README.md from the records'
  titles.

cargo xtask comments same-code [REF]
  checks the files changed since REF (default HEAD) differ from it only in
  comments and whitespace.

PATH is a file or a directory, from the workspace root. In scope: tracked
and new code files (.rs .hlsl .js .css .html .py .ps1 .toml, Makefile),
not data/ or testdata/.";

pub(crate) fn main(args: &[String]) -> ExitCode {
    if let Err(e) = std::env::set_current_dir(super::root()) {
        eprintln!("xtask comments: {e}");
        return ExitCode::FAILURE;
    }
    let rest = args.get(1..).unwrap_or(&[]);
    match args.first().map(String::as_str) {
        Some("count") => count(rest),
        Some("check") => {
            let approved = super::refs::Approved::of(apex_evidence::provenance::reference_commit("main").map(|(_, c)| c).as_deref());
            let c = check(&approved);
            print!("{}", c.report);
            if c.pass { ExitCode::SUCCESS } else { ExitCode::FAILURE }
        }
        Some("ratchet") => ratchet(),
        Some("list") => list(rest),
        Some("strip") => strip_files(rest),
        Some("adr-index") => adr_index(),
        Some("same-code") => same_code(rest.first().map_or("HEAD", String::as_str)),
        Some("--help" | "-h" | "help") => {
            println!("{USAGE}");
            ExitCode::SUCCESS
        }
        _ => {
            eprintln!("{USAGE}");
            ExitCode::from(2)
        }
    }
}

pub(crate) fn in_scope(path: &str) -> bool {
    !path.starts_with("data/") && !path.contains("/testdata/") && Lang::of(path).is_some()
}

pub(crate) fn files() -> Vec<String> {
    let listed = git(&["ls-files", "--cached", "--others", "--exclude-standard"]).unwrap_or_default();
    let set: BTreeSet<String> = listed.lines().map(str::to_string).filter(|p| in_scope(p) && std::path::Path::new(p).is_file()).collect();
    set.into_iter().collect()
}

fn select(args: &[String]) -> Vec<String> {
    let all = files();
    let wanted: Vec<String> = args.iter().filter(|a| !a.starts_with("--")).map(|a| a.replace('\\', "/").trim_end_matches('/').to_string()).collect();
    if wanted.is_empty() {
        return all;
    }
    all.into_iter().filter(|f| wanted.iter().any(|w| f == w || f.starts_with(&format!("{w}/")))).collect()
}

#[derive(Debug, Clone)]
pub(crate) struct Comment {
    pub(crate) span: Span,
    pub(crate) first: usize,
    pub(crate) last: usize,
    pub(crate) whole_line: bool,
    pub(crate) exempt: bool,
}

pub(crate) fn comments(path: &str, src: &str) -> Vec<Comment> {
    let Some(lang) = Lang::of(path) else { return Vec::new() };
    let starts: Vec<usize> = std::iter::once(0).chain(src.match_indices('\n').map(|(i, _)| i + 1)).collect();
    let line_of = |b: usize| starts.partition_point(|&s| s <= b);
    let mut out: Vec<Comment> = lex::scan(lang, src)
        .into_iter()
        .map(|span| {
            let first = line_of(span.start);
            let line_start = starts[first - 1];
            let whole_line = src[line_start..span.start].trim().is_empty();
            let text = &src[span.start..span.end];
            let exempt = span.kind == Kind::Line && text.trim_start_matches('/').trim_start().starts_with("SAFETY:");
            Comment { span, first, last: line_of(span.end.saturating_sub(1).max(span.start)), whole_line, exempt }
        })
        .collect();
    for i in 1..out.len() {
        let (a, b) = (&out[i - 1], &out[i]);
        if a.exempt && a.whole_line && b.whole_line && b.span.kind == Kind::Line && b.first == a.last + 1 {
            out[i].exempt = true;
        }
    }
    out
}

pub(crate) fn line_count(cs: &[Comment]) -> usize {
    cs.iter().filter(|c| !c.exempt).flat_map(|c| c.first..=c.last).collect::<BTreeSet<_>>().len()
}

pub(crate) fn strip(src: &str, cs: &[Comment]) -> String {
    let mut removed = vec![false; src.len()];
    for c in cs {
        removed[c.span.start..c.span.end].iter_mut().for_each(|r| *r = true);
    }
    let mut out: Vec<String> = Vec::new();
    let mut blank_near_drop: Vec<bool> = Vec::new();
    let mut dropped_any = false;
    let mut pending_drop = false;
    let mut offset = 0;
    let pieces: Vec<&str> = src.split_inclusive('\n').collect();
    for piece in pieces {
        let (body, ending) = match piece.strip_suffix("\r\n") {
            Some(b) => (b, "\r\n"),
            None => match piece.strip_suffix('\n') {
                Some(b) => (b, "\n"),
                None => (piece, ""),
            },
        };
        let touched = removed[offset..offset + body.len()].iter().any(|&r| r);
        let kept: String = if touched {
            let bytes: Vec<u8> = body.bytes().zip(&removed[offset..offset + body.len()]).filter(|&(_, &r)| !r).map(|(b, _)| b).collect();
            String::from_utf8_lossy(&bytes).trim_end().to_string()
        } else {
            body.to_string()
        };
        offset += piece.len();
        if touched && kept.trim().is_empty() {
            dropped_any = true;
            pending_drop = true;
            continue;
        }
        let blank = kept.trim().is_empty();
        if blank {
            let last = out.last().map(|l| l.trim_end());
            let skip = (out.is_empty() && dropped_any)
                || (pending_drop && last.is_some_and(str::is_empty))
                || (pending_drop && last.is_some_and(|l| l.ends_with('{') || l.ends_with('[') || l.ends_with('(')));
            if !skip {
                out.push(format!("{kept}{ending}"));
                blank_near_drop.push(pending_drop);
            }
        } else {
            let closes = kept.trim_start().starts_with(['}', ']', ')']);
            if closes && out.last().is_some_and(|l| l.trim().is_empty()) && (pending_drop || blank_near_drop.last() == Some(&true)) {
                out.pop();
                blank_near_drop.pop();
            }
            out.push(format!("{kept}{ending}"));
            blank_near_drop.push(false);
        }
        pending_drop = false;
    }
    if dropped_any {
        while out.len() > 1 && out.last().is_some_and(|l| l.trim().is_empty()) {
            out.pop();
        }
        if let (Some(last), true) = (out.last_mut(), src.ends_with('\n'))
            && !last.ends_with('\n')
        {
            last.push_str(if src.contains("\r\n") { "\r\n" } else { "\n" });
        }
    }
    out.concat()
}

pub(crate) fn strip_unexempt(path: &str, src: &str) -> String {
    let cs: Vec<Comment> = comments(path, src).into_iter().filter(|c| !c.exempt).collect();
    strip(src, &cs)
}

fn area(path: &str) -> String {
    let parts: Vec<&str> = path.split('/').collect();
    match parts.as_slice() {
        [top @ ("crates" | "tools"), name, ..] => format!("{top}/{name}"),
        [one] => (*one).to_string(),
        [top, ..] => (*top).to_string(),
        [] => String::new(),
    }
}

fn read(path: &str) -> Option<String> {
    fs::read(path).ok().map(|b| String::from_utf8_lossy(&b).into_owned())
}

fn count(args: &[String]) -> ExitCode {
    let mut by_area: BTreeMap<String, [usize; 3]> = BTreeMap::new();
    let mut by_file: Vec<(usize, usize, String)> = Vec::new();
    for f in select(args) {
        let Some(src) = read(&f) else { continue };
        let cs = comments(&f, &src);
        let n = line_count(&cs);
        let lines = src.lines().count();
        let after = strip_unexempt(&f, &src).lines().count();
        let a = by_area.entry(area(&f)).or_default();
        a[0] += n;
        a[1] += lines - after;
        a[2] += lines;
        if n > 0 {
            by_file.push((n, lines - after, f));
        }
    }
    println!("{:<28} {:>9} {:>9} {:>9} {:>6}", "area", "comments", "shed", "lines", "shed%");
    let mut total = [0usize; 3];
    let mut rows: Vec<_> = by_area.into_iter().collect();
    rows.sort_by_key(|(_, v)| std::cmp::Reverse(v[1]));
    for (a, v) in &rows {
        println!("{a:<28} {:>9} {:>9} {:>9} {:>5.1}%", v[0], v[1], v[2], pct(v[1], v[2]));
        (0..3).for_each(|i| total[i] += v[i]);
    }
    println!("{:<28} {:>9} {:>9} {:>9} {:>5.1}%", "total", total[0], total[1], total[2], pct(total[1], total[2]));
    by_file.sort_by_key(|f| std::cmp::Reverse(f.0));
    println!("\nmost commented files:");
    for (n, shed, f) in by_file.iter().take(15) {
        println!("  {n:>6} comment lines, {shed:>6} shed  {f}");
    }
    ExitCode::SUCCESS
}

fn pct(a: usize, b: usize) -> f64 {
    if b == 0 { 0.0 } else { 100.0 * a as f64 / b as f64 }
}

fn list(args: &[String]) -> ExitCode {
    let flag = |name: &str| args.iter().position(|a| a == name).and_then(|i| args.get(i + 1)).cloned();
    let out_path = flag("--out");
    let prefix = flag("--prefix").unwrap_or_else(|| "B".into());
    let skip: BTreeSet<String> = [out_path.clone(), Some(prefix.clone())].into_iter().flatten().collect();
    let paths: Vec<String> = args.iter().filter(|a| !skip.contains(*a)).cloned().collect();
    let mut text = String::new();
    let mut id = 0usize;
    for f in select(&paths) {
        let Some(src) = read(&f) else { continue };
        let lines: Vec<&str> = src.lines().collect();
        let cs: Vec<Comment> = comments(&f, &src).into_iter().filter(|c| !c.exempt).collect();
        let mut i = 0;
        while i < cs.len() {
            let mut j = i + 1;
            if cs[i].whole_line {
                while j < cs.len() && cs[j].whole_line && cs[j].span.kind == cs[i].span.kind && cs[j].first == cs[j - 1].last + 1 {
                    j += 1;
                }
            }
            id += 1;
            let (first, last) = (cs[i].first, cs[j - 1].last);
            let kind = if cs[i].whole_line { cs[i].span.kind.word() } else { "trailing" };
            let _ = writeln!(text, "## {prefix}{id} {f}:{first}-{last} {kind}");
            for c in &cs[i..j] {
                for l in src[c.span.start..c.span.end].lines() {
                    let _ = writeln!(text, "{}", l.trim());
                }
            }
            let context = if cs[i].whole_line {
                lines.iter().skip(last).find(|l| !l.trim().is_empty()).map_or("", |l| l.trim())
            } else {
                let l = lines.get(first - 1).copied().unwrap_or("");
                let col = cs[i].span.start - src[..cs[i].span.start].rfind('\n').map_or(0, |p| p + 1);
                l.get(..col).unwrap_or(l).trim()
            };
            let context: String = context.chars().take(200).collect();
            let _ = writeln!(text, "=> {context}\n");
            i = j;
        }
    }
    match out_path {
        Some(p) => {
            if let Some(parent) = std::path::Path::new(&p).parent() {
                let _ = fs::create_dir_all(parent);
            }
            if let Err(e) = fs::write(&p, &text) {
                eprintln!("xtask comments list: {p}: {e}");
                return ExitCode::FAILURE;
            }
            println!("{id} blocks to {p}");
        }
        None => print!("{text}"),
    }
    ExitCode::SUCCESS
}

fn strip_files(args: &[String]) -> ExitCode {
    if args.is_empty() {
        eprintln!("xtask comments strip: name the files or directories to strip");
        return ExitCode::from(2);
    }
    let (mut files_changed, mut shed) = (0, 0);
    for f in select(args) {
        let Some(src) = read(&f) else { continue };
        let after = strip_unexempt(&f, &src);
        if after != src {
            shed += src.lines().count() - after.lines().count();
            files_changed += 1;
            if let Err(e) = fs::write(&f, &after) {
                eprintln!("xtask comments strip: {f}: {e}");
                return ExitCode::FAILURE;
            }
        }
    }
    println!("stripped {files_changed} files, {shed} lines shed");
    ExitCode::SUCCESS
}

fn tokens(path: &str, src: &str) -> Vec<String> {
    strip(src, &comments(path, src)).split_whitespace().map(str::to_string).collect()
}

fn same_code(base: &str) -> ExitCode {
    let changed = git(&["diff", "--name-only", base]).unwrap_or_default();
    let new = git(&["ls-files", "--others", "--exclude-standard"]).unwrap_or_default();
    let mut bad = 0;
    let mut seen = 0;
    for f in changed.lines().chain(new.lines()).filter(|f| in_scope(f)).collect::<BTreeSet<_>>() {
        seen += 1;
        let before = git(&["show", &format!("{base}:{f}")]).map(|t| tokens(f, &t));
        let after = read(f).map(|t| tokens(f, &t));
        if before == after {
            continue;
        }
        bad += 1;
        match (before, after) {
            (Some(b), Some(a)) => {
                let at = b.iter().zip(&a).position(|(x, y)| x != y).unwrap_or(b.len().min(a.len()));
                let show = |v: &[String]| v.iter().skip(at.saturating_sub(3)).take(8).cloned().collect::<Vec<_>>().join(" ");
                println!("{f}: code differs at token {at}\n  was: {}\n  now: {}", show(&b), show(&a));
            }
            (None, _) => println!("{f}: new file"),
            (_, None) => println!("{f}: deleted"),
        }
    }
    println!("same-code: {seen} changed files, {bad} with code changes");
    if bad == 0 { ExitCode::SUCCESS } else { ExitCode::FAILURE }
}

const ADR: &str = "docs/adr";

fn adr_index() -> ExitCode {
    let readme = format!("{ADR}/README.md");
    let Some(text) = read(&readme) else {
        eprintln!("xtask comments adr-index: no {readme}");
        return ExitCode::FAILURE;
    };
    let text = text.replace(['\r'], "");
    let head = text.split("\n## Index").next().unwrap_or(&text).trim_end();
    let mut dirs: BTreeMap<String, Vec<(String, String)>> = BTreeMap::new();
    let mut n = 0;
    for dir in fs::read_dir(ADR).into_iter().flatten().flatten().filter(|d| d.path().is_dir()) {
        let name = dir.file_name().to_string_lossy().into_owned();
        for f in fs::read_dir(dir.path()).into_iter().flatten().flatten() {
            let file = f.file_name().to_string_lossy().into_owned();
            let Some(body) = file.ends_with(".md").then(|| read(&format!("{ADR}/{name}/{file}"))).flatten() else { continue };
            let title = body.lines().find_map(|l| l.strip_prefix("# ")).unwrap_or(&file).trim().to_string();
            dirs.entry(name.clone()).or_default().push((file, title));
            n += 1;
        }
    }
    let mut out = format!("{head}\n\n## Index\n");
    for (dir, mut records) in dirs {
        records.sort();
        let _ = write!(out, "\n### {dir}\n\n");
        for (file, title) in records {
            let _ = writeln!(out, "- [{title}]({dir}/{file})");
        }
    }
    if let Err(e) = fs::write(&readme, out) {
        eprintln!("xtask comments adr-index: {readme}: {e}");
        return ExitCode::FAILURE;
    }
    println!("adr-index: {n} records in {readme}");
    ExitCode::SUCCESS
}

pub(crate) fn parse_budget(text: &str) -> BTreeMap<String, usize> {
    let v: toml::Value = toml::from_str(text).unwrap_or(toml::Value::Table(Default::default()));
    v.get("files").and_then(toml::Value::as_table).map_or_else(BTreeMap::new, |t| t.iter().filter_map(|(k, n)| Some((k.clone(), usize::try_from(n.as_integer()?).ok()?))).collect())
}

fn write_budget(b: &BTreeMap<String, usize>) -> std::io::Result<()> {
    let mut s = String::from("[files]\n");
    for (f, n) in b {
        let _ = writeln!(s, "\"{f}\" = {n}");
    }
    fs::write(BUDGET, s)
}

pub(crate) fn counts() -> BTreeMap<String, usize> {
    files().into_iter().filter_map(|f| read(&f).map(|src| (line_count(&comments(&f, &src)), f))).filter(|(n, _)| *n > 0).map(|(n, f)| (f, n)).collect()
}

#[derive(Debug, Default)]
pub(crate) struct Checked {
    pub(crate) pass: bool,
    pub(crate) over: usize,
    pub(crate) raised: usize,
    pub(crate) stale: usize,
    pub(crate) total: usize,
    pub(crate) budget_total: usize,
    pub(crate) report: String,
    pub(crate) line: String,
}

pub(crate) fn check(approved: &super::refs::Approved) -> Checked {
    let working = read(BUDGET).map(|t| parse_budget(&t));
    let main = approved.text(BUDGET).map(|t| parse_budget(&t));
    let now = counts();
    check_against(&now, working.as_ref(), main.as_ref())
}

pub(crate) fn check_against(now: &BTreeMap<String, usize>, working: Option<&BTreeMap<String, usize>>, main: Option<&BTreeMap<String, usize>>) -> Checked {
    let empty = BTreeMap::new();
    let working = working.unwrap_or(&empty);
    let mut c = Checked { total: now.values().sum(), ..Checked::default() };
    let mut r = String::new();
    let limit = |f: &str| {
        let w = working.get(f).copied().unwrap_or(0);
        main.map_or(w, |m| w.min(m.get(f).copied().unwrap_or(0)))
    };
    c.budget_total = now.keys().chain(working.keys()).collect::<BTreeSet<_>>().into_iter().map(|f| limit(f)).sum();
    for (f, &n) in now {
        let l = limit(f);
        if n > l {
            c.over += 1;
            let _ = writeln!(r, "  over    {f}: {n} comment lines, budget {l} (delete the new comments; `cargo xtask comments list {f}`)");
        }
    }
    if let Some(m) = main {
        for (f, &w) in working {
            let a = m.get(f).copied().unwrap_or(0);
            if w > a {
                c.raised += 1;
                let _ = writeln!(r, "  raised  {f}: budget {w}, approved {a} (the budget only goes down)");
            }
        }
    }
    for (f, &w) in working {
        let n = now.get(f).copied().unwrap_or(0);
        if n < w {
            c.stale += 1;
            let _ = writeln!(r, "  lower   {f}: {n} comment lines, budget {w} (`cargo xtask comments ratchet`)");
        }
    }
    c.pass = c.over == 0 && c.raised == 0 && c.stale == 0;
    c.line = format!("{} comment lines in {} files, budget {}; {} over, {} raised, {} to lower", c.total, now.len(), c.budget_total, c.over, c.raised, c.stale);
    c.report = format!("comments: {}{}\n{r}", c.line, if main.is_none() { " (no approved budget on main: judged against the working tree's)" } else { "" });
    c
}

pub(crate) fn step(log: &str, approved: &super::refs::Approved) -> super::Outcome {
    let c = check(approved);
    let _ = fs::write(log, &c.report);
    let why = "CLAUDE.md#Rules: no comments; data/verify/comment_budget.toml only goes down";
    super::Outcome {
        name: "comments",
        pass: c.pass,
        numbers: serde_json::json!({ "comment_lines": c.total, "budget": c.budget_total, "over": c.over, "raised": c.raised, "to_lower": c.stale }),
        line: c.line.clone(),
        log: log.into(),
        failure: (!c.pass).then(|| c.report.clone()),
        metrics: vec![
            apex_evidence::Metric::info("comment_lines", Some(c.total as f64), "count"),
            super::none_allowed("files_over_budget", c.over, why),
            super::none_allowed("budgets_raised", c.raised, why),
            super::none_allowed("budgets_to_lower", c.stale, why),
        ],
        rerun: Some("cargo xtask comments check".into()),
        ..super::Outcome::default()
    }
}

fn ratchet() -> ExitCode {
    let now = counts();
    let Some(old) = read(BUDGET).map(|t| parse_budget(&t)) else {
        if let Err(e) = write_budget(&now) {
            eprintln!("xtask comments ratchet: {BUDGET}: {e}");
            return ExitCode::FAILURE;
        }
        println!("ratchet: {BUDGET} started at {} comment lines in {} files", now.values().sum::<usize>(), now.len());
        return ExitCode::SUCCESS;
    };
    let mut new = BTreeMap::new();
    let mut over = Vec::new();
    for (f, &b) in &old {
        let n = now.get(f).copied().unwrap_or(0);
        if n > b {
            over.push(format!("{f}: {n} > {b}"));
        }
        if n.min(b) > 0 {
            new.insert(f.clone(), n.min(b));
        }
    }
    over.extend(now.iter().filter(|(f, _)| !old.contains_key(*f)).map(|(f, n)| format!("{f}: {n} > 0")));
    if let Err(e) = write_budget(&new) {
        eprintln!("xtask comments ratchet: {BUDGET}: {e}");
        return ExitCode::FAILURE;
    }
    println!("ratchet: budget {} -> {} comment lines, {} -> {} files", old.values().sum::<usize>(), new.values().sum::<usize>(), old.len(), new.len());
    if over.is_empty() {
        return ExitCode::SUCCESS;
    }
    println!("not raised, still over budget:");
    over.iter().for_each(|o| println!("  {o}"));
    ExitCode::FAILURE
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stripped(path: &str, src: &str) -> String {
        strip_unexempt(path, src)
    }

    #[test]
    fn strip_drops_comment_lines_and_the_blanks_they_leave() {
        let src = "//! Module.\n//!\n//! More.\n\nuse x;\n\n/// Doc.\nfn f() {\n    // lead\n\n    let a = 1; // trailing\n\n    // section\n\n    let b = 2;\n    // last\n}\n";
        assert_eq!(stripped("a.rs", src), "use x;\n\nfn f() {\n    let a = 1;\n\n    let b = 2;\n}\n");
    }

    #[test]
    fn strip_keeps_crlf_and_safety() {
        let src = "fn f() {\r\n    // SAFETY: the pointer is live.\r\n    // Still the reason.\r\n    unsafe { g() } // why\r\n}\r\n";
        assert_eq!(stripped("a.rs", src), "fn f() {\r\n    // SAFETY: the pointer is live.\r\n    // Still the reason.\r\n    unsafe { g() }\r\n}\r\n");
        let cs = comments("a.rs", src);
        assert_eq!(line_count(&cs), 1);
    }

    #[test]
    fn a_blank_before_a_closing_brace_goes_with_the_comment() {
        let src = "impl A {\n    fn a() {}\n\n    // later\n}\n";
        assert_eq!(stripped("a.rs", src), "impl A {\n    fn a() {}\n}\n");
    }

    #[test]
    fn untouched_files_are_unchanged() {
        let src = "\n\nfn f() {\n\n}\n\n";
        assert_eq!(stripped("a.rs", src), src);
    }

    #[test]
    fn the_budget_only_goes_down() {
        let m = |v: &[(&str, usize)]| v.iter().map(|(f, n)| ((*f).to_string(), *n)).collect::<BTreeMap<_, _>>();
        let main = m(&[("a.rs", 5), ("b.rs", 2)]);
        let ok = check_against(&m(&[("a.rs", 5), ("b.rs", 2)]), Some(&main), Some(&main));
        assert!(ok.pass, "{}", ok.report);
        let over = check_against(&m(&[("a.rs", 6), ("b.rs", 2), ("c.rs", 1)]), Some(&main), Some(&main));
        assert_eq!(over.over, 2);
        let raised = check_against(&m(&[("a.rs", 7)]), Some(&m(&[("a.rs", 7)])), Some(&main));
        assert_eq!((raised.raised, raised.over), (1, 1));
        let lower = check_against(&m(&[("a.rs", 3)]), Some(&main), Some(&main));
        assert_eq!((lower.pass, lower.stale), (false, 2));
    }

    #[test]
    fn the_workspace_is_within_its_comment_budget() {
        std::env::set_current_dir(super::super::root()).unwrap();
        let working = read(BUDGET).map(|t| parse_budget(&t));
        let c = check_against(&counts(), working.as_ref(), None);
        assert!(c.over == 0, "{}", c.report);
    }
}
