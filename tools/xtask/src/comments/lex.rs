#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Lang {
    Rust,
    CLike { line_comments: bool, js: bool },
    Hash { triple_quotes: bool, ps_blocks: bool, strings: bool },
    Html,
}

impl Lang {
    pub(crate) fn of(path: &str) -> Option<Self> {
        let name = path.rsplit('/').next().unwrap_or(path);
        if name == "Makefile" {
            return Some(Self::Hash { triple_quotes: false, ps_blocks: false, strings: false });
        }
        Some(match name.rsplit_once('.')?.1 {
            "rs" => Self::Rust,
            "hlsl" => Self::CLike { line_comments: true, js: false },
            "js" => Self::CLike { line_comments: true, js: true },
            "css" => Self::CLike { line_comments: false, js: false },
            "html" => Self::Html,
            "py" | "toml" => Self::Hash { triple_quotes: true, ps_blocks: false, strings: true },
            "ps1" => Self::Hash { triple_quotes: false, ps_blocks: true, strings: true },
            _ => return None,
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Kind {
    Line,
    Doc,
    Inner,
    Block,
}

impl Kind {
    pub(crate) fn word(self) -> &'static str {
        match self {
            Self::Line => "line",
            Self::Doc => "doc",
            Self::Inner => "inner-doc",
            Self::Block => "block",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Span {
    pub(crate) start: usize,
    pub(crate) end: usize,
    pub(crate) kind: Kind,
}

pub(crate) fn scan(lang: Lang, src: &str) -> Vec<Span> {
    let s = src.as_bytes();
    let mut out = Vec::new();
    match lang {
        Lang::Rust => rust(s, &mut out),
        Lang::CLike { line_comments, js } => {
            let mut c = CLike { s, line_comments, js, out: &mut out, last: None, word_ends_operand: false };
            c.code(0, false);
        }
        Lang::Hash { triple_quotes, ps_blocks, strings } => hash(s, triple_quotes, ps_blocks, strings, &mut out),
        Lang::Html => html(s, &mut out),
    }
    out
}

fn line_end(s: &[u8], i: usize) -> usize {
    let mut j = i;
    while j < s.len() && s[j] != b'\n' {
        j += 1;
    }
    if j > i && s[j - 1] == b'\r' { j - 1 } else { j }
}

fn is_ident(b: u8) -> bool {
    b.is_ascii_alphanumeric() || b == b'_' || b >= 0x80
}

fn skip_escaped(s: &[u8], mut i: usize, quote: u8) -> usize {
    while i < s.len() {
        match s[i] {
            b'\\' => i += 2,
            c if c == quote => return i + 1,
            _ => i += 1,
        }
    }
    s.len()
}

fn skip_raw(s: &[u8], mut i: usize, hashes: usize) -> usize {
    while i < s.len() {
        if s[i] == b'"' && s[i + 1..].iter().take(hashes).filter(|&&b| b == b'#').count() == hashes && s.len() >= i + 1 + hashes {
            return i + 1 + hashes;
        }
        i += 1;
    }
    s.len()
}

fn utf8_len(b: u8) -> usize {
    match b {
        0xF0..=0xFF => 4,
        0xE0..=0xEF => 3,
        0xC0..=0xDF => 2,
        _ => 1,
    }
}

fn rust_char(s: &[u8], i: usize) -> Option<usize> {
    match s.get(i + 1)? {
        b'\\' => {
            let mut j = i + 3;
            while j < s.len() && s[j] != b'\'' && s[j] != b'\n' {
                j += 1;
            }
            (s.get(j) == Some(&b'\'')).then_some(j + 1)
        }
        &b => {
            let j = i + 1 + utf8_len(b);
            (s.get(j) == Some(&b'\'') && b != b'\'').then_some(j + 1)
        }
    }
}

fn rust(s: &[u8], out: &mut Vec<Span>) {
    let mut i = 0;
    while i < s.len() {
        let c = s[i];
        if c == b'/' && s.get(i + 1) == Some(&b'/') {
            let end = line_end(s, i);
            let t = &s[i..end];
            let kind = if t.starts_with(b"////") {
                Kind::Line
            } else if t.starts_with(b"///") {
                Kind::Doc
            } else if t.starts_with(b"//!") {
                Kind::Inner
            } else {
                Kind::Line
            };
            out.push(Span { start: i, end, kind });
            i = end;
        } else if c == b'/' && s.get(i + 1) == Some(&b'*') {
            let mut depth = 1;
            let mut j = i + 2;
            while j < s.len() && depth > 0 {
                if s[j..].starts_with(b"/*") {
                    depth += 1;
                    j += 2;
                } else if s[j..].starts_with(b"*/") {
                    depth -= 1;
                    j += 2;
                } else {
                    j += 1;
                }
            }
            let t = &s[i..j];
            let kind = if t.starts_with(b"/**") && !t.starts_with(b"/***") && !t.starts_with(b"/**/") {
                Kind::Doc
            } else if t.starts_with(b"/*!") {
                Kind::Inner
            } else {
                Kind::Block
            };
            out.push(Span { start: i, end: j, kind });
            i = j;
        } else if c == b'"' {
            i = skip_escaped(s, i + 1, b'"');
        } else if c == b'\'' {
            i = rust_char(s, i).unwrap_or(i + 1);
        } else if is_ident(c) {
            let mut j = i;
            while j < s.len() && is_ident(s[j]) {
                j += 1;
            }
            let id = &s[i..j];
            let next = s.get(j).copied();
            if matches!(id, b"r" | b"br" | b"cr") && matches!(next, Some(b'"' | b'#')) {
                let mut k = j;
                while s.get(k) == Some(&b'#') {
                    k += 1;
                }
                i = if s.get(k) == Some(&b'"') { skip_raw(s, k + 1, k - j) } else { j };
            } else if matches!(id, b"b" | b"c") && next == Some(b'"') {
                i = skip_escaped(s, j + 1, b'"');
            } else if id == b"b" && next == Some(b'\'') {
                i = rust_char(s, j).unwrap_or(j + 1);
            } else {
                i = j;
            }
        } else {
            i += 1;
        }
    }
}

struct CLike<'a> {
    s: &'a [u8],
    line_comments: bool,
    js: bool,
    out: &'a mut Vec<Span>,
    last: Option<u8>,
    word_ends_operand: bool,
}

const REGEX_AFTER_WORD: [&[u8]; 13] = [b"return", b"typeof", b"case", b"do", b"else", b"in", b"of", b"new", b"delete", b"void", b"throw", b"yield", b"await"];

impl CLike<'_> {
    fn regex_allowed(&self) -> bool {
        match self.last {
            None => true,
            Some(b')' | b']' | b'}' | b'"' | b'\'' | b'`') => false,
            Some(c) if is_ident(c) => !self.word_ends_operand,
            Some(_) => true,
        }
    }

    fn code(&mut self, mut i: usize, until_brace: bool) -> usize {
        let s = self.s;
        let mut depth = 0usize;
        while i < s.len() {
            let c = s[i];
            if c == b'/' && self.line_comments && s.get(i + 1) == Some(&b'/') {
                let end = line_end(s, i);
                self.out.push(Span { start: i, end, kind: Kind::Line });
                i = end;
                continue;
            }
            if c == b'/' && s.get(i + 1) == Some(&b'*') {
                let mut j = i + 2;
                while j < s.len() && !s[j..].starts_with(b"*/") {
                    j += 1;
                }
                let end = (j + 2).min(s.len());
                let kind = if s[i..end].starts_with(b"/**") && end - i > 4 { Kind::Doc } else { Kind::Block };
                self.out.push(Span { start: i, end, kind });
                i = end;
                continue;
            }
            if c.is_ascii_whitespace() {
                i += 1;
                continue;
            }
            match c {
                b'"' | b'\'' => i = skip_escaped(s, i + 1, c),
                b'`' if self.js => i = self.template(i + 1),
                b'/' if self.js && self.regex_allowed() => i = regex(s, i + 1),
                b'{' => {
                    depth += 1;
                    i += 1;
                }
                b'}' => {
                    if until_brace && depth == 0 {
                        return i + 1;
                    }
                    depth = depth.saturating_sub(1);
                    i += 1;
                }
                c if is_ident(c) => {
                    let mut j = i;
                    while j < s.len() && is_ident(s[j]) {
                        j += 1;
                    }
                    self.word_ends_operand = !REGEX_AFTER_WORD.contains(&&s[i..j]);
                    self.last = Some(s[j - 1]);
                    i = j;
                    continue;
                }
                _ => i += 1,
            }
            self.last = Some(c);
        }
        s.len()
    }

    fn template(&mut self, mut i: usize) -> usize {
        let s = self.s;
        while i < s.len() {
            match s[i] {
                b'\\' => i += 2,
                b'`' => return i + 1,
                b'$' if s.get(i + 1) == Some(&b'{') => {
                    self.last = Some(b'{');
                    i = self.code(i + 2, true);
                }
                _ => i += 1,
            }
        }
        s.len()
    }
}

fn regex(s: &[u8], mut i: usize) -> usize {
    let mut class = false;
    while i < s.len() {
        match s[i] {
            b'\\' => i += 2,
            b'\n' => return i,
            b'[' => {
                class = true;
                i += 1;
            }
            b']' => {
                class = false;
                i += 1;
            }
            b'/' if !class => return i + 1,
            _ => i += 1,
        }
    }
    s.len()
}

fn hash(s: &[u8], triple: bool, ps_blocks: bool, strings: bool, out: &mut Vec<Span>) {
    let mut i = 0;
    while i < s.len() {
        let c = s[i];
        if ps_blocks && s[i..].starts_with(b"<#") {
            let mut j = i + 2;
            while j < s.len() && !s[j..].starts_with(b"#>") {
                j += 1;
            }
            let end = (j + 2).min(s.len());
            out.push(Span { start: i, end, kind: Kind::Block });
            i = end;
        } else if c == b'#' {
            let end = line_end(s, i);
            if !(i == 0 && s[i..].starts_with(b"#!")) {
                out.push(Span { start: i, end, kind: Kind::Line });
            }
            i = end;
        } else if strings && (c == b'"' || c == b'\'') {
            if triple && s[i..].starts_with(&[c, c, c]) {
                let mut j = i + 3;
                while j < s.len() && !s[j..].starts_with(&[c, c, c]) {
                    j += if s[j] == b'\\' && c == b'"' { 2 } else { 1 };
                }
                i = (j + 3).min(s.len());
            } else {
                let mut j = i + 1;
                while j < s.len() && s[j] != c && s[j] != b'\n' {
                    j += if (s[j] == b'\\' || s[j] == b'`') && c == b'"' { 2 } else { 1 };
                }
                i = j + 1;
            }
        } else {
            i += 1;
        }
    }
}

fn html(s: &[u8], out: &mut Vec<Span>) {
    let mut i = 0;
    while i + 4 <= s.len() {
        if s[i..].starts_with(b"<!--") {
            let mut j = i + 4;
            while j < s.len() && !s[j..].starts_with(b"-->") {
                j += 1;
            }
            let end = (j + 3).min(s.len());
            out.push(Span { start: i, end, kind: Kind::Block });
            i = end;
        } else {
            i += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn texts(lang: Lang, src: &str) -> Vec<&str> {
        scan(lang, src).into_iter().map(|sp| &src[sp.start..sp.end]).collect()
    }

    #[test]
    fn rust_comments_skip_strings_chars_and_lifetimes() {
        let src = "//! m\nfn f<'a>(x: &'a str) -> char { let u = \"http://x\"; let r = r#\"a // b\"#; let c = '/'; let q = '\\''; let b = b'\"'; c } // t\n/* a /* n */ b */ /** d */\n";
        assert_eq!(texts(Lang::Rust, src), ["//! m", "// t", "/* a /* n */ b */", "/** d */"]);
        let kinds: Vec<Kind> = scan(Lang::Rust, src).iter().map(|s| s.kind).collect();
        assert_eq!(kinds, [Kind::Inner, Kind::Line, Kind::Block, Kind::Doc]);
    }

    #[test]
    fn rust_doc_kinds() {
        let src = "/// d\n//// l\n//! i\n// p\r\n";
        let kinds: Vec<Kind> = scan(Lang::Rust, src).iter().map(|s| s.kind).collect();
        assert_eq!(kinds, [Kind::Doc, Kind::Line, Kind::Inner, Kind::Line]);
        assert_eq!(texts(Lang::Rust, src)[3], "// p");
    }

    #[test]
    fn js_skips_templates_and_regex() {
        let js = Lang::of("a.js").unwrap();
        let src = "const u = `http://${a /* c1 */ + '//'}`; // c2\nconst r = x.replace(/\\/\\//g, ''); const d = a / b; // c3\n";
        assert_eq!(texts(js, src), ["/* c1 */", "// c2", "// c3"]);
    }

    #[test]
    fn hash_languages() {
        let toml = Lang::of("Cargo.toml").unwrap();
        assert_eq!(texts(toml, "a = \"#x\" # c\nb = '''\n# no\n'''\n"), ["# c"]);
        let py = Lang::of("k.py").unwrap();
        assert_eq!(texts(py, "#!/usr/bin/env python\nx = 1  # c\n"), ["# c"]);
        let css = Lang::of("s.css").unwrap();
        assert_eq!(texts(css, "a { b: url(http://x); } /* c */\n"), ["/* c */"]);
    }
}
