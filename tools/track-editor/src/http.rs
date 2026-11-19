//! A small HTTP/1.1 server on `std::net`: one thread per connection, one
//! request per connection (`Connection: close`), bodies by
//! `Content-Length`. Enough for a local tool talking to one browser and a
//! few command-line clients; it listens on the loopback address only.
//!
//! Server-sent events (`text/event-stream`) are a [`Response::Stream`]: the
//! handler gets the socket and writes events until the client goes.

use std::collections::BTreeMap;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::Arc;

/// A parsed request.
#[derive(Debug)]
pub struct Request {
    pub method: String,
    /// The path without the query, percent-decoded.
    pub path: String,
    pub query: BTreeMap<String, String>,
    pub headers: BTreeMap<String, String>,
    pub body: Vec<u8>,
}

impl Request {
    /// A query parameter.
    pub fn param(&self, key: &str) -> Option<&str> {
        self.query.get(key).map(String::as_str)
    }

    /// The path's segments (`/api/track/zandvoort` -> `["api", "track", "zandvoort"]`).
    pub fn segments(&self) -> Vec<&str> {
        self.path.split('/').filter(|s| !s.is_empty()).collect()
    }

    /// The body as UTF-8.
    pub fn text(&self) -> Result<&str, Response> {
        std::str::from_utf8(&self.body).map_err(|_| Response::error(400, "the body is not UTF-8"))
    }

    /// The body as JSON.
    pub fn json<T: serde::de::DeserializeOwned>(&self) -> Result<T, Response> {
        serde_json::from_slice(&self.body).map_err(|e| Response::error(400, &format!("bad JSON: {e}")))
    }
}

/// Writes server-sent events to one client until it goes away.
pub type Streamer = Box<dyn FnOnce(&mut dyn Write) + Send>;

/// What a handler answers.
pub enum Response {
    Full { status: u16, content_type: String, body: Vec<u8>, headers: Vec<(String, String)> },
    /// `text/event-stream`: the closure writes `data: ...\n\n` events.
    Stream(Streamer),
}

impl std::fmt::Debug for Response {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Full { status, content_type, body, .. } => write!(f, "Response({status}, {content_type}, {} bytes)", body.len()),
            Self::Stream(_) => write!(f, "Response(stream)"),
        }
    }
}

impl Response {
    pub fn bytes(status: u16, content_type: &str, body: Vec<u8>) -> Self {
        Self::Full { status, content_type: content_type.into(), body, headers: Vec::new() }
    }

    pub fn json<T: serde::Serialize>(value: &T) -> Self {
        match serde_json::to_vec(value) {
            Ok(body) => Self::bytes(200, "application/json", body),
            Err(e) => Self::error(500, &format!("JSON: {e}")),
        }
    }

    pub fn text(status: u16, text: &str) -> Self {
        Self::bytes(status, "text/plain; charset=utf-8", text.as_bytes().to_vec())
    }

    /// An error as JSON: `{"error": "..."}`.
    pub fn error(status: u16, message: &str) -> Self {
        let body = serde_json::json!({ "error": message });
        Self::bytes(status, "application/json", body.to_string().into_bytes())
    }

    pub fn not_found() -> Self {
        Self::error(404, "not found")
    }

    /// Add a header.
    pub fn with_header(mut self, name: &str, value: &str) -> Self {
        if let Self::Full { headers, .. } = &mut self {
            headers.push((name.into(), value.into()));
        }
        self
    }
}

/// The content type for a file name's extension.
pub fn content_type(name: &str) -> &'static str {
    match name.rsplit_once('.').map(|(_, e)| e.to_ascii_lowercase()).as_deref() {
        Some("html") => "text/html; charset=utf-8",
        Some("js" | "mjs") => "text/javascript; charset=utf-8",
        Some("css") => "text/css; charset=utf-8",
        Some("json") => "application/json",
        Some("png") => "image/png",
        Some("jpg" | "jpeg") => "image/jpeg",
        Some("svg") => "image/svg+xml",
        Some("txt" | "log" | "toml" | "md") => "text/plain; charset=utf-8",
        Some("woff2") => "font/woff2",
        Some("ico") => "image/x-icon",
        _ => "application/octet-stream",
    }
}

/// Largest request body accepted [bytes].
const MAX_BODY: usize = 64 << 20;

/// Serve `handler` on `addr` (e.g. `127.0.0.1:8417`) until the process ends.
pub fn serve<H>(addr: &str, handler: H) -> std::io::Result<()>
where
    H: Fn(Request) -> Response + Send + Sync + 'static,
{
    let listener = TcpListener::bind(addr)?;
    let handler = Arc::new(handler);
    for stream in listener.incoming() {
        let Ok(stream) = stream else { continue };
        let handler = Arc::clone(&handler);
        std::thread::spawn(move || {
            let _ = handle(stream, &*handler);
        });
    }
    Ok(())
}

fn handle<H: Fn(Request) -> Response>(mut stream: TcpStream, handler: &H) -> std::io::Result<()> {
    let _ = stream.set_nodelay(true);
    let request = match read_request(&stream) {
        Ok(Some(r)) => r,
        Ok(None) => return Ok(()),
        Err(msg) => return write_response(&mut stream, Response::error(400, &msg), false),
    };
    let head = request.method == "HEAD";
    let response = handler(request);
    write_response(&mut stream, response, head)
}

fn read_request(stream: &TcpStream) -> Result<Option<Request>, String> {
    let mut reader = BufReader::new(stream);
    let mut line = String::new();
    if reader.read_line(&mut line).map_err(|e| e.to_string())? == 0 {
        return Ok(None);
    }
    let mut parts = line.split_whitespace();
    let (method, target) = match (parts.next(), parts.next()) {
        (Some(m), Some(t)) => (m.to_string(), t.to_string()),
        _ => return Err("bad request line".into()),
    };
    let mut headers = BTreeMap::new();
    loop {
        let mut h = String::new();
        if reader.read_line(&mut h).map_err(|e| e.to_string())? == 0 {
            break;
        }
        let h = h.trim_end();
        if h.is_empty() {
            break;
        }
        if let Some((k, v)) = h.split_once(':') {
            headers.insert(k.trim().to_ascii_lowercase(), v.trim().to_string());
        }
    }
    let len: usize = headers.get("content-length").and_then(|v| v.parse().ok()).unwrap_or(0);
    if len > MAX_BODY {
        return Err(format!("body of {len} bytes is over the limit"));
    }
    let mut body = vec![0; len];
    reader.read_exact(&mut body).map_err(|e| e.to_string())?;
    let (path, query) = target.split_once('?').unwrap_or((&target, ""));
    let query = query
        .split('&')
        .filter(|p| !p.is_empty())
        .map(|p| {
            let (k, v) = p.split_once('=').unwrap_or((p, ""));
            (decode(k), decode(v))
        })
        .collect();
    Ok(Some(Request { method, path: decode(path), query, headers, body }))
}

/// Percent-decoding (and `+` as a space).
pub fn decode(s: &str) -> String {
    let b = s.as_bytes();
    let mut out = Vec::with_capacity(b.len());
    let mut i = 0;
    while i < b.len() {
        match b[i] {
            b'%' if i + 2 < b.len() => {
                let hex = std::str::from_utf8(&b[i + 1..i + 3]).ok().and_then(|h| u8::from_str_radix(h, 16).ok());
                match hex {
                    Some(v) => {
                        out.push(v);
                        i += 3;
                        continue;
                    }
                    None => out.push(b'%'),
                }
            }
            b'+' => out.push(b' '),
            c => out.push(c),
        }
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn reason(status: u16) -> &'static str {
    match status {
        200 => "OK",
        201 => "Created",
        204 => "No Content",
        304 => "Not Modified",
        400 => "Bad Request",
        404 => "Not Found",
        405 => "Method Not Allowed",
        409 => "Conflict",
        500 => "Internal Server Error",
        _ => "",
    }
}

fn write_response(stream: &mut TcpStream, response: Response, head: bool) -> std::io::Result<()> {
    match response {
        Response::Full { status, content_type, body, headers } => {
            let mut out = format!("HTTP/1.1 {status} {}\r\nContent-Type: {content_type}\r\nContent-Length: {}\r\nConnection: close\r\nCache-Control: no-store\r\n", reason(status), body.len());
            for (k, v) in headers {
                out.push_str(&format!("{k}: {v}\r\n"));
            }
            out.push_str("\r\n");
            stream.write_all(out.as_bytes())?;
            if !head {
                stream.write_all(&body)?;
            }
            stream.flush()
        }
        Response::Stream(f) => {
            stream.write_all(b"HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n")?;
            stream.flush()?;
            f(stream);
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn percent_decoding() {
        assert_eq!(decode("a%20b+c%2Fd"), "a b c/d");
        assert_eq!(decode("100%"), "100%");
        assert_eq!(decode("%zz"), "%zz");
    }

    /// A request and its answer over a real socket.
    #[test]
    fn serves_a_request() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        drop(listener);
        std::thread::spawn(move || {
            let _ = serve(&addr.to_string(), |r: Request| Response::json(&serde_json::json!({ "path": r.path, "q": r.param("x"), "len": r.body.len() })));
        });
        let mut s = None;
        for _ in 0..50 {
            if let Ok(c) = TcpStream::connect(addr) {
                s = Some(c);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        let mut s = s.expect("server up");
        s.write_all(b"POST /api/x%20y?x=1 HTTP/1.1\r\nHost: a\r\nContent-Length: 3\r\n\r\nabc").unwrap();
        let mut answer = String::new();
        s.read_to_string(&mut answer).unwrap();
        assert!(answer.starts_with("HTTP/1.1 200 OK"), "{answer}");
        assert!(answer.ends_with(r#"{"len":3,"path":"/api/x y","q":"1"}"#), "{answer}");
    }
}
