# The editor's HTTP server is a small std::net server, one request per connection, on loopback only

- Status: accepted
- Code: `tools/track-editor/src/http.rs` (`serve`, `Response::Stream`)
- Issues: APE-412

## Context

The editor is a local tool: one browser and a few command-line clients
talk to it.

## Decision

A small HTTP/1.1 server on `std::net`, enough for that: one thread per
connection, one request per connection (`Connection: close`), bodies by
`Content-Length`, listening on the loopback address only. Server-sent
events are a `Response::Stream`: the handler gets the socket and writes
events until the client goes.

## Consequences

No keep-alive, chunked bodies or TLS. The server is not reachable from
another machine.
