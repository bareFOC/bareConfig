//! In-App Background HTTP/SSE Server for bareConfig MCP on `127.0.0.1:8765`.

use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use serde_json::{json, Value};
use super::protocol::{JsonRpcRequest, JsonRpcResponse};
use super::stdio::handle_request;

pub const DEFAULT_MCP_PORT: u16 = 8765;

pub struct McpServer {
    running: Arc<AtomicBool>,
    client_count: Arc<AtomicUsize>,
    port: u16,
    handle: Option<JoinHandle<()>>,
}

impl McpServer {
    /// Spawns a background HTTP listener on `127.0.0.1:port` (native targets only).
    pub fn spawn_on_port(port: u16) -> Self {
        #[cfg(target_arch = "wasm32")]
        {
            return Self {
                running: Arc::new(AtomicBool::new(false)),
                client_count: Arc::new(AtomicUsize::new(0)),
                port,
                handle: None,
            };
        }

        #[cfg(not(target_arch = "wasm32"))]
        {
            let running = Arc::new(AtomicBool::new(true));
            let client_count = Arc::new(AtomicUsize::new(0));

            let running_clone = running.clone();
            let client_count_clone = client_count.clone();

            let handle = thread::spawn(move || {
                let addr = format!("127.0.0.1:{port}");
                let listener = match TcpListener::bind(&addr) {
                    Ok(l) => l,
                    Err(e) => {
                        eprintln!("Failed to bind MCP server to {addr}: {e}");
                        return;
                    }
                };
                let _ = listener.set_nonblocking(true);

                while running_clone.load(Ordering::Relaxed) {
                    match listener.accept() {
                        Ok((stream, _)) => {
                            client_count_clone.fetch_add(1, Ordering::Relaxed);
                            let _ = handle_connection(stream);
                        }
                        Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                            thread::sleep(std::time::Duration::from_millis(20));
                        }
                        Err(_) => {
                            thread::sleep(std::time::Duration::from_millis(50));
                        }
                    }
                }
            });

            Self {
                running,
                client_count,
                port,
                handle: Some(handle),
            }
        }
    }

    pub fn spawn() -> Self {
        Self::spawn_on_port(DEFAULT_MCP_PORT)
    }

    pub fn is_running(&self) -> bool {
        self.running.load(Ordering::Relaxed)
    }

    pub fn port(&self) -> u16 {
        self.port
    }

    pub fn client_count(&self) -> usize {
        self.client_count.load(Ordering::Relaxed)
    }

    pub fn stop(&mut self) {
        self.running.store(false, Ordering::Relaxed);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

impl Drop for McpServer {
    fn drop(&mut self) {
        self.stop();
    }
}

fn handle_connection(mut stream: TcpStream) -> std::io::Result<()> {
    let mut reader = BufReader::new(stream.try_clone()?);
    let mut line = String::new();
    let bytes_read = reader.read_line(&mut line)?;
    if bytes_read == 0 {
        return Ok(());
    }

    let parts: Vec<&str> = line.split_whitespace().collect();
    if parts.len() < 2 {
        return Ok(());
    }

    let method = parts[0].to_string();
    let path = parts[1].to_string();

    let mut content_length = 0usize;
    loop {
        line.clear();
        let n = reader.read_line(&mut line)?;
        if n == 0 || line.trim().is_empty() {
            break;
        }
        if line.to_lowercase().starts_with("content-length:") {
            if let Some(val) = line.split(':').nth(1) {
                content_length = val.trim().parse().unwrap_or(0);
            }
        }
    }

    if method == "OPTIONS" {
        let resp = "HTTP/1.1 204 No Content\r\n\
                    Access-Control-Allow-Origin: *\r\n\
                    Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n\
                    Access-Control-Allow-Headers: Content-Type\r\n\r\n";
        stream.write_all(resp.as_bytes())?;
        return Ok(());
    }

    if method == "GET" && (path == "/sse" || path == "/") {
        let resp = "HTTP/1.1 200 OK\r\n\
                    Content-Type: text/event-stream\r\n\
                    Cache-Control: no-cache\r\n\
                    Connection: keep-alive\r\n\
                    Access-Control-Allow-Origin: *\r\n\r\n\
                    event: endpoint\r\ndata: /message\r\n\r\n";
        stream.write_all(resp.as_bytes())?;
        return Ok(());
    }

    if method == "POST" {
        let mut body = vec![0u8; content_length];
        reader.read_exact(&mut body)?;
        let body_str = String::from_utf8_lossy(&body);

        let json_resp = if let Ok(req) = serde_json::from_str::<JsonRpcRequest>(&body_str) {
            handle_request(req).unwrap_or_else(|| JsonRpcResponse::success(Value::Null, json!({})))
        } else {
            JsonRpcResponse::error(Value::Null, -32700, "Parse error")
        };

        let serialized = serde_json::to_string(&json_resp)?;
        let http_resp = format!(
            "HTTP/1.1 200 OK\r\n\
             Content-Type: application/json\r\n\
             Content-Length: {}\r\n\
             Access-Control-Allow-Origin: *\r\n\r\n\
             {}",
            serialized.len(),
            serialized
        );
        stream.write_all(http_resp.as_bytes())?;
        return Ok(());
    }

    let not_found = "HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\n\r\n";
    stream.write_all(not_found.as_bytes())?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_mcp_server_spawn_and_connect() {
        let server = McpServer::spawn_on_port(8799);
        assert!(server.is_running());
        assert_eq!(server.port(), 8799);

        // Connect and send ping via HTTP POST
        if let Ok(mut stream) = TcpStream::connect("127.0.0.1:8799") {
            let body = r#"{"jsonrpc":"2.0","id":1,"method":"ping","params":{}}"#;
            let req = format!(
                "POST / HTTP/1.1\r\nHost: 127.0.0.1:8799\r\nContent-Length: {}\r\n\r\n{}",
                body.len(),
                body
            );
            stream.write_all(req.as_bytes()).unwrap();

            let mut reader = BufReader::new(stream);
            let mut line = String::new();
            reader.read_line(&mut line).unwrap();
            assert!(line.contains("200 OK"));
        }
    }
}
