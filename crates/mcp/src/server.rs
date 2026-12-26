//! Multi-threaded Streamable HTTP (`/mcp`) + Legacy SSE (`/sse` + `/message`) MCP server.
//!
//! Zero external HTTP crate dependencies (uses `std::net::TcpListener`), supports
//! optional Bearer token auth, `Mcp-Session-Id` tracking, `/health` liveness probe,
//! and automatic hardware torque disarm when the last remote client disconnects.

use std::collections::HashMap;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use bareconfig_core::services::{SessionConfig, WorkbenchSession};

use crate::router::McpRouter;

pub const DEFAULT_MCP_PORT: u16 = 7429;

struct SseClient {
    stream: TcpStream,
}

pub struct McpServer {
    pub bind_addr: String,
    pub port: u16,
    session: Arc<WorkbenchSession>,
    stop_flag: Arc<AtomicBool>,
    listener_thread: Option<JoinHandle<()>>,
}

impl McpServer {
    /// Spawns a standalone MCP server with its own fresh `WorkbenchSession`.
    pub fn spawn(bind_addr: String, auth_token: Option<String>) -> std::io::Result<Self> {
        let session = WorkbenchSession::new(SessionConfig::default());
        Self::spawn_with_session(session, bind_addr, auth_token)
    }

    /// Spawns the Streamable HTTP + SSE MCP server sharing an existing `Arc<WorkbenchSession>`
    /// (used both by headless CLI and by the desktop GUI so live actions reflect immediately).
    pub fn spawn_with_session(
        session: Arc<WorkbenchSession>,
        bind_addr: String,
        auth_token: Option<String>,
    ) -> std::io::Result<Self> {
        let listener = TcpListener::bind(&bind_addr)?;
        let local_port = listener.local_addr()?.port();
        let actual_addr = listener.local_addr()?.to_string();
        listener.set_nonblocking(true)?;

        let stop_flag = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop_flag);
        let session_bg = Arc::clone(&session);
        let sse_clients: Arc<Mutex<HashMap<String, SseClient>>> =
            Arc::new(Mutex::new(HashMap::new()));
        let http_sessions: Arc<Mutex<HashMap<String, bool>>> =
            Arc::new(Mutex::new(HashMap::new()));
        let next_id = Arc::new(AtomicU64::new(1));

        let listener_thread = thread::spawn(move || {
            let router = Arc::new(McpRouter::new(Arc::clone(&session_bg), "mcp-http"));
            while !stop_bg.load(Ordering::Relaxed) {
                match listener.accept() {
                    Ok((stream, _addr)) => {
                        let _ = stream.set_nonblocking(false);
                        let _ = stream.set_read_timeout(Some(Duration::from_secs(15)));
                        let router_c = Arc::clone(&router);
                        let sse_c = Arc::clone(&sse_clients);
                        let sess_c = Arc::clone(&http_sessions);
                        let token_c = auth_token.clone();
                        let id_gen = Arc::clone(&next_id);
                        let stop_c = Arc::clone(&stop_bg);
                        thread::spawn(move || {
                            handle_connection(
                                stream, router_c, sse_c, sess_c, token_c, id_gen, stop_c,
                            );
                        });
                    }
                    Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(15));
                    }
                    Err(_) => {
                        thread::sleep(Duration::from_millis(30));
                    }
                }
            }
        });

        Ok(Self {
            bind_addr: actual_addr,
            port: local_port,
            session,
            stop_flag,
            listener_thread: Some(listener_thread),
        })
    }

    pub fn session(&self) -> &Arc<WorkbenchSession> {
        &self.session
    }

    pub fn streamable_url(&self) -> String {
        format!("http://{}/mcp", self.bind_addr)
    }

    pub fn sse_url(&self) -> String {
        format!("http://{}/sse", self.bind_addr)
    }

    pub fn is_running(&self) -> bool {
        !self.stop_flag.load(Ordering::Relaxed)
    }

    pub fn stop(&mut self) {
        self.stop_flag.store(true, Ordering::Relaxed);
        if let Some(t) = self.listener_thread.take() {
            let _ = t.join();
        }
    }
}

impl Drop for McpServer {
    fn drop(&mut self) {
        self.stop();
    }
}

fn send_http(
    stream: &mut TcpStream,
    status: &str,
    content_type: &str,
    extra_headers: &[(&str, &str)],
    body: &str,
) {
    let mut header = format!(
        "HTTP/1.1 {status}\r\n\
         Content-Type: {content_type}\r\n\
         Content-Length: {}\r\n\
         Access-Control-Allow-Origin: *\r\n\
         Access-Control-Allow-Methods: GET, POST, DELETE, OPTIONS\r\n\
         Access-Control-Allow-Headers: Content-Type, Authorization, Mcp-Session-Id\r\n\
         Access-Control-Expose-Headers: Mcp-Session-Id\r\n\
         Connection: close\r\n",
        body.len()
    );
    for (k, v) in extra_headers {
        header.push_str(&format!("{k}: {v}\r\n"));
    }
    header.push_str("\r\n");
    let _ = stream.write_all(header.as_bytes());
    let _ = stream.write_all(body.as_bytes());
    let _ = stream.flush();
}

fn check_auth(headers: &HashMap<String, String>, expected_token: &Option<String>) -> bool {
    let Some(token) = expected_token else {
        return true;
    };
    let Some(auth) = headers.get("authorization") else {
        return false;
    };
    auth.strip_prefix("Bearer ")
        .map(|t| t.trim() == token)
        .unwrap_or(false)
}

fn handle_connection(
    mut stream: TcpStream,
    router: Arc<McpRouter>,
    sse_clients: Arc<Mutex<HashMap<String, SseClient>>>,
    http_sessions: Arc<Mutex<HashMap<String, bool>>>,
    auth_token: Option<String>,
    next_id: Arc<AtomicU64>,
    stop_flag: Arc<AtomicBool>,
) {
    let mut reader = match stream.try_clone() {
        Ok(s) => BufReader::new(s),
        Err(_) => return,
    };

    let mut request_line = String::new();
    if reader.read_line(&mut request_line).unwrap_or(0) == 0 {
        return;
    }
    let parts: Vec<&str> = request_line.split_whitespace().collect();
    if parts.len() < 2 {
        return;
    }
    let method = parts[0];
    let raw_target = parts[1];
    let (path, query) = raw_target
        .split_once('?')
        .unwrap_or((raw_target, ""));

    let mut headers: HashMap<String, String> = HashMap::new();
    let mut content_length: usize = 0;
    loop {
        let mut line = String::new();
        if reader.read_line(&mut line).unwrap_or(0) == 0 {
            break;
        }
        let trimmed = line.trim();
        if trimmed.is_empty() {
            break;
        }
        if let Some((k, v)) = trimmed.split_once(':') {
            let kl = k.trim().to_ascii_lowercase();
            let val = v.trim().to_string();
            if kl == "content-length" {
                content_length = val.parse().unwrap_or(0);
            }
            headers.insert(kl, val);
        }
    }

    if method == "OPTIONS" {
        send_http(&mut stream, "204 No Content", "text/plain", &[], "");
        return;
    }

    if path == "/health" && method == "GET" {
        let body = serde_json::json!({
            "ok": true,
            "server": "bareconfig-mcp",
            "version": env!("CARGO_PKG_VERSION"),
            "safety": router.session().safety_status(),
            "connection": router.session().connection_snapshot(),
        })
        .to_string();
        send_http(&mut stream, "200 OK", "application/json", &[], &body);
        return;
    }

    if !check_auth(&headers, &auth_token) {
        send_http(
            &mut stream,
            "401 Unauthorized",
            "application/json",
            &[],
            r#"{"error":"Missing or invalid Bearer token"}"#,
        );
        return;
    }

    let mut body_buf = vec![0u8; content_length.min(4 * 1024 * 1024)];
    if content_length > 0 && reader.read_exact(&mut body_buf).is_err() {
        return;
    }
    let body_str = String::from_utf8_lossy(&body_buf);

    match (method, path) {
        // Streamable HTTP (MCP 2025-03-26)
        ("POST", "/mcp") => {
            let sid = headers
                .get("mcp-session-id")
                .cloned()
                .unwrap_or_else(|| {
                    let id = next_id.fetch_add(1, Ordering::Relaxed);
                    format!("mcp-{id}")
                });
            {
                let mut map = http_sessions.lock().unwrap();
                if !map.contains_key(&sid) {
                    map.insert(sid.clone(), true);
                    router.session().notify_remote_client_connected();
                }
            }
            match router.handle_raw_json(body_str.trim()) {
                Some(resp) => send_http(
                    &mut stream,
                    "200 OK",
                    "application/json",
                    &[("Mcp-Session-Id", &sid)],
                    &resp,
                ),
                None => send_http(
                    &mut stream,
                    "202 Accepted",
                    "application/json",
                    &[("Mcp-Session-Id", &sid)],
                    "",
                ),
            }
        }
        ("DELETE", "/mcp") => {
            if let Some(sid) = headers.get("mcp-session-id") {
                if http_sessions.lock().unwrap().remove(sid).is_some() {
                    router
                        .session()
                        .notify_remote_client_disconnected("HTTP DELETE /mcp");
                }
            }
            send_http(&mut stream, "200 OK", "application/json", &[], r#"{"ok":true}"#);
        }
        // Legacy SSE transport
        ("GET", "/sse") => {
            let sid = format!("sse-{}", next_id.fetch_add(1, Ordering::Relaxed));
            let init_headers = format!(
                "HTTP/1.1 200 OK\r\n\
                 Content-Type: text/event-stream\r\n\
                 Cache-Control: no-cache\r\n\
                 Connection: keep-alive\r\n\
                 Access-Control-Allow-Origin: *\r\n\r\n\
                 event: endpoint\ndata: /message?sessionId={sid}\n\n"
            );
            if stream.write_all(init_headers.as_bytes()).is_err() || stream.flush().is_err() {
                return;
            }
            let Ok(writer_clone) = stream.try_clone() else {
                return;
            };
            sse_clients
                .lock()
                .unwrap()
                .insert(sid.clone(), SseClient { stream: writer_clone });
            router.session().notify_remote_client_connected();

            // Keep-alive loop until client disconnects or server stops
            while !stop_flag.load(Ordering::Relaxed) {
                thread::sleep(Duration::from_secs(5));
                if stream.write_all(b": keepalive\n\n").is_err() || stream.flush().is_err() {
                    break;
                }
            }
            sse_clients.lock().unwrap().remove(&sid);
            router
                .session()
                .notify_remote_client_disconnected("SSE client closed");
        }
        ("POST", "/message") => {
            let sid = query
                .split('&')
                .find_map(|kv| kv.strip_prefix("sessionId="))
                .unwrap_or("");
            if let Some(resp) = router.handle_raw_json(body_str.trim()) {
                if let Some(client) = sse_clients.lock().unwrap().get_mut(sid) {
                    let event = format!("event: message\ndata: {resp}\n\n");
                    let _ = client.stream.write_all(event.as_bytes());
                    let _ = client.stream.flush();
                }
                send_http(&mut stream, "202 Accepted", "application/json", &[], &resp);
            } else {
                send_http(&mut stream, "202 Accepted", "application/json", &[], "");
            }
        }
        _ => {
            send_http(
                &mut stream,
                "404 Not Found",
                "application/json",
                &[],
                r#"{"error":"Not found. Use POST /mcp (Streamable HTTP), GET /sse (Legacy SSE), or GET /health"}"#,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn http_post(port: u16, path: &str, token: Option<&str>, session_id: Option<&str>, body: &str) -> String {
        let mut s = TcpStream::connect(format!("127.0.0.1:{port}")).unwrap();
        let mut req = format!(
            "POST {path} HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nContent-Type: application/json\r\nContent-Length: {}\r\n",
            body.len()
        );
        if let Some(t) = token {
            req.push_str(&format!("Authorization: Bearer {t}\r\n"));
        }
        if let Some(sid) = session_id {
            req.push_str(&format!("Mcp-Session-Id: {sid}\r\n"));
        }
        req.push_str("\r\n");
        req.push_str(body);
        s.write_all(req.as_bytes()).unwrap();
        let mut out = String::new();
        s.read_to_string(&mut out).unwrap();
        out
    }

    #[test]
    fn streamable_http_enforces_auth_and_serves_tools() {
        let mut server =
            McpServer::spawn("127.0.0.1:0".to_string(), Some("secret-ci".to_string())).unwrap();
        let port = server.port;

        let unauth = http_post(port, "/mcp", None, None, r#"{"jsonrpc":"2.0","id":1,"method":"ping"}"#);
        assert!(unauth.contains("401 Unauthorized"));

        let ok = http_post(
            port,
            "/mcp",
            Some("secret-ci"),
            Some("ci-1"),
            r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{}}"#,
        );
        assert!(ok.contains("200 OK"));
        assert!(ok.contains("2025-03-26"));
        assert_eq!(server.session().safety_status().active_remote_clients, 1);

        // DELETE /mcp disconnects client and disarms
        let mut s = TcpStream::connect(format!("127.0.0.1:{port}")).unwrap();
        let del = format!(
            "DELETE /mcp HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nAuthorization: Bearer secret-ci\r\nMcp-Session-Id: ci-1\r\n\r\n"
        );
        s.write_all(del.as_bytes()).unwrap();
        let mut out = String::new();
        s.read_to_string(&mut out).unwrap();
        assert!(out.contains("200 OK"));
        assert_eq!(server.session().safety_status().active_remote_clients, 0);

        server.stop();
    }
}
