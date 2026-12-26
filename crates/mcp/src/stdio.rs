//! Line-delimited JSON-RPC 2.0 MCP transport over stdin/stdout with auto-disarm on EOF.

use std::io::{self, BufRead, BufReader};
use std::sync::Arc;

use bareconfig_core::services::WorkbenchSession;

use crate::router::McpRouter;

struct StdioDisconnectGuard {
    session: Arc<WorkbenchSession>,
}

impl StdioDisconnectGuard {
    fn new(session: Arc<WorkbenchSession>) -> Self {
        session.notify_remote_client_connected();
        Self { session }
    }
}

impl Drop for StdioDisconnectGuard {
    fn drop(&mut self) {
        self.session
            .notify_remote_client_disconnected("stdio EOF/closed");
    }
}

/// Runs the MCP stdio server over arbitrary reader/writer streams (useful for unit tests and CLI).
pub fn run_stdio_io<R: io::Read, W: io::Write>(
    session: Arc<WorkbenchSession>,
    reader: R,
    mut writer: W,
) -> io::Result<()> {
    let _guard = StdioDisconnectGuard::new(Arc::clone(&session));
    let router = McpRouter::new(session, "mcp-stdio");
    let buf = BufReader::new(reader);

    for line_res in buf.lines() {
        let line = line_res?;
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        if let Some(resp_json) = router.handle_raw_json(trimmed) {
            writeln!(writer, "{resp_json}")?;
            writer.flush()?;
        }
    }
    Ok(())
}

/// Runs the MCP stdio server bound to process `stdin` and `stdout`.
pub fn run_stdio(session: Arc<WorkbenchSession>) -> io::Result<()> {
    let stdin = io::stdin();
    let stdout = io::stdout();
    run_stdio_io(session, stdin.lock(), stdout.lock())
}

#[cfg(test)]
mod tests {
    use super::*;
    use bareconfig_core::services::SessionConfig;

    #[test]
    fn stdio_handles_initialize_tools_and_disarms_on_eof() {
        let session = WorkbenchSession::new(SessionConfig::default());
        let input = concat!(
            r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{}}"#,
            "\n",
            r#"{"jsonrpc":"2.0","method":"notifications/initialized"}"#,
            "\n",
            r#"{"jsonrpc":"2.0","id":2,"method":"tools/list"}"#,
            "\n"
        );
        let mut out = Vec::new();
        run_stdio_io(Arc::clone(&session), input.as_bytes(), &mut out).unwrap();
        let text = String::from_utf8(out).unwrap();
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines.len(), 2);
        assert!(lines[0].contains("2025-03-26"));
        assert!(lines[1].contains("bareconfig_connect"));
        assert_eq!(session.safety_status().active_remote_clients, 0);
    }
}
