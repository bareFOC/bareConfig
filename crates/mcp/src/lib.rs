//! # bareconfig-mcp
//!
//! Headless-first Model Context Protocol (MCP `2025-03-26`) control plane for
//! `bareConfig`. Shares `Arc<WorkbenchSession>` with the desktop GUI when embedded,
//! or runs standalone in CI/CD pipelines over `stdio` or Streamable HTTP/SSE with
//! zero GUI (`egui`/`eframe`) dependencies.

pub mod prompts;
pub mod protocol;
pub mod resources;
pub mod router;
pub mod server;
pub mod stdio;
pub mod tools;

pub use router::McpRouter;
pub use server::{McpServer, DEFAULT_MCP_PORT};

/// Generates a ready-to-paste MCP client configuration snippet for Streamable HTTP.
pub fn client_config_snippet(port: u16) -> String {
    serde_json::json!({
        "mcpServers": {
            "bareconfig": {
                "url": format!("http://127.0.0.1:{port}/mcp"),
                "sseUrl": format!("http://127.0.0.1:{port}/sse")
            }
        }
    })
    .to_string()
}
