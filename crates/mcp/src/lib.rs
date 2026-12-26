//! Embedded Model Context Protocol (MCP) Server for bareConfig.
//!
//! Provides dual transports:
//! - CLI Stdio transport (`bareconfig --mcp`)
//! - In-app background HTTP/SSE transport on `127.0.0.1:8765`

pub mod protocol;
pub mod server;
pub mod stdio;
pub mod tools;

pub use protocol::{JsonRpcRequest, JsonRpcResponse, McpTool, ToolCallResult};
pub use server::McpServer;
pub use stdio::{handle_request, run_stdio_server};
pub use tools::{attach_host_bridge, execute_tool, list_tools, McpEvent};

/// Returns standard configuration JSON snippet for MCP clients.
pub fn client_config_snippet(port: u16) -> String {
    serde_json::json!({
        "mcpServers": {
            "bareconfig": {
                "url": format!("http://127.0.0.1:{port}/sse"),
                "command": "bareconfig",
                "args": ["--mcp"]
            }
        }
    })
    .to_string()
}
