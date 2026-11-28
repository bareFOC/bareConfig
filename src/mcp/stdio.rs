//! CLI Stdio Transport for bareConfig MCP server (`bareconfig --mcp`).

use std::io::{self, BufRead, Write};
use serde_json::{json, Value};
use super::protocol::{JsonRpcRequest, JsonRpcResponse};
use super::tools::{execute_tool, list_tools};

/// Handles a single JSON-RPC 2.0 request and produces an optional response.
pub fn handle_request(req: JsonRpcRequest) -> Option<JsonRpcResponse> {
    let id = req.id.unwrap_or(Value::Null);

    match req.method.as_str() {
        "initialize" => {
            let res = json!({
                "protocolVersion": "2024-11-05",
                "capabilities": {
                    "tools": {}
                },
                "serverInfo": {
                    "name": "bareconfig-mcp-server",
                    "version": env!("CARGO_PKG_VERSION")
                }
            });
            Some(JsonRpcResponse::success(id, res))
        }

        "notifications/initialized" => {
            // Notification: no response required
            None
        }

        "ping" => {
            Some(JsonRpcResponse::success(id, json!({})))
        }

        "tools/list" => {
            let tools = list_tools();
            let res = json!({
                "tools": tools
            });
            Some(JsonRpcResponse::success(id, res))
        }

        "tools/call" => {
            let params = req.params.unwrap_or(json!({}));
            let tool_name = params.get("name").and_then(|v| v.as_str()).unwrap_or("");
            let arguments = params.get("arguments").cloned().unwrap_or(json!({}));

            let tool_result = execute_tool(tool_name, &arguments);
            let res = json!({
                "content": tool_result.content,
                "isError": tool_result.is_error.unwrap_or(false)
            });
            Some(JsonRpcResponse::success(id, res))
        }

        unknown => {
            Some(JsonRpcResponse::error(id, -32601, format!("Method not found: {unknown}")))
        }
    }
}

/// Runs the blocking CLI stdio loop reading stdin and writing stdout lines.
pub fn run_stdio_server() -> io::Result<()> {
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut handle = stdout.lock();

    for line in stdin.lock().lines() {
        let line = match line {
            Ok(l) => l,
            Err(_) => break,
        };
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }

        if let Ok(req) = serde_json::from_str::<JsonRpcRequest>(trimmed) {
            if let Some(resp) = handle_request(req) {
                if let Ok(serialized) = serde_json::to_string(&resp) {
                    writeln!(handle, "{serialized}")?;
                    handle.flush()?;
                }
            }
        } else {
            let err = JsonRpcResponse::error(Value::Null, -32700, "Parse error");
            if let Ok(serialized) = serde_json::to_string(&err) {
                writeln!(handle, "{serialized}")?;
                handle.flush()?;
            }
        }
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_initialize_round_trip() {
        let req = JsonRpcRequest {
            jsonrpc: "2.0".to_string(),
            id: Some(json!(1)),
            method: "initialize".to_string(),
            params: None,
        };
        let resp = handle_request(req).unwrap();
        assert_eq!(resp.id, json!(1));
        let result = resp.result.unwrap();
        assert_eq!(result["serverInfo"]["name"], "bareconfig-mcp-server");
    }

    #[test]
    fn test_tools_call_round_trip() {
        let req = JsonRpcRequest {
            jsonrpc: "2.0".to_string(),
            id: Some(json!(2)),
            method: "tools/call".to_string(),
            params: Some(json!({
                "name": "bareconfig_emergency",
                "arguments": { "node_id": 1 }
            })),
        };
        let resp = handle_request(req).unwrap();
        assert_eq!(resp.id, json!(2));
        let result = resp.result.unwrap();
        assert_eq!(result["isError"], false);
    }
}
