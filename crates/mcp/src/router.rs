//! Unified JSON-RPC 2.0 MCP router shared by stdio, Streamable HTTP, and legacy SSE transports.

use std::sync::Arc;

use bareconfig_core::services::WorkbenchSession;
use serde_json::{json, Value};

use crate::prompts;
use crate::protocol::{JsonRpcRequest, JsonRpcResponse, MCP_PROTOCOL_VERSION};
use crate::resources;
use crate::tools;

pub struct McpRouter {
    session: Arc<WorkbenchSession>,
    actor_name: String,
}

impl McpRouter {
    pub fn new(session: Arc<WorkbenchSession>, actor_name: impl Into<String>) -> Self {
        Self {
            session,
            actor_name: actor_name.into(),
        }
    }

    pub fn session(&self) -> &Arc<WorkbenchSession> {
        &self.session
    }

    /// Handles a single JSON-RPC 2.0 request. Returns `None` for notifications (no `id`).
    pub fn handle_request(&self, req: JsonRpcRequest) -> Option<JsonRpcResponse> {
        let id = match req.id {
            Some(id) => id,
            None => {
                // JSON-RPC notification (e.g., notifications/initialized) expects no response body
                return None;
            }
        };

        let resp = match req.method.as_str() {
            "initialize" => JsonRpcResponse::ok(
                id,
                json!({
                    "protocolVersion": MCP_PROTOCOL_VERSION,
                    "capabilities": {
                        "tools": { "listChanged": false },
                        "resources": { "subscribe": false, "listChanged": false },
                        "prompts": { "listChanged": false }
                    },
                    "serverInfo": {
                        "name": "bareconfig-mcp",
                        "version": env!("CARGO_PKG_VERSION")
                    }
                }),
            ),
            "ping" => JsonRpcResponse::ok(id, json!({})),
            "tools/list" => JsonRpcResponse::ok(
                id,
                json!({
                    "tools": tools::list_tools()
                }),
            ),
            "tools/call" => {
                let name = req
                    .params
                    .get("name")
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                let args = req
                    .params
                    .get("arguments")
                    .cloned()
                    .unwrap_or_else(|| json!({}));
                let result = tools::dispatch_tool(&self.session, &self.actor_name, name, &args);
                JsonRpcResponse::ok(id, serde_json::to_value(result).unwrap_or_else(|_| json!({})))
            }
            "resources/list" => JsonRpcResponse::ok(
                id,
                json!({
                    "resources": resources::list_resources()
                }),
            ),
            "resources/read" => {
                let uri = req
                    .params
                    .get("uri")
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                match resources::read_resource(&self.session, uri) {
                    Ok(contents) => JsonRpcResponse::ok(
                        id,
                        json!({
                            "contents": [contents]
                        }),
                    ),
                    Err(e) => JsonRpcResponse::err(id, -32602, e),
                }
            }
            "prompts/list" => JsonRpcResponse::ok(
                id,
                json!({
                    "prompts": prompts::list_prompts()
                }),
            ),
            "prompts/get" => {
                let name = req
                    .params
                    .get("name")
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                let args = req
                    .params
                    .get("arguments")
                    .cloned()
                    .unwrap_or_else(|| json!({}));
                match prompts::get_prompt(name, &args) {
                    Ok(res) => JsonRpcResponse::ok(
                        id,
                        serde_json::to_value(res).unwrap_or_else(|_| json!({})),
                    ),
                    Err(e) => JsonRpcResponse::err(id, -32602, e),
                }
            }
            other => JsonRpcResponse::err(id, -32601, format!("Method not found: {other}")),
        };

        Some(resp)
    }

    pub fn handle_raw_json(&self, raw: &str) -> Option<String> {
        let req: JsonRpcRequest = match serde_json::from_str(raw) {
            Ok(r) => r,
            Err(e) => {
                let err = JsonRpcResponse::err(Value::Null, -32700, format!("Parse error: {e}"));
                return serde_json::to_string(&err).ok();
            }
        };
        let resp = self.handle_request(req)?;
        serde_json::to_string(&resp).ok()
    }
}
