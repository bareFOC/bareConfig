//! Board BSP catalog, `.cfg` authoring, validation, and static GPIO pin-conflict checking MCP tools.

use bareconfig_core::services::WorkbenchSession;
use serde_json::{json, Value};

use crate::protocol::{McpTool, ToolCallResult};

pub fn tools() -> Vec<McpTool> {
    vec![
        McpTool {
            name: "bareconfig_list_boards".to_string(),
            description: "List all discovered BareFOC board definitions and built-in reference samples.".to_string(),
            input_schema: json!({ "type": "object", "properties": {} }),
        },
        McpTool {
            name: "bareconfig_select_board".to_string(),
            description: "Load a board definition as the active workbench board and synchronize logical motor slots.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "board": { "type": "string", "description": "Board name (e.g. miniata, fishyservo)" }
                },
                "required": ["board"]
            }),
        },
        McpTool {
            name: "bareconfig_get_cfg".to_string(),
            description: "Return the raw text of the currently active board .cfg file.".to_string(),
            input_schema: json!({ "type": "object", "properties": {} }),
        },
        McpTool {
            name: "bareconfig_validate_cfg".to_string(),
            description: "Parse and validate a barefoc.cfg or bareboot.cfg document and summarize its MCU, memory, drivers, and pin conflicts.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "content": { "type": "string", "description": "Raw .cfg text (defaults to active board .cfg if omitted)" },
                    "is_bareboot": { "type": "boolean", "description": "Hint for bareboot.cfg (default false)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_check_cfg_pins".to_string(),
            description: "Statically audit all GPIO pin assignments in a .cfg document for pin collisions (allowing shared I2C/SPI/CAN bus lines).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "content": { "type": "string", "description": "Raw .cfg text (defaults to active board .cfg if omitted)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_patch_cfg".to_string(),
            description: "Patch or insert a key/value entry inside a section of the active board .cfg, re-validating schema and GPIO pins.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "section": { "type": "string", "description": "Section header without brackets (e.g. defaults, safety, board)" },
                    "key": { "type": "string", "description": "Configuration key name" },
                    "value": { "type": "string", "description": "Value literal (e.g. 11, 24.0, \"PA8\")" }
                },
                "required": ["section", "key", "value"]
            }),
        },
    ]
}

pub fn dispatch(
    session: &WorkbenchSession,
    actor: &str,
    name: &str,
    args: &Value,
) -> Option<ToolCallResult> {
    match name {
        "bareconfig_list_boards" => {
            let boards = session.list_boards();
            Some(ToolCallResult::ok_json(&json!({
                "ok": true,
                "count": boards.len(),
                "boards": boards,
            })))
        }
        "bareconfig_select_board" => {
            let board = args
                .get("board")
                .or_else(|| args.get("name"))
                .and_then(|v| v.as_str())
                .unwrap_or("");
            if board.is_empty() {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing required parameter 'board'",
                    None,
                ));
            }
            match session.select_board(actor, board) {
                Ok(summary) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "summary": summary,
                    "motors": session.motor_bank_snapshot(),
                }))),
                Err(e) => Some(ToolCallResult::err_json("BOARD_NOT_FOUND", e, None)),
            }
        }
        "bareconfig_get_cfg" => match session.active_cfg_text() {
            Some((board, content)) => Some(ToolCallResult::ok_json(&json!({
                "ok": true,
                "board": board,
                "content": content,
            }))),
            None => Some(ToolCallResult::err_json(
                "NO_ACTIVE_BOARD",
                "No active board .cfg is currently loaded",
                None,
            )),
        },
        "bareconfig_validate_cfg" => {
            let content = match args.get("content").and_then(|v| v.as_str()) {
                Some(s) => s.to_string(),
                None => match session.active_cfg_text() {
                    Some((_, c)) => c,
                    None => {
                        return Some(ToolCallResult::err_json(
                            "INVALID_ARGUMENT",
                            "Provide 'content' or select an active board first",
                            None,
                        ))
                    }
                },
            };
            let is_boot = args
                .get("is_bareboot")
                .and_then(|v| v.as_bool())
                .unwrap_or(false);
            match session.validate_cfg(&content, is_boot) {
                Ok(summary) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "summary": summary,
                }))),
                Err(e) => Some(ToolCallResult::err_json("CFG_INVALID", e, None)),
            }
        }
        "bareconfig_check_cfg_pins" => {
            let content = match args.get("content").and_then(|v| v.as_str()) {
                Some(s) => s.to_string(),
                None => match session.active_cfg_text() {
                    Some((_, c)) => c,
                    None => {
                        return Some(ToolCallResult::err_json(
                            "INVALID_ARGUMENT",
                            "Provide 'content' or select an active board first",
                            None,
                        ))
                    }
                },
            };
            let report = session.check_cfg_pins(&content);
            Some(ToolCallResult::ok_json(&json!({
                "ok": true,
                "report": report,
            })))
        }
        "bareconfig_patch_cfg" => {
            let section = args.get("section").and_then(|v| v.as_str()).unwrap_or("");
            let key = args.get("key").and_then(|v| v.as_str()).unwrap_or("");
            let value = args.get("value").and_then(|v| v.as_str()).unwrap_or("");
            if section.is_empty() || key.is_empty() || value.is_empty() {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "section, key, and value are required",
                    None,
                ));
            }
            match session.patch_active_cfg(actor, section, key, value) {
                Ok((_, summary, pins)) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "summary": summary,
                    "pin_check": pins,
                }))),
                Err(e) => Some(ToolCallResult::err_json("CFG_PATCH_FAILED", e, None)),
            }
        }
        _ => None,
    }
}
