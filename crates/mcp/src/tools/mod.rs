//! Modular MCP tool registry spanning all 6 autonomous bareConfig domains.

pub mod cfg;
pub mod connection;
pub mod control;
pub mod flash;
pub mod health;
pub mod joints;
pub mod motors;

use bareconfig_core::services::WorkbenchSession;
use serde_json::Value;

use crate::protocol::{McpTool, ToolCallResult};

pub fn list_tools() -> Vec<McpTool> {
    let mut all = Vec::new();
    all.extend(connection::tools());
    all.extend(flash::tools());
    all.extend(cfg::tools());
    all.extend(motors::tools());
    all.extend(joints::tools());
    all.extend(control::tools());
    all.extend(health::tools());
    all
}

pub fn dispatch_tool(
    session: &WorkbenchSession,
    actor: &str,
    name: &str,
    args: &Value,
) -> ToolCallResult {
    // Preserve backward-compatible legacy aliases from v1 bareconfig-mcp
    let canonical = match name {
        "list_boards" => "bareconfig_list_boards",
        "parse_cfg" => "bareconfig_validate_cfg",
        "flash_firmware" => "bareconfig_flash_firmware",
        "flash_bootloader" => "bareconfig_flash_bootloader",
        "list_serial_ports" => "bareconfig_list_transports",
        other => other,
    };

    if let Some(res) = connection::dispatch(session, actor, canonical, args) {
        return res;
    }
    if let Some(res) = flash::dispatch(session, actor, canonical, args) {
        return res;
    }
    if let Some(res) = cfg::dispatch(session, actor, canonical, args) {
        return res;
    }
    if let Some(res) = motors::dispatch(session, actor, canonical, args) {
        return res;
    }
    if let Some(res) = joints::dispatch(session, actor, canonical, args) {
        return res;
    }
    if let Some(res) = control::dispatch(session, actor, canonical, args) {
        return res;
    }
    if let Some(res) = health::dispatch(session, actor, canonical, args) {
        return res;
    }

    ToolCallResult::err_json(
        "UNKNOWN_TOOL",
        format!("Unknown MCP tool '{name}'"),
        None,
    )
}
