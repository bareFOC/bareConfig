//! Connection, adapter discovery, and bus-scanning MCP tools.

use bareconfig_core::engine::worker::TransportConfig;
use bareconfig_core::services::WorkbenchSession;
use serde_json::{json, Value};

use crate::protocol::{McpTool, ToolCallResult};

pub fn tools() -> Vec<McpTool> {
    vec![
        McpTool {
            name: "bareconfig_list_transports".to_string(),
            description: "Scan host USB Serial, I2C, I3C, SocketCAN, and SWD debug probes.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {}
            }),
        },
        McpTool {
            name: "bareconfig_connect".to_string(),
            description: "Connect to a BareFOC controller over serial, serial-multibus, i2c, i3c, can, probe-rs, or simulated transport.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "transport": {
                        "type": "string",
                        "enum": ["simulated", "serial", "serial-multibus", "passthrough", "rocky", "i2c", "i3c", "can", "probe-rs"]
                    },
                    "device": { "type": "string", "description": "Serial port, I2C/I3C bus path, CAN interface, or chip name" },
                    "baud": { "type": "integer", "description": "Baud rate for serial/multibus (default 115200) or bitrate for CAN (default 1000000)" },
                    "address": { "type": "integer", "description": "I2C/I3C 7-bit address (default 0x20)" },
                    "node_id": { "type": "integer", "description": "Simulated node ID (default 1)" },
                    "probe_selector": { "type": "string", "description": "Optional probe-rs VID:PID:serial selector" }
                },
                "required": ["transport"]
            }),
        },
        McpTool {
            name: "bareconfig_disconnect".to_string(),
            description: "Safely disarm torque and disconnect from the active transport.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {}
            }),
        },
        McpTool {
            name: "bareconfig_scan_nodes".to_string(),
            description: "Scan the connected bus for responding BareFOC actuator nodes.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {}
            }),
        },
        McpTool {
            name: "bareconfig_get_status".to_string(),
            description: "Return full session status: connection, active board/node, safety guardrails, motor/joint counts, and latest telemetry.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {}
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
        "bareconfig_list_transports" => {
            let report = session.list_transports();
            Some(ToolCallResult::ok_json(&json!({
                "ok": true,
                "report": report,
            })))
        }
        "bareconfig_connect" => {
            let transport = args
                .get("transport")
                .and_then(|v| v.as_str())
                .unwrap_or("simulated")
                .trim()
                .to_ascii_lowercase();
            let device = args.get("device").and_then(|v| v.as_str()).unwrap_or("");
            let cfg = match transport.as_str() {
                "simulated" | "sim" => TransportConfig::Simulated {
                    node_id: args.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8,
                },
                "serial" | "uart" => {
                    if device.is_empty() {
                        return Some(ToolCallResult::err_json(
                            "INVALID_ARGUMENT",
                            "serial transport requires 'device' (e.g. /dev/ttyACM0)",
                            None,
                        ));
                    }
                    TransportConfig::Serial {
                        port: device.to_string(),
                        baud: args.get("baud").and_then(|v| v.as_u64()).unwrap_or(115_200) as u32,
                    }
                }
                "serial-multibus" | "multibus" => {
                    if device.is_empty() {
                        return Some(ToolCallResult::err_json(
                            "INVALID_ARGUMENT",
                            "serial-multibus transport requires 'device' (e.g. /dev/ttyUSB0)",
                            None,
                        ));
                    }
                    TransportConfig::UartMultibus {
                        port: device.to_string(),
                        baud: args.get("baud").and_then(|v| v.as_u64()).unwrap_or(115_200) as u32,
                    }
                }
                "passthrough" | "rocky" => TransportConfig::Passthrough {
                    endpoint: if device.is_empty() {
                        "/dev/ttyACM1".to_string()
                    } else {
                        device.to_string()
                    },
                    bus_id: args.get("bus_id").and_then(|v| v.as_u64()).unwrap_or(0) as u8,
                    address: args.get("address").and_then(|v| v.as_u64()).unwrap_or(0x20) as u8,
                },
                "i2c" => TransportConfig::I2c {
                    bus: if device.is_empty() {
                        "/dev/i2c-1".to_string()
                    } else {
                        device.to_string()
                    },
                    address: args.get("address").and_then(|v| v.as_u64()).unwrap_or(0x20) as u8,
                },
                "i3c" => TransportConfig::I3c {
                    bus: if device.is_empty() {
                        "/dev/i3c-0".to_string()
                    } else {
                        device.to_string()
                    },
                    address: args.get("address").and_then(|v| v.as_u64()).unwrap_or(0x20) as u8,
                },
                "can" | "socketcan" => TransportConfig::Can {
                    interface: if device.is_empty() {
                        "can0".to_string()
                    } else {
                        device.to_string()
                    },
                    bitrate: args
                        .get("baud")
                        .and_then(|v| v.as_u64())
                        .unwrap_or(1_000_000) as u32,
                },
                "probe-rs" | "swd" => TransportConfig::ProbeRs {
                    chip: if device.is_empty() {
                        "STM32G431CB".to_string()
                    } else {
                        device.to_string()
                    },
                    probe_selector: args
                        .get("probe_selector")
                        .and_then(|v| v.as_str())
                        .map(ToString::to_string),
                },
                other => {
                    return Some(ToolCallResult::err_json(
                        "INVALID_ARGUMENT",
                        format!("Unsupported transport '{other}'"),
                        None,
                    ));
                }
            };
            match session.connect(actor, cfg) {
                Ok(conn) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "connection": conn,
                }))),
                Err(e) => Some(ToolCallResult::err_json("CONNECT_FAILED", e, None)),
            }
        }
        "bareconfig_disconnect" => match session.disconnect(actor) {
            Ok(conn) => Some(ToolCallResult::ok_json(&json!({
                "ok": true,
                "connection": conn,
            }))),
            Err(e) => Some(ToolCallResult::err_json("DISCONNECT_FAILED", e, None)),
        },
        "bareconfig_scan_nodes" => match session.scan_nodes(actor) {
            Ok(nodes) => Some(ToolCallResult::ok_json(&json!({
                "ok": true,
                "count": nodes.len(),
                "nodes": nodes,
            }))),
            Err(e) => Some(ToolCallResult::err_json("SCAN_FAILED", e, None)),
        },
        "bareconfig_get_status" => Some(ToolCallResult::ok_json(&json!({
            "ok": true,
            "status": session.status_snapshot(),
        }))),
        _ => None,
    }
}
