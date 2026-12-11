//! Board health, fault diagnostics, hardware limits, register I/O, NVM, reboot, and SafetySupervisor guardrail MCP tools.

use bareconfig_core::safety::SafetyPolicyPatch;
use bareconfig_core::services::{SafetyLimitsPatch, WorkbenchSession};
use serde_json::{json, Value};

use crate::protocol::{McpTool, ToolCallResult};

pub fn tools() -> Vec<McpTool> {
    vec![
        McpTool {
            name: "bareconfig_get_board_health".to_string(),
            description: "Decode active faults, fault history FIFO, bus power, MOSFET/MCU/motor temperatures, RTOS CPU load, capabilities, and hardware safety limits.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_configure_hardware_limits".to_string(),
            description: "Write firmware hardware safety limits (current, velocity, acceleration, voltage, thermal cutoffs, bus under/overvoltage, watchdog timeout).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer" },
                    "current_limit_a": { "type": "number" },
                    "velocity_limit_rad_s": { "type": "number" },
                    "acceleration_limit_rad_s2": { "type": "number" },
                    "voltage_limit_v": { "type": "number" },
                    "temp_limit_mosfet_c": { "type": "number" },
                    "temp_limit_mcu_c": { "type": "number" },
                    "temp_limit_motor_c": { "type": "number" },
                    "min_bus_voltage_v": { "type": "number" },
                    "max_bus_voltage_v": { "type": "number" },
                    "watchdog_timeout_ms": { "type": "integer" },
                    "in_position_band_rad": { "type": "number" },
                    "position_deadband_rad": { "type": "number" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_read_register".to_string(),
            description: "Read raw bytes and decoded values (u8/u16/u32/f32) from any canonical BareFOC control-table register address.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "address": { "type": "integer", "description": "Register byte offset (e.g. 0x12C or 300)" },
                    "length": { "type": "integer", "description": "Number of bytes to read (1..64, default 4)" },
                    "node_id": { "type": "integer" }
                },
                "required": ["address"]
            }),
        },
        McpTool {
            name: "bareconfig_write_register".to_string(),
            description: "Write raw bytes (array of u8, or f32/u32/u16/u8 typed convenience value) to a BareFOC register.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "address": { "type": "integer" },
                    "bytes": { "type": "array", "items": { "type": "integer" } },
                    "f32_value": { "type": "number" },
                    "u32_value": { "type": "integer" },
                    "u16_value": { "type": "integer" },
                    "u8_value": { "type": "integer" },
                    "node_id": { "type": "integer" }
                },
                "required": ["address"]
            }),
        },
        McpTool {
            name: "bareconfig_save_nvm".to_string(),
            description: "Commit current calibration, motor config, and tuning registers to persistent flash NVM (Sector 15).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_set_identify_led".to_string(),
            description: "Toggle the board status / identify LED on or off.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "on": { "type": "boolean" },
                    "node_id": { "type": "integer" }
                },
                "required": ["on"]
            }),
        },
        McpTool {
            name: "bareconfig_reboot_node".to_string(),
            description: "Disarm torque and reboot the node into 'app' or 'bootloader' (BareBoot).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "target": { "type": "string", "enum": ["app", "bootloader"] },
                    "node_id": { "type": "integer" }
                },
                "required": ["target"]
            }),
        },
        McpTool {
            name: "bareconfig_configure_safety_guardrails".to_string(),
            description: "Tighten or adjust runtime autonomous safety envelopes (cannot exceed immutable startup ceilings).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "max_voltage_v": { "type": "number" },
                    "max_current_a": { "type": "number" },
                    "max_velocity_rad_s": { "type": "number" },
                    "lease_ttl_secs": { "type": "integer" },
                    "read_only": { "type": "boolean" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_renew_lease".to_string(),
            description: "Renew the autonomous motion watchdog lease so active torque does not auto-disarm.".to_string(),
            input_schema: json!({ "type": "object", "properties": {} }),
        },
        McpTool {
            name: "bareconfig_emergency_stop".to_string(),
            description: "Immediately disarm inverter torque and latch E-STOP, blocking all subsequent motion until explicitly cleared.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "reason": { "type": "string" },
                    "node_id": { "type": "integer" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_clear_estop".to_string(),
            description: "Clear the E-STOP latch after verifying physical hardware safety (requires confirm=true).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "confirm": { "type": "boolean" }
                },
                "required": ["confirm"]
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
    let node_id = args.get("node_id").and_then(|v| v.as_u64()).map(|v| v as u8);
    match name {
        "bareconfig_get_board_health" => Some(ToolCallResult::ok_json(&json!({
            "ok": true,
            "health": session.board_health(node_id),
        }))),
        "bareconfig_configure_hardware_limits" => {
            let f = |k: &str| args.get(k).and_then(|v| v.as_f64()).map(|n| n as f32);
            let patch = SafetyLimitsPatch {
                current_limit_a: f("current_limit_a"),
                velocity_limit_rad_s: f("velocity_limit_rad_s"),
                acceleration_limit_rad_s2: f("acceleration_limit_rad_s2"),
                voltage_limit_v: f("voltage_limit_v"),
                temp_limit_mosfet_c: f("temp_limit_mosfet_c"),
                temp_limit_mcu_c: f("temp_limit_mcu_c"),
                temp_limit_motor_c: f("temp_limit_motor_c"),
                min_bus_voltage_v: f("min_bus_voltage_v"),
                max_bus_voltage_v: f("max_bus_voltage_v"),
                watchdog_timeout_ms: args
                    .get("watchdog_timeout_ms")
                    .and_then(|v| v.as_u64())
                    .map(|n| n as u16),
                in_position_band_rad: f("in_position_band_rad"),
                position_deadband_rad: f("position_deadband_rad"),
            };
            match session.configure_hardware_limits(actor, node_id, patch) {
                Ok(health) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "health": health,
                }))),
                Err(e) => Some(ToolCallResult::err_json("LIMITS_UPDATE_FAILED", e, None)),
            }
        }
        "bareconfig_read_register" => {
            let Some(address) = args.get("address").and_then(|v| v.as_u64()).map(|v| v as u16) else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing integer 'address'",
                    None,
                ));
            };
            let length = args.get("length").and_then(|v| v.as_u64()).unwrap_or(4) as usize;
            match session.read_register(node_id, address, length) {
                Ok(entry) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "register": entry,
                }))),
                Err(e) => Some(ToolCallResult::err_json("REGISTER_READ_FAILED", e, None)),
            }
        }
        "bareconfig_write_register" => {
            let Some(address) = args.get("address").and_then(|v| v.as_u64()).map(|v| v as u16) else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing integer 'address'",
                    None,
                ));
            };
            let data: Vec<u8> = if let Some(arr) = args.get("bytes").and_then(|v| v.as_array()) {
                arr.iter()
                    .filter_map(|x| x.as_u64().map(|n| n as u8))
                    .collect()
            } else if let Some(v) = args.get("f32_value").and_then(|v| v.as_f64()) {
                (v as f32).to_le_bytes().to_vec()
            } else if let Some(v) = args.get("u32_value").and_then(|v| v.as_u64()) {
                (v as u32).to_le_bytes().to_vec()
            } else if let Some(v) = args.get("u16_value").and_then(|v| v.as_u64()) {
                (v as u16).to_le_bytes().to_vec()
            } else if let Some(v) = args.get("u8_value").and_then(|v| v.as_u64()) {
                vec![v as u8]
            } else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Provide 'bytes', 'f32_value', 'u32_value', 'u16_value', or 'u8_value'",
                    None,
                ));
            };
            match session.write_register(actor, node_id, address, data) {
                Ok(()) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "address": format!("0x{address:03X}"),
                }))),
                Err(e) => Some(ToolCallResult::err_json("REGISTER_WRITE_FAILED", e, None)),
            }
        }
        "bareconfig_save_nvm" => match session.save_nvm(actor, node_id) {
            Ok(()) => Some(ToolCallResult::ok_json(&json!({
                "ok": true,
                "message": "NVM commit dispatched",
            }))),
            Err(e) => Some(ToolCallResult::err_json("NVM_SAVE_FAILED", e, None)),
        },
        "bareconfig_set_identify_led" => {
            let Some(on) = args.get("on").and_then(|v| v.as_bool()) else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing boolean 'on'",
                    None,
                ));
            };
            match session.set_identify_led(actor, node_id, on) {
                Ok(()) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "led_on": on,
                }))),
                Err(e) => Some(ToolCallResult::err_json("LED_FAILED", e, None)),
            }
        }
        "bareconfig_reboot_node" => {
            let target = args
                .get("target")
                .and_then(|v| v.as_str())
                .unwrap_or("app");
            match session.reboot_node(actor, node_id, target) {
                Ok(label) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "target": label,
                    "safety": session.safety_status(),
                }))),
                Err(e) => Some(ToolCallResult::err_json("REBOOT_FAILED", e, None)),
            }
        }
        "bareconfig_configure_safety_guardrails" => {
            let patch = SafetyPolicyPatch {
                max_voltage_v: args
                    .get("max_voltage_v")
                    .and_then(|v| v.as_f64())
                    .map(|n| n as f32),
                max_current_a: args
                    .get("max_current_a")
                    .and_then(|v| v.as_f64())
                    .map(|n| n as f32),
                max_velocity_rad_s: args
                    .get("max_velocity_rad_s")
                    .and_then(|v| v.as_f64())
                    .map(|n| n as f32),
                lease_ttl_secs: args.get("lease_ttl_secs").and_then(|v| v.as_u64()),
                read_only: args.get("read_only").and_then(|v| v.as_bool()),
            };
            match session.configure_safety_guardrails(actor, patch) {
                Ok(status) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "safety": status,
                }))),
                Err(e) => Some(ToolCallResult::err_json("SAFETY_CONFIG_REJECTED", e, None)),
            }
        }
        "bareconfig_renew_lease" => match session.renew_motion_lease(actor) {
            Ok(status) => Some(ToolCallResult::ok_json(&json!({
                "ok": true,
                "safety": status,
            }))),
            Err(e) => Some(ToolCallResult::err_json("LEASE_REJECTED", e, None)),
        },
        "bareconfig_emergency_stop" => {
            let reason = args
                .get("reason")
                .and_then(|v| v.as_str())
                .unwrap_or("Agent emergency stop");
            let status = session.emergency_stop(actor, node_id, reason);
            Some(ToolCallResult::ok_json(&json!({
                "ok": true,
                "safety": status,
            })))
        }
        "bareconfig_clear_estop" => {
            let confirm = args
                .get("confirm")
                .and_then(|v| v.as_bool())
                .unwrap_or(false);
            match session.clear_estop(actor, confirm) {
                Ok(status) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "safety": status,
                }))),
                Err(e) => Some(ToolCallResult::err_json("ESTOP_CLEAR_REJECTED", e, None)),
            }
        }
        _ => None,
    }
}
