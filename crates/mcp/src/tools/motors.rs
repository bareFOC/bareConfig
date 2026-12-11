//! Logical Motor Bank (`DriverResourcePool`) and Sensor Port MCP tools.

use bareconfig_core::services::{MotorUpdatePatch, SensorBusPatch, WorkbenchSession};
use serde_json::{json, Value};

use crate::protocol::{McpTool, ToolCallResult};

pub fn tools() -> Vec<McpTool> {
    vec![
        McpTool {
            name: "bareconfig_list_motors".to_string(),
            description: "List logical motors, assigned wiring ports, remaining driver-pool capacity, and configured sensor ports.".to_string(),
            input_schema: json!({ "type": "object", "properties": {} }),
        },
        McpTool {
            name: "bareconfig_add_motor".to_string(),
            description: "Add a logical motor (bldc, dc, or stepper) automatically claiming an available physical driver port.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "motor_type": { "type": "string", "enum": ["bldc", "dc", "stepper"] },
                    "name": { "type": "string", "description": "Optional friendly motor label" },
                    "node_id": { "type": "integer" }
                },
                "required": ["motor_type"]
            }),
        },
        McpTool {
            name: "bareconfig_update_motor".to_string(),
            description: "Update logical motor parameters (name, motor_type, pole_pairs, phase_resistance_ohm, phase_inductance_h, kv_rating, voltage_align_v, pwm_frequency_hz, enabled, sensor_slot).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "slot": { "type": "integer", "description": "0-based motor slot index (0..3)" },
                    "node_id": { "type": "integer" },
                    "name": { "type": "string" },
                    "motor_type": { "type": "string", "enum": ["bldc", "dc", "stepper"] },
                    "enabled": { "type": "boolean" },
                    "pole_pairs": { "type": "integer" },
                    "phase_resistance_ohm": { "type": "number" },
                    "phase_inductance_h": { "type": "number" },
                    "kv_rating": { "type": "number" },
                    "voltage_align_v": { "type": "number" },
                    "pwm_frequency_hz": { "type": "integer" },
                    "sensor_slot": { "type": ["integer", "null"] }
                },
                "required": ["slot"]
            }),
        },
        McpTool {
            name: "bareconfig_remove_motor".to_string(),
            description: "Remove a logical motor slot and release its underlying driver half-bridges back to the pool.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "slot": { "type": "integer" },
                    "node_id": { "type": "integer" }
                },
                "required": ["slot"]
            }),
        },
        McpTool {
            name: "bareconfig_scan_sensors".to_string(),
            description: "Trigger an on-demand SPI/I2C magnetic encoder bus scan on the connected controller.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_configure_sensor".to_string(),
            description: "Assign a sensor IC type enum and I2C address / SPI CS index to a sensor slot.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "sensor_slot": { "type": "integer" },
                    "sensor_type": { "type": "integer", "description": "SensorType register enum ID" },
                    "bus_addr_or_cs": { "type": "integer", "description": "I2C 7-bit address or SPI CS pin index" },
                    "node_id": { "type": "integer" }
                },
                "required": ["sensor_slot", "sensor_type", "bus_addr_or_cs"]
            }),
        },
        McpTool {
            name: "bareconfig_configure_sensor_bus".to_string(),
            description: "Configure shared sensor bus clock frequency, range, averaging, and CRC checking.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer" },
                    "bus_freq_hz": { "type": "integer" },
                    "range": { "type": "integer" },
                    "averaging": { "type": "integer" },
                    "crc_enable": { "type": "boolean" }
                }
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
        "bareconfig_list_motors" => Some(ToolCallResult::ok_json(&json!({
            "ok": true,
            "bank": session.motor_bank_snapshot(),
        }))),
        "bareconfig_add_motor" => {
            let motor_type = args
                .get("motor_type")
                .and_then(|v| v.as_str())
                .unwrap_or("");
            let mname = args
                .get("name")
                .and_then(|v| v.as_str())
                .map(ToString::to_string);
            match session.add_motor(actor, node_id, motor_type, mname) {
                Ok(motor) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "motor": motor,
                    "bank": session.motor_bank_snapshot(),
                }))),
                Err(e) => Some(ToolCallResult::err_json("MOTOR_ALLOC_FAILED", e, None)),
            }
        }
        "bareconfig_update_motor" => {
            let Some(slot) = args.get("slot").and_then(|v| v.as_u64()).map(|v| v as usize) else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing required integer parameter 'slot'",
                    None,
                ));
            };
            let patch = MotorUpdatePatch {
                name: args
                    .get("name")
                    .and_then(|v| v.as_str())
                    .map(ToString::to_string),
                motor_type: args
                    .get("motor_type")
                    .and_then(|v| v.as_str())
                    .map(ToString::to_string),
                enabled: args.get("enabled").and_then(|v| v.as_bool()),
                pole_pairs: args
                    .get("pole_pairs")
                    .and_then(|v| v.as_u64())
                    .map(|v| v as u16),
                phase_resistance_ohm: args
                    .get("phase_resistance_ohm")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32),
                phase_inductance_h: args
                    .get("phase_inductance_h")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32),
                kv_rating: args
                    .get("kv_rating")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32),
                voltage_align_v: args
                    .get("voltage_align_v")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32),
                pwm_frequency_hz: args
                    .get("pwm_frequency_hz")
                    .and_then(|v| v.as_u64())
                    .map(|v| v as u32),
                sensor_slot: args
                    .get("sensor_slot")
                    .map(|v| v.as_u64().map(|n| n as usize)),
            };
            match session.update_motor(actor, node_id, slot, patch) {
                Ok(motor) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "motor": motor,
                }))),
                Err(e) => Some(ToolCallResult::err_json("MOTOR_UPDATE_FAILED", e, None)),
            }
        }
        "bareconfig_remove_motor" => {
            let Some(slot) = args.get("slot").and_then(|v| v.as_u64()).map(|v| v as usize) else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing required integer parameter 'slot'",
                    None,
                ));
            };
            match session.remove_motor(actor, node_id, slot) {
                Ok(()) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "removed_slot": slot,
                    "bank": session.motor_bank_snapshot(),
                }))),
                Err(e) => Some(ToolCallResult::err_json("MOTOR_REMOVE_FAILED", e, None)),
            }
        }
        "bareconfig_scan_sensors" => match session.scan_sensors(actor, node_id) {
            Ok(sensors) => Some(ToolCallResult::ok_json(&json!({
                "ok": true,
                "count": sensors.len(),
                "sensors": sensors,
            }))),
            Err(e) => Some(ToolCallResult::err_json("SENSOR_SCAN_FAILED", e, None)),
        },
        "bareconfig_configure_sensor" => {
            let Some(sensor_slot) = args
                .get("sensor_slot")
                .and_then(|v| v.as_u64())
                .map(|v| v as usize)
            else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing 'sensor_slot'",
                    None,
                ));
            };
            let Some(sensor_type) = args
                .get("sensor_type")
                .and_then(|v| v.as_u64())
                .map(|v| v as u8)
            else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing 'sensor_type'",
                    None,
                ));
            };
            let Some(addr) = args
                .get("bus_addr_or_cs")
                .and_then(|v| v.as_u64())
                .map(|v| v as u8)
            else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing 'bus_addr_or_cs'",
                    None,
                ));
            };
            match session.configure_sensor_port(actor, node_id, sensor_slot, sensor_type, addr) {
                Ok(()) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "bank": session.motor_bank_snapshot(),
                }))),
                Err(e) => Some(ToolCallResult::err_json("SENSOR_CONFIG_FAILED", e, None)),
            }
        }
        "bareconfig_configure_sensor_bus" => {
            let patch = SensorBusPatch {
                bus_freq_hz: args
                    .get("bus_freq_hz")
                    .and_then(|v| v.as_u64())
                    .map(|v| v as u32),
                range: args.get("range").and_then(|v| v.as_u64()).map(|v| v as u8),
                averaging: args
                    .get("averaging")
                    .and_then(|v| v.as_u64())
                    .map(|v| v as u8),
                crc_enable: args.get("crc_enable").and_then(|v| v.as_bool()),
            };
            match session.configure_sensor_bus(actor, node_id, patch) {
                Ok(()) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "bank": session.motor_bank_snapshot(),
                }))),
                Err(e) => Some(ToolCallResult::err_json("SENSOR_BUS_FAILED", e, None)),
            }
        }
        _ => None,
    }
}
