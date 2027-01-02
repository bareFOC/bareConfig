//! Logical Motor Bank (`DriverResourcePool`) and Sensor Port MCP tools.

use bareconfig_core::services::{
    run_host_calib_1dof, run_host_calib_1dof_lut, run_host_calib_2dof, HostCalib1DConfig,
    HostCalib1DLutConfig, HostCalib2DConfig, MotorUpdatePatch, SensorBusPatch, WorkbenchSession,
};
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
            description: "Assign a sensor IC type enum and I2C address / SPI CS index to a sensor slot (and optional per-slot TMAG5273 magnetic range bitmask).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "sensor_slot": { "type": "integer" },
                    "sensor_type": { "type": "integer", "description": "SensorType register enum ID" },
                    "bus_addr_or_cs": { "type": "integer", "description": "I2C 7-bit address or SPI CS pin index" },
                    "mag_range": { "type": "integer", "description": "Optional TMAG5273 magnetic range bitmask (bit0=Z, bit1=XY; 0=Low, 1=High; default 3)" },
                    "node_id": { "type": "integer" }
                },
                "required": ["sensor_slot", "sensor_type", "bus_addr_or_cs"]
            }),
        },
        McpTool {
            name: "bareconfig_set_disable_mode".to_string(),
            description: "Set per-motor disable output mode (Coast / Hi-Z vs Brake / slow-decay short-brake; safety fault disarms always Coast).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "motor_slot": { "type": "integer", "description": "Motor slot index (0..=3)" },
                    "mode": { "type": "string", "enum": ["coast", "brake"], "description": "Disable mode: 'coast' (0) or 'brake' (1)" },
                    "node_id": { "type": "integer" }
                },
                "required": ["motor_slot", "mode"]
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
        McpTool {
            name: "bareconfig_i2c_proxy".to_string(),
            description: "Run a safety-gated downstream I2C sensor bus passthrough transaction via MultiBus MB_I2C_PROXY_* (0x03D4..=0x03E3). Motors must be disarmed.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer" },
                    "cmd": { "type": "string", "enum": ["transfer", "write", "read"], "default": "transfer", "description": "Passthrough operation: 'transfer' (write_read), 'write', or 'read'" },
                    "i2c_addr": { "type": "integer", "minimum": 8, "maximum": 127, "description": "7-bit downstream I2C address (0x08..=0x7F)" },
                    "reg": { "type": "integer", "minimum": 0, "maximum": 255, "default": 0, "description": "Sensor register byte (for transfer/write)" },
                    "len": { "type": "integer", "minimum": 0, "maximum": 8, "default": 1, "description": "Payload length (0..=8)" },
                    "data": { "type": "array", "items": { "type": "integer", "minimum": 0, "maximum": 255 }, "description": "Optional TX bytes for 'write'" }
                },
                "required": ["i2c_addr"]
            }),
        },
        McpTool {
            name: "bareconfig_set_zero".to_string(),
            description: "Zero the selected motor via MultiBus MB_SET_ZERO_CMD (0x03E4): 'manual' captures current linearized angle (shifting valid soft limits), 'midpoint' centers zero and soft limits symmetrically.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer" },
                    "motor_slot": { "type": "integer", "minimum": 0, "maximum": 3, "description": "0-based motor slot index (0..3)" },
                    "mode": { "type": "string", "enum": ["manual", "midpoint"], "description": "'manual' (Set Zero Here) or 'midpoint' (Center Between Limits)" },
                    "save_nvm": { "type": "boolean", "default": false, "description": "If true, commit updated zero/limits to Flash NVM immediately" }
                },
                "required": ["motor_slot", "mode"]
            }),
        },
        McpTool {
            name: "bareconfig_host_calibrate_1dof".to_string(),
            description: "Run host-driven pure-voltage + angle-sensor 1-DOF endpoint calibration (no current limit dependency). Drives both directions until stall, validates span, and optionally applies soft limits and saves NVM.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer" },
                    "motor_slot": { "type": "integer", "minimum": 0, "maximum": 3, "default": 0 },
                    "probe_voltage_v": { "type": "number", "minimum": 0.5, "maximum": 24.0, "default": 7.0 },
                    "stall_delta_rad": { "type": "number", "default": 0.03 },
                    "stall_hold_ms": { "type": "integer", "default": 450 },
                    "min_travel_ms": { "type": "integer", "default": 500 },
                    "max_seek_ms": { "type": "integer", "default": 5000 },
                    "poll_interval_ms": { "type": "integer", "default": 120 },
                    "min_span_deg": { "type": "number", "default": 15.0 },
                    "max_span_deg": { "type": "number", "default": 360.0 },
                    "retract_ms": { "type": "integer", "default": 250, "description": "Opposite-direction retract pulse duration (ms) between first touch and confirmation re-touch" },
                    "apply_limits": { "type": "boolean", "default": true },
                    "save_nvm": { "type": "boolean", "default": true }
                },
                "required": ["motor_slot"]
            }),
        },
        McpTool {
            name: "bareconfig_host_calibrate_1dof_lut".to_string(),
            description: "Run host-driven time-based constant-voltage 1-DOF sweep to fit, upload, and enable a 5..=16 knot SensorLut1D. Clears existing LUT, widens soft limits during sweep, disarms immediately before fitting, verifies LEN/FLAGS, and optionally applies soft limits and saves NVM.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer" },
                    "motor_slot": { "type": "integer", "minimum": 0, "maximum": 3, "default": 0 },
                    "probe_voltage_v": { "type": "number", "minimum": 0.5, "maximum": 24.0, "default": 7.0 },
                    "mech_min_deg": { "type": "number", "default": -60.0 },
                    "mech_max_deg": { "type": "number", "default": 60.0 },
                    "knot_count": { "type": "integer", "minimum": 5, "maximum": 16, "default": 9 },
                    "stall_delta_rad": { "type": "number", "default": 0.03 },
                    "stall_hold_ms": { "type": "integer", "default": 450 },
                    "min_travel_ms": { "type": "integer", "default": 500 },
                    "min_active_travel_ms": { "type": "integer", "default": 150 },
                    "max_seek_ms": { "type": "integer", "default": 6000 },
                    "poll_interval_ms": { "type": "integer", "default": 35 },
                    "settle_ms": { "type": "integer", "default": 150 },
                    "breakaway_delta_rad": { "type": "number", "default": 0.03 },
                    "min_span_deg": { "type": "number", "default": 15.0 },
                    "max_span_deg": { "type": "number", "default": 360.0 },
                    "max_leg_asymmetry_rad": { "type": "number", "default": 0.25 },
                    "max_hysteresis_rad": { "type": "number", "default": 0.35 },
                    "reversal_tol_rad": { "type": "number", "default": 0.08 },
                    "min_bus_voltage_v": { "type": "number", "default": 5.0 },
                    "apply_limits": { "type": "boolean", "default": true },
                    "save_nvm": { "type": "boolean", "default": true }
                },
                "required": ["motor_slot", "mech_min_deg", "mech_max_deg"]
            }),
        },
        McpTool {
            name: "bareconfig_host_calibrate_2dof".to_string(),
            description: "Run host-driven pure-voltage + 3D Hall 2-DOF compass envelope sweep. Temporarily clears MB_COUPLING_MASK, sweeps evenly spaced voltage vectors, records [Bx,By,Bz] envelope, and always disarms + restores coupling.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer" },
                    "motor_a": { "type": "integer", "minimum": 0, "maximum": 3, "default": 1 },
                    "motor_b": { "type": "integer", "minimum": 0, "maximum": 3, "default": 2 },
                    "sensor_slot": { "type": "integer", "minimum": 0, "maximum": 3, "default": 0 },
                    "probe_voltage_v": { "type": "number", "minimum": 0.5, "maximum": 24.0, "default": 7.0 },
                    "num_directions": { "type": "integer", "minimum": 4, "maximum": 36, "default": 8 },
                    "stall_delta_mt": { "type": "number", "default": 1.2 },
                    "stall_hold_ms": { "type": "integer", "default": 500 },
                    "min_travel_ms": { "type": "integer", "default": 500 },
                    "max_seek_ms": { "type": "integer", "default": 4500 },
                    "poll_interval_ms": { "type": "integer", "default": 120 },
                    "min_span_mt": { "type": "number", "default": 5.0 }
                },
                "required": ["motor_a", "motor_b"]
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
            let mag_range = args
                .get("mag_range")
                .and_then(|v| v.as_u64())
                .map(|v| v as u8);
            match session.configure_sensor_port(actor, node_id, sensor_slot, sensor_type, addr) {
                Ok(()) => {
                    if let Some(r) = mag_range {
                        if let Err(e) = session.set_sensor_mag_range(actor, node_id, sensor_slot, r) {
                            return Some(ToolCallResult::err_json("SENSOR_CONFIG_FAILED", e, None));
                        }
                    }
                    Some(ToolCallResult::ok_json(&json!({
                        "ok": true,
                        "bank": session.motor_bank_snapshot(),
                    })))
                }
                Err(e) => Some(ToolCallResult::err_json("SENSOR_CONFIG_FAILED", e, None)),
            }
        }
        "bareconfig_set_disable_mode" => {
            let Some(motor_slot) = args.get("motor_slot").and_then(|v| v.as_u64()).map(|v| v as usize) else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing 'motor_slot'",
                    None,
                ));
            };
            let Some(mode_str) = args.get("mode").and_then(|v| v.as_str()) else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing 'mode' ('coast' or 'brake')",
                    None,
                ));
            };
            let brake = match mode_str {
                "coast" | "Coast" | "COAST" => false,
                "brake" | "Brake" | "BRAKE" => true,
                _ => {
                    return Some(ToolCallResult::err_json(
                        "INVALID_ARGUMENT",
                        "Invalid 'mode': expected 'coast' or 'brake'",
                        None,
                    ));
                }
            };
            match session.set_disable_mode(actor, node_id, motor_slot, brake) {
                Ok(()) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "motor_slot": motor_slot,
                    "disable_mode": if brake { "brake" } else { "coast" },
                }))),
                Err(e) => Some(ToolCallResult::err_json("DISABLE_MODE_FAILED", e, None)),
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
        "bareconfig_i2c_proxy" => {
            let Some(i2c_addr) = args
                .get("i2c_addr")
                .and_then(|v| v.as_u64())
                .and_then(|v| u8::try_from(v).ok())
            else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing integer 'i2c_addr' (0x08..=0x7F)",
                    None,
                ));
            };
            let cmd = args
                .get("cmd")
                .and_then(|v| v.as_str())
                .unwrap_or("transfer");
            let reg = args.get("reg").and_then(|v| v.as_u64()).unwrap_or(0) as u8;
            let len = args.get("len").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let tx_data: Option<Vec<u8>> = args.get("data").and_then(|v| {
                v.as_array().map(|arr| {
                    arr.iter()
                        .filter_map(|x| x.as_u64().and_then(|n| u8::try_from(n).ok()))
                        .collect()
                })
            });
            match session.i2c_proxy(
                actor,
                node_id,
                cmd,
                i2c_addr,
                reg,
                len,
                tx_data.as_deref(),
            ) {
                Ok(result) => Some(ToolCallResult::ok_json(&json!({
                    "ok": result.ok,
                    "result": result,
                }))),
                Err(e) => Some(ToolCallResult::err_json("I2C_PROXY_FAILED", e, None)),
            }
        }
        "bareconfig_set_zero" => {
            let Some(motor_slot) = args
                .get("motor_slot")
                .and_then(|v| v.as_u64())
                .map(|v| v as usize)
            else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing required integer parameter 'motor_slot' (0..=3)",
                    None,
                ));
            };
            let mode_str = args
                .get("mode")
                .and_then(|v| v.as_str())
                .unwrap_or("")
                .trim()
                .to_ascii_lowercase();
            let mode_code = match mode_str.as_str() {
                "manual" => bareconfig_core::engine::registers::CMD_SET_ZERO_MANUAL,
                "midpoint" => bareconfig_core::engine::registers::CMD_SET_ZERO_MIDPOINT,
                _ => {
                    return Some(ToolCallResult::err_json(
                        "INVALID_ARGUMENT",
                        "Invalid 'mode': expected 'manual' or 'midpoint'",
                        None,
                    ));
                }
            };
            let save_nvm = args
                .get("save_nvm")
                .and_then(|v| v.as_bool())
                .unwrap_or(false);
            match session.set_zero_position(actor, node_id, motor_slot, mode_code, save_nvm) {
                Ok(mode_label) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "node_id": node_id.unwrap_or_else(|| session.active_node_id()),
                    "motor_slot": motor_slot,
                    "mode": mode_label,
                    "save_nvm": save_nvm,
                }))),
                Err(e) => Some(ToolCallResult::err_json("SET_ZERO_FAILED", e, None)),
            }
        }
        "bareconfig_host_calibrate_1dof" => {
            let defaults = HostCalib1DConfig::default();
            let cfg = HostCalib1DConfig {
                node_id,
                motor_slot: args
                    .get("motor_slot")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.motor_slot as u64) as u8,
                probe_voltage_v: args
                    .get("probe_voltage_v")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.probe_voltage_v),
                stall_delta_rad: args
                    .get("stall_delta_rad")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.stall_delta_rad),
                stall_hold_ms: args
                    .get("stall_hold_ms")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.stall_hold_ms),
                min_travel_ms: args
                    .get("min_travel_ms")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.min_travel_ms),
                max_seek_ms: args
                    .get("max_seek_ms")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.max_seek_ms),
                poll_interval_ms: args
                    .get("poll_interval_ms")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.poll_interval_ms),
                min_span_deg: args
                    .get("min_span_deg")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.min_span_deg),
                max_span_deg: args
                    .get("max_span_deg")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.max_span_deg),
                retract_ms: args
                    .get("retract_ms")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.retract_ms),
                apply_limits: args
                    .get("apply_limits")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(defaults.apply_limits),
                save_nvm: args
                    .get("save_nvm")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(defaults.save_nvm),
            };
            let report = run_host_calib_1dof(session, actor, &cfg);
            if report.valid {
                Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "report": report,
                })))
            } else {
                Some(ToolCallResult::err_json(
                    "HOST_CALIB_1DOF_FAILED",
                    report.error.clone().unwrap_or_else(|| "1-DOF sweep failed".to_string()),
                    Some(json!({ "report": report })),
                ))
            }
        }
        "bareconfig_host_calibrate_1dof_lut" => {
            let defaults = HostCalib1DLutConfig::default();
            let cfg = HostCalib1DLutConfig {
                node_id,
                motor_slot: args
                    .get("motor_slot")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.motor_slot as u64) as u8,
                probe_voltage_v: args
                    .get("probe_voltage_v")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.probe_voltage_v),
                mech_min_deg: args
                    .get("mech_min_deg")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.mech_min_deg),
                mech_max_deg: args
                    .get("mech_max_deg")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.mech_max_deg),
                knot_count: args
                    .get("knot_count")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.knot_count as u64) as usize,
                stall_delta_rad: args
                    .get("stall_delta_rad")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.stall_delta_rad),
                stall_hold_ms: args
                    .get("stall_hold_ms")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.stall_hold_ms),
                min_travel_ms: args
                    .get("min_travel_ms")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.min_travel_ms),
                min_active_travel_ms: args
                    .get("min_active_travel_ms")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.min_active_travel_ms),
                max_seek_ms: args
                    .get("max_seek_ms")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.max_seek_ms),
                poll_interval_ms: args
                    .get("poll_interval_ms")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.poll_interval_ms),
                settle_ms: args
                    .get("settle_ms")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.settle_ms),
                breakaway_delta_rad: args
                    .get("breakaway_delta_rad")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.breakaway_delta_rad),
                min_span_deg: args
                    .get("min_span_deg")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.min_span_deg),
                max_span_deg: args
                    .get("max_span_deg")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.max_span_deg),
                max_leg_asymmetry_rad: args
                    .get("max_leg_asymmetry_rad")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.max_leg_asymmetry_rad),
                max_hysteresis_rad: args
                    .get("max_hysteresis_rad")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.max_hysteresis_rad),
                reversal_tol_rad: args
                    .get("reversal_tol_rad")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.reversal_tol_rad),
                min_bus_voltage_v: args
                    .get("min_bus_voltage_v")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.min_bus_voltage_v),
                apply_limits: args
                    .get("apply_limits")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(defaults.apply_limits),
                save_nvm: args
                    .get("save_nvm")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(defaults.save_nvm),
            };
            let report = run_host_calib_1dof_lut(session, actor, &cfg);
            if report.valid {
                Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "report": report,
                })))
            } else {
                Some(ToolCallResult::err_json(
                    "HOST_CALIB_1DOF_LUT_FAILED",
                    report
                        .error
                        .clone()
                        .unwrap_or_else(|| "1-DOF LUT sweep failed".to_string()),
                    Some(json!({ "report": report })),
                ))
            }
        }
        "bareconfig_host_calibrate_2dof" => {
            let defaults = HostCalib2DConfig::default();
            let cfg = HostCalib2DConfig {
                node_id,
                motor_a: args
                    .get("motor_a")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.motor_a as u64) as u8,
                motor_b: args
                    .get("motor_b")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.motor_b as u64) as u8,
                sensor_slot: args
                    .get("sensor_slot")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.sensor_slot as u64) as u8,
                probe_voltage_v: args
                    .get("probe_voltage_v")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.probe_voltage_v),
                num_directions: args
                    .get("num_directions")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.num_directions as u64) as usize,
                stall_delta_mt: args
                    .get("stall_delta_mt")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.stall_delta_mt),
                stall_hold_ms: args
                    .get("stall_hold_ms")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.stall_hold_ms),
                min_travel_ms: args
                    .get("min_travel_ms")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.min_travel_ms),
                max_seek_ms: args
                    .get("max_seek_ms")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.max_seek_ms),
                poll_interval_ms: args
                    .get("poll_interval_ms")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(defaults.poll_interval_ms),
                min_span_mt: args
                    .get("min_span_mt")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32)
                    .unwrap_or(defaults.min_span_mt),
            };
            let report = run_host_calib_2dof(session, actor, &cfg);
            if report.valid {
                Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "report": report,
                })))
            } else {
                Some(ToolCallResult::err_json(
                    "HOST_CALIB_2DOF_FAILED",
                    report.error.clone().unwrap_or_else(|| "2-DOF sweep failed".to_string()),
                    Some(json!({ "report": report })),
                ))
            }
        }
        _ => None,
    }
}
