//! Calibration, closed-loop & open-loop motion control, PID/ADRC tuning, step benchmarks, and telemetry sampling MCP tools.

use bareconfig_core::services::{LoopTuningPatch, MotionCommandInput, WorkbenchSession};
use serde_json::{json, Value};

use crate::protocol::{McpTool, ToolCallResult};

pub fn tools() -> Vec<McpTool> {
    vec![
        McpTool {
            name: "bareconfig_run_calibration".to_string(),
            description: "Run electrical zero alignment & pole-pair verification (guarded by voltage safety limit and motion lease).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer" },
                    "motor_slot": { "type": "integer", "description": "Optional specific motor slot (0..3)" },
                    "expected_pole_pairs": { "type": "integer", "description": "Expected pole pairs (default 7)" },
                    "align_voltage_v": { "type": "number", "description": "Alignment phase voltage in Volts (default 3.0)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_set_torque_enable".to_string(),
            description: "Arm (true) or coast/disarm (false) the inverter power stage on a node.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "enable": { "type": "boolean" },
                    "node_id": { "type": "integer" }
                },
                "required": ["enable"]
            }),
        },
        McpTool {
            name: "bareconfig_drive_motion".to_string(),
            description: "Command actuator motion in position, velocity, current, voltage, or open_loop mode (enforces SafetySupervisor limits & renews lease).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "mode": { "type": "string", "enum": ["position", "velocity", "current", "voltage", "open_loop"] },
                    "target": { "type": "number", "description": "Target rad, rad/s, A, or V depending on mode" },
                    "motor_slot": { "type": "integer" },
                    "open_loop_voltage_v": { "type": "number", "description": "Voltage for open_loop velocity mode (default 2.0 V)" },
                    "node_id": { "type": "integer" }
                },
                "required": ["mode", "target"]
            }),
        },
        McpTool {
            name: "bareconfig_tune_loop".to_string(),
            description: "Update PID or ADRC outer-loop controller mode, gains, and trapezoidal motion profile parameters.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer" },
                    "joint_index": { "type": "integer" },
                    "outer_controller": { "type": "string", "enum": ["pid", "adrc"] },
                    "pos_kp": { "type": "number" },
                    "pos_ki": { "type": "number" },
                    "pos_kd": { "type": "number" },
                    "vel_kp": { "type": "number" },
                    "vel_ki": { "type": "number" },
                    "profile_velocity": { "type": "number" },
                    "profile_acceleration": { "type": "number" },
                    "adrc_omega_c": { "type": "number" },
                    "adrc_omega_o": { "type": "number" },
                    "adrc_b0": { "type": "number" },
                    "adrc_limit": { "type": "number" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_run_step_benchmark".to_string(),
            description: "Command a position step and compute rise time, settling time, overshoot, and steady-state error from live sampled telemetry.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "step_rad": { "type": "number", "description": "Step displacement in radians (e.g. 1.0)" },
                    "duration_ms": { "type": "integer", "description": "Sampling window in ms (150..4000, default 450)" },
                    "node_id": { "type": "integer" }
                },
                "required": ["step_rad"]
            }),
        },
        McpTool {
            name: "bareconfig_sample_telemetry".to_string(),
            description: "Return the most recent live telemetry samples (position, velocity, Iq/Id, bus V/A, MOSFET/MCU temps).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "count": { "type": "integer", "description": "Number of recent samples (default 16)" }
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
        "bareconfig_run_calibration" => {
            let slot = args
                .get("motor_slot")
                .and_then(|v| v.as_u64())
                .map(|v| v as usize);
            let pp = args
                .get("expected_pole_pairs")
                .and_then(|v| v.as_u64())
                .map(|v| v as u16);
            let volt = args
                .get("align_voltage_v")
                .and_then(|v| v.as_f64())
                .map(|v| v as f32);
            match session.run_calibration(actor, node_id, slot, pp, volt) {
                Ok(report) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "report": report,
                    "safety": session.safety_status(),
                }))),
                Err(e) => Some(ToolCallResult::err_json("CALIBRATION_FAILED", e, None)),
            }
        }
        "bareconfig_set_torque_enable" => {
            let Some(enable) = args.get("enable").and_then(|v| v.as_bool()) else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing required boolean 'enable'",
                    None,
                ));
            };
            match session.set_torque_enable(actor, node_id, enable) {
                Ok(()) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "torque_enabled": enable,
                    "safety": session.safety_status(),
                }))),
                Err(e) => Some(ToolCallResult::err_json("SAFETY_BLOCKED", e, None)),
            }
        }
        "bareconfig_drive_motion" => {
            let mode = args
                .get("mode")
                .and_then(|v| v.as_str())
                .unwrap_or("")
                .to_string();
            let Some(target) = args.get("target").and_then(|v| v.as_f64()).map(|v| v as f32) else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing numeric 'target'",
                    None,
                ));
            };
            let input = MotionCommandInput {
                mode,
                target,
                motor_slot: args
                    .get("motor_slot")
                    .and_then(|v| v.as_u64())
                    .map(|v| v as usize),
                open_loop_voltage_v: args
                    .get("open_loop_voltage_v")
                    .and_then(|v| v.as_f64())
                    .map(|v| v as f32),
            };
            match session.drive_motion(actor, node_id, input) {
                Ok(lease_secs) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "lease_secs": lease_secs,
                    "safety": session.safety_status(),
                }))),
                Err(e) => Some(ToolCallResult::err_json("MOTION_REJECTED", e, None)),
            }
        }
        "bareconfig_tune_loop" => {
            let f = |k: &str| args.get(k).and_then(|v| v.as_f64()).map(|n| n as f32);
            let patch = LoopTuningPatch {
                outer_controller: args
                    .get("outer_controller")
                    .and_then(|v| v.as_str())
                    .map(ToString::to_string),
                joint_index: args
                    .get("joint_index")
                    .and_then(|v| v.as_u64())
                    .map(|n| n as usize),
                pos_kp: f("pos_kp"),
                pos_ki: f("pos_ki"),
                pos_kd: f("pos_kd"),
                vel_kp: f("vel_kp"),
                vel_ki: f("vel_ki"),
                profile_velocity: f("profile_velocity"),
                profile_acceleration: f("profile_acceleration"),
                adrc_omega_c: f("adrc_omega_c"),
                adrc_omega_o: f("adrc_omega_o"),
                adrc_b0: f("adrc_b0"),
                adrc_limit: f("adrc_limit"),
            };
            match session.tune_loop(actor, node_id, patch) {
                Ok(writes) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "registers_written": writes.len(),
                }))),
                Err(e) => Some(ToolCallResult::err_json("TUNING_FAILED", e, None)),
            }
        }
        "bareconfig_run_step_benchmark" => {
            let Some(step_rad) = args
                .get("step_rad")
                .and_then(|v| v.as_f64())
                .map(|v| v as f32)
            else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing numeric 'step_rad'",
                    None,
                ));
            };
            let dur = args
                .get("duration_ms")
                .and_then(|v| v.as_u64())
                .unwrap_or(450);
            match session.run_step_benchmark(actor, node_id, step_rad, dur) {
                Ok(report) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "report": report,
                }))),
                Err(e) => Some(ToolCallResult::err_json("BENCHMARK_FAILED", e, None)),
            }
        }
        "bareconfig_sample_telemetry" => {
            let count = args
                .get("count")
                .and_then(|v| v.as_u64())
                .unwrap_or(16) as usize;
            let samples = session.sample_telemetry(count);
            Some(ToolCallResult::ok_json(&json!({
                "ok": true,
                "count": samples.len(),
                "latest": session.latest_telemetry(),
                "samples": samples,
            })))
        }
        _ => None,
    }
}
