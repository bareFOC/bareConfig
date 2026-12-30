//! Joints & Kinematics MCP tools (Single, Differential, Parallel 2-DOF/3-DOF, Homing, Drive).

use bareconfig_core::engine::worker::HomingStrategy;
use bareconfig_core::services::{JointConfigInput, JointKind, WorkbenchSession};
use serde_json::{json, Value};

use crate::protocol::{McpTool, ToolCallResult};

pub fn tools() -> Vec<McpTool> {
    vec![
        McpTool {
            name: "bareconfig_list_joints".to_string(),
            description: "List all configured logical joints, kinematic coupling modes, gear ratios, soft limits, and homing states.".to_string(),
            input_schema: json!({ "type": "object", "properties": {} }),
        },
        McpTool {
            name: "bareconfig_configure_joint".to_string(),
            description: "Create or update a single or coupled joint (single, differential, parallel_2dof, parallel_3dof) with exclusive motor ownership.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "index": { "type": "integer", "description": "Optional existing joint index to update in place" },
                    "name": { "type": "string" },
                    "kind": { "type": "string", "enum": ["single", "differential", "parallel_2dof", "parallel_3dof"] },
                    "motor_slots": { "type": "array", "items": { "type": "integer" } },
                    "gear_ratio": { "type": "number" },
                    "soft_min_deg": { "type": "number" },
                    "soft_max_deg": { "type": "number" },
                    "homing_offset_rad": { "type": "number" },
                    "diff_matrix": { "type": "array", "items": { "type": "number" } },
                    "linkage_lengths_mm": { "type": "array", "items": { "type": "number" } },
                    "node_id": { "type": "integer" }
                },
                "required": ["name", "kind", "motor_slots"]
            }),
        },
        McpTool {
            name: "bareconfig_remove_joint".to_string(),
            description: "Remove a configured joint definition by index.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "joint_index": { "type": "integer" }
                },
                "required": ["joint_index"]
            }),
        },
        McpTool {
            name: "bareconfig_home_joint".to_string(),
            description: "Start or abort an automated hard-stop homing sweep on a joint (guarded by SafetySupervisor).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "joint_index": { "type": "integer" },
                    "strategy": { "type": "string", "enum": ["both_stops_center", "min_stop_zero", "max_stop"] },
                    "current_limit_a": { "type": "number" },
                    "speed_rad_s": { "type": "number" },
                    "margin_deg": { "type": "number" },
                    "abort": { "type": "boolean" },
                    "node_id": { "type": "integer" }
                },
                "required": ["joint_index"]
            }),
        },
        McpTool {
            name: "bareconfig_drive_joint".to_string(),
            description: "Drive a joint to target angle(s) in degrees (or velocity in rad/s when velocity_mode=true), respecting soft limits and safety guardrails.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "joint_index": { "type": "integer" },
                    "targets_deg": { "type": "array", "items": { "type": "number" } },
                    "velocity_mode": { "type": "boolean" },
                    "node_id": { "type": "integer" }
                },
                "required": ["joint_index", "targets_deg"]
            }),
        },
        McpTool {
            name: "bareconfig_run_2dof_calibration".to_string(),
            description: "Start, finish, or abort 2-DOF workspace boundary calibration on a MultiBus node (auto_sweep -> MB_CALIB_CMD=9, freedrive -> 10, finish_freedrive -> 7, abort -> 2).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer" },
                    "mode": { "type": "string", "enum": ["auto_sweep", "freedrive", "finish_freedrive", "abort"] },
                    "probe_limit_a": { "type": "number", "description": "Probe current limit in amps (default 0.8)" },
                    "sweep_vel_rad_s": { "type": "number", "description": "Perimeter sweep velocity in rad/s (default 1.0)" },
                    "stall_thresh": { "type": "number", "description": "Stall detection velocity threshold (default 0.15)" },
                    "margin_deg": { "type": "number", "description": "Boundary inset margin in degrees (default 3.0)" }
                },
                "required": ["mode"]
            }),
        },
        McpTool {
            name: "bareconfig_read_boundary_lut".to_string(),
            description: "Read the 16-ray 2-DOF BoundaryLut2D table (enabled, center alpha/beta, margin, ray_progress, and all 16 rays) in both radians and degrees.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer" }
                }
            }),
        },
    ]
}

fn parse_array4(v: Option<&Value>) -> Option<[f32; 4]> {
    let arr = v?.as_array()?;
    if arr.len() != 4 {
        return None;
    }
    Some([
        arr[0].as_f64()? as f32,
        arr[1].as_f64()? as f32,
        arr[2].as_f64()? as f32,
        arr[3].as_f64()? as f32,
    ])
}

pub fn dispatch(
    session: &WorkbenchSession,
    actor: &str,
    name: &str,
    args: &Value,
) -> Option<ToolCallResult> {
    let node_id = args.get("node_id").and_then(|v| v.as_u64()).map(|v| v as u8);
    match name {
        "bareconfig_list_joints" => Some(ToolCallResult::ok_json(&json!({
            "ok": true,
            "joints": session.list_joints(),
        }))),
        "bareconfig_configure_joint" => {
            let jname = args
                .get("name")
                .and_then(|v| v.as_str())
                .unwrap_or("joint")
                .to_string();
            let kind_str = args
                .get("kind")
                .and_then(|v| v.as_str())
                .unwrap_or("single");
            let kind = match JointKind::from_str_name(kind_str) {
                Ok(k) => k,
                Err(e) => return Some(ToolCallResult::err_json("INVALID_ARGUMENT", e, None)),
            };
            let motor_slots: Vec<usize> = args
                .get("motor_slots")
                .and_then(|v| v.as_array())
                .map(|arr| {
                    arr.iter()
                        .filter_map(|x| x.as_u64().map(|n| n as usize))
                        .collect()
                })
                .unwrap_or_default();
            let input = JointConfigInput {
                index: args
                    .get("index")
                    .and_then(|v| v.as_u64())
                    .map(|n| n as usize),
                name: jname,
                kind,
                motor_slots,
                gear_ratio: args
                    .get("gear_ratio")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(1.0) as f32,
                diff_matrix: parse_array4(args.get("diff_matrix")),
                linkage_lengths_mm: parse_array4(args.get("linkage_lengths_mm")),
                soft_min_deg: args
                    .get("soft_min_deg")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(-180.0) as f32,
                soft_max_deg: args
                    .get("soft_max_deg")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(180.0) as f32,
                homing_offset_rad: args
                    .get("homing_offset_rad")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0) as f32,
            };
            match session.configure_joint(actor, node_id, input) {
                Ok(joint) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "joint": joint,
                    "joints": session.list_joints(),
                }))),
                Err(e) => Some(ToolCallResult::err_json("JOINT_CONFIG_FAILED", e, None)),
            }
        }
        "bareconfig_remove_joint" => {
            let Some(idx) = args
                .get("joint_index")
                .and_then(|v| v.as_u64())
                .map(|n| n as usize)
            else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing 'joint_index'",
                    None,
                ));
            };
            match session.remove_joint(actor, idx) {
                Ok(removed) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "removed": removed,
                    "joints": session.list_joints(),
                }))),
                Err(e) => Some(ToolCallResult::err_json("JOINT_REMOVE_FAILED", e, None)),
            }
        }
        "bareconfig_home_joint" => {
            let Some(idx) = args
                .get("joint_index")
                .and_then(|v| v.as_u64())
                .map(|n| n as usize)
            else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing 'joint_index'",
                    None,
                ));
            };
            let strategy = match args
                .get("strategy")
                .and_then(|v| v.as_str())
                .unwrap_or("both_stops_center")
                .to_ascii_lowercase()
                .as_str()
            {
                "min_stop_zero" | "min" => HomingStrategy::MinStopZero,
                "max_stop" | "max" => HomingStrategy::MaxStop,
                _ => HomingStrategy::BothStopsCenter,
            };
            let current_limit_a = args
                .get("current_limit_a")
                .and_then(|v| v.as_f64())
                .unwrap_or(1.5) as f32;
            let speed_rad_s = args
                .get("speed_rad_s")
                .and_then(|v| v.as_f64())
                .unwrap_or(1.5) as f32;
            let margin_deg = args
                .get("margin_deg")
                .and_then(|v| v.as_f64())
                .unwrap_or(5.0) as f32;
            let abort = args.get("abort").and_then(|v| v.as_bool()).unwrap_or(false);
            match session.home_joint(
                actor,
                node_id,
                idx,
                strategy,
                current_limit_a,
                speed_rad_s,
                margin_deg,
                abort,
            ) {
                Ok(()) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "joint_index": idx,
                    "abort": abort,
                    "safety": session.safety_status(),
                }))),
                Err(e) => Some(ToolCallResult::err_json("HOMING_FAILED", e, None)),
            }
        }
        "bareconfig_drive_joint" => {
            let Some(idx) = args
                .get("joint_index")
                .and_then(|v| v.as_u64())
                .map(|n| n as usize)
            else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing 'joint_index'",
                    None,
                ));
            };
            let targets: Vec<f32> = args
                .get("targets_deg")
                .and_then(|v| v.as_array())
                .map(|arr| {
                    arr.iter()
                        .filter_map(|x| x.as_f64().map(|n| n as f32))
                        .collect()
                })
                .unwrap_or_default();
            let vel_mode = args
                .get("velocity_mode")
                .and_then(|v| v.as_bool())
                .unwrap_or(false);
            match session.drive_joint(actor, node_id, idx, &targets, vel_mode) {
                Ok(()) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "joint_index": idx,
                    "targets_deg": targets,
                    "velocity_mode": vel_mode,
                    "safety": session.safety_status(),
                }))),
                Err(e) => Some(ToolCallResult::err_json("JOINT_DRIVE_FAILED", e, None)),
            }
        }
        "bareconfig_run_2dof_calibration" => {
            let Some(mode) = args.get("mode").and_then(|v| v.as_str()) else {
                return Some(ToolCallResult::err_json(
                    "INVALID_ARGUMENT",
                    "Missing 'mode' ('auto_sweep', 'freedrive', 'finish_freedrive', or 'abort')",
                    None,
                ));
            };
            let probe_limit_a = args
                .get("probe_limit_a")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.8) as f32;
            let sweep_vel_rad_s = args
                .get("sweep_vel_rad_s")
                .and_then(|v| v.as_f64())
                .unwrap_or(1.0) as f32;
            let stall_thresh = args
                .get("stall_thresh")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.15) as f32;
            let margin_deg = args
                .get("margin_deg")
                .and_then(|v| v.as_f64())
                .unwrap_or(3.0) as f32;
            match session.run_2dof_calibration(
                actor,
                node_id,
                mode,
                probe_limit_a,
                sweep_vel_rad_s,
                stall_thresh,
                margin_deg,
            ) {
                Ok(result) => Some(ToolCallResult::ok_json(&json!({
                    "ok": true,
                    "result": result,
                    "safety": session.safety_status(),
                }))),
                Err(e) => Some(ToolCallResult::err_json("CALIB_2DOF_FAILED", e, None)),
            }
        }
        "bareconfig_read_boundary_lut" => match session.read_boundary_lut(node_id) {
            Ok(lut) => Some(ToolCallResult::ok_json(&json!({
                "ok": true,
                "boundary_lut": lut,
            }))),
            Err(e) => Some(ToolCallResult::err_json("BOUNDARY_LUT_READ_FAILED", e, None)),
        },
        _ => None,
    }
}
