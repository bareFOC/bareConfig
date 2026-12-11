//! Autonomous workflow MCP Prompts guiding agents through safe robotics procedures.

use serde_json::Value;

use crate::protocol::{McpContent, McpPrompt, PromptArgument, PromptMessage, PromptResult};

pub fn list_prompts() -> Vec<McpPrompt> {
    vec![
        McpPrompt {
            name: "bringup_board".to_string(),
            description: "End-to-end autonomous board bring-up: discover adapters, validate .cfg pins, flash firmware, configure motors/sensors, calibrate, and verify health.".to_string(),
            arguments: vec![
                PromptArgument {
                    name: "board".to_string(),
                    description: "Board name (e.g. miniata, fishyservo)".to_string(),
                    required: true,
                },
                PromptArgument {
                    name: "transport".to_string(),
                    description: "Target transport (serial, serial-multibus, i2c, can, simulated)".to_string(),
                    required: false,
                },
            ],
        },
        McpPrompt {
            name: "calibrate_and_tune".to_string(),
            description: "Safely align electrical zero, tune PID or ADRC loop gains, run step-response benchmarks, and persist to NVM.".to_string(),
            arguments: vec![PromptArgument {
                name: "controller".to_string(),
                description: "Outer loop controller: pid or adrc".to_string(),
                required: false,
            }],
        },
        McpPrompt {
            name: "ci_hil_smoke_test".to_string(),
            description: "Deterministic CI/CD hardware-in-the-loop regression sequence verifying flash, safety guardrails, calibration, step tracking, and zero faults.".to_string(),
            arguments: vec![PromptArgument {
                name: "firmware_path".to_string(),
                description: "Optional path to firmware binary for flashing".to_string(),
                required: false,
            }],
        },
        McpPrompt {
            name: "diagnose_faults".to_string(),
            description: "Inspect active hardware faults, fault history FIFO, bus voltage, temperatures, and sensor CRC errors to recommend corrective actions.".to_string(),
            arguments: vec![],
        },
    ]
}

pub fn get_prompt(name: &str, args: &Value) -> Result<PromptResult, String> {
    let arg_str = |k: &str, default: &str| -> String {
        args.get(k)
            .and_then(|v| v.as_str())
            .filter(|s| !s.trim().is_empty())
            .unwrap_or(default)
            .to_string()
    };

    match name {
        "bringup_board" => {
            let board = arg_str("board", "miniata");
            let transport = arg_str("transport", "simulated");
            Ok(PromptResult {
                description: format!("Autonomous bring-up workflow for board '{board}'"),
                messages: vec![PromptMessage {
                    role: "user".to_string(),
                    content: McpContent::text(format!(
                        "Perform a safe autonomous bring-up for BareFOC board '{board}' over '{transport}':\n\
                         1. Call bareconfig_select_board(board='{board}') and bareconfig_check_cfg_pins to verify zero GPIO collisions.\n\
                         2. Call bareconfig_list_transports and bareconfig_connect(transport='{transport}').\n\
                         3. Call bareconfig_scan_nodes and read bareconfig://health to confirm zero active faults.\n\
                         4. Inspect bareconfig://motors, verify logical motor wiring ports, and run bareconfig_scan_sensors.\n\
                         5. Configure conservative safety limits with bareconfig_configure_safety_guardrails before energizing.\n\
                         6. Run bareconfig_run_calibration, verify alignment, then call bareconfig_save_nvm if nominal."
                    )),
                }],
            })
        }
        "calibrate_and_tune" => {
            let ctrl = arg_str("controller", "pid");
            Ok(PromptResult {
                description: format!("Calibrate and tune {ctrl} closed-loop response"),
                messages: vec![PromptMessage {
                    role: "user".to_string(),
                    content: McpContent::text(format!(
                        "Calibrate and tune the connected actuator using outer controller '{ctrl}':\n\
                         1. Check bareconfig://safety and bareconfig://health (abort if E-STOP latched or faults present).\n\
                         2. Run bareconfig_run_calibration with a safe align voltage (<= 3.0 V).\n\
                         3. Apply initial gains via bareconfig_tune_loop(outer_controller='{ctrl}').\n\
                         4. Execute bareconfig_run_step_benchmark(step_rad=1.0) and inspect rise_time_ms, settling_time_ms, and overshoot_pct.\n\
                         5. Iterate gains until overshoot_pct < 15% and steady_state_error_rad < 0.05, then disarm and save NVM."
                    )),
                }],
            })
        }
        "ci_hil_smoke_test" => {
            let fw = arg_str("firmware_path", "");
            let flash_step = if fw.is_empty() {
                "1. Run bareconfig_flash_firmware(backend='memory', dry_run=true, chip_name='STM32G431CB') to validate flash pipeline."
                    .to_string()
            } else {
                format!("1. Flash firmware '{fw}' via bareconfig_flash_firmware and verify clean completion.")
            };
            Ok(PromptResult {
                description: "CI/CD hardware-in-the-loop smoke test".to_string(),
                messages: vec![PromptMessage {
                    role: "user".to_string(),
                    content: McpContent::text(format!(
                        "Execute deterministic CI/CD HIL verification:\n\
                         {flash_step}\n\
                         2. Connect to target, scan nodes, and verify bareconfig://health reports nominal=true.\n\
                         3. Verify safety guardrails reject an out-of-envelope voltage command.\n\
                         4. Run bareconfig_run_calibration and bareconfig_run_step_benchmark(step_rad=0.75).\n\
                         5. Trigger bareconfig_emergency_stop, verify motion is blocked, clear E-STOP, and disconnect cleanly."
                    )),
                }],
            })
        }
        "diagnose_faults" => Ok(PromptResult {
            description: "Diagnose hardware faults and sensor health".to_string(),
            messages: vec![PromptMessage {
                role: "user".to_string(),
                content: McpContent::text(
                    "Diagnose the connected BareFOC board:\n\
                     1. Read bareconfig://health and bareconfig://telemetry.\n\
                     2. Summarize active_faults, fault_history, bus_voltage_v, temp_mosfet_c, temp_mcu_c, and sensor_crc_errors.\n\
                     3. Compare bus voltage and temperatures against safety_limits.\n\
                     4. Propose concrete remediation steps before clearing faults or re-enabling torque.",
                ),
            }],
        }),
        other => Err(format!("Unknown prompt '{other}'")),
    }
}
