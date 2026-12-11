//! End-to-end headless autonomous MCP workflow integration test.
//!
//! Exercises all 6 domains, all 7 `bareconfig://` resources, all 4 workflow prompts,
//! safety guardrail enforcement, and E-STOP latch/clear without any GUI crate.

use std::sync::Arc;

use bareconfig_core::services::{SessionConfig, WorkbenchSession};
use bareconfig_mcp::protocol::JsonRpcRequest;
use bareconfig_mcp::McpRouter;
use serde_json::{json, Value};

fn call_tool(router: &McpRouter, name: &str, args: Value) -> (bool, Value) {
    let req = JsonRpcRequest {
        jsonrpc: Some("2.0".to_string()),
        id: Some(json!(1)),
        method: "tools/call".to_string(),
        params: json!({
            "name": name,
            "arguments": args
        }),
    };
    let resp = router.handle_request(req).expect("response expected");
    let result = resp.result.expect("result expected");
    let is_error = result
        .get("isError")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let text = result["content"][0]["text"].as_str().unwrap_or("{}");
    let parsed: Value = serde_json::from_str(text).unwrap_or_else(|_| json!({ "raw": text }));
    (is_error, parsed)
}

#[test]
fn full_autonomous_ci_workflow_over_mcp_router() {
    let session = WorkbenchSession::new(SessionConfig::default());
    let router = McpRouter::new(Arc::clone(&session), "ci-agent");

    // 1. Initialize & list tools/resources/prompts
    let init = router
        .handle_request(JsonRpcRequest {
            jsonrpc: Some("2.0".to_string()),
            id: Some(json!(1)),
            method: "initialize".to_string(),
            params: json!({}),
        })
        .unwrap();
    assert_eq!(init.result.unwrap()["protocolVersion"], "2025-03-26");

    let tools_resp = router
        .handle_request(JsonRpcRequest {
            jsonrpc: Some("2.0".to_string()),
            id: Some(json!(2)),
            method: "tools/list".to_string(),
            params: json!({}),
        })
        .unwrap();
    let tool_count = tools_resp.result.unwrap()["tools"].as_array().unwrap().len();
    assert!(tool_count >= 35, "Expected >=35 MCP tools, got {tool_count}");

    // 2. Select board, check GPIO pins, patch .cfg
    let (err, sel) = call_tool(&router, "bareconfig_select_board", json!({ "board": "miniata" }));
    assert!(!err, "select_board failed: {sel}");

    let (err, pin_rep) = call_tool(&router, "bareconfig_check_cfg_pins", json!({}));
    assert!(!err);
    assert_eq!(pin_rep["report"]["valid"], true);

    let (err, patched) = call_tool(
        &router,
        "bareconfig_patch_cfg",
        json!({ "section": "defaults", "key": "pole_pairs", "value": "11" }),
    );
    assert!(!err, "patch_cfg failed: {patched}");

    // 3. Connect simulated & scan nodes
    let (err, conn) = call_tool(
        &router,
        "bareconfig_connect",
        json!({ "transport": "simulated", "node_id": 1 }),
    );
    assert!(!err, "connect failed: {conn}");
    assert_eq!(conn["connection"]["connected"], true);

    let (err, scan) = call_tool(&router, "bareconfig_scan_nodes", json!({}));
    assert!(!err, "scan_nodes failed: {scan}");

    // 4. Flash dry-run validation & negative missing-binary test
    let (err, dry) = call_tool(
        &router,
        "bareconfig_flash_firmware",
        json!({ "backend": "memory", "chip_name": "STM32G431CB", "dry_run": true }),
    );
    assert!(!err, "dry-run flash failed: {dry}");
    let (err, missing) = call_tool(
        &router,
        "bareconfig_flash_firmware",
        json!({ "backend": "memory", "chip_name": "STM32G431CB", "dry_run": false }),
    );
    assert!(err, "missing binary must fail: {missing}");

    // 5. Update motor & configure joint 0 in place
    let (err, upd) = call_tool(
        &router,
        "bareconfig_update_motor",
        json!({ "slot": 0, "name": "Shoulder BLDC", "pole_pairs": 11 }),
    );
    assert!(!err, "update_motor failed: {upd}");

    let (err, jcfg) = call_tool(
        &router,
        "bareconfig_configure_joint",
        json!({
            "index": 0,
            "name": "shoulder",
            "kind": "single",
            "motor_slots": [0],
            "gear_ratio": 6.0,
            "soft_min_deg": -90.0,
            "soft_max_deg": 90.0
        }),
    );
    assert!(!err, "configure_joint failed: {jcfg}");

    // 6. Calibration, loop tuning, step benchmark
    let (err, cal) = call_tool(
        &router,
        "bareconfig_run_calibration",
        json!({ "align_voltage_v": 2.5 }),
    );
    assert!(!err, "calibration failed: {cal}");

    let (err, tune) = call_tool(
        &router,
        "bareconfig_tune_loop",
        json!({ "outer_controller": "adrc", "adrc_omega_c": 18.0, "adrc_omega_o": 72.0 }),
    );
    assert!(!err, "tune_loop failed: {tune}");

    let (err, bench) = call_tool(
        &router,
        "bareconfig_run_step_benchmark",
        json!({ "step_rad": 0.75, "duration_ms": 200 }),
    );
    assert!(!err, "step benchmark failed: {bench}");

    // 7. Guardrail enforcement & E-STOP latch/clear
    let (err, over_v) = call_tool(
        &router,
        "bareconfig_drive_motion",
        json!({ "mode": "voltage", "target": 48.0 }),
    );
    assert!(err, "excess voltage must be rejected: {over_v}");

    let (err, estop) = call_tool(
        &router,
        "bareconfig_emergency_stop",
        json!({ "reason": "CI safety check" }),
    );
    assert!(!err);
    assert_eq!(estop["safety"]["estop_latched"], true);

    let (err, blocked) = call_tool(
        &router,
        "bareconfig_drive_motion",
        json!({ "mode": "position", "target": 0.5 }),
    );
    assert!(err, "motion while E-STOP latched must fail: {blocked}");

    let (err, cleared) = call_tool(&router, "bareconfig_clear_estop", json!({ "confirm": true }));
    assert!(!err);
    assert_eq!(cleared["safety"]["estop_latched"], false);

    // 8. Verify all 7 MCP resources & all 4 prompts
    let res_list = router
        .handle_request(JsonRpcRequest {
            jsonrpc: Some("2.0".to_string()),
            id: Some(json!(10)),
            method: "resources/list".to_string(),
            params: json!({}),
        })
        .unwrap()
        .result
        .unwrap();
    let resources = res_list["resources"].as_array().unwrap();
    assert_eq!(resources.len(), 7);
    for r in resources {
        let uri = r["uri"].as_str().unwrap();
        let read = router
            .handle_request(JsonRpcRequest {
                jsonrpc: Some("2.0".to_string()),
                id: Some(json!(11)),
                method: "resources/read".to_string(),
                params: json!({ "uri": uri }),
            })
            .unwrap();
        assert!(read.error.is_none(), "Failed reading resource {uri}: {:?}", read.error);
    }

    let prompt_list = router
        .handle_request(JsonRpcRequest {
            jsonrpc: Some("2.0".to_string()),
            id: Some(json!(20)),
            method: "prompts/list".to_string(),
            params: json!({}),
        })
        .unwrap()
        .result
        .unwrap();
    let prompts = prompt_list["prompts"].as_array().unwrap();
    assert_eq!(prompts.len(), 4);
    for p in prompts {
        let pname = p["name"].as_str().unwrap();
        let got = router
            .handle_request(JsonRpcRequest {
                jsonrpc: Some("2.0".to_string()),
                id: Some(json!(21)),
                method: "prompts/get".to_string(),
                params: json!({ "name": pname, "arguments": { "board": "miniata" } }),
            })
            .unwrap();
        assert!(got.error.is_none(), "Failed getting prompt {pname}: {:?}", got.error);
    }

    // 9. Clean disconnect
    let (err, _) = call_tool(&router, "bareconfig_disconnect", json!({}));
    assert!(!err);
}
