//! Firmware and Bootloader flashing MCP tools (SWD, Serial, Multibus, I2C, CAN, Passthrough, Host OTA, In-Memory CI).

use bareconfig_core::services::{FlashBackend, FlashRequest, WorkbenchSession};
use serde_json::{json, Value};

use crate::protocol::{McpTool, ToolCallResult};

pub fn tools() -> Vec<McpTool> {
    let schema = json!({
        "type": "object",
        "properties": {
            "backend": {
                "type": "string",
                "enum": ["probe-rs", "serial-multibus", "serial", "i2c", "can", "passthrough", "host-ota", "memory"],
                "description": "Flashing backend transport"
            },
            "chip_name": { "type": "string", "description": "Target MCU chip name (e.g. STM32G431CB or ESP32-S3)" },
            "binary_path": { "type": "string", "description": "Path to compiled .bin or .elf firmware image" },
            "device": { "type": "string", "description": "Serial port, I2C bus, CAN interface, or passthrough endpoint (serial:// or udp://host:7779)" },
            "bus_id": { "type": "integer", "description": "Downstream passthrough bus ID (default 0x00 for I2C0; 0x10..=0x1F for UART/RS-485/single-wire)" },
            "baud": { "type": "integer", "description": "UART baud rate for serial/passthrough buses (default 115200)" },
            "address": { "type": "integer", "description": "Bus address for multibus/I2C (or target OTA slot for host-ota)" },
            "can_node_id": { "type": "integer", "description": "CAN node ID for SocketCAN flashing" },
            "preserve_nvm": { "type": "boolean", "description": "Preserve Sector 15 calibration NVM (default true)" },
            "verify": { "type": "boolean", "description": "Read-back verify flash CRC (default true)" },
            "dry_run": { "type": "boolean", "description": "Validate parameters and binary without writing hardware (default false)" },
            "request_bootloader": { "type": "boolean", "description": "Send app-to-bootloader entry command first (default false)" },
            "peripheral": { "type": "string", "description": "Optional bootloader host peripheral identifier" },
            "static_addr": { "type": "integer", "description": "Optional static 7-bit I2C bootloader address (0x08..0x77)" }
        },
        "required": ["backend", "chip_name"]
    });

    let host_ota_schema = json!({
        "type": "object",
        "properties": {
            "chip_name": { "type": "string", "description": "Host board MCU chip name (e.g. ESP32-S3 or ESP32-P4)" },
            "binary_path": { "type": "string", "description": "Path to compiled host firmware .bin image" },
            "device": { "type": "string", "description": "Passthrough endpoint (e.g. udp://192.168.4.1:7779 or serial:///dev/ttyACM0)" },
            "target_slot": { "type": "integer", "description": "Target inactive OTA partition slot (default 1)" },
            "verify": { "type": "boolean", "description": "Verify CRC-32 before committing (default true)" },
            "dry_run": { "type": "boolean", "description": "Validate parameters and binary without writing hardware (default false)" }
        },
        "required": ["chip_name", "device"]
    });

    vec![
        McpTool {
            name: "bareconfig_flash_firmware".to_string(),
            description: "Flash BareFOC application firmware via SWD, BareBoot Serial/Multibus, I2C, SocketCAN, Passthrough, or in-memory CI bus.".to_string(),
            input_schema: schema.clone(),
        },
        McpTool {
            name: "bareconfig_flash_bootloader".to_string(),
            description: "Flash a BareBoot bootloader image to a target MCU (disarms torque first; supports dry_run validation).".to_string(),
            input_schema: schema,
        },
        McpTool {
            name: "bareconfig_flash_host_ota".to_string(),
            description: "Self-update a host bridge board (e.g. ESP32-S3/P4) over Wi-Fi UDP or USB Serial via safety-gated OP_OTA_* opcodes.".to_string(),
            input_schema: host_ota_schema,
        },
    ]
}

fn build_request(
    args: &Value,
    is_bootloader: bool,
    force_backend: Option<FlashBackend>,
) -> Result<FlashRequest, String> {
    let backend = match force_backend {
        Some(b) => b,
        None => {
            let backend_str = args
                .get("backend")
                .and_then(|v| v.as_str())
                .unwrap_or("probe-rs");
            FlashBackend::from_str_name(backend_str)?
        }
    };
    let chip_name = args
        .get("chip_name")
        .or_else(|| args.get("chip"))
        .and_then(|v| v.as_str())
        .unwrap_or("STM32G431CB")
        .to_string();

    Ok(FlashRequest {
        backend,
        chip_name,
        binary_path: args
            .get("binary_path")
            .or_else(|| args.get("firmware_path"))
            .and_then(|v| v.as_str())
            .map(ToString::to_string),
        preserve_nvm: args
            .get("preserve_nvm")
            .and_then(|v| v.as_bool())
            .unwrap_or(true),
        verify: args.get("verify").and_then(|v| v.as_bool()).unwrap_or(true),
        dry_run: args.get("dry_run").and_then(|v| v.as_bool()).unwrap_or(false),
        is_bootloader,
        device: args
            .get("device")
            .or_else(|| args.get("port"))
            .and_then(|v| v.as_str())
            .map(ToString::to_string),
        bus_id: args
            .get("bus_id")
            .and_then(|v| v.as_u64())
            .map(|v| v as u8),
        baud: args.get("baud").and_then(|v| v.as_u64()).unwrap_or(115_200) as u32,
        address: args
            .get("address")
            .or_else(|| args.get("target_slot"))
            .and_then(|v| v.as_u64())
            .map(|v| v as u8),
        can_node_id: args
            .get("can_node_id")
            .and_then(|v| v.as_u64())
            .map(|v| v as u32),
        peripheral: args
            .get("peripheral")
            .and_then(|v| v.as_str())
            .map(ToString::to_string),
        static_addr: args
            .get("static_addr")
            .and_then(|v| v.as_u64())
            .map(|v| v as u8),
        request_bootloader: args
            .get("request_bootloader")
            .and_then(|v| v.as_bool())
            .unwrap_or(false),
    })
}

pub fn dispatch(
    session: &WorkbenchSession,
    actor: &str,
    name: &str,
    args: &Value,
) -> Option<ToolCallResult> {
    let (is_bootloader, force_backend) = match name {
        "bareconfig_flash_firmware" => (false, None),
        "bareconfig_flash_bootloader" => (true, None),
        "bareconfig_flash_host_ota" => (false, Some(FlashBackend::HostOta)),
        _ => return None,
    };

    let req = match build_request(args, is_bootloader, force_backend) {
        Ok(r) => r,
        Err(e) => return Some(ToolCallResult::err_json("INVALID_ARGUMENT", e, None)),
    };

    match session.flash_firmware(actor, &req) {
        Ok(report) => Some(ToolCallResult::ok_json(&json!({
            "ok": true,
            "report": report,
        }))),
        Err(e) => Some(ToolCallResult::err_json("FLASH_FAILED", e, None)),
    }
}
