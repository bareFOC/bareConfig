//! Unified real Firmware & Bootloader flashing service for headless MCP, CLI, and GUI.
//!
//! Supports `probe-rs` SWD, `serial-multibus`, `serial`, `i2c`, `can`, `passthrough`,
//! and `memory` (in-memory simulated BareBoot bus for CI). Never fakes success:
//! a missing binary always fails unless `dry_run == true`.

use serde::{Deserialize, Serialize};
#[cfg(not(target_arch = "wasm32"))]
use std::time::Duration;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum FlashBackend {
    ProbeRs,
    SerialMultibus,
    Serial,
    I2c,
    Can,
    Passthrough,
    HostOta,
    Memory,
}

impl FlashBackend {
    pub fn from_str_name(raw: &str) -> Result<Self, String> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "probe-rs" | "swd" | "probe_rs" => Ok(Self::ProbeRs),
            "serial-multibus" | "multibus" | "serial_multibus" => Ok(Self::SerialMultibus),
            "serial" | "uart" => Ok(Self::Serial),
            "i2c" => Ok(Self::I2c),
            "can" | "socketcan" => Ok(Self::Can),
            "passthrough" | "udp" => Ok(Self::Passthrough),
            "host-ota" | "host_ota" | "ota" => Ok(Self::HostOta),
            "memory" | "in-memory" | "sim" | "simulated" => Ok(Self::Memory),
            other => Err(format!(
                "Unsupported flash backend '{other}'. Expected probe-rs, serial-multibus, serial, i2c, can, passthrough, host-ota, or memory"
            )),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FlashRequest {
    pub backend: FlashBackend,
    pub chip_name: String,
    pub binary_path: Option<String>,
    pub preserve_nvm: bool,
    pub verify: bool,
    pub dry_run: bool,
    pub is_bootloader: bool,
    pub device: Option<String>,
    pub bus_id: Option<u8>,
    pub baud: u32,
    pub address: Option<u8>,
    pub can_node_id: Option<u32>,
    pub peripheral: Option<String>,
    pub static_addr: Option<u8>,
    pub request_bootloader: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FlashReport {
    pub status: String,
    pub backend: FlashBackend,
    pub chip_name: String,
    pub is_bootloader: bool,
    pub binary_path: Option<String>,
    pub bytes_written: usize,
    pub preserve_nvm: bool,
    pub verify: bool,
    pub dry_run: bool,
    pub peripheral: Option<String>,
    pub static_addr: Option<String>,
    pub logs: Vec<String>,
}

/// Validates and executes a firmware or bootloader flash operation.
pub fn execute_flash(req: &FlashRequest) -> Result<FlashReport, String> {
    if req.chip_name.trim().is_empty() {
        return Err("chip_name must not be empty".to_string());
    }
    if let Some(addr) = req.static_addr {
        if !(0x08..=0x77).contains(&addr) {
            return Err(format!(
                "static_addr 0x{addr:02X} out of valid 7-bit I2C range 0x08..=0x77"
            ));
        }
    }

    let static_addr_hex = req.static_addr.map(|a| format!("0x{a:02X}"));

    if req.dry_run {
        let mut logs = vec![format!(
            "Dry-run validated: backend={:?}, chip={}, bootloader={}, preserve_nvm={}, verify={}",
            req.backend, req.chip_name, req.is_bootloader, req.preserve_nvm, req.verify
        )];
        let bytes_len = if let Some(path) = &req.binary_path {
            let meta = std::fs::metadata(path)
                .map_err(|e| format!("Dry-run failed: cannot read binary '{path}': {e}"))?;
            logs.push(format!("Binary verified on disk: {path} ({} bytes)", meta.len()));
            meta.len() as usize
        } else {
            0
        };
        return Ok(FlashReport {
            status: "dry_run_validated".to_string(),
            backend: req.backend,
            chip_name: req.chip_name.clone(),
            is_bootloader: req.is_bootloader,
            binary_path: req.binary_path.clone(),
            bytes_written: bytes_len,
            preserve_nvm: req.preserve_nvm,
            verify: req.verify,
            dry_run: true,
            peripheral: req.peripheral.clone(),
            static_addr: static_addr_hex,
            logs,
        });
    }

    let bin_path = req
        .binary_path
        .as_deref()
        .filter(|s| !s.trim().is_empty())
        .ok_or_else(|| {
            "Missing required binary_path. Pass a valid firmware/bootloader binary path or set dry_run=true."
                .to_string()
        })?;

    let bytes = std::fs::read(bin_path)
        .map_err(|e| format!("Failed to read binary '{bin_path}': {e}"))?;
    if bytes.is_empty() {
        return Err(format!("Binary file '{bin_path}' is empty"));
    }

    #[cfg(target_arch = "wasm32")]
    {
        let _ = bytes;
        Err("Direct native flash execution is unavailable on wasm32; use WebSerial or native bareconfig-mcp.".to_string())
    }

    #[cfg(not(target_arch = "wasm32"))]
    {
        let mut logs = Vec::new();
        match req.backend {
            FlashBackend::Memory => {
                let bus = bareboot_client::InMemoryBus::new_simulated();
                bareboot_client::run_flash(
                    bus,
                    &bytes,
                    5,
                    req.verify,
                    |_| {},
                    |line| logs.push(line),
                )
                .map_err(|e| format!("In-memory BareBoot flash failed: {e}"))?;
            }
            FlashBackend::Passthrough => {
                let endpoint = req
                    .device
                    .as_deref()
                    .filter(|s| !s.trim().is_empty())
                    .ok_or("passthrough flash requires device/endpoint (e.g. serial:///dev/ttyACM0 or udp://host:7779)")?;
                let timeout = Duration::from_secs(2);
                let bus_id = req.bus_id.unwrap_or(0x00);
                let target_node = req.address;
                if req.request_bootloader {
                    if let Ok(mut b) = bareboot_client::open_passthrough(endpoint, timeout) {
                        b = b.with_bus(bus_id);
                        if let Some(node) = target_node {
                            b = b.with_node(node);
                        }
                        if req.baud > 0 && bus_id >= bareboot_passthrough::BUS_UART_BASE {
                            let _ = b.session_mut().configure_bus(bus_id, req.baud, 0);
                        }
                        let _ = b.enter_bootloader();
                    }
                }
                let mut bus = if let Some(node) = target_node {
                    bareboot_client::open_passthrough_node(endpoint, node, timeout)
                } else {
                    bareboot_client::open_passthrough(endpoint, timeout)
                }
                .map_err(|e| format!("Failed to open passthrough endpoint '{endpoint}': {e}"))?
                .with_bus(bus_id);
                if req.baud > 0 && bus_id >= bareboot_passthrough::BUS_UART_BASE {
                    bus.session_mut()
                        .configure_bus(bus_id, req.baud, 0)
                        .map_err(|e| {
                            format!(
                                "Failed to configure passthrough bus 0x{bus_id:02X} baud {}: {e}",
                                req.baud
                            )
                        })?;
                }
                bareboot_client::run_flash(
                    bus,
                    &bytes,
                    5,
                    req.verify,
                    |_| {},
                    |line| logs.push(line),
                )
                .map_err(|e| format!("Passthrough flash failed: {e}"))?;
            }
            FlashBackend::HostOta => {
                let endpoint = req
                    .device
                    .as_deref()
                    .filter(|s| !s.trim().is_empty())
                    .ok_or("host-ota flash requires device/endpoint (e.g. udp://192.168.4.1:7779 or serial:///dev/ttyACM0)")?;
                let timeout = Duration::from_secs(2);
                let target_slot = req.address.unwrap_or(1);
                let mut session = bareboot_client::open_passthrough_session(endpoint, timeout)
                    .map_err(|e| format!("Failed to open host OTA endpoint '{endpoint}': {e}"))?;
                logs.push(format!(
                    "Starting host OTA to slot {target_slot} over {endpoint} ({} bytes)",
                    bytes.len()
                ));
                bareboot_client::run_host_ota(&mut session, &bytes, target_slot, |done, total| {
                    if done == total || done % (total / 4).max(1) == 0 {
                        logs.push(format!("Host OTA progress: {done}/{total} bytes"));
                    }
                })
                .map_err(|e| format!("Host OTA failed: {e}"))?;
                logs.push("Host OTA committed and reboot requested".to_string());
            }
            FlashBackend::Serial => {
                let dev = req
                    .device
                    .as_deref()
                    .filter(|s| !s.trim().is_empty())
                    .ok_or("serial flash requires device (e.g. /dev/ttyACM0)")?;
                let bus = bareboot_client::SerialBus::new(dev, req.baud)
                    .map_err(|e| format!("Failed to open serial '{dev}' @ {}: {e}", req.baud))?;
                bareboot_client::run_flash(
                    bus,
                    &bytes,
                    5,
                    req.verify,
                    |_| {},
                    |line| logs.push(line),
                )
                .map_err(|e| format!("Serial flash failed: {e}"))?;
            }
            FlashBackend::SerialMultibus => {
                let dev = req
                    .device
                    .as_deref()
                    .filter(|s| !s.trim().is_empty())
                    .ok_or("serial-multibus flash requires device (e.g. /dev/ttyUSB0)")?;
                let addr = req.address.unwrap_or(0x08);
                let serial = bareboot_client::SerialBus::new(dev, req.baud)
                    .map_err(|e| format!("Failed to open multibus serial '{dev}': {e}"))?;
                let bus = bareboot_client::SerialMultibusBus::new(serial, addr, req.baud);
                bareboot_client::run_flash(
                    bus,
                    &bytes,
                    5,
                    req.verify,
                    |_| {},
                    |line| logs.push(line),
                )
                .map_err(|e| format!("Serial-multibus flash failed: {e}"))?;
            }
            FlashBackend::I2c => {
                #[cfg(target_os = "linux")]
                {
                    let dev = req.device.as_deref().unwrap_or("/dev/i2c-1");
                    let addr = req.address.unwrap_or(0x20);
                    let bus = bareboot_client::I2cBus::new(dev, addr, Duration::from_secs(2))
                        .map_err(|e| format!("Failed to open I2C '{dev}' @ 0x{addr:02X}: {e}"))?;
                    bareboot_client::run_flash(
                        bus,
                        &bytes,
                        5,
                        req.verify,
                        |_| {},
                        |line| logs.push(line),
                    )
                    .map_err(|e| format!("I2C flash failed: {e}"))?;
                }
                #[cfg(not(target_os = "linux"))]
                {
                    return Err("Direct Linux I2C flashing requires Linux host".to_string());
                }
            }
            FlashBackend::Can => {
                #[cfg(target_os = "linux")]
                {
                    let iface = req.device.as_deref().unwrap_or("can0");
                    let node_id = req.can_node_id.unwrap_or(0x100);
                    let bus = bareboot_client::SocketCanBus::new(iface, node_id)
                        .map_err(|e| format!("Failed to open SocketCAN '{iface}': {e}"))?;
                    bareboot_client::run_flash(
                        bus,
                        &bytes,
                        5,
                        req.verify,
                        |_| {},
                        |line| logs.push(line),
                    )
                    .map_err(|e| format!("CAN flash failed: {e}"))?;
                }
                #[cfg(not(target_os = "linux"))]
                {
                    return Err("Direct SocketCAN flashing requires Linux host".to_string());
                }
            }
            FlashBackend::ProbeRs => {
                let status = std::process::Command::new("probe-rs")
                    .arg("download")
                    .arg("--chip")
                    .arg(&req.chip_name)
                    .arg(bin_path)
                    .output()
                    .map_err(|e| {
                        format!(
                            "Failed to launch probe-rs CLI ({e}). Ensure probe-rs is installed on PATH."
                        )
                    })?;
                let stdout = String::from_utf8_lossy(&status.stdout).to_string();
                let stderr = String::from_utf8_lossy(&status.stderr).to_string();
                if !stdout.trim().is_empty() {
                    logs.push(stdout.trim().to_string());
                }
                if !stderr.trim().is_empty() {
                    logs.push(stderr.trim().to_string());
                }
                if !status.status.success() {
                    return Err(format!(
                        "probe-rs download failed (exit {:?}): {}",
                        status.status.code(),
                        stderr.trim()
                    ));
                }
            }
        }

        Ok(FlashReport {
            status: "flash_successful".to_string(),
            backend: req.backend,
            chip_name: req.chip_name.clone(),
            is_bootloader: req.is_bootloader,
            binary_path: Some(bin_path.to_string()),
            bytes_written: bytes.len(),
            preserve_nvm: req.preserve_nvm,
            verify: req.verify,
            dry_run: false,
            peripheral: req.peripheral.clone(),
            static_addr: static_addr_hex,
            logs,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_missing_binary_unless_dry_run_and_runs_in_memory_flash() {
        let err = execute_flash(&FlashRequest {
            backend: FlashBackend::ProbeRs,
            chip_name: "stm32h503kbu6".to_string(),
            binary_path: None,
            preserve_nvm: true,
            verify: true,
            dry_run: false,
            is_bootloader: false,
            device: None,
            bus_id: None,
            baud: 115_200,
            address: None,
            can_node_id: None,
            peripheral: None,
            static_addr: None,
            request_bootloader: false,
        });
        assert!(err.is_err());

        let dry = execute_flash(&FlashRequest {
            backend: FlashBackend::ProbeRs,
            chip_name: "stm32h503kbu6".to_string(),
            binary_path: None,
            preserve_nvm: true,
            verify: true,
            dry_run: true,
            is_bootloader: false,
            device: None,
            bus_id: None,
            baud: 115_200,
            address: None,
            can_node_id: None,
            peripheral: Some("I2C2".to_string()),
            static_addr: Some(0x20),
            request_bootloader: false,
        })
        .unwrap();
        assert_eq!(dry.status, "dry_run_validated");
        assert_eq!(dry.static_addr.as_deref(), Some("0x20"));

        let tmp = std::env::temp_dir().join("bareconfig_flash_test.bin");
        std::fs::write(&tmp, vec![0xA5u8; 512]).unwrap();
        let mem_res = execute_flash(&FlashRequest {
            backend: FlashBackend::Memory,
            chip_name: "stm32h503kbu6".to_string(),
            binary_path: Some(tmp.to_string_lossy().to_string()),
            preserve_nvm: true,
            verify: true,
            dry_run: false,
            is_bootloader: false,
            device: None,
            bus_id: None,
            baud: 115_200,
            address: None,
            can_node_id: None,
            peripheral: None,
            static_addr: None,
            request_bootloader: false,
        })
        .unwrap();
        assert_eq!(mem_res.status, "flash_successful");
        assert_eq!(mem_res.bytes_written, 512);
        let _ = std::fs::remove_file(&tmp);
    }
}
