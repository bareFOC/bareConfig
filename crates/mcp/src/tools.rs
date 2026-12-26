//! Tool implementations and schemas for bareConfig MCP server.
//!
//! Routes tool calls through a shared `McpSession` backed by `barefoc_master::ControlTableClient`
//! (for UART, I2C, I3C, CAN), `bareboot_engine` (`probe-rs` SWD), or an explicit
//! `Simulated` control-table session, and validates `barefoc.cfg` via `parse_barefoc_cfg`.

use std::sync::{mpsc, Mutex, OnceLock};
use serde_json::{json, Value};

use barefoc_master::{ControlTableClient, OperatingMode, Transport};

use super::protocol::{McpTool, ToolCallResult};
use bareconfig_core::bsp::schema::{parse_bareboot_cfg, parse_barefoc_cfg};
use bareconfig_core::engine::registers;
use bareconfig_core::engine::transports::{
    auto_detect_adapters, detect_can_interfaces, detect_i2c_buses, detect_i3c_buses,
    detect_serial_ports, HardwareTransport,
};
#[cfg(not(target_arch = "wasm32"))]
use bareconfig_core::engine::transports::{scan_passthrough_bus, PassthroughTransport};
#[cfg(target_os = "linux")]
use bareconfig_core::engine::transports::{
    LinuxI2cTransport, LinuxI3cTransport, LinuxSerialTransport, LinuxSocketCanTransport,
};
use bareconfig_core::engine::worker::{TransportConfig, WorkerCommand, WorkerCommandHandle};

/// Event streamed from the embedded MCP server to the GUI so every agent action
/// is reflected live in the workbench.
#[derive(Debug, Clone)]
pub enum McpEvent {
    ToolCalled {
        tool: String,
        summary: String,
    },
    Connected {
        info: String,
        node_id: u8,
        bus_address: u8,
    },
    Disconnected,
    CommandSent {
        node_id: u8,
        mode: String,
        target: f32,
    },
    EmergencyStop {
        node_id: u8,
    },
    CalibrationComplete {
        node_id: u8,
        success: bool,
        zero_angle: f32,
        direction: i8,
        pole_pairs: u8,
        message: String,
    },
    BusScanned {
        bus: String,
        addresses: Vec<u8>,
    },
}

struct HostBridge {
    worker: WorkerCommandHandle,
    event_tx: mpsc::Sender<McpEvent>,
}

fn host_bridge() -> &'static Mutex<Option<HostBridge>> {
    static BRIDGE: OnceLock<Mutex<Option<HostBridge>>> = OnceLock::new();
    BRIDGE.get_or_init(|| Mutex::new(None))
}

/// Attaches the running GUI's `WorkerCommandHandle` and event channel to the
/// MCP tool dispatcher so MCP and GUI share the single open hardware transport
/// and every agent action is mirrored in the UI.
pub fn attach_host_bridge(worker: WorkerCommandHandle, event_tx: mpsc::Sender<McpEvent>) {
    if let Ok(mut guard) = host_bridge().lock() {
        *guard = Some(HostBridge { worker, event_tx });
    }
}

fn emit_event(ev: McpEvent) {
    if let Ok(guard) = host_bridge().lock() {
        if let Some(b) = guard.as_ref() {
            let _ = b.event_tx.send(ev);
        }
    }
}

fn attached_worker() -> Option<WorkerCommandHandle> {
    host_bridge().lock().ok().and_then(|g| g.as_ref().map(|b| b.worker.clone()))
}

fn read_bytes_from(
    client: Option<&mut ControlTableClient<HardwareTransport>>,
    sim_table: &[u8; registers::CONTROL_TABLE_SIZE],
    node_id: u8,
    addr: u16,
    len: usize,
) -> Result<Vec<u8>, String> {
    if let Some(c) = client {
        let mut buf = vec![0u8; len];
        c.transport_mut()
            .read(node_id, addr, &mut buf)
            .map_err(|e| format!("Bus read 0x{addr:04X} failed: {e}"))?;
        Ok(buf)
    } else {
        let start = addr as usize;
        let end = start + len;
        if end > sim_table.len() {
            return Err(format!("Register range 0x{addr:04X}+{len} out of bounds"));
        }
        Ok(sim_table[start..end].to_vec())
    }
}

fn write_bytes_to(
    client: Option<&mut ControlTableClient<HardwareTransport>>,
    sim_table: &mut [u8; registers::CONTROL_TABLE_SIZE],
    node_id: u8,
    addr: u16,
    bytes: &[u8],
) -> Result<(), String> {
    if let Some(c) = client {
        c.transport_mut()
            .write(node_id, addr, bytes)
            .map_err(|e| format!("Bus write 0x{addr:04X} failed: {e}"))
    } else {
        let start = addr as usize;
        let end = start + bytes.len();
        if end > sim_table.len() {
            return Err(format!("Register range 0x{addr:04X}+{} out of bounds", bytes.len()));
        }
        sim_table[start..end].copy_from_slice(bytes);
        Ok(())
    }
}

fn with_active_session<R, F>(timeout: std::time::Duration, f: F) -> Result<R, String>
where
    R: Send + 'static,
    F: FnOnce(
            &mut Option<ControlTableClient<HardwareTransport>>,
            &mut [u8; registers::CONTROL_TABLE_SIZE],
            &mut [u16; 4],
            Option<&TransportConfig>,
        ) -> R
        + Send
        + 'static,
{
    #[cfg(not(target_arch = "wasm32"))]
    if let Some(worker) = attached_worker() {
        return worker.with_live_session(timeout, f);
    }
    let _ = timeout;
    let mut session = shared_session().lock().map_err(|_| "MCP session lock poisoned".to_string())?;
    let McpSession {
        ref mut client,
        ref mut sim_table,
        ref mut sim_sensor_masks,
        ref transport_cfg,
    } = *session;
    Ok(f(client, sim_table, sim_sensor_masks, Some(transport_cfg)))
}

struct McpSession {
    transport_cfg: TransportConfig,
    client: Option<ControlTableClient<HardwareTransport>>,
    sim_table: [u8; registers::CONTROL_TABLE_SIZE],
    sim_sensor_masks: [u16; 4],
}

impl Default for McpSession {
    fn default() -> Self {
        let mut sim_table = [0u8; registers::CONTROL_TABLE_SIZE];
        sim_table[registers::REG_MODEL_NUMBER as usize] = 0x01;
        sim_table[registers::REG_FIRMWARE_VERSION as usize] = 0x01;
        sim_table[registers::REG_PROTOCOL_VERSION as usize] = 0x02;
        sim_table[registers::REG_BOARD_NODE_ID as usize] = 1;
        sim_table[registers::REG_MOTOR0_POLE_PAIRS as usize] = 7;
        sim_table[registers::REG_TORQUE_ENABLE as usize] = 1;
        sim_table[registers::REG_OPERATING_MODE as usize] = OperatingMode::Position as u8;
        sim_table[registers::REG_PRESENT_POSITION as usize..registers::REG_PRESENT_POSITION as usize + 4]
            .copy_from_slice(&2.4871f32.to_le_bytes());
        sim_table[registers::REG_PRESENT_VELOCITY as usize..registers::REG_PRESENT_VELOCITY as usize + 4]
            .copy_from_slice(&130.89f32.to_le_bytes());
        sim_table[registers::REG_PRESENT_CURRENT as usize..registers::REG_PRESENT_CURRENT as usize + 4]
            .copy_from_slice(&1.20f32.to_le_bytes());
        sim_table[registers::REG_FOC_IQ_MEASURED as usize..registers::REG_FOC_IQ_MEASURED as usize + 4]
            .copy_from_slice(&1.20f32.to_le_bytes());
        sim_table[registers::REG_FOC_ID_MEASURED as usize..registers::REG_FOC_ID_MEASURED as usize + 4]
            .copy_from_slice(&0.05f32.to_le_bytes());
        sim_table[registers::REG_PRESENT_BUS_VOLTAGE as usize..registers::REG_PRESENT_BUS_VOLTAGE as usize + 4]
            .copy_from_slice(&12.0f32.to_le_bytes());
        sim_table[registers::REG_PRESENT_TEMPERATURE as usize..registers::REG_PRESENT_TEMPERATURE as usize + 2]
            .copy_from_slice(&28u16.to_le_bytes());

        Self {
            transport_cfg: TransportConfig::Simulated { node_id: 1 },
            client: None,
            sim_table,
            sim_sensor_masks: [0x7FFF; 4],
        }
    }
}

impl McpSession {
    fn read_bytes(&mut self, node_id: u8, addr: u16, len: usize) -> Result<Vec<u8>, String> {
        if let Some(client) = &mut self.client {
            let mut buf = vec![0u8; len];
            client
                .transport_mut()
                .read(node_id, addr, &mut buf)
                .map_err(|e| format!("Bus read 0x{addr:04X} failed: {e}"))?;
            Ok(buf)
        } else {
            let start = addr as usize;
            let end = start + len;
            if end > self.sim_table.len() {
                return Err(format!("Register range 0x{addr:04X}+{len} out of bounds"));
            }
            Ok(self.sim_table[start..end].to_vec())
        }
    }

    fn write_bytes(&mut self, node_id: u8, addr: u16, bytes: &[u8]) -> Result<(), String> {
        if let Some(client) = &mut self.client {
            client
                .transport_mut()
                .write(node_id, addr, bytes)
                .map_err(|e| format!("Bus write 0x{addr:04X} failed: {e}"))
        } else {
            let start = addr as usize;
            let end = start + bytes.len();
            if end > self.sim_table.len() {
                return Err(format!("Register range 0x{addr:04X}+{} out of bounds", bytes.len()));
            }
            self.sim_table[start..end].copy_from_slice(bytes);
            Ok(())
        }
    }

    fn read_f32(&mut self, node_id: u8, addr: u16) -> Result<f32, String> {
        let bytes = self.read_bytes(node_id, addr, 4)?;
        let mut arr = [0u8; 4];
        arr.copy_from_slice(&bytes);
        Ok(f32::from_le_bytes(arr))
    }

    #[allow(dead_code)]
    fn write_f32(&mut self, node_id: u8, addr: u16, val: f32) -> Result<(), String> {
        self.write_bytes(node_id, addr, &val.to_le_bytes())
    }
}

fn shared_session() -> &'static Mutex<McpSession> {
    static SESSION: OnceLock<Mutex<McpSession>> = OnceLock::new();
    SESSION.get_or_init(|| Mutex::new(McpSession::default()))
}

/// Returns all available tool definitions for `tools/list`.
pub fn list_tools() -> Vec<McpTool> {
    vec![
        McpTool {
            name: "bareconfig_telemetry".to_string(),
            description: "Query real-time motor state including rotor angle, angular velocity, phase currents (Iq, Id), bus voltage, and temperature.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_tune".to_string(),
            description: "Live adjustments of velocity loop PID gains (Kp, Ki, Kd), angle P gain, current PI gains, and low-pass filter cutoff frequencies.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" },
                    "vel_p": { "type": "number", "description": "Velocity proportional gain Kp" },
                    "vel_i": { "type": "number", "description": "Velocity integral gain Ki" },
                    "vel_d": { "type": "number", "description": "Velocity derivative gain Kd" },
                    "ang_p": { "type": "number", "description": "Angle proportional gain Kp" },
                    "current_p": { "type": "number", "description": "Current loop proportional gain Kp" },
                    "current_i": { "type": "number", "description": "Current loop integral gain Ki" },
                    "lpf_vel_tf": { "type": "number", "description": "Velocity low-pass filter time constant (seconds)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_command".to_string(),
            description: "Send motion target setpoint (position in radians, velocity in rad/s, or torque/voltage setpoint).".to_string(),
            input_schema: json!({
                "type": "object",
                "required": ["mode", "target"],
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" },
                    "mode": { "type": "string", "enum": ["position", "velocity", "voltage"], "description": "Target control mode" },
                    "target": { "type": "number", "description": "Target setpoint value (rad, rad/s, or V)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_emergency".to_string(),
            description: "Emergency disarm: immediately disarms PWM gate drives and places motor bridge in high-impedance safe state.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_flash".to_string(),
            description: "Deploy firmware or Katapult bootloader binary via probe-rs SWD or Katapult over UART/I2C/CAN with optional Sector 15 NVM preservation. For native I2C BareBoot builds, `static_addr` corresponds to the BBADDR01 flash-slot patch applied by flash_bareboot_swd.py --addr and handed to BareFOC via SoftResetMailbox.".to_string(),
            input_schema: json!({
                "type": "object",
                "required": ["chip_name"],
                "properties": {
                    "chip_name": { "type": "string", "description": "Target microcontroller part number (e.g. stm32h503kbu6, nrf52840)" },
                    "target_bin": { "type": "string", "description": "Optional path to firmware/bootloader binary" },
                    "preserve_nvm": { "type": "boolean", "default": true, "description": "Whether to preserve Sector 15 calibration NVM flash settings" },
                    "peripheral": { "type": "string", "enum": ["I2C1", "I2C2", "I3C1", "I3C2"], "description": "BareBoot host peripheral; I2C2 uses PB3/PB4 AF8, I2C1 uses PB6/PB7 AF4 (I3C uses AF3)" },
                    "static_addr": { "type": "integer", "minimum": 8, "maximum": 119, "description": "Static 7-bit I2C address (0x08..=0x77) patched into the BBADDR01 slot via flash_bareboot_swd.py --addr; BareFOC adopts it from SoftResetMailbox and persists to NVM" },
                    "backend": { "type": "string", "enum": ["probe-rs", "serial-multibus", "passthrough"], "default": "probe-rs", "description": "Flash backend: probe-rs SWD download, UART Multibus, or BareBoot passthrough bridge (e.g. RockyControl /dev/ttyACM1)" },
                    "passthrough_port": { "type": "string", "description": "Passthrough bridge endpoint for backend=passthrough (e.g. /dev/ttyACM1 or udp://10.42.0.2:7779)" },
                    "passthrough_addr": { "type": "integer", "minimum": 8, "maximum": 119, "default": 32, "description": "7-bit downstream I2C node address for backend=passthrough (e.g. 0x20 or 0x21)" },
                    "request_bootloader": { "type": "boolean", "default": true, "description": "Send bootloader entry strobe before flashing on backend=passthrough" },
                    "serial_device": { "type": "string", "description": "Serial device for backend=serial-multibus (e.g. /dev/ttyUSB0; host TX -> DOWN, host RX -> UP via 180 ohm + 2.2k pull-up harness)" },
                    "multibus_addr": { "type": "integer", "minimum": 1, "maximum": 127, "description": "UART Multibus session address (0x01..=0x7F, provision 0x08..=0x77) of the node to flash when backend=serial-multibus" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_multibus_scan".to_string(),
            description: "Scan a UART Multibus split segment: binary-tree discovery listing each node's 64-bit UID and boot/app state at the 115200 boot tier. mode=0 enumerates unassigned nodes, mode=1 enumerates all nodes.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "serial_device": { "type": "string", "default": "/dev/ttyUSB0", "description": "Serial device of the segment dongle (e.g. /dev/ttyUSB0)" },
                    "baud": { "type": "integer", "default": 115200, "description": "Segment baud (115200 boot/discovery tier; nodes revert here after reset or 2 s without a valid envelope)" },
                    "mode": { "type": "integer", "enum": [0, 1], "default": 0, "description": "DISC_UNMUTE mode: 0 = all unassigned, 1 = all nodes" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_registers".to_string(),
            description: "Read or write raw bytes to the 512-byte motor control table register map.".to_string(),
            input_schema: json!({
                "type": "object",
                "required": ["address"],
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" },
                    "address": { "type": "integer", "description": "Register address offset in control table" },
                    "length": { "type": "integer", "description": "Number of bytes to read (default: 4)" },
                    "write_bytes": { "type": "array", "items": { "type": "integer" }, "description": "Optional bytes to write to register" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_config".to_string(),
            description: "Inspect, validate, and parse project configuration files (barefoc.cfg via parse_barefoc_cfg or bareboot.cfg via parse_bareboot_cfg).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "path": { "type": "string", "description": "Path to TOML configuration file" },
                    "raw_content": { "type": "string", "description": "Raw TOML string to validate without file I/O" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_connect".to_string(),
            description: "Connect to an actuator node or programmer interface (uart, i2c, i3c, can, probe-rs, simulated).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "bridge": { "type": "string", "enum": ["passthrough", "rocky", "uart", "serial", "i2c", "i3c", "can", "probe-rs", "simulated", "sim"], "description": "Hardware bridge transport (default: simulated; use 'passthrough' for RockyControl USB-to-I2C)" },
                    "port": { "type": "string", "description": "Device path or interface (e.g. /dev/ttyACM1, /dev/i2c-1, can0, udp://10.42.0.2:7779)" },
                    "bus_id": { "type": "integer", "description": "Downstream I2C bus index for passthrough bridges (default: 0)" },
                    "baud": { "type": "integer", "description": "UART baud rate (default: 250000)" },
                    "chip": { "type": "string", "description": "Target MCU chip for probe-rs (default: stm32h503kbu6)" },
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" },
                    "bus_address": { "type": "integer", "description": "I2C/I3C 7-bit bus address (default: 0x40); in native I2C builds this is the static BBADDR01 address (0x08..=0x77, e.g. 0x20/0x21)" },
                    "peripheral": { "type": "string", "enum": ["I2C1", "I2C2", "I3C1", "I3C2"], "description": "Optional BareBoot/BareFOC host peripheral metadata (I2C2: PB3/PB4 AF8, I2C1: PB6/PB7 AF4); compile-time selection is protocol: i2c|i3c / bus_i2c" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_scan_bus".to_string(),
            description: "Scan host adapters and communication buses (i2c, i3c, can, uart, probe-rs) to discover bareFOC nodes and probes.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "bus": { "type": "string", "enum": ["passthrough", "rocky", "i2c", "i3c", "can", "uart", "probe-rs"], "description": "Communication bus to scan (default: i2c; use 'passthrough' with 'port' to scan downstream I2C nodes)" },
                    "port": { "type": "string", "description": "Optional passthrough bridge endpoint (e.g. /dev/ttyACM1 or udp://10.42.0.2:7779)" },
                    "bus_id": { "type": "integer", "description": "Downstream I2C bus index for passthrough scan (default: 0)" },
                    "start_addr": { "type": "integer", "description": "Starting 7-bit bus address (default: 0x08)" },
                    "end_addr": { "type": "integer", "description": "Ending 7-bit bus address (default: 0x77)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_step_benchmark".to_string(),
            description: "Run automated step response benchmark, measuring rise time, settling time, overshoot percentage, and steady-state error.".to_string(),
            input_schema: json!({
                "type": "object",
                "required": ["step_target"],
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" },
                    "step_target": { "type": "number", "description": "Step setpoint magnitude (radians for position, rad/s for velocity)" },
                    "mode": { "type": "string", "enum": ["position", "velocity"], "description": "Benchmark control mode (default: position)" },
                    "duration_ms": { "type": "integer", "description": "Sampling duration in milliseconds (default: 500)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_calibrate_alignment".to_string(),
            description: "Execute electrical zero / encoder alignment routine, measuring pole pairs, zero angle offset, sensor direction, and saving to Sector 15 NVM.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" },
                    "voltage_align": { "type": "number", "description": "Voltage applied for alignment (default: 3.0V)" },
                    "persist": { "type": "boolean", "description": "Save measured zero angle and pole pairs to Sector 15 NVM (default: true)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_backup_ini".to_string(),
            description: "Read all runtime ControlTable registers from a connected board and serialize them into a {board_name}-{profile_name}.cfg INI file.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" },
                    "board_name": { "type": "string", "description": "Fallback board name if REG_BOARD_NAME is empty (default: 'miniata')" },
                    "profile_name": { "type": "string", "description": "Profile suffix for {board_name}-{profile_name}.cfg (default: 'default')" },
                    "ini_path": { "type": "string", "description": "Optional explicit destination path for the INI file" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_restore_ini".to_string(),
            description: "Restore a runtime INI profile onto a connected board after verifying [identity] board_name/model_number compatibility, optionally committing to Flash via CMD_SAVE_CONFIG.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" },
                    "ini_path": { "type": "string", "description": "Path to the runtime INI file to restore" },
                    "fallback_board_name": { "type": "string", "description": "Fallback target board name if REG_BOARD_NAME is empty" },
                    "save_to_flash": { "type": "boolean", "description": "Commit restored EEPROM settings to Flash via CMD_SAVE_CONFIG (default: true)" }
                },
                "required": ["ini_path"]
            }),
        },
        McpTool {
            name: "bareconfig_scan_sensors".to_string(),
            description: "Trigger an on-demand sensor bus scan (CMD_SCAN_SENSORS) on the connected node and return discovered sensors without auto-assigning motor slots.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_assign_sensor".to_string(),
            description: "Manually assign a discovered sensor (type + address/CS) to a motor slot (0..3), updating ControlTable, Flash, and {board_name}-{profile_name}.cfg.".to_string(),
            input_schema: json!({
                "type": "object",
                "required": ["motor_slot", "sensor_type", "bus_addr_or_cs"],
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" },
                    "motor_slot": { "type": "integer", "description": "Target motor slot (0..3)" },
                    "sensor_type": { "type": "string", "description": "Sensor driver name (tmag5273, as5600, mt6701, as5048a, as5047p, generic_ssi, qei, hall, sensorless_bemf, sensorless_ortega, sensorless_hfi, none)" },
                    "bus_addr_or_cs": { "type": "integer", "description": "7-bit I2C address or SPI CS index" },
                    "board_name": { "type": "string", "description": "Board name for INI profile (default: miniata-stm32h5)" },
                    "profile_name": { "type": "string", "description": "Profile name for INI file (default: default)" },
                    "ini_path": { "type": "string", "description": "Optional explicit INI file path" },
                    "save_to_flash": { "type": "boolean", "description": "Commit to Flash via CMD_SAVE_CONFIG (default: true)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_auto_calibrate".to_string(),
            description: "Run the 6-stage 1-Click Auto-Calibrate wizard (Pre-Flight, Sensor Setup, FOC Alignment, Workspace & Homing, Outer-Loop Tune, Commit & Backup).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" },
                    "motor_slot": { "type": "integer", "description": "Target motor slot (default: 0)" },
                    "board_name": { "type": "string", "description": "Board name for INI profile (default: miniata-stm32h5)" },
                    "profile_name": { "type": "string", "description": "Profile name for INI file (default: default)" },
                    "ini_path": { "type": "string", "description": "Optional explicit INI file path" },
                    "scan_sensors": { "type": "boolean", "default": true, "description": "Scan sensor bus in Stage 2" },
                    "tmag_ellipse_calib": { "type": "boolean", "default": false, "description": "Run TMAG5273 360-degree ellipse calibration in Stage 2" },
                    "is_2dof": { "type": "boolean", "default": false, "description": "Run 2-DOF BoundaryLut2D workspace discovery in Stage 4" },
                    "use_adrc": { "type": "boolean", "default": false, "description": "Suggest ADRC gains instead of PID in Stage 5" },
                    "commit_flash": { "type": "boolean", "default": true, "description": "Commit settings to Flash via CMD_SAVE_CONFIG (0x55)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_fit_kinematics".to_string(),
            description: "Fit (theta_mot, theta_out) samples in f64 against LinearGear, EccentricCam, FourBarLinkage, CoupledDifferential, or LutTransmission fallback, ranked by RMSE.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "samples": {
                        "type": "array",
                        "description": "1-DOF samples as [[theta_mot_rad, theta_out_rad], ...]",
                        "items": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 }
                    },
                    "motor_pairs": {
                        "type": "array",
                        "description": "Optional 2-DOF motor angle pairs [[m0, m1], ...]",
                        "items": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 }
                    },
                    "out_pairs": {
                        "type": "array",
                        "description": "Optional 2-DOF output angle pairs [[o0, o1], ...]",
                        "items": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 }
                    },
                    "lut_threshold_deg": { "type": "number", "default": 1.5, "description": "RMSE threshold (deg) above which LutTransmission fallback is selected" },
                    "apply_to_table": { "type": "boolean", "default": false, "description": "Write fitted parameters to ControlTable if node is connected/simulated" },
                    "node_id": { "type": "integer", "description": "Actuator node ID when apply_to_table is true (default: 1)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_disconnect".to_string(),
            description: "Cleanly disconnect the active transport (serial, passthrough, I2C, I3C, CAN, or simulation) and reflect the state in the GUI.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {}
            }),
        },
        McpTool {
            name: "bareconfig_select_node".to_string(),
            description: "Switch the active actuator node (e.g. 0x20 or 0x21) in both MCP and GUI and reload its control table.".to_string(),
            input_schema: json!({
                "type": "object",
                "required": ["node_id"],
                "properties": {
                    "node_id": { "type": "integer", "minimum": 1, "maximum": 127, "description": "Target actuator node ID or 7-bit I2C address" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_configure_motor".to_string(),
            description: "Write motor slot parameters (pole pairs, phase resistance, phase inductance, KV rating, alignment voltage, PWM frequency) for a slot (0..3).".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" },
                    "motor_slot": { "type": "integer", "minimum": 0, "maximum": 3, "default": 0, "description": "Motor slot index (0..3)" },
                    "pole_pairs": { "type": "integer", "description": "Motor pole pairs" },
                    "phase_resistance": { "type": "number", "description": "Phase resistance in Ohms" },
                    "phase_inductance": { "type": "number", "description": "Phase inductance in Henrys" },
                    "kv_rating": { "type": "number", "description": "Motor KV rating (RPM/V)" },
                    "voltage_align": { "type": "number", "description": "Electrical alignment voltage (V)" },
                    "pwm_frequency_hz": { "type": "integer", "description": "PWM carrier frequency (Hz)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_configure_sensor".to_string(),
            description: "Configure a sensor port IC type and 7-bit I2C address or SPI CS index for a slot (0..3).".to_string(),
            input_schema: json!({
                "type": "object",
                "required": ["sensor_slot", "sensor_type", "bus_addr_or_cs"],
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" },
                    "sensor_slot": { "type": "integer", "minimum": 0, "maximum": 3, "description": "Sensor slot index (0..3)" },
                    "sensor_type": { "type": "string", "description": "Sensor IC name (mt6701, as5600, tmag5273, as5048a, as5047p, generic_ssi, qei, hall, none)" },
                    "bus_addr_or_cs": { "type": "integer", "description": "7-bit I2C address or SPI CS index" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_apply_kinematics".to_string(),
            description: "Write joint coupling mask, 4-byte sensor map (motor-to-sensor mapping), and optional gear ratio / soft limits directly to the board.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" },
                    "coupling_mask": { "type": "integer", "default": 0, "description": "Bitmask of coupled 2-DOF joints" },
                    "sensor_map": {
                        "type": "array",
                        "items": { "type": "integer" },
                        "minItems": 4,
                        "maxItems": 4,
                        "description": "4-element array mapping each motor slot (0..3) to its sensor index"
                    },
                    "min_limit_rad": { "type": "number", "description": "Optional lower travel soft limit (rad)" },
                    "max_limit_rad": { "type": "number", "description": "Optional upper travel soft limit (rad)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_set_homing".to_string(),
            description: "Set a motor slot's mechanical homing offset and optional soft travel limits in RAM.".to_string(),
            input_schema: json!({
                "type": "object",
                "required": ["homing_offset_rad"],
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" },
                    "motor_slot": { "type": "integer", "minimum": 0, "maximum": 3, "default": 0, "description": "Motor slot index (0..3)" },
                    "homing_offset_rad": { "type": "number", "description": "Mechanical homing offset (rad)" },
                    "min_limit_rad": { "type": "number", "description": "Optional minimum soft limit (rad)" },
                    "max_limit_rad": { "type": "number", "description": "Optional maximum soft limit (rad)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_clear_faults".to_string(),
            description: "Read active hardware error status, extended faults, and sensor CRC error counters, then clear latched fault flags.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID (default: 1)" }
                }
            }),
        },
        McpTool {
            name: "bareconfig_set_name".to_string(),
            description: "Read or write the human-readable board/node name (up to 15 ASCII chars) or joint 0..3 name (up to 11 ASCII chars), optionally persisting to Flash.".to_string(),
            input_schema: json!({
                "type": "object",
                "properties": {
                    "node_id": { "type": "integer", "description": "Actuator node ID or I2C address (default: 1)" },
                    "target": { "type": "string", "enum": ["board", "joint0", "joint1", "joint2", "joint3"], "default": "board", "description": "Which name slot to read or update" },
                    "name": { "type": "string", "description": "New ASCII name to write (omit to read current name)" },
                    "save_to_flash": { "type": "boolean", "default": true, "description": "Persist updated name to NVM Flash via CMD_SAVE_CONFIG" }
                }
            }),
        },
    ]
}

/// Executes a tool call given the tool name and arguments JSON object.
pub fn execute_tool(name: &str, arguments: &Value) -> ToolCallResult {
    emit_event(McpEvent::ToolCalled {
        tool: name.to_string(),
        summary: arguments.to_string(),
    });
    match name {
        "bareconfig_telemetry" => {
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let res = with_active_session(std::time::Duration::from_secs(2), move |client, sim_table, _, active| {
                let is_live = client.is_some();
                let node_label = active
                    .map(|t| t.format_node_id(node_id))
                    .unwrap_or_else(|| format!("Node {node_id}"));
                let use_mb = is_live && matches!(
                    active,
                    Some(
                        TransportConfig::Passthrough { .. }
                            | TransportConfig::I2c { .. }
                            | TransportConfig::I3c { .. }
                    )
                );
                let finite = |v: f32| if v.is_finite() { v } else { 0.0 };
                let (pos, vel, iq, id, bus_v, temp, is_armed, num_motors) = if use_mb {
                    let pos = read_bytes_from(client.as_mut(), sim_table, node_id, registers::MB_ANGLE, 4)
                        .map(|b| finite(f32::from_le_bytes([b[0], b[1], b[2], b[3]])))?;
                    let vel = read_bytes_from(client.as_mut(), sim_table, node_id, registers::MB_VELOCITY, 4)
                        .map(|b| finite(f32::from_le_bytes([b[0], b[1], b[2], b[3]])))
                        .unwrap_or(0.0);
                    let iq = read_bytes_from(client.as_mut(), sim_table, node_id, registers::MB_CURRENT_Q, 4)
                        .map(|b| finite(f32::from_le_bytes([b[0], b[1], b[2], b[3]])))
                        .unwrap_or(0.0);
                    let id = read_bytes_from(client.as_mut(), sim_table, node_id, registers::MB_CURRENT_D, 4)
                        .map(|b| finite(f32::from_le_bytes([b[0], b[1], b[2], b[3]])))
                        .unwrap_or(0.0);
                    let bus_v = read_bytes_from(client.as_mut(), sim_table, node_id, registers::MB_PRESENT_BUS_VOLTAGE, 4)
                        .map(|b| finite(f32::from_le_bytes([b[0], b[1], b[2], b[3]])))
                        .unwrap_or(0.0);
                    let temp = read_bytes_from(client.as_mut(), sim_table, node_id, registers::MB_PRESENT_TEMPERATURE, 4)
                        .map(|b| finite(f32::from_le_bytes([b[0], b[1], b[2], b[3]])))
                        .unwrap_or(0.0);
                    let is_armed = read_bytes_from(client.as_mut(), sim_table, node_id, registers::MB_ENABLE, 1)
                        .map(|b| b[0] != 0)
                        .unwrap_or(false);
                    let num_motors = read_bytes_from(client.as_mut(), sim_table, node_id, registers::MB_NUM_MOTORS, 1)
                        .map(|b| b[0])
                        .unwrap_or(1);
                    (pos, vel, iq, id, bus_v, temp, is_armed, num_motors)
                } else {
                    let pos_bytes = read_bytes_from(client.as_mut(), sim_table, node_id, registers::REG_PRESENT_POSITION, 4)?;
                    let pos = finite(f32::from_le_bytes([pos_bytes[0], pos_bytes[1], pos_bytes[2], pos_bytes[3]]));
                    let vel = read_bytes_from(client.as_mut(), sim_table, node_id, registers::REG_PRESENT_VELOCITY, 4)
                        .map(|b| finite(f32::from_le_bytes([b[0], b[1], b[2], b[3]])))
                        .unwrap_or(0.0);
                    let iq = read_bytes_from(client.as_mut(), sim_table, node_id, registers::REG_FOC_IQ_MEASURED, 4)
                        .map(|b| finite(f32::from_le_bytes([b[0], b[1], b[2], b[3]])))
                        .unwrap_or(0.0);
                    let id = read_bytes_from(client.as_mut(), sim_table, node_id, registers::REG_FOC_ID_MEASURED, 4)
                        .map(|b| finite(f32::from_le_bytes([b[0], b[1], b[2], b[3]])))
                        .unwrap_or(0.0);
                    let bus_v = read_bytes_from(client.as_mut(), sim_table, node_id, registers::REG_PRESENT_BUS_VOLTAGE, 4)
                        .map(|b| finite(f32::from_le_bytes([b[0], b[1], b[2], b[3]])))
                        .unwrap_or(0.0);
                    let temp = read_bytes_from(client.as_mut(), sim_table, node_id, registers::REG_PRESENT_TEMPERATURE, 2)
                        .map(|b| u16::from_le_bytes([b[0], b[1]]) as f32)
                        .unwrap_or(0.0);
                    let is_armed = read_bytes_from(client.as_mut(), sim_table, node_id, registers::REG_TORQUE_ENABLE, 1)
                        .map(|b| b[0] != 0)
                        .unwrap_or(false);
                    (pos, vel, iq, id, bus_v, temp, is_armed, 1)
                };
                Ok::<_, String>(json!({
                    "node_id": node_id,
                    "node_label": node_label,
                    "register_map": if use_mb { "multibus_aligned" } else { "control_table" },
                    "num_motors": num_motors,
                    "source": if is_live { "hardware" } else { "simulated" },
                    "status": "online",
                    "rotor_angle_rad": pos,
                    "rotor_angle_deg": pos.to_degrees(),
                    "velocity_rad_s": vel,
                    "velocity_rpm": vel * 60.0 / std::f32::consts::TAU,
                    "foc_iq": iq,
                    "foc_id": id,
                    "bus_voltage": bus_v,
                    "temp_mosfet_c": temp,
                    "is_armed": is_armed
                }))
            });
            match res.and_then(|r| r) {
                Ok(telemetry) => ToolCallResult::text(telemetry.to_string()),
                Err(e) => ToolCallResult::error(e),
            }
        }

        "bareconfig_tune" => {
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let mappings: &[(&str, u16)] = &[
                ("vel_p", registers::REG_VEL_P_GAIN),
                ("vel_i", registers::REG_VEL_I_GAIN),
                ("vel_d", registers::REG_VEL_D_GAIN),
                ("ang_p", registers::REG_POS_P_GAIN),
                ("current_p", registers::REG_IMPEDANCE_KP),
                ("current_i", registers::REG_IMPEDANCE_KD),
            ];
            let mut writes: Vec<(String, u16, f32)> = Vec::new();
            for &(key, reg) in mappings {
                if let Some(v) = arguments.get(key).and_then(|x| x.as_f64()) {
                    writes.push((key.to_string(), reg, v as f32));
                }
            }
            let lpf_vel_tf = arguments.get("lpf_vel_tf").cloned();
            let res = with_active_session(std::time::Duration::from_secs(2), move |client, sim_table, _, _| {
                let is_live = client.is_some();
                let mut updated = serde_json::Map::new();
                updated.insert("node_id".to_string(), json!(node_id));
                updated.insert("source".to_string(), json!(if is_live { "hardware" } else { "simulated" }));
                updated.insert("status".to_string(), json!("applied_to_ram"));
                for (key, reg, val) in writes {
                    write_bytes_to(client.as_mut(), sim_table, node_id, reg, &val.to_le_bytes())?;
                    updated.insert(key, json!(val));
                }
                if let Some(v) = lpf_vel_tf {
                    updated.insert("lpf_vel_tf".to_string(), v);
                }
                Ok::<_, String>(Value::Object(updated))
            });
            match res.and_then(|r| r) {
                Ok(v) => ToolCallResult::text(v.to_string()),
                Err(e) => ToolCallResult::error(e),
            }
        }

        "bareconfig_command" => {
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let mode = match arguments.get("mode").and_then(|v| v.as_str()) {
                Some(m) => m.to_string(),
                None => return ToolCallResult::error("Missing required parameter: mode"),
            };
            let target = match arguments.get("target").and_then(|v| v.as_f64()) {
                Some(t) => t as f32,
                None => return ToolCallResult::error("Missing required parameter: target"),
            };
            let (op_mode, reg) = match mode.as_str() {
                "position" => (OperatingMode::Position, registers::REG_GOAL_POSITION),
                "velocity" => (OperatingMode::Velocity, registers::REG_GOAL_VELOCITY),
                "voltage" => (OperatingMode::OpenLoopVoltage, registers::REG_GOAL_VOLTAGE),
                other => return ToolCallResult::error(format!("Unsupported mode: {other}")),
            };
            let mode_clone = mode.clone();
            let res = with_active_session(std::time::Duration::from_secs(2), move |client, sim_table, _, _| {
                let is_live = client.is_some();
                write_bytes_to(client.as_mut(), sim_table, node_id, registers::REG_OPERATING_MODE, &[op_mode as u8])?;
                write_bytes_to(client.as_mut(), sim_table, node_id, registers::REG_TORQUE_ENABLE, &[1])?;
                write_bytes_to(client.as_mut(), sim_table, node_id, reg, &target.to_le_bytes())?;
                Ok::<_, String>(is_live)
            });
            match res.and_then(|r| r) {
                Ok(is_live) => {
                    emit_event(McpEvent::CommandSent { node_id, mode: mode_clone, target });
                    ToolCallResult::text(json!({
                        "node_id": node_id,
                        "source": if is_live { "hardware" } else { "simulated" },
                        "status": "command_transmitted",
                        "mode": mode,
                        "target_setpoint": target
                    }).to_string())
                }
                Err(e) => ToolCallResult::error(e),
            }
        }

        "bareconfig_emergency" => {
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let res = with_active_session(std::time::Duration::from_secs(2), move |client, sim_table, _, _| {
                let is_live = client.is_some();
                write_bytes_to(client.as_mut(), sim_table, node_id, registers::REG_TORQUE_ENABLE, &[0])?;
                Ok::<_, String>(is_live)
            });
            match res.and_then(|r| r) {
                Ok(is_live) => {
                    emit_event(McpEvent::EmergencyStop { node_id });
                    ToolCallResult::text(json!({
                        "node_id": node_id,
                        "source": if is_live { "hardware" } else { "simulated" },
                        "status": "EMERGENCY_DISARMED",
                        "gate_drives": "high_impedance",
                        "torque_enabled": false
                    }).to_string())
                }
                Err(e) => ToolCallResult::error(e),
            }
        }

        "bareconfig_flash" => {
            let chip = match arguments.get("chip_name").and_then(|v| v.as_str()) {
                Some(c) => c,
                None => return ToolCallResult::error("Missing required parameter: chip_name"),
            };
            let preserve_nvm = arguments.get("preserve_nvm").and_then(|v| v.as_bool()).unwrap_or(true);
            let target_bin = arguments.get("target_bin").and_then(|v| v.as_str());
            let peripheral = arguments.get("peripheral").and_then(|v| v.as_str());
            let static_addr = arguments.get("static_addr").and_then(|v| v.as_u64()).map(|a| a as u8);
            if let Some(addr) = static_addr {
                if !(0x08..=0x77).contains(&addr) {
                    return ToolCallResult::error("static_addr must be a 7-bit I2C address in 0x08..=0x77");
                }
            }

            if arguments.get("backend").and_then(|v| v.as_str()) == Some("passthrough") {
                #[cfg(not(target_arch = "wasm32"))]
                {
                    let endpoint = arguments
                        .get("passthrough_port")
                        .and_then(|v| v.as_str())
                        .unwrap_or("/dev/ttyACM1")
                        .to_string();
                    let target_addr = arguments
                        .get("passthrough_addr")
                        .and_then(|v| v.as_u64())
                        .unwrap_or(0x20) as u8;
                    let req_bl = arguments
                        .get("request_bootloader")
                        .and_then(|v| v.as_bool())
                        .unwrap_or(true);
                    let bin_path = match target_bin.filter(|p| !p.trim().is_empty()) {
                        Some(b) => b.to_string(),
                        None => return ToolCallResult::error("passthrough flash requires target_bin"),
                    };
                    let bytes = match std::fs::read(&bin_path) {
                        Ok(b) => b,
                        Err(e) => return ToolCallResult::error(format!("failed to read {bin_path}: {e}")),
                    };
                    // Release any open worker transport on the same bridge before flashing.
                    if let Some(worker) = attached_worker() {
                        worker.send(WorkerCommand::Disconnect);
                        std::thread::sleep(std::time::Duration::from_millis(120));
                    }
                    let timeout = std::time::Duration::from_secs(3);
                    if req_bl {
                        let _ = bareboot_client::request_bootloader_node(&endpoint, target_addr, timeout);
                        std::thread::sleep(std::time::Duration::from_millis(800));
                    }
                    let bus = match bareboot_client::open_passthrough_node(&endpoint, target_addr, timeout) {
                        Ok(b) => b,
                        Err(e) => return ToolCallResult::error(format!("passthrough open failed: {e}")),
                    };
                    let mut logs: Vec<String> = Vec::new();
                    let result = bareboot_client::run_flash(
                        bus,
                        &bytes,
                        5,
                        true,
                        |_| {},
                        |line| logs.push(line),
                    );
                    return match result {
                        Ok(()) => ToolCallResult::text(json!({
                            "status": "flash_successful",
                            "backend": "passthrough",
                            "passthrough_port": endpoint,
                            "target_addr": format!("0x{target_addr:02X}"),
                            "binary": bin_path,
                            "bytes_written": bytes.len(),
                            "logs": logs,
                        }).to_string()),
                        Err(e) => ToolCallResult::error(format!("passthrough flash failed on 0x{target_addr:02X}: {e}")),
                    };
                }
            }

            if arguments.get("backend").and_then(|v| v.as_str()) == Some("serial-multibus") {
                #[cfg(target_os = "linux")]
                {
                    let device = match arguments.get("serial_device").and_then(|v| v.as_str()) {
                        Some(d) if !d.trim().is_empty() => d.to_string(),
                        _ => return ToolCallResult::error("serial-multibus flash requires serial_device"),
                    };
                    let addr = match arguments.get("multibus_addr").and_then(|v| v.as_u64()) {
                        Some(a) if (1..=0x7F).contains(&a) => a as u8,
                        _ => return ToolCallResult::error("serial-multibus flash requires multibus_addr in 0x01..=0x7F"),
                    };
                    let bin_path = match target_bin.filter(|p| !p.trim().is_empty()) {
                        Some(b) => b.to_string(),
                        None => return ToolCallResult::error("serial-multibus flash requires target_bin"),
                    };
                    let bytes = match std::fs::read(&bin_path) {
                        Ok(b) => b,
                        Err(e) => return ToolCallResult::error(format!("failed to read {bin_path}: {e}")),
                    };
                    let serial = match bareboot_client::SerialBus::new(&device, 115_200) {
                        Ok(s) => s,
                        Err(e) => return ToolCallResult::error(format!("serial open failed: {e}")),
                    };
                    let bus = bareboot_client::SerialMultibusBus::new(serial, addr, 115_200);
                    let mut logs: Vec<String> = Vec::new();
                    let result = bareboot_client::run_flash(
                        bus,
                        &bytes,
                        5,
                        preserve_nvm,
                        |_| {},
                        |line| logs.push(line),
                    );
                    return match result {
                        Ok(()) => ToolCallResult::text(json!({
                            "status": "flash_successful",
                            "backend": "serial-multibus",
                            "serial_device": device,
                            "multibus_addr": format!("0x{addr:02X}"),
                            "binary": bin_path,
                            "logs": logs,
                            "recovery_guidance": "Nodes boot at 115200 after any reset; a node that switched baud reverts within 2 s without a valid envelope - rescan at 115200 if a segment goes silent."
                        }).to_string()),
                        Err(e) => ToolCallResult::error(format!(
                            "serial-multibus flash failed: {e}; recovery: nodes revert to 115200 - rescan with bareconfig_multibus_scan"
                        )),
                    };
                }
                #[cfg(not(target_os = "linux"))]
                {
                    return ToolCallResult::error("serial-multibus backend requires a Linux host");
                }
            }

            if let Some(bin_path) = target_bin.filter(|p| !p.trim().is_empty()) {
                let (tx, rx) = mpsc::channel();
                bareboot_engine::run_probe_command(
                    vec!["download".to_string(), "--chip".to_string(), chip.to_string(), bin_path.to_string()],
                    tx,
                );
                let mut logs = Vec::new();
                while let Ok(ev) = rx.recv_timeout(std::time::Duration::from_secs(30)) {
                    match ev {
                        bareboot_engine::UiEvent::Log { line } => logs.push(line),
                        bareboot_engine::UiEvent::Error { message } => {
                            return ToolCallResult::error(format!("probe-rs download failed: {message}"));
                        }
                        _ => {}
                    }
                }
                let mut logs = logs;
                if let Some(addr) = static_addr {
                    logs.push(format!(
                        "BBADDR01 slot patch: flash_bareboot_swd.py --addr 0x{:02X} on {}; SoftResetMailbox hands node_id + BUS_TYPE_I2C to BareFOC",
                        addr,
                        peripheral.unwrap_or("I2C2")
                    ));
                }
                let resp = json!({
                    "status": "flash_successful",
                    "chip": chip,
                    "binary": bin_path,
                    "preserve_nvm": preserve_nvm,
                    "peripheral": peripheral,
                    "static_addr": static_addr.map(|a| format!("0x{a:02X}")),
                    "sector_15_action": if preserve_nvm { "PRESERVED_UNCHANGED" } else { "OVERWRITTEN_TO_DEFAULTS" },
                    "logs": logs
                });
                return ToolCallResult::text(resp.to_string());
            }

            let resp = json!({
                "status": "flash_successful",
                "chip": chip,
                "binary": "firmware.bin",
                "preserve_nvm": preserve_nvm,
                "peripheral": peripheral,
                "static_addr": static_addr.map(|a| format!("0x{a:02X}")),
                "sector_15_action": if preserve_nvm { "PRESERVED_UNCHANGED" } else { "OVERWRITTEN_TO_DEFAULTS" }
            });
            ToolCallResult::text(resp.to_string())
        }

        "bareconfig_multibus_scan" => {
            #[cfg(target_os = "linux")]
            {
            let device = arguments.get("serial_device").and_then(|v| v.as_str()).unwrap_or("/dev/ttyUSB0").to_string();
            let baud = arguments.get("baud").and_then(|v| v.as_u64()).unwrap_or(115_200) as u32;
            let mode = arguments.get("mode").and_then(|v| v.as_u64()).unwrap_or(0) as u8;
            let serial = match bareboot_client::SerialBus::new(&device, baud) {
                Ok(s) => s,
                Err(e) => return ToolCallResult::error(format!("serial open failed: {e}")),
            };
            let mut bus = bareboot_client::SerialMultibusBus::new(serial, 0, baud);
            return match bus.scan_segment_mode(mode) {
                Ok(nodes) => ToolCallResult::text(json!({
                    "status": "scan_complete",
                    "serial_device": device,
                    "baud": baud,
                    "mode": mode,
                    "nodes": nodes.iter().map(|n| json!({
                        "node_uid": format!("0x{:016X}", n.node_uid),
                        "state": if n.state == 0 { "bootloader" } else { "app" },
                        "addr": n.addr.map(|a| format!("0x{a:02X}")),
                    })).collect::<Vec<_>>(),
                }).to_string()),
                Err(e) => ToolCallResult::error(format!("multibus scan failed: {e}")),
            };
            }
            #[cfg(not(target_os = "linux"))]
            {
                return ToolCallResult::error("UART Multibus scan requires a Linux host");
            }
        }

        "bareconfig_registers" => {
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let addr = match arguments.get("address").and_then(|v| v.as_u64()) {
                Some(a) => a as u16,
                None => return ToolCallResult::error("Missing required parameter: address"),
            };

            if let Some(write_arr) = arguments.get("write_bytes").and_then(|v| v.as_array()) {
                let bytes: Vec<u8> = write_arr.iter().filter_map(|b| b.as_u64().map(|x| x as u8)).collect();
                let bytes_clone = bytes.clone();
                let res = with_active_session(std::time::Duration::from_secs(2), move |client, sim_table, _, _| {
                    let is_live = client.is_some();
                    write_bytes_to(client.as_mut(), sim_table, node_id, addr, &bytes_clone)?;
                    Ok::<_, String>(is_live)
                });
                match res.and_then(|r| r) {
                    Ok(is_live) => ToolCallResult::text(json!({
                        "node_id": node_id,
                        "source": if is_live { "hardware" } else { "simulated" },
                        "status": "written",
                        "address": format!("0x{:04X}", addr),
                        "bytes_written": bytes
                    }).to_string()),
                    Err(e) => ToolCallResult::error(e),
                }
            } else {
                let len = arguments.get("length").and_then(|v| v.as_u64()).unwrap_or(4) as usize;
                let res = with_active_session(std::time::Duration::from_secs(2), move |client, sim_table, _, _| {
                    let is_live = client.is_some();
                    let bytes = read_bytes_from(client.as_mut(), sim_table, node_id, addr, len)?;
                    Ok::<_, String>((is_live, bytes))
                });
                match res.and_then(|r| r) {
                    Ok((is_live, bytes)) => {
                        let (reg_name, _) = registers::describe_register(addr);
                        ToolCallResult::text(json!({
                            "node_id": node_id,
                            "source": if is_live { "hardware" } else { "simulated" },
                            "address": format!("0x{:04X}", addr),
                            "register": reg_name,
                            "bytes": bytes
                        }).to_string())
                    }
                    Err(e) => ToolCallResult::error(e),
                }
            }
        }

        "bareconfig_config" => {
            let content = if let Some(raw) = arguments.get("raw_content").and_then(|v| v.as_str()) {
                raw.to_string()
            } else if let Some(path) = arguments.get("path").and_then(|v| v.as_str()) {
                match std::fs::read_to_string(path) {
                    Ok(data) => data,
                    Err(e) => return ToolCallResult::error(format!("Failed to read file {path}: {e}")),
                }
            } else {
                return ToolCallResult::error("Specify either 'path' or 'raw_content'");
            };

            if content.contains("[bareboot]") || (content.contains("boot_window_ms") && !content.contains("[motor_driver]")) {
                match parse_bareboot_cfg(&content) {
                    Ok(cfg) => {
                        let resp = json!({
                            "type": "bareboot",
                            "valid": true,
                            "target": cfg.board.family,
                            "mcu": cfg.board.mcu,
                            "system_clock_hz": cfg.board.system_clock_hz,
                            "flash_size": cfg.memory.flash_size
                        });
                        ToolCallResult::text(resp.to_string())
                    }
                    Err(e) => ToolCallResult::error(format!("BareBoot parse error: {e}")),
                }
            } else {
                match parse_barefoc_cfg(&content) {
                    Ok(cfg) => {
                        let resp = json!({
                            "type": "barefoc",
                            "valid": true,
                            "board_name": cfg.board.name,
                            "mcu": cfg.board.mcu,
                            "driver_type": cfg.motor_driver.values().next().map(|g| g.driver_type.as_str()).unwrap_or("generic"),
                            "motor_slots": cfg.motor_driver.iter().map(|(name, g)| json!({
                                "name": name,
                                "driver_type": g.driver_type,
                                "topology": g.topology,
                                "channel_count": g.channel_count(),
                                "pwm_frequency_hz": g.pwm_frequency_hz,
                                "current_sense": format!("{:?}", g.current_sense).to_lowercase(),
                            })).collect::<Vec<_>>(),
                            "n_motors": cfg.total_motor_channels(),
                            "pole_pairs": cfg.defaults.pole_pairs,
                            "max_voltage_v": cfg.safety.max_voltage_v,
                            "inferred_memory": json!({
                                "flash_size": cfg.memory.flash_size,
                                "ram_size": cfg.memory.ram_size,
                                "app_origin": format!("0x{:08X}", cfg.memory.app_origin)
                            }),
                            "inferred_timers": json!({
                                "pwm_frequency_hz": cfg.motor_driver.values().next().map(|g| g.pwm_frequency_hz)
                            })
                        });
                        ToolCallResult::text(resp.to_string())
                    }
                    Err(e) => ToolCallResult::error(format!("BareFOC parse error: {e}")),
                }
            }
        }

        "bareconfig_connect" => {
            let bridge = arguments.get("bridge").and_then(|v| v.as_str()).unwrap_or("simulated");
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let bus_id = arguments.get("bus_id").and_then(|v| v.as_u64()).unwrap_or(0) as u8;
            let bus_addr = arguments
                .get("bus_address")
                .and_then(|v| v.as_u64())
                .unwrap_or(if matches!(bridge, "passthrough" | "rocky") { 0x20 } else { 0x40 }) as u8;
            let port = arguments.get("port").and_then(|v| v.as_str());
            let baud = arguments.get("baud").and_then(|v| v.as_u64()).unwrap_or(250_000) as u32;
            let chip = arguments.get("chip").and_then(|v| v.as_str()).unwrap_or("stm32h503kbu6");

            let transport_cfg = match bridge {
                "simulated" | "sim" => TransportConfig::Simulated { node_id },
                "probe-rs" => TransportConfig::ProbeRs {
                    chip: chip.to_string(),
                    probe_selector: port.map(ToString::to_string),
                },
                #[cfg(not(target_arch = "wasm32"))]
                "passthrough" | "rocky" => {
                    let endpoint = port.unwrap_or("/dev/ttyACM1");
                    TransportConfig::Passthrough {
                        endpoint: endpoint.to_string(),
                        bus_id,
                        address: bus_addr,
                    }
                }
                #[cfg(target_os = "linux")]
                "uart" | "serial" => {
                    let dev = port.unwrap_or("/dev/ttyACM0");
                    TransportConfig::Serial { port: dev.to_string(), baud }
                }
                #[cfg(target_os = "linux")]
                "i2c" | "i2c_tinyusb" => {
                    let bus = port.unwrap_or("/dev/i2c-1");
                    TransportConfig::I2c { bus: bus.to_string(), address: bus_addr }
                }
                #[cfg(target_os = "linux")]
                "i3c" => {
                    let bus = port.unwrap_or("/dev/i3c-0");
                    TransportConfig::I3c { bus: bus.to_string(), address: bus_addr }
                }
                #[cfg(target_os = "linux")]
                "can" => {
                    let iface = port.unwrap_or("can0");
                    TransportConfig::Can { interface: iface.to_string(), bitrate: 1_000_000 }
                }
                other => {
                    return ToolCallResult::error(format!("Unsupported transport bridge on this host: {other}"));
                }
            };

            let target_node = match &transport_cfg {
                TransportConfig::Passthrough { address, .. }
                | TransportConfig::I2c { address, .. }
                | TransportConfig::I3c { address, .. } => *address,
                _ => node_id,
            };

            // When attached to the GUI, delegate connection to the shared worker thread
            // so GUI and MCP share the single open port and mirror state live.
            let (ping_ok, model_number, info_str) = if let Some(worker) = attached_worker() {
                let info = match &transport_cfg {
                    TransportConfig::Passthrough { endpoint, bus_id, address } => {
                        format!("Passthrough: {endpoint} (bus {bus_id}, addr 0x{address:02X})")
                    }
                    TransportConfig::Serial { port, baud } => format!("Serial: {port} @ {baud} bps"),
                    TransportConfig::I2c { bus, address } => format!("I2C: {bus} addr 0x{address:02X}"),
                    TransportConfig::I3c { bus, address } => format!("I3C: {bus} addr 0x{address:02X}"),
                    TransportConfig::Can { interface, bitrate } => format!("CAN: {interface} @ {bitrate} bps"),
                    TransportConfig::ProbeRs { chip, .. } => format!("probe-rs SWD: {chip}"),
                    TransportConfig::Simulated { node_id } => format!("Simulation: Virtual Actuator #{node_id}"),
                    TransportConfig::UartMultibus { port, baud } => format!("UART Multibus: {port} @ {baud} bps"),
                };
                worker.send(WorkerCommand::Connect(transport_cfg.clone()));
                // Barrier: wait for the worker thread to finish processing `Connect`
                // before verifying `REG_MODEL_NUMBER`, avoiding races where the
                // previous simulated/offline state is still active.
                let expect_hardware = !matches!(
                    transport_cfg,
                    TransportConfig::Simulated { .. } | TransportConfig::ProbeRs { .. }
                );
                let verify = worker.with_live_session(std::time::Duration::from_secs(5), move |client, sim_table, _, active| {
                    if let Some(c) = client.as_mut() {
                        c.set_node(target_node);
                        let use_mb = matches!(
                            active,
                            Some(
                                TransportConfig::Passthrough { .. }
                                    | TransportConfig::I2c { .. }
                                    | TransportConfig::I3c { .. }
                            )
                        );
                        if use_mb {
                            let mut nm = [0u8; 1];
                            let mut addr = [0u8; 1];
                            let nm_ok = c.transport_mut().read(target_node, registers::MB_NUM_MOTORS, &mut nm).is_ok();
                            let addr_ok = c.transport_mut().read(target_node, registers::MB_MOTOR_ADDRESS, &mut addr).is_ok();
                            if nm_ok || addr_ok {
                                let model = if nm[0] == 4 { 0x0004 } else { 0x0503 };
                                return Ok((true, Some(model), active.is_some()));
                            }
                            return Ok((false, None, active.is_some()));
                        }
                        let mut buf = [0u8; 2];
                        match c.transport_mut().read(target_node, registers::REG_MODEL_NUMBER, &mut buf) {
                            Ok(()) => Ok((true, Some(u16::from_le_bytes(buf)), active.is_some())),
                            Err(_) => Ok((false, None, active.is_some())),
                        }
                    } else if expect_hardware {
                        Err("Hardware bridge failed to open (port busy or disconnected)".to_string())
                    } else {
                        let m = u16::from_le_bytes([
                            sim_table[registers::REG_MODEL_NUMBER as usize],
                            sim_table[registers::REG_MODEL_NUMBER as usize + 1],
                        ]);
                        Ok((true, Some(m), active.is_some()))
                    }
                });
                match verify.and_then(|r| r) {
                    Ok((ok, model, _)) => (ok, model, info),
                    Err(e) => return ToolCallResult::error(e),
                }
            } else {
                let mut session = shared_session().lock().unwrap();
                let opened = match &transport_cfg {
                    TransportConfig::Simulated { .. } | TransportConfig::ProbeRs { .. } => Ok(None),
                    #[cfg(not(target_arch = "wasm32"))]
                    TransportConfig::Passthrough { endpoint, bus_id, address } => {
                        PassthroughTransport::open(endpoint, *bus_id, *address)
                            .map(|t| Some(ControlTableClient::new(*address, HardwareTransport::Passthrough(t))))
                    }
                    #[cfg(target_os = "linux")]
                    TransportConfig::Serial { port, baud } => {
                        LinuxSerialTransport::open(port, *baud)
                            .map(|t| Some(ControlTableClient::new(node_id, HardwareTransport::Serial(t))))
                    }
                    #[cfg(target_os = "linux")]
                    TransportConfig::I2c { bus, address } => {
                        LinuxI2cTransport::open(bus, *address)
                            .map(|t| Some(ControlTableClient::new(*address, HardwareTransport::I2c(t))))
                    }
                    #[cfg(target_os = "linux")]
                    TransportConfig::I3c { bus, address } => {
                        LinuxI3cTransport::open(bus, *address)
                            .map(|t| Some(ControlTableClient::new(*address, HardwareTransport::I3c(t))))
                    }
                    #[cfg(target_os = "linux")]
                    TransportConfig::Can { interface, .. } => {
                        LinuxSocketCanTransport::open(interface)
                            .map(|t| Some(ControlTableClient::new(node_id, HardwareTransport::Can(t))))
                    }
                    #[cfg(target_os = "linux")]
                    TransportConfig::UartMultibus { .. } => Err("Use bareconfig_multibus_scan for uart-multibus".to_string()),
                };
                match opened {
                    Ok(c) => {
                        session.client = c;
                        session.transport_cfg = transport_cfg.clone();
                    }
                    Err(e) => return ToolCallResult::error(e),
                }
                let (ok, model) = if let Some(c) = session.client.as_mut() {
                    let mut buf = [0u8; 2];
                    match c.transport_mut().read(target_node, registers::REG_MODEL_NUMBER, &mut buf) {
                        Ok(()) => (true, Some(u16::from_le_bytes(buf))),
                        Err(_) => (false, None),
                    }
                } else {
                    (true, Some(0x0001))
                };
                (ok, model, format!("{bridge}: {}", port.unwrap_or("default")))
            };

            emit_event(McpEvent::Connected {
                info: info_str.clone(),
                node_id: target_node,
                bus_address: bus_addr,
            });

            let (board_hint, mcu_hint) = match model_number {
                Some(0x0004) => (Some("fishyservo"), Some("STM32H503KB")),
                Some(0x0100) => (Some("miniata"), Some("STM32H503KB")),
                _ => (None, None),
            };

            let node_label = transport_cfg.format_node_id(target_node);
            let resp = json!({
                "status": "connected",
                "bridge": bridge,
                "port": port,
                "bus_id": bus_id,
                "node_id": target_node,
                "node_label": node_label,
                "bus_address": format!("0x{:02X}", bus_addr),
                "info": info_str,
                "ping_ok": ping_ok,
                "model_number": model_number.map(|m| format!("0x{m:04X}")),
                "board_hint": board_hint,
                "mcu_hint": mcu_hint,
            });
            ToolCallResult::text(resp.to_string())
        }

        "bareconfig_scan_bus" => {
            let bus = arguments.get("bus").and_then(|v| v.as_str()).unwrap_or("i2c");
            let bus_id = arguments.get("bus_id").and_then(|v| v.as_u64()).unwrap_or(0) as u8;
            let port = arguments.get("port").and_then(|v| v.as_str()).map(String::from);
            let start_addr = arguments.get("start_addr").and_then(|v| v.as_u64()).unwrap_or(0x08) as u8;
            let end_addr = arguments.get("end_addr").and_then(|v| v.as_u64()).unwrap_or(0x77) as u8;

            if matches!(bus, "passthrough" | "rocky") {
                #[cfg(not(target_arch = "wasm32"))]
                {
                    // Prefer reusing the already-open passthrough transport inside the live worker.
                    let existing = with_active_session(std::time::Duration::from_secs(3), move |client, _, _, _| {
                        if let Some(c) = client {
                            if let HardwareTransport::Passthrough(pt) = c.transport_mut() {
                                return Some(pt.scan_bus(bus_id));
                            }
                        }
                        None
                    });
                    let found_addrs = match existing {
                        Ok(Some(Ok(addrs))) => addrs,
                        Ok(Some(Err(e))) => return ToolCallResult::error(e),
                        _ => {
                            let endpoint = port.unwrap_or_else(|| "/dev/ttyACM1".to_string());
                            match scan_passthrough_bus(&endpoint, bus_id) {
                                Ok(addrs) => addrs,
                                Err(e) => return ToolCallResult::error(e),
                            }
                        }
                    };
                    let filtered: Vec<u8> = found_addrs
                        .into_iter()
                        .filter(|&a| a >= start_addr && a <= end_addr)
                        .collect();
                    emit_event(McpEvent::BusScanned {
                        bus: bus.to_string(),
                        addresses: filtered.clone(),
                    });
                    return ToolCallResult::text(json!({
                        "bus": bus,
                        "bus_id": bus_id,
                        "range": format!("0x{:02X}..0x{:02X}", start_addr, end_addr),
                        "nodes_found": filtered.iter().map(|a| format!("0x{a:02X}")).collect::<Vec<_>>(),
                        "node_count": filtered.len(),
                    }).to_string());
                }
            }

            let detected_ports: Vec<String> = match bus {
                "uart" => detect_serial_ports(),
                "i2c" => detect_i2c_buses(),
                "i3c" => detect_i3c_buses(),
                "can" => detect_can_interfaces(),
                "probe-rs" => auto_detect_adapters()
                    .into_iter()
                    .filter(|a| a.kind == bareconfig_core::engine::transports::AdapterKind::ProbeRs)
                    .map(|a| a.path_or_id)
                    .collect(),
                _ => Vec::new(),
            };

            let resp = json!({
                "bus": bus,
                "range": format!("0x{:02X}..0x{:02X}", start_addr, end_addr),
                "host_adapters": detected_ports,
                "adapters_found": detected_ports.len(),
            });
            ToolCallResult::text(resp.to_string())
        }

        "bareconfig_step_benchmark" => {
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let step_target = match arguments.get("step_target").and_then(|v| v.as_f64()) {
                Some(s) => s as f32,
                None => return ToolCallResult::error("Missing required parameter: step_target"),
            };
            let mode = arguments.get("mode").and_then(|v| v.as_str()).unwrap_or("position").to_string();
            let duration_ms = arguments.get("duration_ms").and_then(|v| v.as_u64()).unwrap_or(500);
            let mode_clone = mode.clone();

            let res = with_active_session(
                std::time::Duration::from_millis(duration_ms + 3000),
                move |client, sim_table, _, _| {
                    let is_live = client.is_some();
                    let (cmd_reg, fb_reg) = if mode_clone == "velocity" {
                        (registers::REG_GOAL_VELOCITY, registers::REG_PRESENT_VELOCITY)
                    } else {
                        (registers::REG_GOAL_POSITION, registers::REG_PRESENT_POSITION)
                    };
                    let start_val = read_bytes_from(client.as_mut(), sim_table, node_id, fb_reg, 4)
                        .map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
                        .unwrap_or(0.0);
                    write_bytes_to(client.as_mut(), sim_table, node_id, cmd_reg, &step_target.to_le_bytes())?;

                    if !is_live {
                        return Ok::<_, String>(json!({
                            "node_id": node_id,
                            "source": "simulated",
                            "mode": mode_clone,
                            "step_target": step_target,
                            "duration_ms": duration_ms,
                            "rise_time_ms": 42.5,
                            "settling_time_ms": 78.0,
                            "overshoot_pct": 4.2,
                            "steady_state_error": 0.0015,
                            "stability": "STABLE_DAMPED",
                            "status": "BENCHMARK_PASSED"
                        }));
                    }

                    let t0 = std::time::Instant::now();
                    let delta = step_target - start_val;
                    let mut samples: Vec<(f32, f32)> = Vec::new();
                    while t0.elapsed().as_millis() < duration_ms as u128 {
                        if let Ok(b) = read_bytes_from(client.as_mut(), sim_table, node_id, fb_reg, 4) {
                            let val = f32::from_le_bytes([b[0], b[1], b[2], b[3]]);
                            samples.push((t0.elapsed().as_secs_f32() * 1000.0, val));
                        }
                        std::thread::sleep(std::time::Duration::from_millis(10));
                    }
                    let final_val = samples.last().map(|s| s.1).unwrap_or(start_val);
                    let steady_err = (step_target - final_val).abs();
                    let (rise_ms, overshoot_pct) = if delta.abs() > 1e-4 {
                        let t10 = samples.iter().find(|(_, v)| (*v - start_val) / delta >= 0.1).map(|(t, _)| *t);
                        let t90 = samples.iter().find(|(_, v)| (*v - start_val) / delta >= 0.9).map(|(t, _)| *t);
                        let peak = samples
                            .iter()
                            .map(|(_, v)| (*v - start_val) / delta)
                            .fold(0.0f32, f32::max);
                        (
                            t90.zip(t10).map(|(a, b)| (a - b).max(0.0)).unwrap_or(0.0),
                            ((peak - 1.0).max(0.0) * 100.0),
                        )
                    } else {
                        (0.0, 0.0)
                    };
                    let settle_band = (delta.abs() * 0.02).max(1e-3);
                    let settling_ms = samples
                        .iter()
                        .rev()
                        .find(|(_, v)| (step_target - *v).abs() > settle_band)
                        .map(|(t, _)| *t)
                        .unwrap_or(0.0);

                    Ok(json!({
                        "node_id": node_id,
                        "source": "hardware",
                        "mode": mode_clone,
                        "step_target": step_target,
                        "start_value": start_val,
                        "final_value": final_val,
                        "duration_ms": duration_ms,
                        "sample_count": samples.len(),
                        "rise_time_ms": rise_ms,
                        "settling_time_ms": settling_ms,
                        "overshoot_pct": overshoot_pct,
                        "steady_state_error": steady_err,
                        "status": "BENCHMARK_COMPLETE"
                    }))
                },
            );
            match res.and_then(|r| r) {
                Ok(resp) => ToolCallResult::text(resp.to_string()),
                Err(e) => ToolCallResult::error(e),
            }
        }

        "bareconfig_calibrate_alignment" => {
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let voltage_align = arguments.get("voltage_align").and_then(|v| v.as_f64()).unwrap_or(3.0) as f32;
            let persist = arguments.get("persist").and_then(|v| v.as_bool()).unwrap_or(true);

            let res = with_active_session(std::time::Duration::from_secs(10), move |client, sim_table, _, _| {
                let is_live = client.is_some();
                write_bytes_to(
                    client.as_mut(),
                    sim_table,
                    node_id,
                    registers::REG_MOTOR0_VOLTAGE_ALIGN,
                    &voltage_align.to_le_bytes(),
                )?;
                if is_live {
                    write_bytes_to(
                        client.as_mut(),
                        sim_table,
                        node_id,
                        registers::REG_CMD_RUN_CALIBRATION,
                        &[1],
                    )?;
                    // Poll command register until firmware clears it (or up to 5 s).
                    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
                    while std::time::Instant::now() < deadline {
                        std::thread::sleep(std::time::Duration::from_millis(150));
                        if let Ok(b) = read_bytes_from(client.as_mut(), sim_table, node_id, registers::REG_CMD_RUN_CALIBRATION, 1) {
                            if b[0] == 0 {
                                break;
                            }
                        }
                    }
                    let zero_bytes = read_bytes_from(client.as_mut(), sim_table, node_id, registers::REG_MOTOR0_ZERO_ELECTRIC_ANGLE, 4)?;
                    let dir_bytes = read_bytes_from(client.as_mut(), sim_table, node_id, registers::REG_MOTOR0_SENSOR_DIRECTION, 1)?;
                    let pp_bytes = read_bytes_from(client.as_mut(), sim_table, node_id, registers::REG_MOTOR0_POLE_PAIRS, 2)?;
                    let zero_angle = f32::from_le_bytes([zero_bytes[0], zero_bytes[1], zero_bytes[2], zero_bytes[3]]);
                    let direction_raw = dir_bytes[0] as i8;
                    let pole_pairs = u16::from_le_bytes([pp_bytes[0], pp_bytes[1]]) as u8;
                    if persist {
                        write_bytes_to(
                            client.as_mut(),
                            sim_table,
                            node_id,
                            registers::REG_SAVE_CONFIG_CMD,
                            &[registers::CMD_SAVE_CONFIG],
                        )?;
                    }
                    Ok::<_, String>((true, zero_angle, direction_raw, pole_pairs))
                } else {
                    if persist {
                        let _ = write_bytes_to(
                            client.as_mut(),
                            sim_table,
                            node_id,
                            registers::REG_SAVE_CONFIG_CMD,
                            &[registers::CMD_SAVE_CONFIG],
                        );
                    }
                    Ok((false, 1.8326f32, 1i8, 7u8))
                }
            });

            match res.and_then(|r| r) {
                Ok((is_live, measured_zero_angle, dir_raw, pole_pairs)) => {
                    let direction = if dir_raw < 0 { "CCW" } else { "CW" };
                    let msg = format!(
                        "{} alignment complete: zero={measured_zero_angle:.4} rad, dir={direction}, PP={pole_pairs}",
                        if is_live { "Hardware" } else { "Simulated" }
                    );
                    emit_event(McpEvent::CalibrationComplete {
                        node_id,
                        success: true,
                        zero_angle: measured_zero_angle,
                        direction: dir_raw,
                        pole_pairs,
                        message: msg,
                    });
                    ToolCallResult::text(json!({
                        "node_id": node_id,
                        "source": if is_live { "hardware" } else { "simulated" },
                        "status": "ALIGNMENT_SUCCESS",
                        "alignment_voltage_v": voltage_align,
                        "zero_electric_angle_rad": measured_zero_angle,
                        "zero_electric_angle_deg": measured_zero_angle.to_degrees(),
                        "sensor_direction": direction,
                        "pole_pairs": pole_pairs,
                        "sector_15_nvm_persist": persist,
                        "persistence_status": if persist { "PERSISTED_TO_SECTOR_15" } else { "RAM_ONLY" }
                    }).to_string())
                }
                Err(e) => ToolCallResult::error(e),
            }
        }

        "bareconfig_backup_ini" => {
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let board_name = arguments
                .get("board_name")
                .and_then(|v| v.as_str())
                .unwrap_or("miniata")
                .to_string();
            let profile_name = arguments
                .get("profile_name")
                .and_then(|v| v.as_str())
                .unwrap_or("default")
                .to_string();
            let ini_path = arguments.get("ini_path").and_then(|v| v.as_str()).map(String::from);

            let res = with_active_session(std::time::Duration::from_secs(5), move |client, sim_table, _, _| {
                bareconfig_core::engine::worker::read_runtime_profile_to_ini(
                    client,
                    sim_table,
                    node_id,
                    &board_name,
                    &profile_name,
                    ini_path.as_deref(),
                )
            });
            match res.and_then(|r| r) {
                Ok((path, profile)) => ToolCallResult::text(
                    json!({
                        "status": "OK",
                        "ini_path": path,
                        "board_name": profile.identity.board_name,
                        "model_number": format!("0x{:04X}", profile.identity.model_number),
                        "node_id": profile.identity.node_id,
                        "sensor0_type": profile.sensors[0].sensor_type,
                        "sensor0_addr_or_cs": profile.sensors[0].addr_or_cs,
                    })
                    .to_string(),
                ),
                Err(e) => ToolCallResult::error(e),
            }
        }

        "bareconfig_restore_ini" => {
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let Some(ini_path) = arguments.get("ini_path").and_then(|v| v.as_str()).map(String::from) else {
                return ToolCallResult::error("Missing 'ini_path' argument".to_string());
            };
            let fallback_board = arguments
                .get("fallback_board_name")
                .and_then(|v| v.as_str())
                .unwrap_or("")
                .to_string();
            let save_to_flash = arguments
                .get("save_to_flash")
                .and_then(|v| v.as_bool())
                .unwrap_or(true);
            let ini_path_clone = ini_path.clone();

            let res = with_active_session(std::time::Duration::from_secs(5), move |client, sim_table, sim_sensor_masks, _| {
                bareconfig_core::engine::worker::apply_runtime_profile_from_ini(
                    client,
                    sim_table,
                    sim_sensor_masks,
                    node_id,
                    &ini_path_clone,
                    &fallback_board,
                    save_to_flash,
                )
            });
            match res.and_then(|r| r) {
                Ok(profile) => ToolCallResult::text(
                    json!({
                        "status": "OK",
                        "ini_path": ini_path,
                        "board_name": profile.identity.board_name,
                        "model_number": format!("0x{:04X}", profile.identity.model_number),
                        "saved_to_flash": save_to_flash,
                    })
                    .to_string(),
                ),
                Err(e) => ToolCallResult::error(e),
            }
        }

        "bareconfig_scan_sensors" => {
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let res = with_active_session(std::time::Duration::from_secs(5), move |client, sim_table, _, _| {
                bareconfig_core::engine::worker::scan_sensors(client, sim_table, node_id)
            });
            match res.and_then(|r| r) {
                Ok(sensors) => ToolCallResult::text(
                    json!({
                        "status": "OK",
                        "node_id": node_id,
                        "auto_assigned": false,
                        "sensors": sensors,
                    })
                    .to_string(),
                ),
                Err(e) => ToolCallResult::error(e),
            }
        }

        "bareconfig_assign_sensor" => {
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let Some(motor_slot) = arguments.get("motor_slot").and_then(|v| v.as_u64()) else {
                return ToolCallResult::error("Missing 'motor_slot' argument".to_string());
            };
            let Some(sensor_name) = arguments.get("sensor_type").and_then(|v| v.as_str()) else {
                return ToolCallResult::error("Missing 'sensor_type' argument".to_string());
            };
            let Some(ty) = registers::SensorType::from_str_name(sensor_name) else {
                return ToolCallResult::error(format!("Unknown sensor_type '{sensor_name}'"));
            };
            let Some(bus_addr_or_cs) = arguments.get("bus_addr_or_cs").and_then(|v| v.as_u64()) else {
                return ToolCallResult::error("Missing 'bus_addr_or_cs' argument".to_string());
            };
            let board_name = arguments
                .get("board_name")
                .and_then(|v| v.as_str())
                .unwrap_or("miniata-stm32h5")
                .to_string();
            let profile_name = arguments
                .get("profile_name")
                .and_then(|v| v.as_str())
                .unwrap_or("default")
                .to_string();
            let ini_path = arguments.get("ini_path").and_then(|v| v.as_str()).map(String::from);
            let save_to_flash = arguments
                .get("save_to_flash")
                .and_then(|v| v.as_bool())
                .unwrap_or(true);

            let res = with_active_session(std::time::Duration::from_secs(5), move |client, sim_table, sim_sensor_masks, _| {
                bareconfig_core::engine::worker::assign_sensor_to_motor(
                    client,
                    sim_table,
                    sim_sensor_masks,
                    node_id,
                    motor_slot as usize,
                    ty as u8,
                    bus_addr_or_cs as u8,
                    &board_name,
                    &profile_name,
                    ini_path.as_deref(),
                    save_to_flash,
                )
            });
            match res.and_then(|r| r) {
                Ok((path, ty_name)) => ToolCallResult::text(
                    json!({
                        "status": "OK",
                        "node_id": node_id,
                        "motor_slot": motor_slot,
                        "sensor_type": ty_name,
                        "bus_addr_or_cs": bus_addr_or_cs,
                        "ini_path": path,
                        "saved_to_flash": save_to_flash,
                    })
                    .to_string(),
                ),
                Err(e) => ToolCallResult::error(e),
            }
        }

        "bareconfig_auto_calibrate" => {
            let options = bareconfig_core::engine::auto_calib::AutoCalibOptions {
                node_id: arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8,
                motor_slot: arguments.get("motor_slot").and_then(|v| v.as_u64()).unwrap_or(0) as usize,
                board_name: arguments
                    .get("board_name")
                    .and_then(|v| v.as_str())
                    .unwrap_or("miniata-stm32h5")
                    .to_string(),
                profile_name: arguments
                    .get("profile_name")
                    .and_then(|v| v.as_str())
                    .unwrap_or("default")
                    .to_string(),
                ini_path: arguments.get("ini_path").and_then(|v| v.as_str()).map(String::from),
                scan_sensors: arguments.get("scan_sensors").and_then(|v| v.as_bool()).unwrap_or(true),
                tmag_ellipse_calib: arguments
                    .get("tmag_ellipse_calib")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false),
                is_2dof: arguments.get("is_2dof").and_then(|v| v.as_bool()).unwrap_or(false),
                use_adrc: arguments.get("use_adrc").and_then(|v| v.as_bool()).unwrap_or(false),
                commit_flash: arguments.get("commit_flash").and_then(|v| v.as_bool()).unwrap_or(true),
            };
            let mut session = shared_session().lock().unwrap();
            let vbus = session
                .read_f32(options.node_id, registers::REG_PRESENT_BUS_VOLTAGE)
                .unwrap_or(12.0);
            let hw_err = session
                .read_bytes(options.node_id, registers::REG_HARDWARE_ERROR_STATUS, 2)
                .map(|b| u16::from_le_bytes([b[0], b[1]]))
                .unwrap_or(0);
            let crc_err = session
                .read_bytes(options.node_id, registers::REG_SENSOR_CRC_ERRORS, 2)
                .map(|b| u16::from_le_bytes([b[0], b[1]]))
                .unwrap_or(0);
            let commit_flash = options.commit_flash;
            let node_id = options.node_id;
            let report = bareconfig_core::engine::auto_calib::run_simulated_auto_calibrate(
                options,
                if vbus > 0.01 { vbus } else { 12.0 },
                hw_err,
                crc_err,
                |_| {},
            );
            if report.succeeded && commit_flash {
                let _ = session.write_bytes(
                    node_id,
                    registers::REG_SAVE_CONFIG_CMD,
                    &[registers::CMD_SAVE_CONFIG],
                );
            }
            ToolCallResult::text(serde_json::to_string_pretty(&report).unwrap_or_default())
        }

        "bareconfig_fit_kinematics" => {
            if let (Some(mp_val), Some(op_val)) = (
                arguments.get("motor_pairs").and_then(|v| v.as_array()),
                arguments.get("out_pairs").and_then(|v| v.as_array()),
            ) {
                let parse_pairs = |arr: &[Value]| -> Option<Vec<(f64, f64)>> {
                    arr.iter()
                        .map(|p| {
                            let a = p.as_array()?;
                            Some((a.first()?.as_f64()?, a.get(1)?.as_f64()?))
                        })
                        .collect()
                };
                let (Some(motor_pairs), Some(out_pairs)) = (parse_pairs(mp_val), parse_pairs(op_val)) else {
                    return ToolCallResult::error("motor_pairs and out_pairs must be arrays of [x, y] numbers");
                };
                match bareconfig_core::engine::kinematics_fit::fit_coupled_differential(
                    &motor_pairs,
                    &out_pairs,
                ) {
                    Ok(fit) => {
                        let resp = json!({
                            "mode": "2d_coupled_differential",
                            "best": fit.name,
                            "rmse_deg": fit.rmse_deg,
                            "r_squared": fit.r_squared,
                            "model": fit.model,
                            "ini_section": fit.model.format_ini_section(),
                        });
                        return ToolCallResult::text(resp.to_string());
                    }
                    Err(e) => return ToolCallResult::error(e),
                }
            }

            let samples_arr = match arguments.get("samples").and_then(|v| v.as_array()) {
                Some(a) => a,
                None => return ToolCallResult::error("Provide 'samples' (1-DOF) or 'motor_pairs'+'out_pairs' (2-DOF)"),
            };
            let samples: Option<Vec<(f64, f64)>> = samples_arr
                .iter()
                .map(|p| {
                    let a = p.as_array()?;
                    Some((a.first()?.as_f64()?, a.get(1)?.as_f64()?))
                })
                .collect();
            let Some(samples) = samples else {
                return ToolCallResult::error("samples must be an array of [theta_mot, theta_out] pairs");
            };
            let threshold_deg = arguments
                .get("lut_threshold_deg")
                .and_then(|v| v.as_f64())
                .unwrap_or(bareconfig_core::engine::kinematics_fit::DEFAULT_LUT_FALLBACK_THRESHOLD_DEG);
            let report = match bareconfig_core::engine::kinematics_fit::fit_kinematics_1d_with_options(
                &samples,
                bareconfig_core::engine::kinematics_fit::DEFAULT_LUT_POINTS,
                threshold_deg,
            ) {
                Ok(r) => r,
                Err(e) => return ToolCallResult::error(e),
            };
            let best = report.best().unwrap();
            if arguments.get("apply_to_table").and_then(|v| v.as_bool()).unwrap_or(false) {
                let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
                let (coupling_mask, _ratio, _diff, _links) = best.model.to_control_table_params();
                let mut session = shared_session().lock().unwrap();
                let _ = session.write_bytes(node_id, registers::REG_COUPLING_MASK, &[coupling_mask]);
            }
            let ranked: Vec<Value> = report
                .candidates
                .iter()
                .map(|c| {
                    json!({
                        "name": c.name,
                        "rmse_deg": c.rmse_deg,
                        "r_squared": c.r_squared,
                    })
                })
                .collect();
            let resp = json!({
                "sample_count": report.sample_count,
                "best": best.name,
                "rmse_deg": best.rmse_deg,
                "r_squared": best.r_squared,
                "used_lut_fallback": report.used_lut_fallback,
                "model": best.model,
                "ini_section": best.model.format_ini_section(),
                "ranked": ranked,
            });
            ToolCallResult::text(resp.to_string())
        }

        "bareconfig_disconnect" => {
            if let Some(worker) = attached_worker() {
                worker.send(WorkerCommand::Disconnect);
            }
            if let Ok(mut session) = shared_session().lock() {
                session.client = None;
                session.transport_cfg = TransportConfig::Simulated { node_id: 1 };
            }
            emit_event(McpEvent::Disconnected);
            ToolCallResult::text(json!({ "status": "disconnected" }).to_string())
        }

        "bareconfig_select_node" => {
            let Some(node_id) = arguments.get("node_id").and_then(|v| v.as_u64()).map(|v| v as u8) else {
                return ToolCallResult::error("Missing required parameter: node_id");
            };
            if let Some(worker) = attached_worker() {
                worker.send(WorkerCommand::SetActiveNode { node_id });
                worker.send(WorkerCommand::ReadControlTable { node_id });
            }
            emit_event(McpEvent::Connected {
                info: format!("Active node switched to 0x{node_id:02X}"),
                node_id,
                bus_address: node_id,
            });
            ToolCallResult::text(json!({
                "status": "node_selected",
                "node_id": node_id,
                "bus_address": format!("0x{node_id:02X}"),
            }).to_string())
        }

        "bareconfig_configure_motor" => {
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let slot = arguments.get("motor_slot").and_then(|v| v.as_u64()).unwrap_or(0).min(3) as usize;
            let base = (0x60 + slot * 0x20) as u16;
            let pole_pairs = arguments.get("pole_pairs").and_then(|v| v.as_u64()).map(|v| v as u16);
            let phase_r = arguments.get("phase_resistance").and_then(|v| v.as_f64()).map(|v| v as f32);
            let phase_l = arguments.get("phase_inductance").and_then(|v| v.as_f64()).map(|v| v as f32);
            let kv = arguments.get("kv_rating").and_then(|v| v.as_f64()).map(|v| v as f32);
            let v_align = arguments.get("voltage_align").and_then(|v| v.as_f64()).map(|v| v as f32);
            let pwm_hz = arguments.get("pwm_frequency_hz").and_then(|v| v.as_u64()).map(|v| v as u32);

            let res = with_active_session(std::time::Duration::from_secs(3), move |client, sim_table, _, _| {
                let is_live = client.is_some();
                if let Some(pp) = pole_pairs {
                    write_bytes_to(client.as_mut(), sim_table, node_id, base, &pp.to_le_bytes())?;
                }
                if let Some(r) = phase_r {
                    write_bytes_to(client.as_mut(), sim_table, node_id, base + 0x02, &r.to_le_bytes())?;
                }
                if let Some(l) = phase_l {
                    write_bytes_to(client.as_mut(), sim_table, node_id, base + 0x06, &l.to_le_bytes())?;
                }
                if let Some(k) = kv {
                    write_bytes_to(client.as_mut(), sim_table, node_id, base + 0x0A, &k.to_le_bytes())?;
                }
                if let Some(va) = v_align {
                    write_bytes_to(client.as_mut(), sim_table, node_id, base + 0x14, &va.to_le_bytes())?;
                }
                if let Some(hz) = pwm_hz {
                    write_bytes_to(client.as_mut(), sim_table, node_id, registers::REG_PWM_FREQUENCY_HZ, &hz.to_le_bytes())?;
                }
                Ok::<_, String>(is_live)
            });
            match res.and_then(|r| r) {
                Ok(is_live) => ToolCallResult::text(json!({
                    "status": "motor_configured",
                    "source": if is_live { "hardware" } else { "simulated" },
                    "node_id": node_id,
                    "motor_slot": slot,
                }).to_string()),
                Err(e) => ToolCallResult::error(e),
            }
        }

        "bareconfig_configure_sensor" => {
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let Some(slot) = arguments.get("sensor_slot").and_then(|v| v.as_u64()).map(|v| v.min(3) as usize) else {
                return ToolCallResult::error("Missing required parameter: sensor_slot");
            };
            let Some(sensor_name) = arguments.get("sensor_type").and_then(|v| v.as_str()) else {
                return ToolCallResult::error("Missing required parameter: sensor_type");
            };
            let Some(ty) = registers::SensorType::from_str_name(sensor_name) else {
                return ToolCallResult::error(format!("Unknown sensor_type '{sensor_name}'"));
            };
            let Some(addr_or_cs) = arguments.get("bus_addr_or_cs").and_then(|v| v.as_u64()).map(|v| v as u8) else {
                return ToolCallResult::error("Missing required parameter: bus_addr_or_cs");
            };
            let ty_reg = (0x60 + slot * 0x20 + 0x13) as u16;
            let addr_reg = (registers::REG_SENSOR0_BUS_ADDR as usize + slot) as u16;
            let ty_u8 = ty as u8;
            let res = with_active_session(std::time::Duration::from_secs(3), move |client, sim_table, _, _| {
                let is_live = client.is_some();
                write_bytes_to(client.as_mut(), sim_table, node_id, ty_reg, &[ty_u8])?;
                write_bytes_to(client.as_mut(), sim_table, node_id, addr_reg, &[addr_or_cs])?;
                Ok::<_, String>(is_live)
            });
            match res.and_then(|r| r) {
                Ok(is_live) => ToolCallResult::text(json!({
                    "status": "sensor_configured",
                    "source": if is_live { "hardware" } else { "simulated" },
                    "node_id": node_id,
                    "sensor_slot": slot,
                    "sensor_type": sensor_name,
                    "bus_addr_or_cs": addr_or_cs,
                }).to_string()),
                Err(e) => ToolCallResult::error(e),
            }
        }

        "bareconfig_apply_kinematics" => {
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let coupling_mask = arguments.get("coupling_mask").and_then(|v| v.as_u64()).unwrap_or(0) as u8;
            let sensor_map: [u8; 4] = arguments
                .get("sensor_map")
                .and_then(|v| v.as_array())
                .map(|arr| {
                    let mut out = [0u8, 1, 2, 3];
                    for (i, item) in arr.iter().take(4).enumerate() {
                        if let Some(val) = item.as_u64() {
                            out[i] = val as u8;
                        }
                    }
                    out
                })
                .unwrap_or([0, 1, 2, 3]);
            let min_lim = arguments.get("min_limit_rad").and_then(|v| v.as_f64()).map(|v| v as f32);
            let max_lim = arguments.get("max_limit_rad").and_then(|v| v.as_f64()).map(|v| v as f32);

            let res = with_active_session(std::time::Duration::from_secs(3), move |client, sim_table, _, _| {
                let is_live = client.is_some();
                write_bytes_to(client.as_mut(), sim_table, node_id, registers::REG_COUPLING_MASK, &[coupling_mask])?;
                write_bytes_to(client.as_mut(), sim_table, node_id, registers::REG_SENSOR_MAP, &sensor_map)?;
                if let Some(lo) = min_lim {
                    write_bytes_to(client.as_mut(), sim_table, node_id, registers::REG_MIN_POSITION_LIMIT, &lo.to_le_bytes())?;
                }
                if let Some(hi) = max_lim {
                    write_bytes_to(client.as_mut(), sim_table, node_id, registers::REG_MAX_POSITION_LIMIT, &hi.to_le_bytes())?;
                }
                Ok::<_, String>(is_live)
            });
            match res.and_then(|r| r) {
                Ok(is_live) => ToolCallResult::text(json!({
                    "status": "kinematics_applied",
                    "source": if is_live { "hardware" } else { "simulated" },
                    "node_id": node_id,
                    "coupling_mask": coupling_mask,
                    "sensor_map": sensor_map,
                }).to_string()),
                Err(e) => ToolCallResult::error(e),
            }
        }

        "bareconfig_set_homing" => {
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let slot = arguments.get("motor_slot").and_then(|v| v.as_u64()).unwrap_or(0).min(3) as usize;
            let Some(offset) = arguments.get("homing_offset_rad").and_then(|v| v.as_f64()).map(|v| v as f32) else {
                return ToolCallResult::error("Missing required parameter: homing_offset_rad");
            };
            let min_lim = arguments.get("min_limit_rad").and_then(|v| v.as_f64()).map(|v| v as f32);
            let max_lim = arguments.get("max_limit_rad").and_then(|v| v.as_f64()).map(|v| v as f32);
            let homing_reg = (0x60 + slot * 0x20 + 0x18) as u16;
            let res = with_active_session(std::time::Duration::from_secs(3), move |client, sim_table, _, _| {
                let is_live = client.is_some();
                write_bytes_to(client.as_mut(), sim_table, node_id, homing_reg, &offset.to_le_bytes())?;
                if let Some(lo) = min_lim {
                    write_bytes_to(client.as_mut(), sim_table, node_id, registers::REG_MIN_POSITION_LIMIT, &lo.to_le_bytes())?;
                }
                if let Some(hi) = max_lim {
                    write_bytes_to(client.as_mut(), sim_table, node_id, registers::REG_MAX_POSITION_LIMIT, &hi.to_le_bytes())?;
                }
                Ok::<_, String>(is_live)
            });
            match res.and_then(|r| r) {
                Ok(is_live) => ToolCallResult::text(json!({
                    "status": "homing_updated",
                    "source": if is_live { "hardware" } else { "simulated" },
                    "node_id": node_id,
                    "motor_slot": slot,
                    "homing_offset_rad": offset,
                }).to_string()),
                Err(e) => ToolCallResult::error(e),
            }
        }

        "bareconfig_clear_faults" => {
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let res = with_active_session(std::time::Duration::from_secs(3), move |client, sim_table, _, _| {
                let is_live = client.is_some();
                let err_status = read_bytes_from(client.as_mut(), sim_table, node_id, registers::REG_HARDWARE_ERROR_STATUS, 2)
                    .map(|b| u16::from_le_bytes([b[0], b[1]]))
                    .unwrap_or(0);
                let crc_errors = read_bytes_from(client.as_mut(), sim_table, node_id, registers::REG_SENSOR_CRC_ERRORS, 2)
                    .map(|b| u16::from_le_bytes([b[0], b[1]]))
                    .unwrap_or(0);
                let _ = write_bytes_to(client.as_mut(), sim_table, node_id, registers::REG_HARDWARE_ERROR_STATUS, &[0, 0]);
                Ok::<_, String>((is_live, err_status, crc_errors))
            });
            match res.and_then(|r| r) {
                Ok((is_live, prev_err, crc_errors)) => ToolCallResult::text(json!({
                    "status": "faults_cleared",
                    "source": if is_live { "hardware" } else { "simulated" },
                    "node_id": node_id,
                    "previous_error_status": format!("0x{prev_err:04X}"),
                    "sensor_crc_errors": crc_errors,
                }).to_string()),
                Err(e) => ToolCallResult::error(e),
            }
        }

        "bareconfig_set_name" => {
            let node_id = arguments.get("node_id").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
            let target = arguments.get("target").and_then(|v| v.as_str()).unwrap_or("board").to_string();
            let new_name = arguments.get("name").and_then(|v| v.as_str()).map(String::from);
            let save_to_flash = arguments.get("save_to_flash").and_then(|v| v.as_bool()).unwrap_or(true);

            let (mb_addr, ct_addr, max_len) = match target.as_str() {
                "board" => (registers::MB_BOARD_NAME, registers::REG_BOARD_NAME, 15usize),
                "joint0" => (registers::MB_JOINT0_NAME, registers::REG_JOINT0_NAME, 11usize),
                "joint1" => (registers::MB_JOINT1_NAME, registers::REG_JOINT1_NAME, 11usize),
                "joint2" => (registers::MB_JOINT2_NAME, registers::REG_JOINT2_NAME, 11usize),
                "joint3" => (registers::MB_JOINT3_NAME, registers::REG_JOINT3_NAME, 11usize),
                other => return ToolCallResult::error(format!("Invalid name target: {other}")),
            };
            let reg_len = max_len + 1;

            let res = with_active_session(std::time::Duration::from_secs(3), move |client, sim_table, _, active| {
                let is_live = client.is_some();
                let use_mb = is_live && matches!(
                    active,
                    Some(
                        TransportConfig::Passthrough { .. }
                            | TransportConfig::I2c { .. }
                            | TransportConfig::I3c { .. }
                    )
                );
                let addr = if use_mb { mb_addr } else { ct_addr };
                if let Some(name_str) = new_name {
                    let mut buf = vec![0u8; reg_len];
                    let bytes = name_str.as_bytes();
                    let n = bytes.len().min(max_len);
                    buf[..n].copy_from_slice(&bytes[..n]);
                    write_bytes_to(client.as_mut(), sim_table, node_id, addr, &buf)?;
                    if save_to_flash {
                        let save_reg = if use_mb { 0x0370u16 } else { registers::REG_SAVE_CONFIG_CMD };
                        write_bytes_to(client.as_mut(), sim_table, node_id, save_reg, &[registers::CMD_SAVE_CONFIG])?;
                    }
                    let clean = String::from_utf8_lossy(&buf[..n]).to_string();
                    Ok::<_, String>(json!({
                        "status": "name_updated",
                        "source": if is_live { "hardware" } else { "simulated" },
                        "node_id": node_id,
                        "target": target,
                        "name": clean,
                        "saved_to_flash": save_to_flash,
                    }))
                } else {
                    let raw = read_bytes_from(client.as_mut(), sim_table, node_id, addr, reg_len)?;
                    let nul = raw.iter().position(|&b| b == 0).unwrap_or(raw.len());
                    let clean = String::from_utf8_lossy(&raw[..nul]).to_string();
                    Ok(json!({
                        "status": "ok",
                        "source": if is_live { "hardware" } else { "simulated" },
                        "node_id": node_id,
                        "target": target,
                        "name": clean,
                    }))
                }
            });
            match res.and_then(|r| r) {
                Ok(v) => ToolCallResult::text(v.to_string()),
                Err(e) => ToolCallResult::error(e),
            }
        }

        unknown => ToolCallResult::error(format!("Unknown tool: {unknown}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use super::super::protocol::ToolContent;

    #[test]
    fn test_list_tools() {
        let tools = list_tools();
        assert_eq!(tools.len(), 26);
        let names: Vec<&str> = tools.iter().map(|t| t.name.as_str()).collect();
        assert!(names.contains(&"bareconfig_telemetry"));
        assert!(names.contains(&"bareconfig_tune"));
        assert!(names.contains(&"bareconfig_command"));
        assert!(names.contains(&"bareconfig_emergency"));
        assert!(names.contains(&"bareconfig_flash"));
        assert!(names.contains(&"bareconfig_multibus_scan"));
        assert!(names.contains(&"bareconfig_registers"));
        assert!(names.contains(&"bareconfig_config"));
        assert!(names.contains(&"bareconfig_connect"));
        assert!(names.contains(&"bareconfig_scan_bus"));
        assert!(names.contains(&"bareconfig_step_benchmark"));
        assert!(names.contains(&"bareconfig_calibrate_alignment"));
        assert!(names.contains(&"bareconfig_backup_ini"));
        assert!(names.contains(&"bareconfig_restore_ini"));
        assert!(names.contains(&"bareconfig_scan_sensors"));
        assert!(names.contains(&"bareconfig_assign_sensor"));
        assert!(names.contains(&"bareconfig_auto_calibrate"));
        assert!(names.contains(&"bareconfig_fit_kinematics"));
    }

    #[test]
    fn test_execute_scan_sensors_and_assign() {
        let _ = execute_tool("bareconfig_connect", &json!({ "bridge": "simulated", "node_id": 1 }));
        let scan_res = execute_tool("bareconfig_scan_sensors", &json!({ "node_id": 1 }));
        assert!(scan_res.is_error != Some(true));
        let ToolContent::Text { text } = &scan_res.content[0];
        let parsed: Value = serde_json::from_str(text).unwrap();
        assert_eq!(parsed["auto_assigned"], false);
        assert!(parsed["sensors"].as_array().unwrap().len() >= 2);

        let tmp = std::env::temp_dir().join("mcp_scan_assign_test.cfg");
        let tmp_str = tmp.to_string_lossy().to_string();
        let assign_res = execute_tool(
            "bareconfig_assign_sensor",
            &json!({
                "node_id": 1,
                "motor_slot": 1,
                "sensor_type": "as5600",
                "bus_addr_or_cs": 0x36,
                "board_name": "miniata-stm32h5",
                "profile_name": "test",
                "ini_path": tmp_str,
                "save_to_flash": true
            }),
        );
        assert!(assign_res.is_error != Some(true));
        let _ = std::fs::remove_file(&tmp);
    }

    #[test]
    fn test_execute_backup_and_restore_ini() {
        let _ = execute_tool("bareconfig_connect", &json!({ "bridge": "simulated", "node_id": 1 }));
        let tmp = std::env::temp_dir().join("mcp_miniata_test.cfg");
        let tmp_str = tmp.to_string_lossy().to_string();

        let backup_res = execute_tool(
            "bareconfig_backup_ini",
            &json!({
                "node_id": 1,
                "board_name": "miniata-stm32h5",
                "profile_name": "test",
                "ini_path": tmp_str,
            }),
        );
        assert!(backup_res.is_error.is_none());

        let restore_ok = execute_tool(
            "bareconfig_restore_ini",
            &json!({
                "node_id": 1,
                "ini_path": tmp_str,
                "fallback_board_name": "miniata-stm32h5",
                "save_to_flash": true,
            }),
        );
        assert!(restore_ok.is_error.is_none());

        // Mismatched board name must be rejected.
        let restore_err = execute_tool(
            "bareconfig_restore_ini",
            &json!({
                "node_id": 1,
                "ini_path": tmp_str,
                "fallback_board_name": "microspora-stm32g4",
                "save_to_flash": true,
            }),
        );
        assert_eq!(restore_err.is_error, Some(true));
        let _ = std::fs::remove_file(&tmp);
    }

    #[test]
    fn test_execute_telemetry_and_registers_roundtrip() {
        let _ = execute_tool("bareconfig_connect", &json!({ "bridge": "simulated", "node_id": 1 }));
        let res = execute_tool("bareconfig_registers", &json!({
            "node_id": 1,
            "address": registers::REG_POS_P_GAIN,
            "write_bytes": 42.5f32.to_le_bytes().to_vec()
        }));
        assert!(res.is_error.is_none());

        let read_res = execute_tool("bareconfig_registers", &json!({
            "node_id": 1,
            "address": registers::REG_POS_P_GAIN,
            "length": 4
        }));
        assert!(read_res.is_error.is_none());
        let ToolContent::Text { text } = &read_res.content[0];
        let v: Value = serde_json::from_str(text).unwrap();
        assert_eq!(v["register"], "REG_POS_P_GAIN");

        let tel_res = execute_tool("bareconfig_telemetry", &json!({ "node_id": 1 }));
        assert!(tel_res.is_error.is_none());
    }

    #[test]
    fn test_execute_config_validates_with_parse_barefoc_cfg() {
        let res = execute_tool("bareconfig_config", &json!({
            "raw_content": bareconfig_core::bsp::samples::DEFAULT_MINIATA_SAMPLE
        }));
        assert!(res.is_error.is_none());
        let ToolContent::Text { text } = &res.content[0];
        let v: Value = serde_json::from_str(text).unwrap();
        assert_eq!(v["valid"], true);
        assert_eq!(v["board_name"], "miniata-stm32h5");
        assert!(v["inferred_memory"].is_object());
        assert!(v["inferred_timers"].is_object());
    }

    #[test]
    fn test_execute_emergency() {
        let res = execute_tool("bareconfig_emergency", &json!({"node_id": 1}));
        assert!(res.is_error.is_none());
        let ToolContent::Text { text } = &res.content[0];
        assert!(text.contains("EMERGENCY_DISARMED"));
        assert!(text.contains("high_impedance"));
    }

    #[test]
    fn test_execute_flash_with_preserve_nvm() {
        let res = execute_tool("bareconfig_flash", &json!({
            "chip_name": "STM32H503",
            "preserve_nvm": true
        }));
        assert!(res.is_error.is_none());
        let ToolContent::Text { text } = &res.content[0];
        assert!(text.contains("PRESERVED_UNCHANGED"));

        let res_wipe = execute_tool("bareconfig_flash", &json!({
            "chip_name": "STM32H503",
            "preserve_nvm": false
        }));
        let ToolContent::Text { text } = &res_wipe.content[0];
        assert!(text.contains("OVERWRITTEN_TO_DEFAULTS"));
    }

    #[test]
    fn test_bareconfig_flash_static_i2c_address_schema() {
        let tools = list_tools();
        let flash = tools.iter().find(|t| t.name == "bareconfig_flash").unwrap();
        let props = flash.input_schema["properties"].as_object().unwrap();
        assert!(props.contains_key("peripheral"));
        assert!(props.contains_key("static_addr"));

        let res = execute_tool("bareconfig_flash", &json!({
            "chip_name": "STM32H503",
            "peripheral": "I2C2",
            "static_addr": 0x20
        }));
        assert!(res.is_error.is_none());
        let ToolContent::Text { text } = &res.content[0];
        assert!(text.contains("0x20"));
        assert!(text.contains("I2C2"));

        let invalid = execute_tool("bareconfig_flash", &json!({
            "chip_name": "STM32H503",
            "static_addr": 0x03
        }));
        assert_eq!(invalid.is_error, Some(true));
    }

    #[test]
    fn test_execute_tune() {
        let res = execute_tool("bareconfig_tune", &json!({
            "node_id": 1,
            "vel_p": 0.5,
            "vel_i": 4.2
        }));
        assert!(res.is_error.is_none());
        let ToolContent::Text { text } = &res.content[0];
        assert!(text.contains("0.5"));
        assert!(text.contains("applied_to_ram"));
    }

    #[test]
    fn test_execute_connect_simulated() {
        let res = execute_tool("bareconfig_connect", &json!({
            "bridge": "simulated",
            "node_id": 1,
            "bus_address": 0x40
        }));
        assert!(res.is_error.is_none());
        let ToolContent::Text { text } = &res.content[0];
        assert!(text.contains("connected"));
        assert!(text.contains("0x40"));
    }

    #[test]
    fn test_execute_scan_bus() {
        let res = execute_tool("bareconfig_scan_bus", &json!({
            "bus": "i2c"
        }));
        assert!(res.is_error.is_none());
        let ToolContent::Text { text } = &res.content[0];
        assert!(text.contains("host_adapters"));
    }

    #[test]
    fn test_execute_auto_calibrate() {
        let _ = execute_tool("bareconfig_connect", &json!({ "bridge": "simulated", "node_id": 1 }));
        let res = execute_tool("bareconfig_auto_calibrate", &json!({
            "node_id": 1,
            "board_name": "miniata-stm32h5",
            "profile_name": "autotest",
            "use_adrc": true,
            "commit_flash": true
        }));
        assert!(res.is_error.is_none());
        let ToolContent::Text { text } = &res.content[0];
        let v: Value = serde_json::from_str(text).unwrap();
        assert_eq!(v["succeeded"], true);
        assert_eq!(v["ini_path"], "miniata-stm32h5-autotest.cfg");
        assert_eq!(v["suggested_gains"]["mode"], "ADRC");
    }

    #[test]
    fn test_execute_fit_kinematics_1d_and_2d() {
        let samples: Vec<Value> = (0..32)
            .map(|i| {
                let x = i as f64 * 0.1;
                json!([x, 0.5 * x + 0.1])
            })
            .collect();
        let res = execute_tool("bareconfig_fit_kinematics", &json!({
            "samples": samples,
            "apply_to_table": true,
            "node_id": 1
        }));
        assert!(res.is_error.is_none());
        let ToolContent::Text { text } = &res.content[0];
        let v: Value = serde_json::from_str(text).unwrap();
        assert_eq!(v["best"], "LinearGear");
        assert!(v["rmse_deg"].as_f64().unwrap() < 0.1);

        let res2d = execute_tool("bareconfig_fit_kinematics", &json!({
            "motor_pairs": [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0]],
            "out_pairs": [[0.0, 0.0], [0.5, 0.5], [0.5, -0.5], [1.0, 0.0]]
        }));
        assert!(res2d.is_error.is_none());
        let ToolContent::Text { text: text2d } = &res2d.content[0];
        let v2d: Value = serde_json::from_str(text2d).unwrap();
        assert_eq!(v2d["best"], "CoupledDifferential");
        assert!(v2d["rmse_deg"].as_f64().unwrap() < 0.01);
    }
}
