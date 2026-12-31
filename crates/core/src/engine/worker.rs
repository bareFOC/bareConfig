//! Background worker engine managing asynchronous communication with actuators and bootloaders.

use std::sync::mpsc::{self, Receiver, Sender};
#[cfg(not(target_arch = "wasm32"))]
use std::time::Instant;
#[cfg(not(target_arch = "wasm32"))]
use std::thread::{self, JoinHandle};

#[cfg(not(target_arch = "wasm32"))]
use barefoc_master::{ControlTableClient, OperatingMode, Transport};

#[cfg(not(target_arch = "wasm32"))]
use crate::bsp::discovery::BspDiscovery;
use crate::engine::registers;
#[cfg(not(target_arch = "wasm32"))]
use crate::engine::transports::HardwareTransport;
#[cfg(not(target_arch = "wasm32"))]
use crate::engine::transports::PassthroughTransport;
#[cfg(not(target_arch = "wasm32"))]
use crate::engine::transports::SharedHostTransport;
#[cfg(target_os = "linux")]
use crate::engine::transports::{
    LinuxI2cTransport, LinuxI3cTransport, LinuxSerialTransport, LinuxSocketCanTransport,
    LinuxUartMultibusTransport,
};

#[derive(Debug, Clone, PartialEq)]
pub enum TransportConfig {
    Serial { port: String, baud: u32 },
    /// UART Multibus split segment: same serial device, enveloped
    /// channel-2 register protocol (boot tier 115200, then 1 Mbps).
    UartMultibus { port: String, baud: u32 },
    /// Cross-platform `bareboot-passthrough` bridge (e.g. RockyControl USB-to-I2C
    /// on `/dev/ttyACM1` or `udp://10.42.0.2:7779`).
    Passthrough { endpoint: String, bus_id: u8, address: u8 },
    I2c { bus: String, address: u8 },
    I3c { bus: String, address: u8 },
    Can { interface: String, bitrate: u32 },
    ProbeRs { chip: String, probe_selector: Option<String> },
    Simulated { node_id: u8 },
}

impl TransportConfig {
    /// Formats a node ID using the convention of this transport/protocol:
    /// - I2C / I3C / Passthrough / CAN → hex (`0x20`, `0x21`)
    /// - Serial / UART Multibus / RS-485 → decimal (`Node 1`, `Node 2`)
    /// - ProbeRs → `SWD`
    pub fn format_node_id(&self, node_id: u8) -> String {
        match self {
            Self::Passthrough { .. } | Self::I2c { .. } | Self::I3c { .. } | Self::Can { .. } => {
                format!("0x{node_id:02X}")
            }
            Self::Serial { .. } | Self::UartMultibus { .. } | Self::Simulated { .. } => {
                format!("Node {node_id}")
            }
            Self::ProbeRs { .. } => "SWD".to_string(),
        }
    }
}

/// Protocol-agnostic node ID formatter keyed by `BareconfigApp::transport_choice`
/// (`0` = Sim, `1` = Serial/RS-485, `2` = I2C/Passthrough, `3` = I3C, `4` = CAN, `5` = SWD).
pub fn format_node_label(transport_choice: usize, node_id: u8) -> String {
    match transport_choice {
        2 | 3 | 4 => format!("0x{node_id:02X}"),
        5 => "SWD".to_string(),
        _ => format!("Node {node_id}"),
    }
}

/// Opaque, cloneable, debuggable wrapper around a synchronous callback run on
/// the worker thread against the live `ControlTableClient`.
#[cfg(not(target_arch = "wasm32"))]
#[derive(Clone)]
pub struct LiveSessionOp(
    pub std::sync::Arc<
        std::sync::Mutex<
            Option<
                Box<
                    dyn FnOnce(
                            &mut Option<ControlTableClient<HardwareTransport>>,
                            &mut [u8; registers::CONTROL_TABLE_SIZE],
                            &mut [u16; 4],
                            Option<&TransportConfig>,
                        ) + Send,
                >,
            >,
        >,
    >,
);

#[cfg(not(target_arch = "wasm32"))]
impl std::fmt::Debug for LiveSessionOp {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("LiveSessionOp(..)")
    }
}

#[derive(Debug, Clone)]
pub enum WorkerCommand {
    Connect(TransportConfig),
    Disconnect,
    ScanNodes,
    ReadRegister { node_id: u8, address: u16, len: usize },
    WriteRegister { node_id: u8, address: u16, data: Vec<u8> },
    ReadControlTable { node_id: u8 },
    SetTorqueEnable { node_id: u8, enable: bool },
    /// Hardened synchronous emergency stop across one or more nodes: clears
    /// active calibration/homing/open-loop state, writes `MB_ENABLE_ALL=0`,
    /// `MB_CALIB_COMMAND=2`, disables and zeroes slots `0..4`, and writes a
    /// final `MB_ENABLE_ALL=0`.
    EmergencyStopAll { node_ids: Vec<u8> },
    SetGoalVelocity { node_id: u8, velocity: f32 },
    SetGoalPosition { node_id: u8, position: f32 },
    SetGoalCurrent { node_id: u8, current: f32 },
    SetGoalVoltage { node_id: u8, voltage: f32 },
    TriggerElectricalAlignment { node_id: u8 },
    CommitSector15Nvm { node_id: u8 },
    RunStepBenchmark { node_id: u8, step_rad: f32 },
    MakeFlash {
        manifest_path: String,
        target_bin: Option<String>,
        preserve_nvm: bool,
        chip_name: String,
    },
    /// Flash `firmware_path` through BareBoot reusing the currently open
    /// transport handle (app -> bootloader -> app, no re-open/re-scan).
    FlashFirmwareViaBareboot { node_id: u8, firmware_path: String },
    BringupBoard { bsp_name: String },
    SendRawFrame { frame: Vec<u8> },
    ExportLiveSettingsToCfg { node_id: u8, bsp_name: String, cfg_path: String },
    BackupRuntimeProfileIni {
        node_id: u8,
        board_name: String,
        profile_name: String,
        ini_path: Option<String>,
    },
    RestoreRuntimeProfileIni {
        node_id: u8,
        ini_path: String,
        save_to_flash: bool,
    },
    ScanSensors {
        node_id: u8,
    },
    AssignSensorToMotor {
        node_id: u8,
        motor_slot: usize,
        sensor_type: u8,
        bus_addr_or_cs: u8,
        board_name: String,
        profile_name: String,
        ini_path: Option<String>,
        save_to_flash: bool,
    },
    DriveOpenLoop {
        node_id: u8,
        motor_slot: usize,
        voltage: f32,
        velocity_rad_s: f32,
    },
    WriteMotorSlotConfig {
        node_id: u8,
        motor_slot: usize,
        pole_pairs: u16,
        phase_resistance: f32,
        phase_inductance: f32,
        kv_rating: f32,
        voltage_align: f32,
        pwm_frequency_hz: u32,
    },
    TriggerSlotAlignment {
        node_id: u8,
        motor_slot: usize,
        expected_pole_pairs: u16,
        align_voltage: f32,
    },
    ApplyJointKinematics {
        node_id: u8,
        coupling_mask: u8,
        sensor_map: [u8; 4],
        gear_ratio: f32,
        diff_matrix: [f32; 4],
        linkage_lengths: [f32; 4],
        soft_min_rad: f32,
        soft_max_rad: f32,
        homing_offset: f32,
    },
    DriveJointTarget {
        node_id: u8,
        joint_index: usize,
        motor_slots: Vec<usize>,
        targets_rad: Vec<f32>,
        velocity_mode: bool,
    },
    /// Dynamically configures the simulation engine to match the active board's motor & sensor counts.
    ConfigureSimBoard {
        motor_count: usize,
        sensor_count: usize,
    },
    /// Enables or disables a specific motor driver channel.
    SetMotorEnabled {
        node_id: u8,
        motor_slot: usize,
        enabled: bool,
    },
    /// Configures an external/runtime-configurable sensor port's IC type and bus address / CS.
    ConfigureSensorPort {
        node_id: u8,
        sensor_slot: usize,
        sensor_type: u8,
        bus_addr_or_cs: u8,
    },
    /// Starts an automated hard-stop homing sequence for a joint.
    StartJointHoming {
        node_id: u8,
        joint_index: usize,
        motor_slots: Vec<usize>,
        gear_ratio: f32,
        strategy: HomingStrategy,
        current_limit_a: f32,
        speed_rad_s: f32,
        margin_deg: f32,
    },
    /// Immediately aborts any in-progress homing sweep.
    AbortJointHoming {
        node_id: u8,
        joint_index: usize,
        motor_slots: Vec<usize>,
    },
    /// Manually sets a joint's mechanical homing offset and software travel limits in RAM.
    SetJointHoming {
        node_id: u8,
        motor_slot: usize,
        homing_offset_rad: f32,
        min_limit_rad: f32,
        max_limit_rad: f32,
    },
    /// Starts the 6-stage 1-click Auto-Calibrate orchestrator.
    StartAutoCalibrate {
        options: crate::engine::auto_calib::AutoCalibOptions,
    },
    /// Emergency-aborts an active Auto-Calibrate run and disarms torque.
    AbortAutoCalibrate {
        node_id: u8,
    },
    /// Starts a 2-DOF autonomous workspace calibration sweep (`cmd=9`) or freedrive trace (`cmd=10`).
    Start2DWorkspaceCalib {
        node_id: u8,
        freedrive: bool,
        probe_limit: f32,
        sweep_vel: f32,
        stall_thresh: f32,
        margin_deg: f32,
    },
    /// Finishes an active 2-DOF freedrive teach-and-trace recording (`cmd=7`).
    Finish2DFreedrive {
        node_id: u8,
    },
    /// Aborts any active 2-DOF calibration routine (`cmd=2`) and disarms torque (`MB_ENABLE=0`).
    Abort2DWorkspaceCalib {
        node_id: u8,
    },
    /// Reads the live joint configuration (`MB_COUPLING_MASK`, `MB_SENSOR_MAP`,
    /// `MB_NUM_MOTORS`, and `MB_JOINT0_NAME..MB_JOINT3_NAME`) from a MultiBus node.
    ReadJointConfig {
        node_id: u8,
    },
    /// Reads the 16-ray `BoundaryLut2D` table (center, margin, enabled, 16 radii) from the device.
    ReadBoundaryLut2D {
        node_id: u8,
    },
    /// Enables/disables the discovered 2-DOF boundary in RAM and optionally saves to flash (`0x0370 = 0x55`).
    ApplyBoundaryLut2D {
        node_id: u8,
        enabled: bool,
        margin_deg: f32,
        save_to_flash: bool,
    },
    /// Switches the active node address targeted by the live `ControlTableClient`
    /// so `tick_telemetry()` immediately polls the selected node (e.g. `0x20` vs `0x21`).
    SetActiveNode {
        node_id: u8,
    },
    /// Updates the human-readable board/node name (up to 15 ASCII chars) and
    /// optionally commits it to NVM Flash via `CMD_SAVE_CONFIG`.
    SetBoardName {
        node_id: u8,
        name: String,
        save_to_flash: bool,
    },
    /// Runs a synchronous callback against the worker's live `ControlTableClient`
    /// and simulated control table so callers (such as the embedded MCP server)
    /// share the single open hardware transport without port conflicts.
    #[cfg(not(target_arch = "wasm32"))]
    WithLiveSession {
        op: LiveSessionOp,
    },
    Shutdown,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HomingStrategy {
    BothStopsCenter,
    MinStopZero,
    MaxStop,
}

impl HomingStrategy {
    pub fn label(self) -> &'static str {
        match self {
            Self::BothStopsCenter => "Both Stops (Min -> Max -> Center 0°)",
            Self::MinStopZero => "Find Min Stop (Set Min = 0°)",
            Self::MaxStop => "Find Max Stop",
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct TelemetryData {
    pub timestamp_s: f64,
    pub node_id: u8,
    pub present_position: f32,
    pub goal_position: f32,
    pub present_velocity: f32,
    pub goal_velocity: f32,
    pub present_current: f32,
    pub goal_current: f32,
    pub foc_iq: f32,
    pub foc_id: f32,
    pub phase_u: f32,
    pub phase_v: f32,
    pub phase_w: f32,
    pub bus_voltage: f32,
    pub bus_current: f32,
    pub temp_mosfet: f32,
    pub temp_mcu: f32,
    pub mag_field_magnitude: f32,
    /// Optional 3-axis magnetic flux `[Bx, By, Bz]` (mT) read from 3D Hall registers.
    pub mag_xyz: Option<[f32; 3]>,
    pub mag_status_flags: u8,
    pub sensor_crc_errors: u16,
    pub sensor_angles: [f32; 4],
    pub sensor_mag_fields: [f32; 4],
    pub motor_positions: [f32; 4],
    pub motor_velocities: [f32; 4],
    /// Dynamic 1..N channel telemetry matching the active board.
    pub dyn_sensor_angles: Vec<f32>,
    pub dyn_sensor_mag_fields: Vec<f32>,
    pub dyn_sensor_mag_xyz: Vec<Option<[f32; 3]>>,
    pub dyn_sensor_bus_addrs: Vec<u8>,
    pub dyn_sensor_types: Vec<u8>,
    /// Live sensor bus clock frequency in Hz from `MB_SENSOR_BUS_FREQ_HZ` (`0x021C`).
    pub sensor_bus_freq_hz: Option<u32>,
    pub scanned_sensor_addrs: Option<Vec<u8>>,
    /// Per-address `(bus_addr_or_cs, SCAN_FLAG_*)` health flags from the latest scan registers.
    pub scanned_sensor_health: Option<Vec<(u8, u8)>>,
    pub dyn_sensor_crc_errors: Vec<u16>,
    pub dyn_motor_positions: Vec<f32>,
    pub dyn_motor_velocities: Vec<f32>,
    pub dyn_motor_iq: Vec<f32>,
    pub dyn_motor_id: Vec<f32>,
    pub active_motor_count: usize,
    pub active_sensor_count: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SnifferProtocol {
    Katapult,
    MultiBus,
    Dxl2,
    Commander,
    Unknown,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PacketDirection {
    HostToNode,
    NodeToHost,
}

#[derive(Debug, Clone)]
pub struct SnifferPacket {
    pub timestamp_s: f64,
    pub protocol: SnifferProtocol,
    pub direction: PacketDirection,
    pub raw_bytes: Vec<u8>,
    pub summary: String,
}

#[derive(Debug, Clone)]
pub struct DiscoveredNode {
    pub node_id: u8,
    pub model_number: u16,
    pub fw_version: u8,
    pub uid: [u8; 12],
    /// Human-readable ASCII name read from `REG_BOARD_NAME` / `MB_BOARD_NAME` (empty if unnamed).
    pub board_name: String,
}

impl DiscoveredNode {
    /// Returns the human-readable name if set, or a clean address-based fallback
    /// (e.g. `"Servo 0x20"` on I2C/CAN or `"Servo 1"` on Serial/RS-485).
    pub fn display_name(&self, is_hex_bus: bool) -> String {
        let trimmed = self.board_name.trim();
        if !trimmed.is_empty() {
            trimmed.to_string()
        } else if is_hex_bus {
            format!("Servo 0x{:02X}", self.node_id)
        } else {
            format!("Servo {}", self.node_id)
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct DiscoveredSensorInfo {
    pub sensor_type: String,
    pub sensor_type_id: u8,
    pub bus_addr_or_cs: u8,
    pub max_freq_hz: u32,
    /// 2-bit health flag decoded from scan record byte 2 (`SCAN_FLAG_LIVE`, `SCAN_FLAG_ZERO_FIELD`, `SCAN_FLAG_UNRESPONSIVE`).
    #[serde(default)]
    pub health_flags: u8,
}

#[derive(Debug, Clone)]
pub enum UiEvent {
    Connected { info: String },
    Disconnected,
    Status(String),
    Log(String),
    Error(String),
    Progress(u8),
    NodeDiscovered(DiscoveredNode),
    BoardNameUpdated {
        node_id: u8,
        board_name: String,
    },
    BusScanComplete { found_count: usize },
    /// Lightweight result of a periodic background multi-drop bridge scan.
    /// Does not clear tabs, overwrite live board names, or reset active selection.
    BridgeNodesRefreshed { nodes: Vec<DiscoveredNode> },
    Telemetry(TelemetryData),
    ControlTableData { node_id: u8, table: Vec<u8> },
    RegisterValue { node_id: u8, address: u16, data: Vec<u8> },
    AlignmentComplete {
        node_id: u8,
        success: bool,
        zero_angle: f32,
        direction: i8,
        measured_pp: u8,
        message: String,
    },
    SlotAlignmentComplete {
        node_id: u8,
        motor_slot: usize,
        success: bool,
        zero_angle: f32,
        direction: i8,
        measured_pp: u8,
        message: String,
    },
    StepBenchmarkFinished {
        rise_time_ms: Option<f32>,
        settling_time_ms: Option<f32>,
        overshoot_pct: Option<f32>,
    },
    SnifferFrame(SnifferPacket),
    FlashComplete { success: bool, message: String },
    BringupComplete { success: bool, message: String },
    SettingsExported { path: String, message: String },
    RuntimeProfileBackedUp { path: String, message: String },
    RuntimeProfileRestored { path: String, message: String },
    SensorsDiscovered {
        node_id: u8,
        sensors: Vec<DiscoveredSensorInfo>,
    },
    SensorSlotMasks {
        node_id: u8,
        masks: [u16; 4],
    },
    SensorAssigned {
        node_id: u8,
        motor_slot: usize,
        sensor_type: String,
        bus_addr_or_cs: u8,
        ini_path: String,
        message: String,
    },
    HomingProgress {
        joint_index: usize,
        phase: String,
        found_min_deg: Option<f32>,
        found_max_deg: Option<f32>,
    },
    HomingComplete {
        joint_index: usize,
        success: bool,
        homing_offset_rad: f32,
        min_limit_deg: f32,
        max_limit_deg: f32,
        message: String,
    },
    AutoCalibProgress(crate::engine::auto_calib::AutoCalibProgress),
    AutoCalibFinished(crate::engine::auto_calib::AutoCalibReport),
    Calib2DStatus {
        node_id: u8,
        state: u8,
        progress: f32,
        rays_done: u8,
        alpha_rad: f32,
        beta_rad: f32,
    },
    BoundaryLut2DData {
        node_id: u8,
        enabled: bool,
        center_alpha_rad: f32,
        center_beta_rad: f32,
        margin_rad: f32,
        radii_rad: [f32; 16],
    },
    JointConfigLoaded {
        node_id: u8,
        coupling_mask: u8,
        sensor_map: [u8; 4],
        joint_names: [String; 4],
        num_motors: u8,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum HomingPhase {
    SweepMin,
    StallMin,
    SweepMax,
    StallMax,
}

#[derive(Debug, Clone)]
struct ActiveHomingJob {
    joint_index: usize,
    motor_slots: Vec<usize>,
    gear_ratio: f32,
    strategy: HomingStrategy,
    #[allow(dead_code)]
    current_limit_a: f32,
    speed_rad_s: f32,
    margin_deg: f32,
    phase: HomingPhase,
    stall_timer_s: f32,
    virt_min_motor_rad: f32,
    virt_max_motor_rad: f32,
    found_min_motor_rad: Option<f32>,
    found_max_motor_rad: Option<f32>,
}

impl ActiveHomingJob {
    fn new(
        joint_index: usize,
        motor_slots: Vec<usize>,
        gear_ratio: f32,
        strategy: HomingStrategy,
        current_limit_a: f32,
        speed_rad_s: f32,
        margin_deg: f32,
    ) -> Self {
        let ratio = gear_ratio.max(0.05);
        // Realistic slightly asymmetric virtual hard-stops per joint for simulation verification
        let min_joint_deg = -86.0 - ((joint_index % 4) as f32) * 2.5;
        let max_joint_deg = 89.0 + ((joint_index % 4) as f32) * 2.0;
        let initial_phase = match strategy {
            HomingStrategy::MaxStop => HomingPhase::SweepMax,
            HomingStrategy::BothStopsCenter | HomingStrategy::MinStopZero => HomingPhase::SweepMin,
        };
        Self {
            joint_index,
            motor_slots,
            gear_ratio: ratio,
            strategy,
            current_limit_a,
            speed_rad_s: speed_rad_s.clamp(0.4, 8.0),
            margin_deg: margin_deg.clamp(0.0, 25.0),
            phase: initial_phase,
            stall_timer_s: 0.0,
            virt_min_motor_rad: min_joint_deg.to_radians() * ratio,
            virt_max_motor_rad: max_joint_deg.to_radians() * ratio,
            found_min_motor_rad: None,
            found_max_motor_rad: None,
        }
    }

    /// Steps simulated hard-stop homing. Returns `Some(UiEvent::HomingComplete)` when finished.
    fn step_sim(
        &mut self,
        step_dt: f32,
        sim_motor_pos: &mut [f32],
        sim_motor_vel: &mut [f32],
        sim_motor_target_pos: &mut [f32],
        sim_motor_target_vel: &mut [f32],
        sim_motor_vel_mode: &mut [bool],
        event_tx: &Sender<UiEvent>,
    ) -> Option<(f32, f32, f32, String)> {
        let primary = self.motor_slots.first().copied().unwrap_or(0);
        if primary >= sim_motor_pos.len() {
            return Some((0.0, -180.0, 180.0, "Motor slot out of range".to_string()));
        }
        let sweep_motor_vel = (self.speed_rad_s * self.gear_ratio).clamp(1.2, 18.0);

        match self.phase {
            HomingPhase::SweepMin => {
                for &slot in &self.motor_slots {
                    if slot < sim_motor_vel_mode.len() {
                        sim_motor_vel_mode[slot] = true;
                        sim_motor_target_vel[slot] = -sweep_motor_vel;
                    }
                }
                if sim_motor_pos[primary] <= self.virt_min_motor_rad {
                    sim_motor_pos[primary] = self.virt_min_motor_rad;
                    sim_motor_vel[primary] = 0.0;
                    sim_motor_target_vel[primary] = 0.0;
                    self.phase = HomingPhase::StallMin;
                    self.stall_timer_s = 0.0;
                    let found_deg = (self.virt_min_motor_rad / self.gear_ratio).to_degrees();
                    let _ = event_tx.send(UiEvent::HomingProgress {
                        joint_index: self.joint_index,
                        phase: format!("Min hard-stop detected at {found_deg:+.1}° (confirming stall)…"),
                        found_min_deg: Some(found_deg),
                        found_max_deg: None,
                    });
                }
            }
            HomingPhase::StallMin => {
                sim_motor_pos[primary] = self.virt_min_motor_rad;
                sim_motor_vel[primary] = 0.0;
                self.stall_timer_s += step_dt;
                if self.stall_timer_s >= 0.28 {
                    self.found_min_motor_rad = Some(self.virt_min_motor_rad);
                    let found_min_deg = (self.virt_min_motor_rad / self.gear_ratio).to_degrees();
                    match self.strategy {
                        HomingStrategy::MinStopZero => {
                            let margin_motor = self.margin_deg.to_radians() * self.gear_ratio;
                            let offset = self.virt_min_motor_rad + margin_motor;
                            for &slot in &self.motor_slots {
                                if slot < sim_motor_vel_mode.len() {
                                    sim_motor_vel_mode[slot] = false;
                                    sim_motor_target_vel[slot] = 0.0;
                                    sim_motor_target_pos[slot] = offset;
                                }
                            }
                            return Some((
                                offset,
                                0.0,
                                180.0,
                                format!(
                                    "Min stop captured ({found_min_deg:+.1}°), backed off {:.1}° → Home set to 0.0°.",
                                    self.margin_deg
                                ),
                            ));
                        }
                        HomingStrategy::BothStopsCenter | HomingStrategy::MaxStop => {
                            self.phase = HomingPhase::SweepMax;
                            let _ = event_tx.send(UiEvent::HomingProgress {
                                joint_index: self.joint_index,
                                phase: format!("Min stop locked ({found_min_deg:+.1}°) · Sweeping CW to Max stop…"),
                                found_min_deg: Some(found_min_deg),
                                found_max_deg: None,
                            });
                        }
                    }
                }
            }
            HomingPhase::SweepMax => {
                for &slot in &self.motor_slots {
                    if slot < sim_motor_vel_mode.len() {
                        sim_motor_vel_mode[slot] = true;
                        sim_motor_target_vel[slot] = sweep_motor_vel;
                    }
                }
                if sim_motor_pos[primary] >= self.virt_max_motor_rad {
                    sim_motor_pos[primary] = self.virt_max_motor_rad;
                    sim_motor_vel[primary] = 0.0;
                    sim_motor_target_vel[primary] = 0.0;
                    self.phase = HomingPhase::StallMax;
                    self.stall_timer_s = 0.0;
                    let found_min = self.found_min_motor_rad.map(|v| (v / self.gear_ratio).to_degrees());
                    let found_max = (self.virt_max_motor_rad / self.gear_ratio).to_degrees();
                    let _ = event_tx.send(UiEvent::HomingProgress {
                        joint_index: self.joint_index,
                        phase: format!("Max hard-stop detected at {found_max:+.1}° (confirming stall)…"),
                        found_min_deg: found_min,
                        found_max_deg: Some(found_max),
                    });
                }
            }
            HomingPhase::StallMax => {
                sim_motor_pos[primary] = self.virt_max_motor_rad;
                sim_motor_vel[primary] = 0.0;
                self.stall_timer_s += step_dt;
                if self.stall_timer_s >= 0.28 {
                    self.found_max_motor_rad = Some(self.virt_max_motor_rad);
                    match self.strategy {
                        HomingStrategy::BothStopsCenter => {
                            let min_m = self.found_min_motor_rad.unwrap_or(self.virt_min_motor_rad);
                            let max_m = self.virt_max_motor_rad;
                            let offset = 0.5 * (min_m + max_m);
                            let half_span_deg = (0.5 * (max_m - min_m) / self.gear_ratio).to_degrees();
                            let safe_half = (half_span_deg - self.margin_deg).max(5.0);
                            for &slot in &self.motor_slots {
                                if slot < sim_motor_vel_mode.len() {
                                    sim_motor_vel_mode[slot] = false;
                                    sim_motor_target_vel[slot] = 0.0;
                                    sim_motor_target_pos[slot] = offset;
                                }
                            }
                            return Some((
                                offset,
                                -safe_half,
                                safe_half,
                                format!(
                                    "Auto-homing complete: Home centered · Safe travel [{:+.1}°, {:+.1}°] ({:.1}° margin).",
                                    -safe_half, safe_half, self.margin_deg
                                ),
                            ));
                        }
                        HomingStrategy::MaxStop | HomingStrategy::MinStopZero => {
                            let margin_motor = self.margin_deg.to_radians() * self.gear_ratio;
                            let backoff_pos = self.virt_max_motor_rad - margin_motor;
                            let safe_max_deg = (backoff_pos / self.gear_ratio).to_degrees();
                            for &slot in &self.motor_slots {
                                if slot < sim_motor_vel_mode.len() {
                                    sim_motor_vel_mode[slot] = false;
                                    sim_motor_target_vel[slot] = 0.0;
                                    sim_motor_target_pos[slot] = backoff_pos;
                                }
                            }
                            return Some((
                                0.0,
                                -180.0,
                                safe_max_deg,
                                format!(
                                    "Max stop captured, backed off {:.1}° → Max limit set to {:+.1}°.",
                                    self.margin_deg, safe_max_deg
                                ),
                            ));
                        }
                    }
                }
            }
        }
        None
    }
}

pub struct WorkerHandles {
    pub command_tx: Sender<WorkerCommand>,
    pub event_rx: Receiver<UiEvent>,
    owns_worker: bool,
    #[cfg(not(target_arch = "wasm32"))]
    thread: Option<JoinHandle<()>>,
    #[cfg(target_arch = "wasm32")]
    command_rx: Option<Receiver<WorkerCommand>>,
    #[cfg(target_arch = "wasm32")]
    wasm_worker: Option<WasmSimWorker>,
}

/// Cloneable command/session handle into a running [`WorkerHandles`] thread,
/// allowing the embedded MCP server and GUI to share the single open transport.
#[derive(Clone)]
pub struct WorkerCommandHandle {
    pub command_tx: Sender<WorkerCommand>,
}

impl WorkerCommandHandle {
    pub fn send(&self, cmd: WorkerCommand) {
        let _ = self.command_tx.send(cmd);
    }

    #[cfg(not(target_arch = "wasm32"))]
    pub fn with_live_session<R, F>(&self, timeout: std::time::Duration, f: F) -> Result<R, String>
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
        let (tx, rx) = mpsc::channel();
        let cb: Box<
            dyn FnOnce(
                    &mut Option<ControlTableClient<HardwareTransport>>,
                    &mut [u8; registers::CONTROL_TABLE_SIZE],
                    &mut [u16; 4],
                    Option<&TransportConfig>,
                ) + Send,
        > = Box::new(move |client, sim_table, sim_masks, transport| {
            let _ = tx.send(f(client, sim_table, sim_masks, transport));
        });
        let op = LiveSessionOp(std::sync::Arc::new(std::sync::Mutex::new(Some(cb))));
        self.command_tx
            .send(WorkerCommand::WithLiveSession { op })
            .map_err(|_| "Worker command channel closed".to_string())?;
        rx.recv_timeout(timeout)
            .map_err(|e| format!("Timed out waiting for worker session: {e}"))
    }
}

impl WorkerHandles {
    pub fn spawn() -> Self {
        let (command_tx, command_rx) = mpsc::channel();
        let (event_tx, event_rx) = mpsc::channel();

        #[cfg(not(target_arch = "wasm32"))]
        {
            let thread = thread::spawn(move || {
                let mut state = WorkerState::new(event_tx);
                state.run(command_rx);
            });
            Self {
                command_tx,
                event_rx,
                owns_worker: true,
                thread: Some(thread),
            }
        }

        #[cfg(target_arch = "wasm32")]
        {
            Self {
                command_tx,
                event_rx,
                owns_worker: true,
                command_rx: Some(command_rx),
                wasm_worker: Some(WasmSimWorker::new(event_tx)),
            }
        }
    }

    /// Creates a non-owning command proxy pointing at an existing worker channel
    /// (used by the GUI when `WorkbenchSession` owns the underlying worker).
    pub fn from_sender(command_tx: Sender<WorkerCommand>) -> Self {
        let (_dummy_tx, event_rx) = mpsc::channel();
        #[cfg(not(target_arch = "wasm32"))]
        {
            Self {
                command_tx,
                event_rx,
                owns_worker: false,
                thread: None,
            }
        }
        #[cfg(target_arch = "wasm32")]
        {
            Self {
                command_tx,
                event_rx,
                owns_worker: false,
                command_rx: None,
                wasm_worker: None,
            }
        }
    }

    pub fn send(&self, cmd: WorkerCommand) {
        let _ = self.command_tx.send(cmd);
    }

    /// Executes a synchronous closure against the worker thread's live
    /// `ControlTableClient<HardwareTransport>`, simulated control table,
    /// sensor masks, and active `TransportConfig`.
    ///
    /// Returns `Err` if the worker thread has stopped or timed out.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn with_live_session<R, F>(&self, timeout: std::time::Duration, f: F) -> Result<R, String>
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
        let (tx, rx) = mpsc::channel();
        let cb: Box<
            dyn FnOnce(
                    &mut Option<ControlTableClient<HardwareTransport>>,
                    &mut [u8; registers::CONTROL_TABLE_SIZE],
                    &mut [u16; 4],
                    Option<&TransportConfig>,
                ) + Send,
        > = Box::new(move |client, sim_table, sim_masks, transport| {
            let _ = tx.send(f(client, sim_table, sim_masks, transport));
        });
        let op = LiveSessionOp(std::sync::Arc::new(std::sync::Mutex::new(Some(cb))));
        self.command_tx
            .send(WorkerCommand::WithLiveSession { op })
            .map_err(|_| "Worker command channel closed".to_string())?;
        rx.recv_timeout(timeout)
            .map_err(|e| format!("Timed out waiting for worker session: {e}"))
    }

    /// Returns a cloneable handle sharing this worker's command channel (e.g. for `bareconfig-mcp`).
    pub fn shared_handle(&self) -> WorkerCommandHandle {
        WorkerCommandHandle {
            command_tx: self.command_tx.clone(),
        }
    }

    pub fn try_recv(&self) -> Option<UiEvent> {
        self.event_rx.try_recv().ok()
    }

    /// Advances the non-blocking simulation engine on `wasm32` targets.
    /// On native targets, telemetry runs on the dedicated background thread.
    pub fn tick(&mut self, _dt_s: f64) {
        #[cfg(target_arch = "wasm32")]
        {
            if let (Some(rx), Some(worker)) = (&self.command_rx, &mut self.wasm_worker) {
                while let Ok(cmd) = rx.try_recv() {
                    if !matches!(cmd, WorkerCommand::Shutdown) {
                        worker.handle_command(cmd);
                    }
                }
                worker.tick(_dt_s);
            }
        }
    }
}

impl Drop for WorkerHandles {
    fn drop(&mut self) {
        if self.owns_worker {
            let _ = self.command_tx.send(WorkerCommand::Shutdown);
            #[cfg(not(target_arch = "wasm32"))]
            if let Some(t) = self.thread.take() {
                let _ = t.join();
            }
        }
    }
}

#[cfg(target_arch = "wasm32")]
struct WasmSimWorker {
    event_tx: Sender<UiEvent>,
    elapsed_s: f64,
    telemetry_accum_s: f64,
    active_transport: Option<TransportConfig>,
    sim_table: [u8; crate::engine::registers::CONTROL_TABLE_SIZE],
    sim_sensor_masks: [u16; 4],
    sim_pos: f32,
    sim_vel: f32,
    sim_target_pos: f32,
    sim_target_vel: f32,
    sim_velocity_mode: bool,
    sim_motor_pos: Vec<f32>,
    sim_motor_vel: Vec<f32>,
    sim_motor_target_pos: Vec<f32>,
    sim_motor_target_vel: Vec<f32>,
    sim_motor_vel_mode: Vec<bool>,
    sim_motor_open_loop: Vec<bool>,
    sim_motor_voltage: Vec<f32>,
    sim_motor_enabled: Vec<bool>,
    sim_motor_count: usize,
    sim_sensor_count: usize,
    sim_active_slot: usize,
    #[allow(dead_code)]
    sim_sensor_map: [u8; 4],
    active_homing: Option<ActiveHomingJob>,
    calib_2d_poll_node: Option<u8>,
    armed_nodes: std::collections::BTreeSet<u8>,
    flash_in_progress: bool,
    known_bridge_nodes: Vec<u8>,
    last_calib_2d_poll_s: f64,
}

#[cfg(target_arch = "wasm32")]
impl WasmSimWorker {
    fn new(event_tx: Sender<UiEvent>) -> Self {
        use crate::engine::registers;
        let mut sim_table = [0u8; registers::CONTROL_TABLE_SIZE];
        sim_table[registers::REG_MODEL_NUMBER as usize] = 0x00;
        sim_table[registers::REG_MODEL_NUMBER as usize + 1] = 0x01;
        sim_table[registers::REG_FIRMWARE_VERSION as usize] = 0x01;
        sim_table[registers::REG_PROTOCOL_VERSION as usize] = 0x02;
        sim_table[registers::REG_BOARD_NODE_ID as usize] = 1;
        for slot in 0..4 {
            let base = registers::REG_MOTOR0_BASE as usize + slot * 0x20;
            sim_table[base..base + 2].copy_from_slice(&7u16.to_le_bytes());
            sim_table[base + 0x14..base + 0x18].copy_from_slice(&1.5f32.to_le_bytes());
        }
        sim_table[registers::REG_PWM_FREQUENCY_HZ as usize..registers::REG_PWM_FREQUENCY_HZ as usize + 4]
            .copy_from_slice(&24_000u32.to_le_bytes());
        sim_table[registers::REG_TORQUE_ENABLE as usize] = 1;
        let sm_idx = registers::REG_SENSOR_MAP as usize;
        if sm_idx + 4 <= sim_table.len() {
            sim_table[sm_idx..sm_idx + 4].copy_from_slice(&[0, 1, 2, 3]);
        }

        sim_table[registers::REG_CURRENT_LIMIT as usize..registers::REG_CURRENT_LIMIT as usize + 4]
            .copy_from_slice(&2.5f32.to_le_bytes());
        sim_table[registers::REG_VELOCITY_LIMIT as usize..registers::REG_VELOCITY_LIMIT as usize + 4]
            .copy_from_slice(&200.0f32.to_le_bytes());
        sim_table[registers::REG_VOLTAGE_LIMIT as usize..registers::REG_VOLTAGE_LIMIT as usize + 4]
            .copy_from_slice(&12.0f32.to_le_bytes());
        sim_table[registers::REG_TEMPERATURE_LIMIT as usize..registers::REG_TEMPERATURE_LIMIT as usize + 4]
            .copy_from_slice(&85.0f32.to_le_bytes());
        sim_table[registers::REG_TEMP_LIMIT_MCU as usize..registers::REG_TEMP_LIMIT_MCU as usize + 4]
            .copy_from_slice(&90.0f32.to_le_bytes());
        sim_table[registers::REG_TEMP_LIMIT_MOTOR as usize..registers::REG_TEMP_LIMIT_MOTOR as usize + 4]
            .copy_from_slice(&100.0f32.to_le_bytes());
        sim_table[registers::REG_MIN_BUS_VOLTAGE as usize..registers::REG_MIN_BUS_VOLTAGE as usize + 4]
            .copy_from_slice(&8.0f32.to_le_bytes());
        sim_table[registers::REG_MAX_BUS_VOLTAGE as usize..registers::REG_MAX_BUS_VOLTAGE as usize + 4]
            .copy_from_slice(&28.0f32.to_le_bytes());
        sim_table[registers::REG_PROFILE_VELOCITY as usize..registers::REG_PROFILE_VELOCITY as usize + 4]
            .copy_from_slice(&60.0f32.to_le_bytes());
        sim_table[registers::REG_PROFILE_ACCELERATION as usize..registers::REG_PROFILE_ACCELERATION as usize + 4]
            .copy_from_slice(&100.0f32.to_le_bytes());
        sim_table[registers::REG_IN_POSITION_BAND as usize..registers::REG_IN_POSITION_BAND as usize + 4]
            .copy_from_slice(&0.02f32.to_le_bytes());
        sim_table[registers::REG_POSITION_DEADBAND as usize..registers::REG_POSITION_DEADBAND as usize + 4]
            .copy_from_slice(&0.005f32.to_le_bytes());
        sim_table[registers::REG_SENSOR_BUS_FREQ_HZ as usize..registers::REG_SENSOR_BUS_FREQ_HZ as usize + 4]
            .copy_from_slice(&1_000_000u32.to_le_bytes());
        sim_table[registers::REG_SENSOR_AVERAGING as usize] = 1;
        sim_table[registers::REG_SENSOR_CRC_ENABLE as usize] = 1;
        sim_table[registers::REG_POS_P_GAIN as usize..registers::REG_POS_P_GAIN as usize + 4]
            .copy_from_slice(&25.0f32.to_le_bytes());
        sim_table[registers::REG_POS_D_GAIN as usize..registers::REG_POS_D_GAIN as usize + 4]
            .copy_from_slice(&0.05f32.to_le_bytes());
        sim_table[registers::REG_VEL_P_GAIN as usize..registers::REG_VEL_P_GAIN as usize + 4]
            .copy_from_slice(&0.25f32.to_le_bytes());
        sim_table[registers::REG_VEL_I_GAIN as usize..registers::REG_VEL_I_GAIN as usize + 4]
            .copy_from_slice(&3.5f32.to_le_bytes());
        sim_table[registers::REG_OPERATING_MODE as usize] = registers::OperatingMode::Velocity as u8;
        sim_table[registers::REG_MOTOR0_TYPE as usize] = registers::MotorType::Bldc as u8;
        sim_table[registers::REG_LOOP_TIME_US as usize..registers::REG_LOOP_TIME_US as usize + 2]
            .copy_from_slice(&38u16.to_le_bytes());
        sim_table[registers::REG_MAX_LOOP_JITTER_US as usize..registers::REG_MAX_LOOP_JITTER_US as usize + 2]
            .copy_from_slice(&6u16.to_le_bytes());
        sim_table[registers::REG_CPU_LOAD_PCT as usize] = 24;
        sim_table[registers::REG_TOTAL_OPERATING_HOURS as usize..registers::REG_TOTAL_OPERATING_HOURS as usize + 4]
            .copy_from_slice(&1.4f32.to_le_bytes());
        sim_table[registers::REG_HARDWARE_CAPABILITIES as usize..registers::REG_HARDWARE_CAPABILITIES as usize + 4]
            .copy_from_slice(
                &(registers::CAP_CURRENT_SENSE
                    | registers::CAP_DUAL_ENCODER
                    | registers::CAP_TEMPERATURE
                    | registers::CAP_MAGNETIC_DIAGNOSTICS
                    | registers::CAP_POWER_TELEMETRY
                    | registers::CAP_WATCHDOG
                    | registers::CAP_RTOS_PROFILING
                    | registers::CAP_BRAKE_CHOPPER)
                    .to_le_bytes(),
            );

        Self {
            event_tx,
            elapsed_s: 0.0,
            telemetry_accum_s: 0.0,
            active_transport: None,
            sim_table,
            sim_sensor_masks: [0x7FFF; 4],
            sim_pos: 0.0,
            sim_vel: 0.0,
            sim_target_pos: 0.0,
            sim_target_vel: 0.0,
            sim_velocity_mode: true,
            sim_motor_pos: vec![0.0, 0.42, -0.35, 0.90, 0.15, -0.25, 0.60, -0.50],
            sim_motor_vel: vec![0.0; 8],
            sim_motor_target_pos: vec![0.0, 0.42, -0.35, 0.90, 0.15, -0.25, 0.60, -0.50],
            sim_motor_target_vel: vec![0.0; 8],
            sim_motor_vel_mode: vec![true; 8],
            sim_motor_open_loop: vec![false; 8],
            sim_motor_voltage: vec![0.0; 8],
            sim_motor_enabled: vec![true; 8],
            sim_motor_count: 1,
            sim_sensor_count: 1,
            sim_active_slot: 0,
            sim_sensor_map: [0, 1, 2, 3],
            active_homing: None,
            calib_2d_poll_node: None,
            armed_nodes: std::collections::BTreeSet::new(),
            flash_in_progress: false,
            known_bridge_nodes: Vec::new(),
            last_calib_2d_poll_s: -1.0,
        }
    }

    fn ensure_sim_capacity(&mut self, motor_count: usize, sensor_count: usize) {
        let m = motor_count.clamp(1, 16);
        let s = sensor_count.clamp(1, 16);
        self.sim_motor_count = m;
        self.sim_sensor_count = s;
        while self.sim_motor_pos.len() < m {
            let idx = self.sim_motor_pos.len();
            let seed = ((idx as f32) * 0.37).sin() * 0.6;
            self.sim_motor_pos.push(seed);
            self.sim_motor_vel.push(0.0);
            self.sim_motor_target_pos.push(seed);
            self.sim_motor_target_vel.push(0.0);
            self.sim_motor_vel_mode.push(true);
            self.sim_motor_open_loop.push(false);
            self.sim_motor_voltage.push(0.0);
            self.sim_motor_enabled.push(true);
        }
        if self.sim_active_slot >= m {
            self.sim_active_slot = 0;
        }
    }

    fn record_sniffer(&self, direction: PacketDirection, protocol: SnifferProtocol, raw: &[u8], summary: &str) {
        let _ = self.event_tx.send(UiEvent::SnifferFrame(SnifferPacket {
            timestamp_s: self.elapsed_s,
            protocol,
            direction,
            raw_bytes: raw.to_vec(),
            summary: summary.to_string(),
        }));
    }

    fn emit_discovery(&self) {
        let is_sim = matches!(self.active_transport, Some(TransportConfig::Simulated { .. }));
        if !is_sim {
            // Physical serial / bus / SWD links in browser preview without a verified BareFOC reply
            // finish probing cleanly with 0 nodes so the inline blank-board Build & Flash flow triggers.
            let _ = self.event_tx.send(UiEvent::BusScanComplete { found_count: 0 });
            let _ = self
                .event_tx
                .send(UiEvent::Status("Bus scan complete: no BareFOC firmware responded".to_string()));
            return;
        }
        let node = DiscoveredNode {
            node_id: 1,
            model_number: 0x0100,
            fw_version: 0x01,
            uid: [0x32, 0x58, 0x30, 0x36, 0x35, 0x30, 0x18, 0x00, 0x24, 0x00, 0x48, 0x00],
            board_name: String::new(),
        };
        let _ = self.event_tx.send(UiEvent::NodeDiscovered(node));
        let _ = self.event_tx.send(UiEvent::BusScanComplete { found_count: 1 });
        let _ = self.event_tx.send(UiEvent::ControlTableData {
            node_id: 1,
            table: self.sim_table.to_vec(),
        });
        self.record_sniffer(
            PacketDirection::NodeToHost,
            SnifferProtocol::MultiBus,
            &[0xFF, 0xFF, 0xFD, 0x00, 0x01],
            "SCAN_PING_REPLY node=1 (BareFOC Sim)",
        );
    }

    fn handle_command(&mut self, cmd: WorkerCommand) {
        use crate::engine::registers;
        match cmd {
            WorkerCommand::Connect(transport) => {
                let info = match &transport {
                    TransportConfig::Simulated { node_id } => format!("Simulation #{node_id}"),
                    TransportConfig::Serial { port, baud } => format!("Web Serial ({port} @ {baud})"),
                    TransportConfig::UartMultibus { port, baud } => format!("Sim UART Multibus ({port} @ {baud})"),
                    TransportConfig::Passthrough { endpoint, bus_id, address } => format!("Sim Passthrough ({endpoint} bus {bus_id} 0x{address:02X})"),
                    TransportConfig::I2c { bus, address } => format!("Sim I2C ({bus} 0x{address:02X})"),
                    TransportConfig::I3c { bus, address } => format!("Sim I3C ({bus} 0x{address:02X})"),
                    TransportConfig::Can { interface, bitrate } => format!("Sim CAN ({interface} @ {bitrate})"),
                    TransportConfig::ProbeRs { chip, .. } => format!("Sim SWD ({chip})"),
                };
                self.active_transport = Some(transport);
                let _ = self.event_tx.send(UiEvent::Connected { info });
                let _ = self.event_tx.send(UiEvent::SensorSlotMasks {
                    node_id: 1,
                    masks: self.sim_sensor_masks,
                });
                let _ = self.event_tx.send(UiEvent::Status("Link established".to_string()));
                self.emit_discovery();
            }
            WorkerCommand::Disconnect => {
                self.active_transport = None;
                self.sim_target_vel = 0.0;
                self.sim_table[registers::REG_TORQUE_ENABLE as usize] = 0;
                let _ = self.event_tx.send(UiEvent::Disconnected);
                let _ = self.event_tx.send(UiEvent::Status("Disconnected".to_string()));
            }
            WorkerCommand::SetActiveNode { .. } | WorkerCommand::SetBoardName { .. } => {}
            #[cfg(not(target_arch = "wasm32"))]
            WorkerCommand::WithLiveSession { op } => {
                if let Some(cb) = op.0.lock().ok().and_then(|mut g| g.take()) {
                    let mut dummy: Option<ControlTableClient<HardwareTransport>> = None;
                    cb(
                        &mut dummy,
                        &mut self.sim_table,
                        &mut self.sim_sensor_masks,
                        self.active_transport.as_ref(),
                    );
                }
            }
            WorkerCommand::ScanNodes => {
                self.emit_discovery();
            }
            WorkerCommand::ReadRegister { node_id, address, len } => {
                let addr = address as usize;
                if addr + len <= self.sim_table.len() {
                    let data = self.sim_table[addr..addr + len].to_vec();
                    let _ = self.event_tx.send(UiEvent::RegisterValue { node_id, address, data });
                }
            }
            WorkerCommand::WriteRegister { node_id, address, data } => {
                let addr = address as usize;
                if addr + data.len() <= self.sim_table.len() {
                    self.sim_table[addr..addr + data.len()].copy_from_slice(&data);
                    if address == registers::REG_GOAL_POSITION && data.len() >= 4 {
                        let mut arr = [0u8; 4];
                        arr.copy_from_slice(&data[..4]);
                        self.sim_target_pos = f32::from_le_bytes(arr);
                        self.sim_velocity_mode = false;
                    } else if address == registers::REG_GOAL_VELOCITY && data.len() >= 4 {
                        let mut arr = [0u8; 4];
                        arr.copy_from_slice(&data[..4]);
                        self.sim_target_vel = f32::from_le_bytes(arr);
                        self.sim_velocity_mode = true;
                    } else if address == registers::REG_GOAL_CURRENT && data.len() >= 4 {
                        let mut arr = [0u8; 4];
                        arr.copy_from_slice(&data[..4]);
                        let iq = f32::from_le_bytes(arr);
                        self.sim_target_vel = iq * 18.0;
                        self.sim_motor_target_vel[self.sim_active_slot] = self.sim_target_vel;
                        self.sim_velocity_mode = true;
                    } else if address == registers::REG_REBOOT_CMD && !data.is_empty() {
                        self.sim_table[registers::REG_TORQUE_ENABLE as usize] = 0;
                        self.sim_target_vel = 0.0;
                        let msg = if data[0] == 0xF0 {
                            format!("Node #{node_id}: Jump to BareBoot bootloader issued (0xF0).")
                        } else {
                            format!("Node #{node_id}: Warm MCU reboot issued.")
                        };
                        let _ = self.event_tx.send(UiEvent::Status(msg));
                    } else if address == registers::REG_LED && !data.is_empty() {
                        let state_str = if data[0] != 0 { "ON" } else { "OFF" };
                        let _ = self.event_tx.send(UiEvent::Status(format!(
                            "Node #{node_id}: Identify LED set to {state_str}."
                        )));
                    }
                    self.record_sniffer(
                        PacketDirection::HostToNode,
                        SnifferProtocol::MultiBus,
                        &data,
                        &format!("WRITE node={node_id} addr=0x{address:04X} len={}", data.len()),
                    );
                }
            }
            WorkerCommand::ReadControlTable { node_id } => {
                let _ = self.event_tx.send(UiEvent::ControlTableData {
                    node_id,
                    table: self.sim_table.to_vec(),
                });
                let _ = self.event_tx.send(UiEvent::SensorSlotMasks {
                    node_id,
                    masks: self.sim_sensor_masks,
                });
            }
            WorkerCommand::EmergencyStopAll { node_ids } => {
                self.sim_table[registers::REG_TORQUE_ENABLE as usize] = 0;
                self.calib_2d_poll_node = None;
                self.sim_target_vel = 0.0;
                for v in &mut self.sim_motor_target_vel {
                    *v = 0.0;
                }
                for ol in &mut self.sim_motor_open_loop {
                    *ol = false;
                }
                if let Some(job) = self.active_homing.take() {
                    let _ = self.event_tx.send(UiEvent::HomingComplete {
                        joint_index: job.joint_index,
                        success: false,
                        homing_offset_rad: 0.0,
                        min_limit_deg: -180.0,
                        max_limit_deg: 180.0,
                        message: "Homing aborted by E-STOP.".to_string(),
                    });
                }
                for node_id in node_ids {
                    let _ = self.event_tx.send(UiEvent::Calib2DStatus {
                        node_id,
                        state: 0,
                        progress: 0.0,
                        rays_done: 0,
                        alpha_rad: 0.0,
                        beta_rad: 0.0,
                    });
                }
                let msg = "E-STOP executed (all motors disarmed, calibration aborted)";
                let _ = self.event_tx.send(UiEvent::Status(msg.to_string()));
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &[0x00, 0x08, 0x00],
                    msg,
                );
            }
            WorkerCommand::SetTorqueEnable { enable, .. } => {
                self.sim_table[registers::REG_TORQUE_ENABLE as usize] = u8::from(enable);
                if !enable {
                    if let Some(job) = self.active_homing.take() {
                        let _ = self.event_tx.send(UiEvent::HomingComplete {
                            joint_index: job.joint_index,
                            success: false,
                            homing_offset_rad: 0.0,
                            min_limit_deg: -180.0,
                            max_limit_deg: 180.0,
                            message: "Homing aborted (motor disarmed / coasting).".to_string(),
                        });
                    }
                    self.sim_target_vel = 0.0;
                    for v in &mut self.sim_motor_target_vel {
                        *v = 0.0;
                    }
                    for ol in &mut self.sim_motor_open_loop {
                        *ol = false;
                    }
                    for volt in &mut self.sim_motor_voltage {
                        *volt = 0.0;
                    }
                }
                let msg = if enable { "Motor armed" } else { "Motor disarmed (coast)" };
                let _ = self.event_tx.send(UiEvent::Status(msg.to_string()));
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &[0x01, 0x2C, u8::from(enable)],
                    msg,
                );
            }
            WorkerCommand::SetGoalVelocity { velocity, .. } => {
                self.sim_target_vel = velocity;
                self.sim_velocity_mode = true;
                self.sim_motor_target_vel[self.sim_active_slot] = velocity;
                self.sim_motor_vel_mode[self.sim_active_slot] = true;
                self.sim_motor_open_loop[self.sim_active_slot] = false;
                self.sim_table[registers::REG_OPERATING_MODE as usize] = registers::OperatingMode::Velocity as u8;
                let idx = registers::REG_GOAL_VELOCITY as usize;
                self.sim_table[idx..idx + 4].copy_from_slice(&velocity.to_le_bytes());
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &velocity.to_le_bytes(),
                    &format!("GOAL_VEL: {velocity:.2} rad/s"),
                );
            }
            WorkerCommand::SetGoalPosition { position, .. } => {
                self.sim_target_pos = position;
                self.sim_velocity_mode = false;
                self.sim_motor_target_pos[self.sim_active_slot] = position;
                self.sim_motor_vel_mode[self.sim_active_slot] = false;
                self.sim_motor_open_loop[self.sim_active_slot] = false;
                self.sim_table[registers::REG_OPERATING_MODE as usize] = registers::OperatingMode::Position as u8;
                let idx = registers::REG_GOAL_POSITION as usize;
                self.sim_table[idx..idx + 4].copy_from_slice(&position.to_le_bytes());
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &position.to_le_bytes(),
                    &format!("GOAL_POS: {position:.3} rad"),
                );
            }
            WorkerCommand::SetGoalCurrent { node_id, current } => {
                self.sim_table[registers::REG_OPERATING_MODE as usize] =
                    registers::OperatingMode::Torque as u8;
                let idx = registers::REG_GOAL_CURRENT as usize;
                self.sim_table[idx..idx + 4].copy_from_slice(&current.to_le_bytes());
                let equiv_vel = current * 18.0;
                self.sim_target_vel = equiv_vel;
                self.sim_velocity_mode = true;
                self.sim_motor_target_vel[self.sim_active_slot] = equiv_vel;
                self.sim_motor_vel_mode[self.sim_active_slot] = true;
                self.sim_motor_open_loop[self.sim_active_slot] = false;
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &current.to_le_bytes(),
                    &format!("GOAL_CURRENT node={node_id}: {current:+.2} A"),
                );
            }
            WorkerCommand::SetGoalVoltage { node_id, voltage } => {
                self.sim_table[registers::REG_OPERATING_MODE as usize] =
                    registers::OperatingMode::OpenLoopVoltage as u8;
                let idx = registers::REG_GOAL_VOLTAGE as usize;
                self.sim_table[idx..idx + 4].copy_from_slice(&voltage.to_le_bytes());
                let equiv_vel = voltage * 5.0;
                self.sim_target_vel = equiv_vel;
                self.sim_velocity_mode = true;
                self.sim_motor_target_vel[self.sim_active_slot] = equiv_vel;
                self.sim_motor_vel_mode[self.sim_active_slot] = true;
                self.sim_motor_open_loop[self.sim_active_slot] = false;
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &voltage.to_le_bytes(),
                    &format!("GOAL_VOLTAGE node={node_id}: {voltage:+.2} V"),
                );
            }
            WorkerCommand::TriggerElectricalAlignment { node_id } => {
                let zero_angle: f32 = 1.2566;
                let direction = 1i8;
                let measured_pp = 7u8;
                let z_idx = registers::REG_MOTOR0_ZERO_ELECTRIC_ANGLE as usize;
                self.sim_table[z_idx..z_idx + 4].copy_from_slice(&zero_angle.to_le_bytes());
                self.sim_table[registers::REG_MOTOR0_SENSOR_DIRECTION as usize] = direction as u8;
                self.sim_table[registers::REG_CALIBRATION_VALID as usize] = 1;
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &[0x00, 0x0C, 0x01],
                    "CMD_RUN_CALIBRATION (init_foc)",
                );
                let _ = self.event_tx.send(UiEvent::AlignmentComplete {
                    node_id,
                    success: true,
                    zero_angle,
                    direction,
                    measured_pp,
                    message: "Aligned successfully: Zero 72.0 deg, CW (+1), 7 pole pairs.".to_string(),
                });
            }
            WorkerCommand::CommitSector15Nvm { .. } => {
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &[0x01, 0x23, registers::CMD_SAVE_CONFIG],
                    "SAVE_CONFIG (Sector 15 Flash)",
                );
                let _ = self.event_tx.send(UiEvent::Status("Calibration saved to board flash.".to_string()));
            }
            WorkerCommand::RunStepBenchmark { step_rad, .. } => {
                self.sim_table[registers::REG_TORQUE_ENABLE as usize] = 1;
                self.sim_target_pos = self.sim_pos + step_rad;
                self.sim_velocity_mode = false;
                let idx = registers::REG_GOAL_POSITION as usize;
                self.sim_table[idx..idx + 4].copy_from_slice(&self.sim_target_pos.to_le_bytes());
                let _ = self.event_tx.send(UiEvent::StepBenchmarkFinished {
                    rise_time_ms: None,
                    settling_time_ms: None,
                    overshoot_pct: None,
                });
                let _ = self.event_tx.send(UiEvent::Status(format!(
                    "Injected step +{step_rad:.2} rad (metrics not measured — requires live capture)"
                )));
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &self.sim_target_pos.to_le_bytes(),
                    &format!("STEP_BENCHMARK +{step_rad:.2} rad"),
                );
            }
            WorkerCommand::MakeFlash { manifest_path, target_bin, preserve_nvm, chip_name } => {
                let label = target_bin.unwrap_or(manifest_path);
                let nvm_note = if preserve_nvm {
                    "existing calibration preserved"
                } else {
                    "factory defaults written"
                };
                let _ = self.event_tx.send(UiEvent::Log(format!("[browser-sim] Preparing {label} for {chip_name}...")));
                let _ = self.event_tx.send(UiEvent::Log(format!("[browser-sim] Verified image checksum ({nvm_note}).")));
                let _ = self.event_tx.send(UiEvent::FlashComplete {
                    success: true,
                    message: format!("Simulated flash complete for {chip_name} ({nvm_note}). Use desktop CLI or Web Serial for physical boards."),
                });
            }
            WorkerCommand::FlashFirmwareViaBareboot { firmware_path, .. } => {
                let _ = self.event_tx.send(UiEvent::FlashComplete {
                    success: false,
                    message: format!(
                        "Shared-handle BareBoot handoff flashing needs a physical transport (desktop/Linux host); the browser simulation has no open OS handle to hand off ({firmware_path})."
                    ),
                });
            }
            WorkerCommand::BringupBoard { bsp_name } => {
                let _ = self.event_tx.send(UiEvent::BringupComplete {
                    success: true,
                    message: format!("Simulated board bring-up complete for {bsp_name}."),
                });
            }
            WorkerCommand::SendRawFrame { frame } => {
                self.record_sniffer(PacketDirection::HostToNode, SnifferProtocol::Katapult, &frame, "RAW_SEND");
            }
            WorkerCommand::ExportLiveSettingsToCfg { cfg_path, .. } => {
                let _ = self.event_tx.send(UiEvent::SettingsExported {
                    path: cfg_path.clone(),
                    message: format!("Prepared settings export for {cfg_path}"),
                });
            }
            WorkerCommand::BackupRuntimeProfileIni { board_name, profile_name, .. } => {
                let path = format!("{board_name}.{profile_name}.ini");
                let _ = self.event_tx.send(UiEvent::RuntimeProfileBackedUp {
                    path: path.clone(),
                    message: format!("Backed up runtime profile {path}"),
                });
            }
            WorkerCommand::RestoreRuntimeProfileIni { ini_path, .. } => {
                let _ = self.event_tx.send(UiEvent::RuntimeProfileRestored {
                    path: ini_path.clone(),
                    message: format!("Restored runtime profile {ini_path}"),
                });
            }
            WorkerCommand::ScanSensors { node_id } => {
                let sensors = vec![
                    DiscoveredSensorInfo {
                        sensor_type: "MT6701 (SSI/SPI)".to_string(),
                        sensor_type_id: registers::SensorType::Mt6701 as u8,
                        bus_addr_or_cs: 0x00,
                        max_freq_hz: 1_000_000,
                        health_flags: registers::SCAN_FLAG_LIVE,
                    },
                    DiscoveredSensorInfo {
                        sensor_type: "AS5600 (I2C)".to_string(),
                        sensor_type_id: registers::SensorType::As5600 as u8,
                        bus_addr_or_cs: 0x36,
                        max_freq_hz: 400_000,
                        health_flags: registers::SCAN_FLAG_LIVE,
                    },
                    DiscoveredSensorInfo {
                        sensor_type: "TMAG5273 (I2C)".to_string(),
                        sensor_type_id: registers::SensorType::Tmag5273 as u8,
                        bus_addr_or_cs: 0x35,
                        max_freq_hz: 1_000_000,
                        health_flags: registers::SCAN_FLAG_LIVE,
                    },
                    DiscoveredSensorInfo {
                        sensor_type: "MT6701 (SSI/SPI)".to_string(),
                        sensor_type_id: registers::SensorType::Mt6701 as u8,
                        bus_addr_or_cs: 0x01,
                        max_freq_hz: 1_000_000,
                        health_flags: registers::SCAN_FLAG_LIVE,
                    },
                ];
                let _ = self.event_tx.send(UiEvent::SensorSlotMasks {
                    node_id,
                    masks: self.sim_sensor_masks,
                });
                let _ = self.event_tx.send(UiEvent::SensorsDiscovered { node_id, sensors });
            }
            WorkerCommand::AssignSensorToMotor {
                node_id,
                motor_slot,
                sensor_type,
                bus_addr_or_cs,
                board_name,
                profile_name,
                ..
            } => {
                let slot = motor_slot.min(3);
                if let Some(off) = registers::reg_sensor_type(slot) {
                    self.sim_table[off] = sensor_type;
                }
                if let Some(off) = registers::reg_sensor_bus_addr(slot) {
                    self.sim_table[off] = bus_addr_or_cs;
                }
                let ty_name = registers::SensorType::try_from(sensor_type)
                    .map(|t| format!("{t:?}"))
                    .unwrap_or_else(|_| format!("Sensor({sensor_type})"));
                let ini_path = format!("{board_name}.{profile_name}.ini");
                let _ = self.event_tx.send(UiEvent::SensorAssigned {
                    node_id,
                    motor_slot: slot,
                    sensor_type: ty_name.clone(),
                    bus_addr_or_cs,
                    ini_path: ini_path.clone(),
                    message: format!("Assigned {ty_name} (0x{bus_addr_or_cs:02X}) to Motor {slot}."),
                });
            }
            WorkerCommand::DriveOpenLoop {
                motor_slot,
                voltage,
                velocity_rad_s,
                ..
            } => {
                if motor_slot >= self.sim_motor_pos.len() {
                    self.ensure_sim_capacity(motor_slot + 1, self.sim_sensor_count);
                }
                let slot = motor_slot;
                self.sim_active_slot = slot;
                let enabled = self.sim_motor_enabled.get(slot).copied().unwrap_or(true);
                let active = enabled && velocity_rad_s.abs() > 1e-4 && voltage.abs() > 1e-4;
                self.sim_motor_open_loop[slot] = active;
                self.sim_motor_voltage[slot] = if active { voltage } else { 0.0 };
                self.sim_motor_vel_mode[slot] = true;
                self.sim_motor_target_vel[slot] = if active { velocity_rad_s } else { 0.0 };
                if active {
                    self.sim_table[registers::REG_TORQUE_ENABLE as usize] = 1;
                    self.sim_table[registers::REG_OPERATING_MODE as usize] =
                        registers::OperatingMode::OpenLoopVelocity as u8;
                    let v_idx = registers::REG_GOAL_VOLTAGE as usize;
                    self.sim_table[v_idx..v_idx + 4].copy_from_slice(&voltage.to_le_bytes());
                }
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &velocity_rad_s.to_le_bytes(),
                    &format!("OPEN_LOOP M{slot}: {voltage:.1}V @ {velocity_rad_s:+.1} rad/s"),
                );
            }
            WorkerCommand::WriteMotorSlotConfig {
                motor_slot,
                pole_pairs,
                phase_resistance,
                phase_inductance,
                kv_rating,
                voltage_align,
                pwm_frequency_hz,
                ..
            } => {
                let slot = motor_slot.min(3);
                let base = registers::REG_MOTOR0_BASE as usize + slot * 0x20;
                self.sim_table[base..base + 2].copy_from_slice(&pole_pairs.to_le_bytes());
                self.sim_table[base + 0x02..base + 0x06].copy_from_slice(&phase_resistance.to_le_bytes());
                self.sim_table[base + 0x06..base + 0x0A].copy_from_slice(&phase_inductance.to_le_bytes());
                self.sim_table[base + 0x0A..base + 0x0E].copy_from_slice(&kv_rating.to_le_bytes());
                self.sim_table[base + 0x14..base + 0x18].copy_from_slice(&voltage_align.to_le_bytes());
                let pwm_idx = registers::REG_PWM_FREQUENCY_HZ as usize;
                self.sim_table[pwm_idx..pwm_idx + 4].copy_from_slice(&pwm_frequency_hz.to_le_bytes());
                let _ = self.event_tx.send(UiEvent::Status(format!(
                    "Updated Motor {slot} driver config ({pole_pairs} PP, {pwm_frequency_hz} Hz PWM)."
                )));
            }
            WorkerCommand::TriggerSlotAlignment {
                node_id,
                motor_slot,
                expected_pole_pairs,
                align_voltage,
            } => {
                let slot = motor_slot.min(3);
                let zero_angle: f32 = 0.84 + (slot as f32) * 0.41;
                let direction = if slot % 2 == 0 { 1i8 } else { -1i8 };
                let measured_pp = expected_pole_pairs.clamp(1, 64) as u8;
                let base = registers::REG_MOTOR0_BASE as usize + slot * 0x20;
                self.sim_table[base..base + 2].copy_from_slice(&(measured_pp as u16).to_le_bytes());
                self.sim_table[base + 0x0E..base + 0x12].copy_from_slice(&zero_angle.to_le_bytes());
                self.sim_table[base + 0x12] = direction as u8;
                self.sim_table[base + 0x14..base + 0x18].copy_from_slice(&align_voltage.to_le_bytes());
                self.sim_table[registers::REG_CALIBRATION_VALID as usize] = 1;
                let dir_label = if direction >= 0 { "CW (+1)" } else { "CCW (-1)" };
                let msg = format!(
                    "Motor {slot} aligned: Zero {:.1} deg, {dir_label}, {measured_pp} PP.",
                    zero_angle.to_degrees()
                );
                let _ = self.event_tx.send(UiEvent::SlotAlignmentComplete {
                    node_id,
                    motor_slot: slot,
                    success: true,
                    zero_angle,
                    direction,
                    measured_pp,
                    message: msg.clone(),
                });
                let _ = self.event_tx.send(UiEvent::AlignmentComplete {
                    node_id,
                    success: true,
                    zero_angle,
                    direction,
                    measured_pp,
                    message: msg,
                });
            }
            WorkerCommand::ApplyJointKinematics {
                coupling_mask,
                sensor_map,
                soft_min_rad,
                soft_max_rad,
                homing_offset,
                ..
            } => {
                self.sim_table[registers::REG_COUPLING_MASK as usize] = coupling_mask;
                self.sim_sensor_map = sensor_map;
                let sm_idx = registers::REG_SENSOR_MAP as usize;
                if sm_idx + 4 <= self.sim_table.len() {
                    self.sim_table[sm_idx..sm_idx + 4].copy_from_slice(&sensor_map);
                }
                let min_idx = registers::REG_MIN_POSITION_LIMIT as usize;
                let max_idx = registers::REG_MAX_POSITION_LIMIT as usize;
                let home_idx = registers::REG_HOMING_OFFSET as usize;
                self.sim_table[min_idx..min_idx + 4].copy_from_slice(&soft_min_rad.to_le_bytes());
                self.sim_table[max_idx..max_idx + 4].copy_from_slice(&soft_max_rad.to_le_bytes());
                self.sim_table[home_idx..home_idx + 4].copy_from_slice(&homing_offset.to_le_bytes());
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &[coupling_mask, sensor_map[0], sensor_map[1], sensor_map[2], sensor_map[3]],
                    &format!("JOINT_KINEMATICS mask=0x{coupling_mask:02X}"),
                );
                let _ = self.event_tx.send(UiEvent::Status(format!(
                    "Applied joint kinematics (coupling mask 0x{coupling_mask:02X})."
                )));
            }
            WorkerCommand::DriveJointTarget {
                motor_slots,
                targets_rad,
                velocity_mode,
                ..
            } => {
                self.sim_table[registers::REG_TORQUE_ENABLE as usize] = 1;
                for (slot, target) in motor_slots.iter().zip(targets_rad.iter()) {
                    let idx = *slot;
                    if idx >= self.sim_motor_pos.len() {
                        self.ensure_sim_capacity(idx + 1, self.sim_sensor_count);
                    }
                    if !self.sim_motor_enabled.get(idx).copied().unwrap_or(true) {
                        continue;
                    }
                    self.sim_active_slot = idx;
                    self.sim_motor_open_loop[idx] = false;
                    self.sim_motor_vel_mode[idx] = velocity_mode;
                    if velocity_mode {
                        self.sim_motor_target_vel[idx] = *target;
                    } else {
                        self.sim_motor_target_pos[idx] = *target;
                    }
                }
                if let Some(&first_slot) = motor_slots.first() {
                    let s = first_slot.min(self.sim_motor_pos.len().saturating_sub(1));
                    self.sim_velocity_mode = velocity_mode;
                    if velocity_mode {
                        self.sim_target_vel = self.sim_motor_target_vel[s];
                    } else {
                        self.sim_target_pos = self.sim_motor_target_pos[s];
                    }
                }
            }
            WorkerCommand::ConfigureSimBoard {
                motor_count,
                sensor_count,
            } => {
                self.ensure_sim_capacity(motor_count, sensor_count);
            }
            WorkerCommand::SetMotorEnabled {
                motor_slot,
                enabled,
                ..
            } => {
                if motor_slot >= self.sim_motor_enabled.len() {
                    self.ensure_sim_capacity(motor_slot + 1, self.sim_sensor_count);
                }
                self.sim_motor_enabled[motor_slot] = enabled;
                if !enabled {
                    self.sim_motor_open_loop[motor_slot] = false;
                    self.sim_motor_target_vel[motor_slot] = 0.0;
                    self.sim_motor_voltage[motor_slot] = 0.0;
                }
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &[motor_slot as u8, u8::from(enabled)],
                    &format!("MOTOR_ENABLE M{motor_slot}={enabled}"),
                );
            }
            WorkerCommand::ConfigureSensorPort {
                node_id,
                sensor_slot,
                sensor_type,
                bus_addr_or_cs,
            } => {
                if sensor_slot >= self.sim_sensor_count {
                    self.ensure_sim_capacity(self.sim_motor_count, sensor_slot + 1);
                }
                if let Some(off) = registers::reg_sensor_type(sensor_slot) {
                    self.sim_table[off] = sensor_type;
                }
                if let Some(off) = registers::reg_sensor_bus_addr(sensor_slot) {
                    self.sim_table[off] = bus_addr_or_cs;
                }
                let ty_name = registers::SensorType::try_from(sensor_type)
                    .map(|t| format!("{t:?}"))
                    .unwrap_or_else(|_| format!("Sensor({sensor_type})"));
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &[sensor_slot as u8, sensor_type, bus_addr_or_cs],
                    &format!("SENSOR_PORT S{sensor_slot}: {ty_name} @ 0x{bus_addr_or_cs:02X}"),
                );
                let _ = self.event_tx.send(UiEvent::SensorAssigned {
                    node_id,
                    motor_slot: sensor_slot,
                    sensor_type: ty_name.clone(),
                    bus_addr_or_cs,
                    ini_path: String::new(),
                    message: format!("Configured S{sensor_slot} as {ty_name} (0x{bus_addr_or_cs:02X})."),
                });
            }
            WorkerCommand::StartJointHoming {
                joint_index,
                motor_slots,
                gear_ratio,
                strategy,
                current_limit_a,
                speed_rad_s,
                margin_deg,
                ..
            } => {
                let max_slot = motor_slots.iter().copied().max().unwrap_or(0);
                if max_slot >= self.sim_motor_pos.len() {
                    self.ensure_sim_capacity(max_slot + 1, self.sim_sensor_count);
                }
                self.sim_table[registers::REG_TORQUE_ENABLE as usize] = 1;
                if let Some(&first) = motor_slots.first() {
                    self.sim_active_slot = first;
                }
                let start_label = match strategy {
                    HomingStrategy::MaxStop => "Sweeping CW toward Max hard-stop…",
                    HomingStrategy::MinStopZero | HomingStrategy::BothStopsCenter => {
                        "Sweeping CCW toward Min hard-stop…"
                    }
                };
                self.active_homing = Some(ActiveHomingJob::new(
                    joint_index,
                    motor_slots,
                    gear_ratio,
                    strategy,
                    current_limit_a,
                    speed_rad_s,
                    margin_deg,
                ));
                let _ = self.event_tx.send(UiEvent::HomingProgress {
                    joint_index,
                    phase: format!("{start_label} (I_lim {current_limit_a:.2} A)"),
                    found_min_deg: None,
                    found_max_deg: None,
                });
            }
            WorkerCommand::AbortJointHoming {
                joint_index,
                motor_slots,
                ..
            } => {
                self.active_homing = None;
                for &slot in &motor_slots {
                    if slot < self.sim_motor_target_vel.len() {
                        self.sim_motor_target_vel[slot] = 0.0;
                        self.sim_motor_open_loop[slot] = false;
                    }
                }
                let _ = self.event_tx.send(UiEvent::HomingComplete {
                    joint_index,
                    success: false,
                    homing_offset_rad: 0.0,
                    min_limit_deg: -180.0,
                    max_limit_deg: 180.0,
                    message: "Auto-homing aborted by user.".to_string(),
                });
            }
            WorkerCommand::SetJointHoming {
                motor_slot,
                homing_offset_rad,
                min_limit_rad,
                max_limit_rad,
                ..
            } => {
                let home_idx = registers::REG_HOMING_OFFSET as usize;
                let min_idx = registers::REG_MIN_POSITION_LIMIT as usize;
                let max_idx = registers::REG_MAX_POSITION_LIMIT as usize;
                if home_idx + 4 <= self.sim_table.len() {
                    self.sim_table[home_idx..home_idx + 4].copy_from_slice(&homing_offset_rad.to_le_bytes());
                }
                if min_idx + 4 <= self.sim_table.len() {
                    self.sim_table[min_idx..min_idx + 4].copy_from_slice(&min_limit_rad.to_le_bytes());
                }
                if max_idx + 4 <= self.sim_table.len() {
                    self.sim_table[max_idx..max_idx + 4].copy_from_slice(&max_limit_rad.to_le_bytes());
                }
                if motor_slot < 4 {
                    let bank_home = registers::REG_MOTOR0_BASE as usize + motor_slot * 0x20 + 0x18;
                    if bank_home + 4 <= self.sim_table.len() {
                        self.sim_table[bank_home..bank_home + 4]
                            .copy_from_slice(&homing_offset_rad.to_le_bytes());
                    }
                }
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &homing_offset_rad.to_le_bytes(),
                    &format!(
                        "SET_HOMING M{motor_slot} off={:.1}° [{:.1}°, {:.1}°]",
                        homing_offset_rad.to_degrees(),
                        min_limit_rad.to_degrees(),
                        max_limit_rad.to_degrees()
                    ),
                );
            }
            WorkerCommand::StartAutoCalibrate { options } => {
                let tx = self.event_tx.clone();
                let addr = registers::REG_PRESENT_BUS_VOLTAGE as usize;
                let vbus = if addr + 4 <= self.sim_table.len() {
                    let v = f32::from_le_bytes([
                        self.sim_table[addr],
                        self.sim_table[addr + 1],
                        self.sim_table[addr + 2],
                        self.sim_table[addr + 3],
                    ]);
                    if v > 0.01 { v } else { 12.0 }
                } else {
                    12.0
                };
                let report = crate::engine::auto_calib::run_simulated_auto_calibrate(
                    options,
                    vbus,
                    0,
                    0,
                    |p| {
                        let _ = tx.send(UiEvent::AutoCalibProgress(p));
                    },
                );
                let _ = self.event_tx.send(UiEvent::AutoCalibFinished(report));
            }
            WorkerCommand::AbortAutoCalibrate { node_id } => {
                self.sim_table[registers::REG_TORQUE_ENABLE as usize] = 0;
                for en in &mut self.sim_motor_enabled {
                    *en = false;
                }
                let mut sm = crate::engine::auto_calib::AutoCalibStateMachine::new(
                    crate::engine::auto_calib::AutoCalibOptions {
                        node_id,
                        ..Default::default()
                    },
                );
                let p = sm.abort("Aborted by operator (torque disarmed)");
                let _ = self.event_tx.send(UiEvent::AutoCalibProgress(p));
                let _ = self
                    .event_tx
                    .send(UiEvent::AutoCalibFinished(sm.build_report(0.0, 1, 7, false)));
            }
            WorkerCommand::ReadJointConfig { .. } => {}
            WorkerCommand::Start2DWorkspaceCalib { .. }
            | WorkerCommand::Finish2DFreedrive { .. }
            | WorkerCommand::Abort2DWorkspaceCalib { .. }
            | WorkerCommand::ReadBoundaryLut2D { .. }
            | WorkerCommand::ApplyBoundaryLut2D { .. } => {
                let _ = self.event_tx.send(UiEvent::Error(
                    "2-DOF workspace calibration requires a live hardware connection.".to_string(),
                ));
            }
            WorkerCommand::Shutdown => {}
        }
    }

    fn tick(&mut self, dt_s: f64) {
        use crate::engine::registers;
        if self.active_transport.is_none() {
            return;
        }
        let dt = dt_s.clamp(0.004, 0.05);
        self.elapsed_s += dt;
        self.telemetry_accum_s += dt;
        if self.telemetry_accum_s < 0.016 {
            return;
        }
        let step_dt = self.telemetry_accum_s as f32;
        self.telemetry_accum_s = 0.0;

        let is_armed = self.sim_table[registers::REG_TORQUE_ENABLE as usize] != 0;
        let m_count = self.sim_motor_count.max(1).min(self.sim_motor_pos.len());
        let s_count = self.sim_sensor_count.max(1);
        for slot in 0..m_count {
            let enabled = self.sim_motor_enabled.get(slot).copied().unwrap_or(true);
            if enabled && (is_armed || self.sim_motor_open_loop[slot]) {
                if self.sim_motor_vel_mode[slot] {
                    let alpha = (step_dt * 10.0).min(1.0);
                    self.sim_motor_vel[slot] +=
                        (self.sim_motor_target_vel[slot] - self.sim_motor_vel[slot]) * alpha;
                    self.sim_motor_pos[slot] += self.sim_motor_vel[slot] * step_dt;
                    self.sim_motor_target_pos[slot] = self.sim_motor_pos[slot];
                } else {
                    let pos_diff = self.sim_motor_target_pos[slot] - self.sim_motor_pos[slot];
                    let desired_vel = (pos_diff * 10.0).clamp(-150.0, 150.0);
                    let alpha = (step_dt * 14.0).min(1.0);
                    self.sim_motor_vel[slot] += (desired_vel - self.sim_motor_vel[slot]) * alpha;
                    self.sim_motor_pos[slot] += self.sim_motor_vel[slot] * step_dt;
                }
            } else {
                self.sim_motor_vel[slot] *= 0.92;
                if self.sim_motor_vel[slot].abs() < 0.01 {
                    self.sim_motor_vel[slot] = 0.0;
                }
                self.sim_motor_pos[slot] += self.sim_motor_vel[slot] * step_dt;
            }
        }

        // Step active auto-homing sequence if running
        if let Some(mut job) = self.active_homing.take() {
            if let Some((offset_rad, min_deg, max_deg, msg)) = job.step_sim(
                step_dt,
                &mut self.sim_motor_pos,
                &mut self.sim_motor_vel,
                &mut self.sim_motor_target_pos,
                &mut self.sim_motor_target_vel,
                &mut self.sim_motor_vel_mode,
                &self.event_tx,
            ) {
                let home_idx = registers::REG_HOMING_OFFSET as usize;
                let min_idx = registers::REG_MIN_POSITION_LIMIT as usize;
                let max_idx = registers::REG_MAX_POSITION_LIMIT as usize;
                if home_idx + 4 <= self.sim_table.len() {
                    self.sim_table[home_idx..home_idx + 4].copy_from_slice(&offset_rad.to_le_bytes());
                }
                if min_idx + 4 <= self.sim_table.len() {
                    self.sim_table[min_idx..min_idx + 4].copy_from_slice(&min_deg.to_radians().to_le_bytes());
                }
                if max_idx + 4 <= self.sim_table.len() {
                    self.sim_table[max_idx..max_idx + 4].copy_from_slice(&max_deg.to_radians().to_le_bytes());
                }
                let _ = self.event_tx.send(UiEvent::HomingComplete {
                    joint_index: job.joint_index,
                    success: true,
                    homing_offset_rad: offset_rad,
                    min_limit_deg: min_deg,
                    max_limit_deg: max_deg,
                    message: msg,
                });
            } else {
                self.active_homing = Some(job);
            }
        }

        let active = self.sim_active_slot.min(m_count - 1);
        self.sim_pos = self.sim_motor_pos[active];
        self.sim_vel = self.sim_motor_vel[active];
        self.sim_target_pos = self.sim_motor_target_pos[active];
        self.sim_target_vel = self.sim_motor_target_vel[active];

        let pos_idx = registers::REG_PRESENT_POSITION as usize;
        let vel_idx = registers::REG_PRESENT_VELOCITY as usize;
        let cur_idx = registers::REG_PRESENT_CURRENT as usize;
        let iq_idx = registers::REG_FOC_IQ_MEASURED as usize;
        let id_idx = registers::REG_FOC_ID_MEASURED as usize;

        self.sim_table[pos_idx..pos_idx + 4].copy_from_slice(&self.sim_pos.to_le_bytes());
        self.sim_table[vel_idx..vel_idx + 4].copy_from_slice(&self.sim_vel.to_le_bytes());

        let iq = if is_armed {
            (self.sim_vel * 0.025 + (self.sim_target_vel - self.sim_vel) * 0.04).clamp(-3.0, 3.0)
        } else {
            0.0
        };
        let id: f32 = if is_armed { 0.02 } else { 0.0 };
        self.sim_table[cur_idx..cur_idx + 4].copy_from_slice(&iq.to_le_bytes());
        self.sim_table[iq_idx..iq_idx + 4].copy_from_slice(&iq.to_le_bytes());
        self.sim_table[id_idx..id_idx + 4].copy_from_slice(&id.to_le_bytes());

        let theta_e = self.sim_pos * 7.0;
        let v_mod = if is_armed {
            (0.15 + (self.sim_vel.abs() / 80.0)).min(0.85)
        } else {
            0.0
        };
        let phase_u = v_mod * theta_e.cos() * 12.0;
        let phase_v = v_mod * (theta_e - 2.09439).cos() * 12.0;
        let phase_w = v_mod * (theta_e + 2.09439).cos() * 12.0;

        let mut dyn_motor_positions = Vec::with_capacity(m_count);
        let mut dyn_motor_velocities = Vec::with_capacity(m_count);
        let mut dyn_motor_iq = Vec::with_capacity(m_count);
        let mut dyn_motor_id = Vec::with_capacity(m_count);
        for slot in 0..m_count {
            let p = self.sim_motor_pos[slot];
            let v = self.sim_motor_vel[slot];
            let en = self.sim_motor_enabled.get(slot).copied().unwrap_or(true);
            let miq = if en && (is_armed || self.sim_motor_open_loop[slot]) {
                (v * 0.025 + (self.sim_motor_target_vel[slot] - v) * 0.04).clamp(-3.0, 3.0)
            } else {
                0.0
            };
            dyn_motor_positions.push(p);
            dyn_motor_velocities.push(v);
            dyn_motor_iq.push(miq);
            dyn_motor_id.push(if en && is_armed { 0.02 } else { 0.0 });
        }

        let mut dyn_sensor_angles = Vec::with_capacity(s_count);
        let mut dyn_sensor_mag_fields = Vec::with_capacity(s_count);
        let mut dyn_sensor_crc_errors = Vec::with_capacity(s_count);
        for s in 0..s_count {
            let angle = if s < m_count {
                self.sim_motor_pos[s]
            } else {
                // External output sensor tracks corresponding motor through a gentle geared compliance
                let parent_m = (s - m_count) % m_count;
                let deflection = ((self.elapsed_s * 1.8) as f32).sin() * 0.012 * self.sim_motor_vel[parent_m].clamp(-3.0, 3.0);
                self.sim_motor_pos[parent_m] / 3.0 + deflection
            };
            dyn_sensor_angles.push(angle);
            dyn_sensor_mag_fields.push(43.5 - (s as f32 * 1.4).rem_euclid(7.0));
            dyn_sensor_crc_errors.push(0);
        }

        let mut sensor_angles = [0.0f32; 4];
        let mut sensor_mag_fields = [42.0f32; 4];
        let mut motor_positions = [0.0f32; 4];
        let mut motor_velocities = [0.0f32; 4];
        for i in 0..4 {
            if let Some(&v) = dyn_sensor_angles.get(i) {
                sensor_angles[i] = v;
            }
            if let Some(&v) = dyn_sensor_mag_fields.get(i) {
                sensor_mag_fields[i] = v;
            }
            if let Some(&v) = dyn_motor_positions.get(i) {
                motor_positions[i] = v;
            }
            if let Some(&v) = dyn_motor_velocities.get(i) {
                motor_velocities[i] = v;
            }
        }

        let bus_voltage = 12.35_f32;
        let bus_current = (iq.abs() * 0.85).max(0.05);
        let bus_power = bus_voltage * bus_current;
        let temp_mosfet = 34.5 + iq.abs() * 2.2;
        let temp_mcu = 33.0 + iq.abs() * 0.8;
        let temp_motor = 36.2 + iq.abs() * 2.8;

        // Mirror live diagnostic & power registers into sim_table for Control Table + Board Health
        let vbus_idx = registers::REG_PRESENT_BUS_VOLTAGE as usize;
        let ibus_idx = registers::REG_PRESENT_BUS_CURRENT as usize;
        let pbus_idx = registers::REG_PRESENT_BUS_POWER as usize;
        let tmos_idx = registers::REG_PRESENT_TEMPERATURE as usize;
        let tmcu_idx = registers::REG_PRESENT_TEMP_MCU as usize;
        let tmot_idx = registers::REG_PRESENT_TEMP_MOTOR as usize;
        self.sim_table[vbus_idx..vbus_idx + 4].copy_from_slice(&bus_voltage.to_le_bytes());
        self.sim_table[ibus_idx..ibus_idx + 4].copy_from_slice(&bus_current.to_le_bytes());
        self.sim_table[pbus_idx..pbus_idx + 4].copy_from_slice(&bus_power.to_le_bytes());
        self.sim_table[tmos_idx..tmos_idx + 2]
            .copy_from_slice(&(temp_mosfet.round() as u16).to_le_bytes());
        self.sim_table[tmcu_idx..tmcu_idx + 4].copy_from_slice(&temp_mcu.to_le_bytes());
        self.sim_table[tmot_idx..tmot_idx + 4].copy_from_slice(&temp_motor.to_le_bytes());
        let wd_timeout = u16::from_le_bytes([
            self.sim_table[registers::REG_WATCHDOG_TIMEOUT_MS as usize],
            self.sim_table[registers::REG_WATCHDOG_TIMEOUT_MS as usize + 1],
        ]);
        let wd_left_idx = registers::REG_WATCHDOG_TIME_LEFT_MS as usize;
        self.sim_table[wd_left_idx..wd_left_idx + 2].copy_from_slice(&wd_timeout.to_le_bytes());

        let goal_current_raw = f32::from_le_bytes([
            self.sim_table[registers::REG_GOAL_CURRENT as usize],
            self.sim_table[registers::REG_GOAL_CURRENT as usize + 1],
            self.sim_table[registers::REG_GOAL_CURRENT as usize + 2],
            self.sim_table[registers::REG_GOAL_CURRENT as usize + 3],
        ]);

        let sample = TelemetryData {
            timestamp_s: self.elapsed_s,
            node_id: 1,
            present_position: self.sim_pos,
            goal_position: self.sim_target_pos,
            present_velocity: self.sim_vel,
            goal_velocity: self.sim_target_vel,
            present_current: iq,
            goal_current: goal_current_raw,
            foc_iq: iq,
            foc_id: id,
            phase_u,
            phase_v,
            phase_w,
            bus_voltage,
            bus_current,
            temp_mosfet,
            temp_mcu,
            mag_field_magnitude: 42.5,
            mag_xyz: None,
            mag_status_flags: 0x01,
            sensor_crc_errors: 0,
            sensor_angles,
            sensor_mag_fields,
            motor_positions,
            motor_velocities,
            dyn_sensor_angles,
            dyn_sensor_mag_fields,
            dyn_sensor_mag_xyz: Vec::new(),
            dyn_sensor_bus_addrs: Vec::new(),
            dyn_sensor_types: Vec::new(),
            sensor_bus_freq_hz: None,
            scanned_sensor_addrs: None,
            scanned_sensor_health: None,
            dyn_sensor_crc_errors,
            dyn_motor_positions,
            dyn_motor_velocities,
            dyn_motor_iq,
            dyn_motor_id,
            active_motor_count: m_count,
            active_sensor_count: s_count,
        };
        let _ = self.event_tx.send(UiEvent::Telemetry(sample));
    }
}

#[cfg(not(target_arch = "wasm32"))]
struct WorkerState {
    event_tx: Sender<UiEvent>,
    start_time: Instant,
    active_transport: Option<TransportConfig>,
    client: Option<ControlTableClient<HardwareTransport>>,
    sim_table: [u8; registers::CONTROL_TABLE_SIZE],
    sim_sensor_masks: [u16; 4],
    sim_pos: f32,
    consecutive_read_errors: u8,
    last_mag_poll_s: f64,
    cached_slot_mags: [(Option<[f32; 3]>, f32); 4],
    cached_slot_addrs: [u8; 4],
    cached_slot_types: [u8; 4],
    cached_sensor_bus_freq_hz: Option<u32>,
    cached_bus_voltage_v: Option<f32>,
    cached_scan_addrs: Option<Vec<u8>>,
    cached_scan_health: Option<Vec<(u8, u8)>>,
    cached_mag_node: u8,
    sim_vel: f32,
    sim_target_pos: f32,
    sim_target_vel: f32,
    sim_velocity_mode: bool,
    sim_motor_pos: Vec<f32>,
    sim_motor_vel: Vec<f32>,
    sim_motor_target_pos: Vec<f32>,
    sim_motor_target_vel: Vec<f32>,
    sim_motor_vel_mode: Vec<bool>,
    sim_motor_open_loop: Vec<bool>,
    sim_motor_enabled: Vec<bool>,
    sim_motor_count: usize,
    sim_sensor_count: usize,
    sim_active_slot: usize,
    #[allow(dead_code)]
    sim_sensor_map: [u8; 4],
    active_homing: Option<ActiveHomingJob>,
    calib_2d_poll_node: Option<u8>,
    armed_nodes: std::collections::BTreeSet<u8>,
    flash_in_progress: bool,
    known_bridge_nodes: Vec<u8>,
    last_calib_2d_poll_s: f64,
    calib_2d_last_ray_progress: u8,
    calib_2d_live_center_loaded: bool,
    calib_2d_live_center_rad: [f32; 2],
    calib_2d_live_margin_rad: f32,
    calib_2d_live_radii_rad: [f32; 16],
}

#[cfg(not(target_arch = "wasm32"))]
impl WorkerState {
    fn new(event_tx: Sender<UiEvent>) -> Self {
        let mut sim_table = [0u8; registers::CONTROL_TABLE_SIZE];
        sim_table[registers::REG_MODEL_NUMBER as usize] = 0x01;
        sim_table[registers::REG_MODEL_NUMBER as usize + 1] = 0x00;
        sim_table[registers::REG_FIRMWARE_VERSION as usize] = 0x01;
        sim_table[registers::REG_PROTOCOL_VERSION as usize] = 0x02;
        sim_table[registers::REG_BOARD_NODE_ID as usize] = 1;
        sim_table[registers::REG_MOTOR0_POLE_PAIRS as usize] = 7;

        sim_table[registers::REG_CURRENT_LIMIT as usize..registers::REG_CURRENT_LIMIT as usize + 4]
            .copy_from_slice(&2.0f32.to_le_bytes());
        sim_table[registers::REG_VELOCITY_LIMIT as usize..registers::REG_VELOCITY_LIMIT as usize + 4]
            .copy_from_slice(&200.0f32.to_le_bytes());
        sim_table[registers::REG_VOLTAGE_LIMIT as usize..registers::REG_VOLTAGE_LIMIT as usize + 4]
            .copy_from_slice(&12.0f32.to_le_bytes());
        sim_table[registers::REG_TEMPERATURE_LIMIT as usize..registers::REG_TEMPERATURE_LIMIT as usize + 4]
            .copy_from_slice(&85.0f32.to_le_bytes());
        sim_table[registers::REG_TEMP_LIMIT_MCU as usize..registers::REG_TEMP_LIMIT_MCU as usize + 4]
            .copy_from_slice(&90.0f32.to_le_bytes());
        sim_table[registers::REG_TEMP_LIMIT_MOTOR as usize..registers::REG_TEMP_LIMIT_MOTOR as usize + 4]
            .copy_from_slice(&100.0f32.to_le_bytes());
        sim_table[registers::REG_MIN_BUS_VOLTAGE as usize..registers::REG_MIN_BUS_VOLTAGE as usize + 4]
            .copy_from_slice(&8.0f32.to_le_bytes());
        sim_table[registers::REG_MAX_BUS_VOLTAGE as usize..registers::REG_MAX_BUS_VOLTAGE as usize + 4]
            .copy_from_slice(&28.0f32.to_le_bytes());
        sim_table[registers::REG_PROFILE_VELOCITY as usize..registers::REG_PROFILE_VELOCITY as usize + 4]
            .copy_from_slice(&60.0f32.to_le_bytes());
        sim_table[registers::REG_PROFILE_ACCELERATION as usize..registers::REG_PROFILE_ACCELERATION as usize + 4]
            .copy_from_slice(&100.0f32.to_le_bytes());
        sim_table[registers::REG_IN_POSITION_BAND as usize..registers::REG_IN_POSITION_BAND as usize + 4]
            .copy_from_slice(&0.02f32.to_le_bytes());
        sim_table[registers::REG_POSITION_DEADBAND as usize..registers::REG_POSITION_DEADBAND as usize + 4]
            .copy_from_slice(&0.005f32.to_le_bytes());
        sim_table[registers::REG_SENSOR_BUS_FREQ_HZ as usize..registers::REG_SENSOR_BUS_FREQ_HZ as usize + 4]
            .copy_from_slice(&1_000_000u32.to_le_bytes());
        sim_table[registers::REG_SENSOR_AVERAGING as usize] = 1;
        sim_table[registers::REG_SENSOR_CRC_ENABLE as usize] = 1;
        sim_table[registers::REG_POS_P_GAIN as usize..registers::REG_POS_P_GAIN as usize + 4]
            .copy_from_slice(&25.0f32.to_le_bytes());
        sim_table[registers::REG_POS_D_GAIN as usize..registers::REG_POS_D_GAIN as usize + 4]
            .copy_from_slice(&0.05f32.to_le_bytes());
        sim_table[registers::REG_VEL_P_GAIN as usize..registers::REG_VEL_P_GAIN as usize + 4]
            .copy_from_slice(&0.25f32.to_le_bytes());
        sim_table[registers::REG_VEL_I_GAIN as usize..registers::REG_VEL_I_GAIN as usize + 4]
            .copy_from_slice(&3.5f32.to_le_bytes());
        sim_table[registers::REG_OPERATING_MODE as usize] = OperatingMode::Position as u8;
        sim_table[registers::REG_MOTOR0_TYPE as usize] = registers::MotorType::Bldc as u8;
        sim_table[registers::REG_LOOP_TIME_US as usize..registers::REG_LOOP_TIME_US as usize + 2]
            .copy_from_slice(&38u16.to_le_bytes());
        sim_table[registers::REG_MAX_LOOP_JITTER_US as usize..registers::REG_MAX_LOOP_JITTER_US as usize + 2]
            .copy_from_slice(&6u16.to_le_bytes());
        sim_table[registers::REG_CPU_LOAD_PCT as usize] = 24;
        sim_table[registers::REG_HARDWARE_CAPABILITIES as usize..registers::REG_HARDWARE_CAPABILITIES as usize + 4]
            .copy_from_slice(
                &(registers::CAP_CURRENT_SENSE
                    | registers::CAP_DUAL_ENCODER
                    | registers::CAP_TEMPERATURE
                    | registers::CAP_MAGNETIC_DIAGNOSTICS
                    | registers::CAP_POWER_TELEMETRY
                    | registers::CAP_WATCHDOG
                    | registers::CAP_RTOS_PROFILING
                    | registers::CAP_BRAKE_CHOPPER)
                    .to_le_bytes(),
            );

        Self {
            event_tx,
            start_time: Instant::now(),
            active_transport: None,
            client: None,
            sim_table,
            sim_sensor_masks: [0x7FFF; 4],
            sim_pos: 0.0,
            consecutive_read_errors: 0,
            last_mag_poll_s: -1.0,
            cached_slot_mags: [(None, 0.0); 4],
            cached_slot_addrs: [0; 4],
            cached_slot_types: [0; 4],
            cached_sensor_bus_freq_hz: None,
            cached_bus_voltage_v: None,
            cached_scan_addrs: None,
            cached_scan_health: None,
            cached_mag_node: 0,
            sim_vel: 0.0,
            sim_target_pos: 0.0,
            sim_target_vel: 0.0,
            sim_velocity_mode: false,
            sim_motor_pos: vec![0.0, 0.42, -0.35, 0.90, 0.15, -0.25, 0.60, -0.50],
            sim_motor_vel: vec![0.0; 8],
            sim_motor_target_pos: vec![0.0, 0.42, -0.35, 0.90, 0.15, -0.25, 0.60, -0.50],
            sim_motor_target_vel: vec![0.0; 8],
            sim_motor_vel_mode: vec![true; 8],
            sim_motor_open_loop: vec![false; 8],
            sim_motor_enabled: vec![true; 8],
            sim_motor_count: 1,
            sim_sensor_count: 1,
            sim_active_slot: 0,
            sim_sensor_map: [0, 1, 2, 3],
            active_homing: None,
            calib_2d_poll_node: None,
            armed_nodes: std::collections::BTreeSet::new(),
            flash_in_progress: false,
            known_bridge_nodes: Vec::new(),
            last_calib_2d_poll_s: -1.0,
            calib_2d_last_ray_progress: 0,
            calib_2d_live_center_loaded: false,
            calib_2d_live_center_rad: [0.0; 2],
            calib_2d_live_margin_rad: 0.0,
            calib_2d_live_radii_rad: [0.0; 16],
        }
    }

    fn ensure_sim_capacity(&mut self, motor_count: usize, sensor_count: usize) {
        let m = motor_count.clamp(1, 16);
        let s = sensor_count.clamp(1, 16);
        self.sim_motor_count = m;
        self.sim_sensor_count = s;
        while self.sim_motor_pos.len() < m {
            let idx = self.sim_motor_pos.len();
            let seed = ((idx as f32) * 0.37).sin() * 0.6;
            self.sim_motor_pos.push(seed);
            self.sim_motor_vel.push(0.0);
            self.sim_motor_target_pos.push(seed);
            self.sim_motor_target_vel.push(0.0);
            self.sim_motor_vel_mode.push(true);
            self.sim_motor_open_loop.push(false);
            self.sim_motor_enabled.push(true);
        }
        if self.sim_active_slot >= m {
            self.sim_active_slot = 0;
        }
    }

    fn run(&mut self, command_rx: Receiver<WorkerCommand>) {
        let mut last_telemetry_poll = Instant::now();
        let telemetry_interval = std::time::Duration::from_millis(50);
        let mut last_bridge_scan = Instant::now();
        let bridge_scan_interval = std::time::Duration::from_secs(3);

        loop {
            if self.active_transport.is_some() {
                while let Ok(cmd) = command_rx.try_recv() {
                    if matches!(cmd, WorkerCommand::Shutdown) {
                        return;
                    }
                    self.handle_command(cmd);
                }
            } else {
                match command_rx.recv_timeout(std::time::Duration::from_millis(50)) {
                    Ok(cmd) => {
                        if matches!(cmd, WorkerCommand::Shutdown) {
                            return;
                        }
                        self.handle_command(cmd);
                    }
                    Err(mpsc::RecvTimeoutError::Timeout) => {}
                    Err(mpsc::RecvTimeoutError::Disconnected) => return,
                }
            }

            if self.active_transport.is_some() && last_telemetry_poll.elapsed() >= telemetry_interval {
                last_telemetry_poll = Instant::now();
                self.tick_telemetry();
            }

            if self.client.is_some() && last_bridge_scan.elapsed() >= bridge_scan_interval {
                last_bridge_scan = Instant::now();
                self.auto_scan_bridge_nodes();
            }

            std::thread::sleep(std::time::Duration::from_millis(2));
        }
    }

    fn open_hardware_transport(cfg: &TransportConfig) -> Result<Option<ControlTableClient<HardwareTransport>>, String> {
        match cfg {
            TransportConfig::Simulated { .. } | TransportConfig::ProbeRs { .. } => Ok(None),
            #[cfg(not(target_arch = "wasm32"))]
            TransportConfig::Passthrough { endpoint, bus_id, address } => {
                let t = PassthroughTransport::open(endpoint, *bus_id, *address)?;
                Ok(Some(ControlTableClient::new(*address, HardwareTransport::Passthrough(t))))
            }
            #[cfg(target_os = "linux")]
            TransportConfig::Serial { port, baud } => {
                let t = LinuxSerialTransport::open(port, *baud)?;
                Ok(Some(ControlTableClient::new(1, HardwareTransport::Serial(t))))
            }
            #[cfg(target_os = "linux")]
            TransportConfig::I2c { bus, address } => {
                let t = LinuxI2cTransport::open(bus, *address)?;
                Ok(Some(ControlTableClient::new(*address, HardwareTransport::I2c(t))))
            }
            #[cfg(target_os = "linux")]
            TransportConfig::I3c { bus, address } => {
                let t = LinuxI3cTransport::open(bus, *address)?;
                Ok(Some(ControlTableClient::new(*address, HardwareTransport::I3c(t))))
            }
            #[cfg(target_os = "linux")]
            TransportConfig::UartMultibus { port, baud } => {
                let t = LinuxUartMultibusTransport::open(port, *baud)?;
                Ok(Some(ControlTableClient::new(1, HardwareTransport::UartMultibus(t))))
            }
            #[cfg(target_os = "linux")]
            TransportConfig::Can { interface, bitrate: _ } => {
                let t = LinuxSocketCanTransport::open(interface)?;
                Ok(Some(ControlTableClient::new(1, HardwareTransport::Can(t))))
            }
            #[cfg(not(target_os = "linux"))]
            _ => Err("Physical bus adapters are currently implemented for Linux hosts; use Simulated or probe-rs".to_string()),
        }
    }

    fn handle_command(&mut self, cmd: WorkerCommand) {
        match cmd {
            WorkerCommand::Connect(transport) => {
                let info = match &transport {
                    TransportConfig::Serial { port, baud } => format!("Serial: {port} @ {baud} bps"),
                    TransportConfig::UartMultibus { port, baud } => format!("UART Multibus: {port} @ {baud} bps"),
                    TransportConfig::Passthrough { endpoint, bus_id, address } => {
                        format!("Passthrough: {endpoint} (bus {bus_id}, addr 0x{address:02X})")
                    }
                    TransportConfig::I2c { bus, address } => format!("I2C: {bus} addr 0x{address:02X}"),
                    TransportConfig::I3c { bus, address } => format!("I3C: {bus} addr 0x{address:02X}"),
                    TransportConfig::Can { interface, bitrate } => format!("CAN: {interface} @ {bitrate} bps"),
                    TransportConfig::ProbeRs { chip, probe_selector } => {
                        let sel = probe_selector.as_deref().unwrap_or("auto");
                        format!("probe-rs SWD: {chip} ({sel})")
                    }
                    TransportConfig::Simulated { node_id } => format!("Simulation: Virtual Actuator #{node_id}"),
                };

                if let TransportConfig::ProbeRs { chip, probe_selector } = &transport {
                    let mut args = vec!["info".to_string(), "--chip".to_string(), chip.clone()];
                    if let Some(sel) = probe_selector {
                        args.push("--probe".to_string());
                        args.push(sel.clone());
                    }
                    let (tx, rx) = mpsc::channel();
                    bareboot_engine::run_probe_command(args, tx);
                    while let Ok(ev) = rx.recv_timeout(std::time::Duration::from_secs(3)) {
                        match ev {
                            bareboot_engine::UiEvent::Log { line } => {
                                let _ = self.event_tx.send(UiEvent::Log(line));
                            }
                            bareboot_engine::UiEvent::Error { message } => {
                                let _ = self.event_tx.send(UiEvent::Error(message));
                            }
                            _ => {}
                        }
                    }
                }

                match Self::open_hardware_transport(&transport) {
                    Ok(client) => {
                        self.client = client;
                        self.active_transport = Some(transport);
                        let _ = self.event_tx.send(UiEvent::Connected { info });
                        let masks = read_slot_supported_masks(&mut self.client, &self.sim_sensor_masks, 1);
                        let _ = self.event_tx.send(UiEvent::SensorSlotMasks { node_id: 1, masks });
                        let _ = self.event_tx.send(UiEvent::Status("Link established".to_string()));
                        self.scan_nodes();
                    }
                    Err(err) => {
                        self.client = None;
                        self.active_transport = None;
                        let _ = self.event_tx.send(UiEvent::Error(err.clone()));
                        let _ = self.event_tx.send(UiEvent::Status(format!("Connect failed: {err}")));
                        let _ = self.event_tx.send(UiEvent::Disconnected);
                    }
                }
            }
            WorkerCommand::Disconnect => {
                self.client = None;
                self.active_transport = None;
                self.armed_nodes.clear();
                self.known_bridge_nodes.clear();
                self.flash_in_progress = false;
                let _ = self.event_tx.send(UiEvent::Disconnected);
                let _ = self.event_tx.send(UiEvent::Status("Disconnected".to_string()));
            }
            WorkerCommand::SetActiveNode { node_id } => {
                let mut should_read_joint_cfg = false;
                if let Some(client) = &mut self.client {
                    client.set_node(node_id);
                    #[cfg(not(target_arch = "wasm32"))]
                    if let HardwareTransport::Passthrough(pt) = client.transport_mut() {
                        pt.set_default_addr(node_id);
                    }
                    should_read_joint_cfg = is_multibus_transport(client.transport_mut());
                }
                if should_read_joint_cfg {
                    self.read_joint_config(node_id);
                }
            }
            WorkerCommand::SetBoardName {
                node_id,
                name,
                save_to_flash,
            } => {
                let mut buf = [0u8; 16];
                let bytes = name.as_bytes();
                let n = bytes.len().min(15);
                buf[..n].copy_from_slice(&bytes[..n]);
                if let Some(client) = &mut self.client {
                    let use_mb = matches!(
                        client.transport_mut(),
                        HardwareTransport::Passthrough(_)
                            | HardwareTransport::I2c(_)
                            | HardwareTransport::I3c(_)
                    );
                    let addr = if use_mb {
                        registers::MB_BOARD_NAME
                    } else {
                        registers::REG_BOARD_NAME
                    };
                    match client.transport_mut().write(node_id, addr, &buf) {
                        Ok(()) => {
                            let save_err = if save_to_flash {
                                let save_reg = if use_mb {
                                    registers::MB_SAVE_CONFIG
                                } else {
                                    registers::REG_SAVE_CONFIG_CMD
                                };
                                client
                                    .transport_mut()
                                    .write(node_id, save_reg, &[registers::CMD_SAVE_CONFIG])
                                    .err()
                            } else {
                                None
                            };
                            if let Some(e) = save_err {
                                let _ = self.event_tx.send(UiEvent::Error(format!(
                                    "Renamed 0x{node_id:02X} in RAM, but SaveConfig failed: {e}"
                                )));
                            } else {
                                let _ = self.event_tx.send(UiEvent::Status(format!(
                                    "Renamed 0x{node_id:02X} to '{}'",
                                    name.trim()
                                )));
                            }
                            let _ = self.event_tx.send(UiEvent::BoardNameUpdated {
                                node_id,
                                board_name: name.trim().to_string(),
                            });
                        }
                        Err(e) => {
                            let _ = self
                                .event_tx
                                .send(UiEvent::Error(format!("Rename failed: {e}")));
                        }
                    }
                }
            }
            #[cfg(not(target_arch = "wasm32"))]
            WorkerCommand::WithLiveSession { op } => {
                if let Some(cb) = op.0.lock().ok().and_then(|mut g| g.take()) {
                    cb(
                        &mut self.client,
                        &mut self.sim_table,
                        &mut self.sim_sensor_masks,
                        self.active_transport.as_ref(),
                    );
                }
            }
            WorkerCommand::ScanNodes => {
                self.scan_nodes();
            }
            WorkerCommand::ReadRegister { node_id, address, len } => {
                if let Some(client) = &mut self.client {
                    let mut buf = vec![0u8; len];
                    match client.transport_mut().read(node_id, address, &mut buf) {
                        Ok(()) => {
                            self.record_sniffer(
                                PacketDirection::NodeToHost,
                                SnifferProtocol::MultiBus,
                                &buf,
                                &format!("READ node={node_id} addr=0x{address:04X} len={len}"),
                            );
                            let _ = self.event_tx.send(UiEvent::RegisterValue { node_id, address, data: buf });
                        }
                        Err(e) => {
                            let _ = self.event_tx.send(UiEvent::Error(format!("ReadRegister 0x{address:04X} failed: {e}")));
                        }
                    }
                } else if matches!(
                    self.active_transport.as_ref(),
                    Some(TransportConfig::Simulated { .. })
                ) {
                    let addr = address as usize;
                    if addr + len <= self.sim_table.len() {
                        let data = self.sim_table[addr..addr + len].to_vec();
                        let _ = self.event_tx.send(UiEvent::RegisterValue { node_id, address, data });
                    } else {
                        let _ = self.event_tx.send(UiEvent::Error(format!(
                            "ReadRegister 0x{address:04X} (len {len}) out of simulated table range ({} bytes)",
                            self.sim_table.len()
                        )));
                    }
                } else {
                    let _ = self.event_tx.send(UiEvent::Error(format!(
                        "ReadRegister 0x{address:04X} failed: not connected to an active transport"
                    )));
                }
            }
            WorkerCommand::WriteRegister { node_id, address, data } => {
                if let Some(client) = &mut self.client {
                    let write_res = client.transport_mut().write(node_id, address, &data);
                    let updated_board_name = if write_res.is_ok() {
                        let use_mb = is_multibus_transport(client.transport_mut());
                        let is_enable_reg = if use_mb {
                            address == registers::MB_ENABLE || address == registers::MB_ENABLE_ALL
                        } else {
                            address == registers::REG_TORQUE_ENABLE
                        };
                        if is_enable_reg {
                            if data.first().copied().unwrap_or(0) != 0 {
                                self.armed_nodes.insert(node_id);
                            } else {
                                self.armed_nodes.remove(&node_id);
                            }
                        }
                        let (base, span) = if use_mb {
                            (registers::MB_BOARD_NAME, 16u16)
                        } else {
                            (registers::REG_BOARD_NAME, 15u16)
                        };
                        let write_end = address.saturating_add(data.len() as u16);
                        if address < base + span && write_end > base {
                            let mut full_buf = vec![0u8; span as usize];
                            if client
                                .transport_mut()
                                .read(node_id, base, &mut full_buf)
                                .is_ok()
                            {
                                registers::decode_ascii_board_name(&full_buf)
                            } else if address == base {
                                registers::decode_ascii_board_name(&data)
                            } else {
                                None
                            }
                        } else {
                            None
                        }
                    } else {
                        None
                    };
                    match write_res {
                        Ok(()) => {
                            self.record_sniffer(
                                PacketDirection::HostToNode,
                                SnifferProtocol::MultiBus,
                                &data,
                                &format!("WRITE node={node_id} addr=0x{address:04X} len={}", data.len()),
                            );
                            if let Some(board_name) = updated_board_name {
                                let _ = self.event_tx.send(UiEvent::BoardNameUpdated {
                                    node_id,
                                    board_name,
                                });
                            }
                        }
                        Err(e) => {
                            let _ = self.event_tx.send(UiEvent::Error(format!("WriteRegister 0x{address:04X} failed: {e}")));
                        }
                    }
                } else {
                    let addr = address as usize;
                    if addr + data.len() <= self.sim_table.len() {
                        self.sim_table[addr..addr + data.len()].copy_from_slice(&data);
                        if address == registers::REG_GOAL_POSITION && data.len() >= 4 {
                            let mut arr = [0u8; 4];
                            arr.copy_from_slice(&data[..4]);
                            self.sim_target_pos = f32::from_le_bytes(arr);
                        } else if address == registers::REG_GOAL_VELOCITY && data.len() >= 4 {
                            let mut arr = [0u8; 4];
                            arr.copy_from_slice(&data[..4]);
                            self.sim_target_vel = f32::from_le_bytes(arr);
                        }
                        self.record_sniffer(
                            PacketDirection::HostToNode,
                            SnifferProtocol::MultiBus,
                            &data,
                            &format!("WRITE addr=0x{address:04X} len={}", data.len()),
                        );
                    }
                }
            }
            WorkerCommand::ReadControlTable { node_id } => {
                if let Some(client) = &mut self.client {
                    let mut table = vec![0u8; registers::CONTROL_TABLE_SIZE];
                    let mut ok = true;
                    for chunk_start in (0..registers::CONTROL_TABLE_SIZE).step_by(32) {
                        let end = (chunk_start + 32).min(registers::CONTROL_TABLE_SIZE);
                        if let Err(e) = client.transport_mut().read(node_id, chunk_start as u16, &mut table[chunk_start..end]) {
                            let _ = self.event_tx.send(UiEvent::Error(format!("ReadControlTable @ 0x{chunk_start:04X}: {e}")));
                            ok = false;
                            break;
                        }
                    }
                    if ok {
                        let _ = self.event_tx.send(UiEvent::ControlTableData { node_id, table });
                        let masks = read_slot_supported_masks(&mut self.client, &self.sim_sensor_masks, node_id);
                        let _ = self.event_tx.send(UiEvent::SensorSlotMasks { node_id, masks });
                    }
                } else {
                    let _ = self.event_tx.send(UiEvent::ControlTableData {
                        node_id,
                        table: self.sim_table.to_vec(),
                    });
                    let _ = self.event_tx.send(UiEvent::SensorSlotMasks {
                        node_id,
                        masks: self.sim_sensor_masks,
                    });
                }
            }
            WorkerCommand::EmergencyStopAll { node_ids } => {
                self.calib_2d_poll_node = None;
                self.last_calib_2d_poll_s = -1.0;
                self.armed_nodes.clear();
                self.sim_table[registers::REG_TORQUE_ENABLE as usize] = 0;
                self.sim_target_vel = 0.0;
                for v in &mut self.sim_motor_target_vel {
                    *v = 0.0;
                }
                for ol in &mut self.sim_motor_open_loop {
                    *ol = false;
                }
                if let Some(job) = self.active_homing.take() {
                    let _ = self.event_tx.send(UiEvent::HomingComplete {
                        joint_index: job.joint_index,
                        success: false,
                        homing_offset_rad: 0.0,
                        min_limit_deg: -180.0,
                        max_limit_deg: 180.0,
                        message: "Homing aborted by E-STOP.".to_string(),
                    });
                }
                let mut targets: Vec<u8> = Vec::new();
                for nid in node_ids {
                    if !targets.contains(&nid) {
                        targets.push(nid);
                    }
                }
                let mut errors: Vec<String> = Vec::new();
                for nid in &targets {
                    if let Some(client) = &mut self.client {
                        let use_mb = is_multibus_transport(client.transport_mut());
                        if use_mb {
                            let errs = execute_multibus_estop(*nid, |n, addr, data| {
                                client
                                    .transport_mut()
                                    .write(n, addr, data)
                                    .map_err(|e| e.to_string())
                            });
                            for (addr, e) in errs {
                                errors.push(format!("0x{nid:02X}@0x{addr:04X}: {e}"));
                            }
                        } else if let Err(e) = client
                            .transport_mut()
                            .write(*nid, registers::REG_TORQUE_ENABLE, &[0])
                        {
                            errors.push(format!("0x{nid:02X}@REG_TORQUE_ENABLE: {e}"));
                        }
                    }
                    let _ = self.event_tx.send(UiEvent::Calib2DStatus {
                        node_id: *nid,
                        state: 0,
                        progress: 0.0,
                        rays_done: 0,
                        alpha_rad: 0.0,
                        beta_rad: 0.0,
                    });
                }
                let msg = if errors.is_empty() {
                    format!(
                        "E-STOP executed across {} node(s) (all motors disarmed, calib aborted)",
                        targets.len()
                    )
                } else {
                    format!(
                        "E-STOP completed with {} write error(s): {}",
                        errors.len(),
                        errors.join(", ")
                    )
                };
                if errors.is_empty() {
                    let _ = self.event_tx.send(UiEvent::Status(msg.clone()));
                } else {
                    let _ = self.event_tx.send(UiEvent::Error(msg.clone()));
                }
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &[0x00, 0x08, 0x00],
                    &msg,
                );
            }
            WorkerCommand::SetTorqueEnable { node_id, enable } => {
                if !enable {
                    if self.calib_2d_poll_node == Some(node_id) {
                        self.calib_2d_poll_node = None;
                        self.last_calib_2d_poll_s = -1.0;
                    }
                    for ol in &mut self.sim_motor_open_loop {
                        *ol = false;
                    }
                    for v in &mut self.sim_motor_target_vel {
                        *v = 0.0;
                    }
                    self.sim_target_vel = 0.0;
                }
                if let Some(client) = &mut self.client {
                    let use_mb = is_multibus_transport(client.transport_mut());
                    if use_mb && !enable {
                        let errs = execute_multibus_estop(node_id, |n, addr, data| {
                            client
                                .transport_mut()
                                .write(n, addr, data)
                                .map_err(|e| e.to_string())
                        });
                        if let Some((addr, e)) = errs.first() {
                            let _ = self.event_tx.send(UiEvent::Error(format!(
                                "SetTorqueEnable(false) partial error at 0x{addr:04X}: {e}"
                            )));
                        }
                    } else {
                        let addr = if use_mb {
                            registers::MB_ENABLE
                        } else {
                            registers::REG_TORQUE_ENABLE
                        };
                        if let Err(e) = client.transport_mut().write(node_id, addr, &[u8::from(enable)]) {
                            let _ = self.event_tx.send(UiEvent::Error(format!("SetTorqueEnable failed: {e}")));
                            return;
                        }
                    }
                } else {
                    self.sim_table[registers::REG_TORQUE_ENABLE as usize] = u8::from(enable);
                }
                if enable {
                    self.armed_nodes.insert(node_id);
                } else {
                    self.armed_nodes.remove(&node_id);
                }
                if !enable {
                    if let Some(job) = self.active_homing.take() {
                        let _ = self.event_tx.send(UiEvent::HomingComplete {
                            joint_index: job.joint_index,
                            success: false,
                            homing_offset_rad: 0.0,
                            min_limit_deg: -180.0,
                            max_limit_deg: 180.0,
                            message: "Homing aborted (motor disarmed / coasting).".to_string(),
                        });
                    }
                }
                let msg = if enable { "Torque drive armed" } else { "Torque drive coast/disarmed" };
                let _ = self.event_tx.send(UiEvent::Status(msg.to_string()));
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &[0x01, 0x2C, u8::from(enable)],
                    msg,
                );
            }
            WorkerCommand::SetGoalVelocity { node_id, velocity } => {
                if let Some(client) = &mut self.client {
                    let use_mb = is_multibus_transport(client.transport_mut());
                    let res = if use_mb {
                        client
                            .transport_mut()
                            .write(node_id, registers::MB_CONTROL_MODE, &[OperatingMode::Velocity as u8])
                            .and_then(|()| {
                                client.transport_mut().write(node_id, registers::MB_TARGET, &velocity.to_le_bytes())
                            })
                    } else {
                        client.transport_mut().write(node_id, registers::REG_GOAL_VELOCITY, &velocity.to_le_bytes())
                    };
                    if let Err(e) = res {
                        let _ = self.event_tx.send(UiEvent::Error(format!("SetGoalVelocity failed: {e}")));
                        return;
                    }
                } else {
                    self.sim_target_vel = velocity;
                    self.sim_velocity_mode = true;
                    let idx = registers::REG_GOAL_VELOCITY as usize;
                    self.sim_table[idx..idx + 4].copy_from_slice(&velocity.to_le_bytes());
                }
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &velocity.to_le_bytes(),
                    &format!("GOAL_VEL: {velocity:.2} rad/s"),
                );
            }
            WorkerCommand::SetGoalPosition { node_id, position } => {
                if let Some(client) = &mut self.client {
                    let use_mb = is_multibus_transport(client.transport_mut());
                    let res = if use_mb {
                        client
                            .transport_mut()
                            .write(node_id, registers::MB_CONTROL_MODE, &[OperatingMode::Position as u8])
                            .and_then(|()| {
                                client.transport_mut().write(node_id, registers::MB_TARGET, &position.to_le_bytes())
                            })
                    } else {
                        client.transport_mut().write(node_id, registers::REG_GOAL_POSITION, &position.to_le_bytes())
                    };
                    if let Err(e) = res {
                        let _ = self.event_tx.send(UiEvent::Error(format!("SetGoalPosition failed: {e}")));
                        return;
                    }
                } else {
                    self.sim_target_pos = position;
                    self.sim_velocity_mode = false;
                    let idx = registers::REG_GOAL_POSITION as usize;
                    self.sim_table[idx..idx + 4].copy_from_slice(&position.to_le_bytes());
                }
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &position.to_le_bytes(),
                    &format!("GOAL_POS: {position:.3} rad"),
                );
            }
            WorkerCommand::SetGoalCurrent { node_id, current } => {
                if let Some(client) = &mut self.client {
                    let use_mb = is_multibus_transport(client.transport_mut());
                    let (mode_reg, target_reg) = if use_mb {
                        (registers::MB_CONTROL_MODE, registers::MB_TARGET)
                    } else {
                        (registers::REG_OPERATING_MODE, registers::REG_GOAL_CURRENT)
                    };
                    let _ = client.transport_mut().write(
                        node_id,
                        mode_reg,
                        &[OperatingMode::Torque as u8],
                    );
                    if let Err(e) = client.transport_mut().write(
                        node_id,
                        target_reg,
                        &current.to_le_bytes(),
                    ) {
                        let _ = self.event_tx.send(UiEvent::Error(format!("SetGoalCurrent failed: {e}")));
                        return;
                    }
                } else {
                    self.sim_table[registers::REG_OPERATING_MODE as usize] =
                        OperatingMode::Torque as u8;
                    let idx = registers::REG_GOAL_CURRENT as usize;
                    self.sim_table[idx..idx + 4].copy_from_slice(&current.to_le_bytes());
                    self.sim_target_vel = current * 18.0;
                    self.sim_velocity_mode = true;
                }
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &current.to_le_bytes(),
                    &format!("GOAL_CURRENT node={node_id}: {current:+.2} A"),
                );
            }
            WorkerCommand::SetGoalVoltage { node_id, voltage } => {
                if let Some(client) = &mut self.client {
                    let use_mb = is_multibus_transport(client.transport_mut());
                    let res = if use_mb {
                        // MultiBus encodes voltage mode as MB_CONTROL_MODE = 0 (torque)
                        // and MB_TORQUE_MODE = 0 (voltage), NOT OperatingMode::OpenLoopVoltage (5).
                        client
                            .transport_mut()
                            .write(node_id, registers::MB_CONTROL_MODE, &[0x00])
                            .and_then(|()| {
                                client.transport_mut().write(
                                    node_id,
                                    registers::MB_TORQUE_MODE,
                                    &[0x00],
                                )
                            })
                            .and_then(|()| {
                                client.transport_mut().write(
                                    node_id,
                                    registers::MB_TARGET,
                                    &voltage.to_le_bytes(),
                                )
                            })
                    } else {
                        client
                            .transport_mut()
                            .write(
                                node_id,
                                registers::REG_OPERATING_MODE,
                                &[OperatingMode::OpenLoopVoltage as u8],
                            )
                            .and_then(|()| {
                                client.transport_mut().write(
                                    node_id,
                                    registers::REG_GOAL_VOLTAGE,
                                    &voltage.to_le_bytes(),
                                )
                            })
                    };
                    if let Err(e) = res {
                        let _ = self.event_tx.send(UiEvent::Error(format!("SetGoalVoltage failed: {e}")));
                        return;
                    }
                } else {
                    self.sim_table[registers::REG_OPERATING_MODE as usize] =
                        OperatingMode::OpenLoopVoltage as u8;
                    let idx = registers::REG_GOAL_VOLTAGE as usize;
                    self.sim_table[idx..idx + 4].copy_from_slice(&voltage.to_le_bytes());
                    self.sim_target_vel = voltage * 5.0;
                    self.sim_velocity_mode = true;
                }
                self.record_sniffer(
                    PacketDirection::HostToNode,
                    SnifferProtocol::MultiBus,
                    &voltage.to_le_bytes(),
                    &format!("GOAL_VOLTAGE node={node_id}: {voltage:+.2} V"),
                );
            }
            WorkerCommand::TriggerElectricalAlignment { node_id } => {
                let _ = self.event_tx.send(UiEvent::Status("Executing init_foc() electrical alignment...".to_string()));
                let _ = self.event_tx.send(UiEvent::Progress(25));
                if let Some(client) = &mut self.client {
                    let use_mb = is_multibus_transport(client.transport_mut());
                    // SAFETY: NEVER write REG_CMD_RUN_CALIBRATION (0x000C) on MultiBus —
                    // 0x000C collides with MB_ENABLE on MultiBus!
                    let (cmd_reg, zero_reg, dir_reg, pp_reg, pp_len) = if use_mb {
                        (
                            registers::MB_CALIB_COMMAND,
                            registers::MB_ZERO_ELECTRIC_ANGLE,
                            registers::MB_SENSOR_DIRECTION,
                            registers::MB_POLE_PAIRS,
                            1usize,
                        )
                    } else {
                        (
                            registers::REG_CMD_RUN_CALIBRATION,
                            registers::REG_MOTOR0_ZERO_ELECTRIC_ANGLE,
                            registers::REG_MOTOR0_SENSOR_DIRECTION,
                            registers::REG_MOTOR0_POLE_PAIRS,
                            2usize,
                        )
                    };
                    if let Err(e) = client.transport_mut().write(node_id, cmd_reg, &[1]) {
                        let _ = self.event_tx.send(UiEvent::Error(format!("Alignment trigger failed: {e}")));
                        let _ = self.event_tx.send(UiEvent::AlignmentComplete {
                            node_id,
                            success: false,
                            zero_angle: 0.0,
                            direction: 0,
                            measured_pp: 0,
                            message: format!("Alignment trigger failed: {e}"),
                        });
                        return;
                    }
                    std::thread::sleep(std::time::Duration::from_millis(400));
                    let mut zero_buf = [0u8; 4];
                    let mut dir_buf = [0u8; 1];
                    let mut pp_buf = [0u8; 2];
                    let z_ok = client.transport_mut().read(node_id, zero_reg, &mut zero_buf).is_ok();
                    let d_ok = client.transport_mut().read(node_id, dir_reg, &mut dir_buf).is_ok();
                    let p_ok = client.transport_mut().read(node_id, pp_reg, &mut pp_buf[..pp_len]).is_ok();
                    let zero_angle = f32::from_le_bytes(zero_buf);
                    let direction = dir_buf[0] as i8;
                    let measured_pp = if pp_len == 1 { pp_buf[0] } else { u16::from_le_bytes(pp_buf) as u8 };
                    let _ = self.event_tx.send(UiEvent::Progress(100));
                    let ok = z_ok && d_ok && p_ok;
                    let _ = self.event_tx.send(UiEvent::AlignmentComplete {
                        node_id,
                        success: ok,
                        zero_angle,
                        direction,
                        measured_pp,
                        message: if ok {
                            format!("Hardware alignment readback: zero={zero_angle:.4} rad, dir={direction}, PP={measured_pp}.")
                        } else {
                            "Alignment triggered, but readback failed on one or more registers.".to_string()
                        },
                    });
                } else {
                    std::thread::sleep(std::time::Duration::from_millis(150));
                    let _ = self.event_tx.send(UiEvent::Progress(60));
                    std::thread::sleep(std::time::Duration::from_millis(150));
                    let _ = self.event_tx.send(UiEvent::Progress(100));

                    let zero_angle: f32 = 1.2566;
                    let direction = 1i8;
                    let measured_pp = 7u8;

                    let z_idx = registers::REG_MOTOR0_ZERO_ELECTRIC_ANGLE as usize;
                    self.sim_table[z_idx..z_idx + 4].copy_from_slice(&zero_angle.to_le_bytes());
                    self.sim_table[registers::REG_MOTOR0_SENSOR_DIRECTION as usize] = direction as u8;

                    let _ = self.event_tx.send(UiEvent::AlignmentComplete {
                        node_id,
                        success: true,
                        zero_angle,
                        direction,
                        measured_pp,
                        message: "Zero angle discovered and pole pairs verified successfully (PP=7).".to_string(),
                    });
                }
                let _ = self.event_tx.send(UiEvent::Status("Alignment completed".to_string()));
            }
            WorkerCommand::CommitSector15Nvm { node_id } => {
                let _ = self.event_tx.send(UiEvent::Status("Writing non-volatile parameters to Sector 15 flash...".to_string()));
                if let Some(client) = &mut self.client {
                    let save_reg = if is_multibus_transport(client.transport_mut()) {
                        registers::MB_SAVE_CONFIG
                    } else {
                        registers::REG_SAVE_CONFIG_CMD
                    };
                    if let Err(e) = client.transport_mut().write(node_id, save_reg, &[registers::CMD_SAVE_CONFIG]) {
                        let _ = self.event_tx.send(UiEvent::Error(format!("NVM commit failed: {e}")));
                        return;
                    }
                } else {
                    self.sim_table[registers::REG_SAVE_CONFIG_CMD as usize] = registers::CMD_SAVE_CONFIG;
                    std::thread::sleep(std::time::Duration::from_millis(50));
                    self.sim_table[registers::REG_SAVE_CONFIG_CMD as usize] = 0x00;
                }
                let _ = self.event_tx.send(UiEvent::Status("Calibration and settings committed to Sector 15 NVM".to_string()));
            }
            WorkerCommand::RunStepBenchmark { node_id, step_rad } => {
                let _ = self.event_tx.send(UiEvent::Status(format!("Injecting square step command: {step_rad:.2} rad...")));
                if let Some(client) = &mut self.client {
                    let use_mb = is_multibus_transport(client.transport_mut());
                    let (pos_reg, mode_reg, target_reg) = if use_mb {
                        (registers::MB_ANGLE, registers::MB_CONTROL_MODE, registers::MB_TARGET)
                    } else {
                        (registers::REG_PRESENT_POSITION, registers::REG_OPERATING_MODE, registers::REG_GOAL_POSITION)
                    };
                    let mut buf = [0u8; 4];
                    let cur_pos = if client.transport_mut().read(node_id, pos_reg, &mut buf).is_ok() {
                        f32::from_le_bytes(buf)
                    } else {
                        let _ = self.event_tx.send(UiEvent::Error("Step benchmark: failed to read current position".to_string()));
                        return;
                    };
                    if use_mb {
                        let _ = client.transport_mut().write(node_id, mode_reg, &[OperatingMode::Position as u8]);
                    }
                    if let Err(e) = client.transport_mut().write(node_id, target_reg, &(cur_pos + step_rad).to_le_bytes()) {
                        let _ = self.event_tx.send(UiEvent::Error(format!("Step benchmark write failed: {e}")));
                        return;
                    }
                } else {
                    self.sim_target_pos += step_rad;
                    self.sim_velocity_mode = false;
                    let idx = registers::REG_GOAL_POSITION as usize;
                    self.sim_table[idx..idx + 4].copy_from_slice(&self.sim_target_pos.to_le_bytes());
                }

                let _ = self.event_tx.send(UiEvent::StepBenchmarkFinished {
                    rise_time_ms: None,
                    settling_time_ms: None,
                    overshoot_pct: None,
                });
                let _ = self.event_tx.send(UiEvent::Status(format!(
                    "Step +{step_rad:.2} rad sent (metrics not measured — requires live capture)"
                )));
            }
            WorkerCommand::MakeFlash { manifest_path, target_bin, preserve_nvm, chip_name } => {
                self.flash_in_progress = true;
                self.execute_make_flash(&manifest_path, target_bin.as_deref(), preserve_nvm, &chip_name);
                self.flash_in_progress = false;
            }
            WorkerCommand::FlashFirmwareViaBareboot { node_id, firmware_path } => {
                self.flash_in_progress = true;
                self.execute_bareboot_handoff_flash(node_id, &firmware_path);
                self.flash_in_progress = false;
            }
            WorkerCommand::BringupBoard { bsp_name } => {
                self.execute_bringup(&bsp_name);
            }
            WorkerCommand::SendRawFrame { frame } => {
                if let Some(client) = &mut self.client {
                    if let Err(e) = client.transport_mut().send_packet(&frame) {
                        let _ = self.event_tx.send(UiEvent::Error(format!("SendRawFrame failed: {e}")));
                        return;
                    }
                }
                self.record_sniffer(PacketDirection::HostToNode, SnifferProtocol::Katapult, &frame, "RAW_SEND");
            }
            WorkerCommand::ExportLiveSettingsToCfg { node_id, bsp_name: _, cfg_path } => {
                self.export_live_settings_to_cfg(node_id, &cfg_path);
            }
            WorkerCommand::BackupRuntimeProfileIni {
                node_id,
                board_name,
                profile_name,
                ini_path,
            } => {
                match self.read_runtime_profile_to_ini(
                    node_id,
                    &board_name,
                    &profile_name,
                    ini_path.as_deref(),
                ) {
                    Ok((path, _profile)) => {
                        let msg = format!("Backed up runtime INI profile to {path}");
                        let _ = self.event_tx.send(UiEvent::RuntimeProfileBackedUp {
                            path,
                            message: msg.clone(),
                        });
                        let _ = self.event_tx.send(UiEvent::Status(msg));
                    }
                    Err(e) => {
                        let _ = self.event_tx.send(UiEvent::Error(e));
                    }
                }
            }
            WorkerCommand::RestoreRuntimeProfileIni {
                node_id,
                ini_path,
                save_to_flash,
            } => {
                match self.apply_runtime_profile_from_ini(node_id, &ini_path, save_to_flash) {
                    Ok(_profile) => {
                        let msg = format!(
                            "Restored runtime INI profile from {ini_path}{}",
                            if save_to_flash { " and saved to Flash" } else { "" }
                        );
                        let _ = self.event_tx.send(UiEvent::RuntimeProfileRestored {
                            path: ini_path,
                            message: msg.clone(),
                        });
                        let _ = self.event_tx.send(UiEvent::Status(msg));
                    }
                    Err(e) => {
                        let _ = self.event_tx.send(UiEvent::Error(e));
                    }
                }
            }
            WorkerCommand::ScanSensors { node_id } => {
                let masks = read_slot_supported_masks(&mut self.client, &self.sim_sensor_masks, node_id);
                let _ = self.event_tx.send(UiEvent::SensorSlotMasks { node_id, masks });
                match scan_sensors(&mut self.client, &mut self.sim_table, node_id) {
                    Ok(sensors) => {
                        let count = sensors.len();
                        let _ = self.event_tx.send(UiEvent::SensorsDiscovered { node_id, sensors });
                        let _ = self.event_tx.send(UiEvent::Status(format!(
                            "Sensor scan complete: {count} sensor(s) discovered (no auto-assignment)."
                        )));
                    }
                    Err(e) => {
                        let _ = self.event_tx.send(UiEvent::Error(e));
                    }
                }
            }
            WorkerCommand::AssignSensorToMotor {
                node_id,
                motor_slot,
                sensor_type,
                bus_addr_or_cs,
                board_name,
                profile_name,
                ini_path,
                save_to_flash,
            } => {
                match assign_sensor_to_motor(
                    &mut self.client,
                    &mut self.sim_table,
                    &self.sim_sensor_masks,
                    node_id,
                    motor_slot,
                    sensor_type,
                    bus_addr_or_cs,
                    &board_name,
                    &profile_name,
                    ini_path.as_deref(),
                    save_to_flash,
                ) {
                    Ok((path, ty_name)) => {
                        let msg = format!(
                            "Assigned {ty_name} @ 0x{bus_addr_or_cs:02X} to Motor {motor_slot} and updated {path}"
                        );
                        let _ = self.event_tx.send(UiEvent::SensorAssigned {
                            node_id,
                            motor_slot,
                            sensor_type: ty_name,
                            bus_addr_or_cs,
                            ini_path: path,
                            message: msg.clone(),
                        });
                        let _ = self.event_tx.send(UiEvent::Status(msg));
                    }
                    Err(e) => {
                        let _ = self.event_tx.send(UiEvent::Error(e));
                    }
                }
            }
            WorkerCommand::DriveOpenLoop {
                node_id,
                motor_slot,
                voltage,
                velocity_rad_s,
            } => {
                let slot = motor_slot.min(3);
                self.sim_active_slot = slot;
                let active = velocity_rad_s.abs() > 1e-4 && voltage.abs() > 1e-4;
                if let Some(client) = &mut self.client {
                    let use_mb = is_multibus_transport(client.transport_mut());
                    if use_mb {
                        let _ = client.transport_mut().write(node_id, registers::MB_MOTOR_SELECT, &[slot as u8]);
                        if active {
                            let _ = client.transport_mut().write(
                                node_id,
                                registers::MB_CONTROL_MODE,
                                &[registers::OperatingMode::OpenLoopVelocity as u8],
                            );
                            let _ = client.transport_mut().write(
                                node_id,
                                registers::MB_VOLTAGE_LIMIT,
                                &voltage.abs().to_le_bytes(),
                            );
                            let _ = client.transport_mut().write(
                                node_id,
                                registers::MB_TARGET,
                                &velocity_rad_s.to_le_bytes(),
                            );
                            let _ = client.transport_mut().write(node_id, registers::MB_ENABLE, &[1]);
                        } else {
                            let _ = client.transport_mut().write(
                                node_id,
                                registers::MB_TARGET,
                                &0.0f32.to_le_bytes(),
                            );
                        }
                    } else if active {
                        let _ = client.transport_mut().write(
                            node_id,
                            registers::REG_OPERATING_MODE,
                            &[registers::OperatingMode::OpenLoopVelocity as u8],
                        );
                        let _ = client.transport_mut().write(
                            node_id,
                            registers::REG_GOAL_VOLTAGE,
                            &voltage.to_le_bytes(),
                        );
                        let _ = client.transport_mut().write(
                            node_id,
                            registers::REG_GOAL_VELOCITY,
                            &velocity_rad_s.to_le_bytes(),
                        );
                        let _ = client.transport_mut().write(node_id, registers::REG_TORQUE_ENABLE, &[1]);
                    } else {
                        let _ = client.transport_mut().write(
                            node_id,
                            registers::REG_GOAL_VELOCITY,
                            &0.0f32.to_le_bytes(),
                        );
                        let _ = client.transport_mut().write(
                            node_id,
                            registers::REG_GOAL_VOLTAGE,
                            &0.0f32.to_le_bytes(),
                        );
                    }
                } else {
                    self.sim_motor_open_loop[slot] = active;
                    self.sim_motor_vel_mode[slot] = true;
                    self.sim_motor_target_vel[slot] = if active { velocity_rad_s } else { 0.0 };
                    if active {
                        self.sim_table[registers::REG_TORQUE_ENABLE as usize] = 1;
                    }
                }
            }
            WorkerCommand::WriteMotorSlotConfig {
                node_id,
                motor_slot,
                pole_pairs,
                phase_resistance,
                phase_inductance,
                kv_rating,
                voltage_align,
                pwm_frequency_hz,
            } => {
                let slot = motor_slot.min(3);
                let base = registers::REG_MOTOR0_BASE + (slot as u16) * 0x20;
                if let Some(client) = &mut self.client {
                    if is_multibus_transport(client.transport_mut()) {
                        let _ = client.transport_mut().write(node_id, registers::MB_MOTOR_SELECT, &[slot as u8]);
                        let _ = client.transport_mut().write(node_id, registers::MB_POLE_PAIRS, &[pole_pairs as u8]);
                        let _ = client.transport_mut().write(node_id, registers::MB_PHASE_RESISTANCE, &phase_resistance.to_le_bytes());
                        let _ = client.transport_mut().write(node_id, registers::MB_INDUCTANCE, &phase_inductance.to_le_bytes());
                        let _ = client.transport_mut().write(node_id, registers::MB_KV, &kv_rating.to_le_bytes());
                        let _ = client.transport_mut().write(node_id, registers::MB_VOLTAGE_SENSOR_ALIGN, &voltage_align.to_le_bytes());
                        let _ = client.transport_mut().write(node_id, registers::MB_PWM_FREQUENCY, &pwm_frequency_hz.to_le_bytes());
                    } else {
                        let _ = client.transport_mut().write(node_id, base, &pole_pairs.to_le_bytes());
                        let _ = client.transport_mut().write(node_id, base + 0x02, &phase_resistance.to_le_bytes());
                        let _ = client.transport_mut().write(node_id, base + 0x06, &phase_inductance.to_le_bytes());
                        let _ = client.transport_mut().write(node_id, base + 0x0A, &kv_rating.to_le_bytes());
                        let _ = client.transport_mut().write(node_id, base + 0x14, &voltage_align.to_le_bytes());
                        let _ = client.transport_mut().write(
                            node_id,
                            registers::REG_PWM_FREQUENCY_HZ,
                            &pwm_frequency_hz.to_le_bytes(),
                        );
                    }
                } else {
                    let b = base as usize;
                    self.sim_table[b..b + 2].copy_from_slice(&pole_pairs.to_le_bytes());
                    self.sim_table[b + 0x02..b + 0x06].copy_from_slice(&phase_resistance.to_le_bytes());
                    self.sim_table[b + 0x06..b + 0x0A].copy_from_slice(&phase_inductance.to_le_bytes());
                    self.sim_table[b + 0x0A..b + 0x0E].copy_from_slice(&kv_rating.to_le_bytes());
                    self.sim_table[b + 0x14..b + 0x18].copy_from_slice(&voltage_align.to_le_bytes());
                    let p = registers::REG_PWM_FREQUENCY_HZ as usize;
                    self.sim_table[p..p + 4].copy_from_slice(&pwm_frequency_hz.to_le_bytes());
                }
                let _ = self.event_tx.send(UiEvent::Status(format!(
                    "Updated Motor {slot} driver settings ({pole_pairs} PP, {pwm_frequency_hz} Hz)."
                )));
            }
            WorkerCommand::TriggerSlotAlignment {
                node_id,
                motor_slot,
                expected_pole_pairs,
                align_voltage,
            } => {
                let slot = motor_slot.min(3);
                let base = registers::REG_MOTOR0_BASE + (slot as u16) * 0x20;
                let (ok, zero_angle, direction, measured_pp) = if let Some(client) = &mut self.client {
                    let use_mb = is_multibus_transport(client.transport_mut());
                    if use_mb {
                        // SAFETY: NEVER write REG_CMD_RUN_CALIBRATION (0x000C) on MultiBus —
                        // 0x000C collides with MB_ENABLE!
                        let _ = client.transport_mut().write(node_id, registers::MB_MOTOR_SELECT, &[slot as u8]);
                        let _ = client.transport_mut().write(node_id, registers::MB_POLE_PAIRS, &[expected_pole_pairs as u8]);
                        let _ = client.transport_mut().write(node_id, registers::MB_VOLTAGE_SENSOR_ALIGN, &align_voltage.to_le_bytes());
                        if let Err(e) = client.transport_mut().write(node_id, registers::MB_CALIB_COMMAND, &[1]) {
                            let _ = self.event_tx.send(UiEvent::Error(format!("Slot alignment trigger failed: {e}")));
                            (false, 0.0, 0, 0)
                        } else {
                            std::thread::sleep(std::time::Duration::from_millis(400));
                            let mut z = [0u8; 4];
                            let mut d = [0u8; 1];
                            let mut pp = [0u8; 1];
                            let z_ok = client.transport_mut().read(node_id, registers::MB_ZERO_ELECTRIC_ANGLE, &mut z).is_ok();
                            let d_ok = client.transport_mut().read(node_id, registers::MB_SENSOR_DIRECTION, &mut d).is_ok();
                            let p_ok = client.transport_mut().read(node_id, registers::MB_POLE_PAIRS, &mut pp).is_ok();
                            (z_ok && d_ok && p_ok, f32::from_le_bytes(z), d[0] as i8, pp[0])
                        }
                    } else {
                        let _ = client.transport_mut().write(node_id, base, &expected_pole_pairs.to_le_bytes());
                        let _ = client.transport_mut().write(node_id, base + 0x14, &align_voltage.to_le_bytes());
                        let _ = client.transport_mut().write(node_id, registers::REG_CMD_RUN_CALIBRATION, &[1]);
                        std::thread::sleep(std::time::Duration::from_millis(400));
                        let mut z = [0u8; 4];
                        let mut d = [0u8; 1];
                        let mut pp = [0u8; 2];
                        let z_ok = client.transport_mut().read(node_id, base + 0x0E, &mut z).is_ok();
                        let d_ok = client.transport_mut().read(node_id, base + 0x12, &mut d).is_ok();
                        let p_ok = client.transport_mut().read(node_id, base, &mut pp).is_ok();
                        (z_ok && d_ok && p_ok, f32::from_le_bytes(z), d[0] as i8, u16::from_le_bytes(pp) as u8)
                    }
                } else {
                    std::thread::sleep(std::time::Duration::from_millis(120));
                    let z = 0.84 + (slot as f32) * 0.41;
                    let d = if slot % 2 == 0 { 1i8 } else { -1i8 };
                    let pp = expected_pole_pairs.clamp(1, 64) as u8;
                    let b = base as usize;
                    self.sim_table[b + 0x0E..b + 0x12].copy_from_slice(&z.to_le_bytes());
                    self.sim_table[b + 0x12] = d as u8;
                    (true, z, d, pp)
                };
                let dir_label = if direction >= 0 { "CW (+1)" } else { "CCW (-1)" };
                let msg = if ok {
                    format!(
                        "Motor {slot} aligned: Zero {:.1} deg, {dir_label}, {measured_pp} PP.",
                        zero_angle.to_degrees()
                    )
                } else {
                    format!("Motor {slot} alignment failed or readback incomplete.")
                };
                let _ = self.event_tx.send(UiEvent::SlotAlignmentComplete {
                    node_id,
                    motor_slot: slot,
                    success: ok,
                    zero_angle,
                    direction,
                    measured_pp,
                    message: msg.clone(),
                });
                let _ = self.event_tx.send(UiEvent::AlignmentComplete {
                    node_id,
                    success: ok,
                    zero_angle,
                    direction,
                    measured_pp,
                    message: msg,
                });
            }
            WorkerCommand::ApplyJointKinematics {
                node_id,
                coupling_mask,
                sensor_map,
                gear_ratio,
                diff_matrix,
                linkage_lengths,
                soft_min_rad,
                soft_max_rad,
                homing_offset,
            } => {
                if let Some(client) = &mut self.client {
                    let use_mb = is_multibus_transport(client.transport_mut());
                    if use_mb {
                        let _ = client.transport_mut().write(node_id, registers::MB_COUPLING_MASK, &[coupling_mask]);
                        let _ = client.transport_mut().write(node_id, registers::MB_SENSOR_MAP, &sensor_map);
                        let _ = client.transport_mut().write(node_id, registers::MB_GEAR_RATIO, &gear_ratio.to_le_bytes());
                        let _ = client.transport_mut().write(node_id, registers::MB_MIN_POSITION_LIMIT, &soft_min_rad.to_le_bytes());
                        let _ = client.transport_mut().write(node_id, registers::MB_MAX_POSITION_LIMIT, &soft_max_rad.to_le_bytes());
                        let has_custom_diff = diff_matrix != [1.0, 0.0, 0.0, 1.0] && diff_matrix != [0.0; 4];
                        let has_custom_linkage = linkage_lengths.iter().any(|&v| v.abs() > 1e-6);
                        if has_custom_diff || has_custom_linkage || homing_offset.abs() > 1e-6 {
                            let _ = self.event_tx.send(UiEvent::Status(
                                "Note: diff_matrix, linkage_lengths, and homing_offset are not yet persisted over MultiBus.".to_string(),
                            ));
                        }
                    } else {
                        let _ = client.transport_mut().write(node_id, registers::REG_COUPLING_MASK, &[coupling_mask]);
                        let _ = client.transport_mut().write(node_id, registers::REG_SENSOR_MAP, &sensor_map);
                        let _ = client.transport_mut().write(node_id, registers::REG_MIN_POSITION_LIMIT, &soft_min_rad.to_le_bytes());
                        let _ = client.transport_mut().write(node_id, registers::REG_MAX_POSITION_LIMIT, &soft_max_rad.to_le_bytes());
                        let _ = client.transport_mut().write(node_id, registers::REG_HOMING_OFFSET, &homing_offset.to_le_bytes());
                    }
                } else {
                    self.sim_table[registers::REG_COUPLING_MASK as usize] = coupling_mask;
                    self.sim_sensor_map = sensor_map;
                    let sm_idx = registers::REG_SENSOR_MAP as usize;
                    if sm_idx + 4 <= self.sim_table.len() {
                        self.sim_table[sm_idx..sm_idx + 4].copy_from_slice(&sensor_map);
                    }
                    let min_idx = registers::REG_MIN_POSITION_LIMIT as usize;
                    let max_idx = registers::REG_MAX_POSITION_LIMIT as usize;
                    let home_idx = registers::REG_HOMING_OFFSET as usize;
                    self.sim_table[min_idx..min_idx + 4].copy_from_slice(&soft_min_rad.to_le_bytes());
                    self.sim_table[max_idx..max_idx + 4].copy_from_slice(&soft_max_rad.to_le_bytes());
                    self.sim_table[home_idx..home_idx + 4].copy_from_slice(&homing_offset.to_le_bytes());
                }
                let _ = self.event_tx.send(UiEvent::Status(format!(
                    "Applied joint kinematics (coupling mask 0x{coupling_mask:02X})."
                )));
            }
            WorkerCommand::DriveJointTarget {
                node_id,
                motor_slots,
                targets_rad,
                velocity_mode,
                ..
            } => {
                if let Some(client) = &mut self.client {
                    let use_mb = is_multibus_transport(client.transport_mut());
                    let mode = if velocity_mode {
                        registers::OperatingMode::Velocity as u8
                    } else {
                        registers::OperatingMode::Position as u8
                    };
                    if use_mb {
                        for (slot, target) in motor_slots.iter().zip(targets_rad.iter()) {
                            let _ = client.transport_mut().write(node_id, registers::MB_MOTOR_SELECT, &[*slot as u8]);
                            let _ = client.transport_mut().write(node_id, registers::MB_CONTROL_MODE, &[mode]);
                            let _ = client.transport_mut().write(node_id, registers::MB_ENABLE, &[1]);
                            if let Err(e) = client.transport_mut().write(node_id, registers::MB_TARGET, &target.to_le_bytes()) {
                                let _ = self.event_tx.send(UiEvent::Error(format!("DriveJointTarget slot {slot} failed: {e}")));
                            }
                        }
                    } else {
                        let _ = client.transport_mut().write(node_id, registers::REG_OPERATING_MODE, &[mode]);
                        let _ = client.transport_mut().write(node_id, registers::REG_TORQUE_ENABLE, &[1]);
                        let reg = if velocity_mode {
                            registers::REG_GOAL_VELOCITY
                        } else {
                            registers::REG_GOAL_POSITION
                        };
                        for (slot, target) in motor_slots.iter().zip(targets_rad.iter()) {
                            if let Err(e) = client.transport_mut().write(node_id, reg, &target.to_le_bytes()) {
                                let _ = self.event_tx.send(UiEvent::Error(format!("DriveJointTarget slot {slot} failed: {e}")));
                            }
                        }
                    }
                } else {
                    self.sim_table[registers::REG_TORQUE_ENABLE as usize] = 1;
                    for (slot, target) in motor_slots.iter().zip(targets_rad.iter()) {
                        let idx = *slot;
                        if idx >= self.sim_motor_pos.len() {
                            self.ensure_sim_capacity(idx + 1, self.sim_sensor_count);
                        }
                        if !self.sim_motor_enabled.get(idx).copied().unwrap_or(true) {
                            continue;
                        }
                        self.sim_active_slot = idx;
                        self.sim_motor_open_loop[idx] = false;
                        self.sim_motor_vel_mode[idx] = velocity_mode;
                        if velocity_mode {
                            self.sim_motor_target_vel[idx] = *target;
                        } else {
                            self.sim_motor_target_pos[idx] = *target;
                        }
                    }
                }
            }
            WorkerCommand::ConfigureSimBoard {
                motor_count,
                sensor_count,
            } => {
                self.ensure_sim_capacity(motor_count, sensor_count);
            }
            WorkerCommand::SetMotorEnabled {
                motor_slot,
                enabled,
                ..
            } => {
                if self.client.is_some() {
                    let _ = self.event_tx.send(UiEvent::Error(format!(
                        "Per-motor enable (slot {motor_slot} -> {enabled}) is not supported on hardware yet; use global Arm/Disarm."
                    )));
                    return;
                }
                if motor_slot >= self.sim_motor_enabled.len() {
                    self.ensure_sim_capacity(motor_slot + 1, self.sim_sensor_count);
                }
                self.sim_motor_enabled[motor_slot] = enabled;
                if !enabled {
                    self.sim_motor_open_loop[motor_slot] = false;
                    self.sim_motor_target_vel[motor_slot] = 0.0;
                }
            }
            WorkerCommand::ConfigureSensorPort {
                node_id,
                sensor_slot,
                sensor_type,
                bus_addr_or_cs,
            } => {
                if sensor_slot >= self.sim_sensor_count {
                    self.ensure_sim_capacity(self.sim_motor_count, sensor_slot + 1);
                }
                let is_mb = self
                    .client
                    .as_mut()
                    .map(|c| is_multibus_transport(c.transport_mut()))
                    .unwrap_or(false);
                if is_mb {
                    let slot = sensor_slot.min(3);
                    let mb_type_addr = 0x0248u16 + (slot as u16) * 4;
                    let mb_addr_addr = 0x0258u16 + (slot as u16) * 4;
                    let _ = write_bytes_to_target(
                        &mut self.client,
                        &mut self.sim_table,
                        node_id,
                        mb_type_addr,
                        &[sensor_type],
                    );
                    let _ = write_bytes_to_target(
                        &mut self.client,
                        &mut self.sim_table,
                        node_id,
                        mb_addr_addr,
                        &[bus_addr_or_cs],
                    );
                } else {
                    if let Some(off) = registers::reg_sensor_type(sensor_slot) {
                        let _ = write_bytes_to_target(&mut self.client, &mut self.sim_table, node_id, off as u16, &[sensor_type]);
                    }
                    if let Some(off) = registers::reg_sensor_bus_addr(sensor_slot) {
                        let _ = write_bytes_to_target(&mut self.client, &mut self.sim_table, node_id, off as u16, &[bus_addr_or_cs]);
                    }
                }
                let ty_name = registers::SensorType::try_from(sensor_type)
                    .map(|t| format!("{t:?}"))
                    .unwrap_or_else(|_| format!("Sensor({sensor_type})"));
                let _ = self.event_tx.send(UiEvent::SensorAssigned {
                    node_id,
                    motor_slot: sensor_slot,
                    sensor_type: ty_name.clone(),
                    bus_addr_or_cs,
                    ini_path: String::new(),
                    message: format!("Configured S{sensor_slot} as {ty_name} (0x{bus_addr_or_cs:02X})."),
                });
            }
            WorkerCommand::StartJointHoming {
                node_id,
                joint_index,
                motor_slots,
                gear_ratio,
                strategy,
                current_limit_a,
                speed_rad_s,
                margin_deg,
            } => {
                let max_slot = motor_slots.iter().copied().max().unwrap_or(0);
                if max_slot >= self.sim_motor_pos.len() {
                    self.ensure_sim_capacity(max_slot + 1, self.sim_sensor_count);
                }
                let _ = write_bytes_to_target(
                    &mut self.client,
                    &mut self.sim_table,
                    node_id,
                    registers::REG_CURRENT_LIMIT,
                    &current_limit_a.to_le_bytes(),
                );
                let _ = write_bytes_to_target(
                    &mut self.client,
                    &mut self.sim_table,
                    node_id,
                    registers::REG_TORQUE_ENABLE,
                    &[1],
                );
                if let Some(&first) = motor_slots.first() {
                    self.sim_active_slot = first;
                }
                let start_label = match strategy {
                    HomingStrategy::MaxStop => "Sweeping CW toward Max hard-stop…",
                    HomingStrategy::MinStopZero | HomingStrategy::BothStopsCenter => {
                        "Sweeping CCW toward Min hard-stop…"
                    }
                };
                self.active_homing = Some(ActiveHomingJob::new(
                    joint_index,
                    motor_slots,
                    gear_ratio,
                    strategy,
                    current_limit_a,
                    speed_rad_s,
                    margin_deg,
                ));
                let _ = self.event_tx.send(UiEvent::HomingProgress {
                    joint_index,
                    phase: format!("{start_label} (I_lim {current_limit_a:.2} A)"),
                    found_min_deg: None,
                    found_max_deg: None,
                });
            }
            WorkerCommand::AbortJointHoming {
                node_id,
                joint_index,
                motor_slots,
            } => {
                self.active_homing = None;
                for &slot in &motor_slots {
                    if slot < self.sim_motor_target_vel.len() {
                        self.sim_motor_target_vel[slot] = 0.0;
                        self.sim_motor_open_loop[slot] = false;
                    }
                }
                if let Some(client) = &mut self.client {
                    let use_mb = is_multibus_transport(client.transport_mut());
                    let stop_reg = if use_mb {
                        registers::MB_TARGET
                    } else {
                        registers::REG_GOAL_VELOCITY
                    };
                    let _ = client
                        .transport_mut()
                        .write(node_id, stop_reg, &0.0f32.to_le_bytes());
                }
                let _ = self.event_tx.send(UiEvent::HomingComplete {
                    joint_index,
                    success: false,
                    homing_offset_rad: 0.0,
                    min_limit_deg: -180.0,
                    max_limit_deg: 180.0,
                    message: "Auto-homing aborted by user.".to_string(),
                });
            }
            WorkerCommand::SetJointHoming {
                node_id,
                motor_slot,
                homing_offset_rad,
                min_limit_rad,
                max_limit_rad,
            } => {
                let _ = write_bytes_to_target(
                    &mut self.client,
                    &mut self.sim_table,
                    node_id,
                    registers::REG_HOMING_OFFSET,
                    &homing_offset_rad.to_le_bytes(),
                );
                let _ = write_bytes_to_target(
                    &mut self.client,
                    &mut self.sim_table,
                    node_id,
                    registers::REG_MIN_POSITION_LIMIT,
                    &min_limit_rad.to_le_bytes(),
                );
                let _ = write_bytes_to_target(
                    &mut self.client,
                    &mut self.sim_table,
                    node_id,
                    registers::REG_MAX_POSITION_LIMIT,
                    &max_limit_rad.to_le_bytes(),
                );
                if motor_slot < 4 {
                    let bank_home = registers::REG_MOTOR0_BASE + (motor_slot as u16) * 0x20 + 0x18;
                    let _ = write_bytes_to_target(
                        &mut self.client,
                        &mut self.sim_table,
                        node_id,
                        bank_home,
                        &homing_offset_rad.to_le_bytes(),
                    );
                }
            }
            WorkerCommand::StartAutoCalibrate { options } => {
                let mut sm = crate::engine::auto_calib::AutoCalibStateMachine::new(options.clone());
                if self.client.is_some() {
                    let p = sm.fail_stage(
                        "Hardware 6-stage auto-calibration is not yet wired for live devices; use individual alignment & sensor scan steps.",
                    );
                    let _ = self.event_tx.send(UiEvent::AutoCalibProgress(p));
                    let _ = self
                        .event_tx
                        .send(UiEvent::AutoCalibFinished(sm.build_report(0.0, 0, 0, false)));
                    let _ = self.event_tx.send(UiEvent::Error(
                        "Auto-calibration wizard is currently supported in simulation only.".to_string(),
                    ));
                    return;
                }
                let mut vbus_buf = [0u8; 4];
                read_bytes_from_target(
                    &mut self.client,
                    &self.sim_table,
                    options.node_id,
                    registers::REG_PRESENT_BUS_VOLTAGE,
                    &mut vbus_buf,
                );
                let vbus = {
                    let v = f32::from_le_bytes(vbus_buf);
                    if v > 0.01 { v } else { 12.0 }
                };
                let mut hw_err_buf = [0u8; 2];
                read_bytes_from_target(
                    &mut self.client,
                    &self.sim_table,
                    options.node_id,
                    registers::REG_HARDWARE_ERROR_STATUS,
                    &mut hw_err_buf,
                );
                let hw_err = u16::from_le_bytes(hw_err_buf);
                let mut crc_err_buf = [0u8; 2];
                read_bytes_from_target(
                    &mut self.client,
                    &self.sim_table,
                    options.node_id,
                    registers::REG_SENSOR_CRC_ERRORS,
                    &mut crc_err_buf,
                );
                let crc_err = u16::from_le_bytes(crc_err_buf);

                if !(5.0..=60.0).contains(&vbus) || hw_err != 0 || crc_err != 0 {
                    let p = sm.fail_stage(format!(
                        "Pre-flight failed: Vbus={vbus:.1}V, err=0x{hw_err:04X}, crc_err={crc_err}"
                    ));
                    let _ = self.event_tx.send(UiEvent::AutoCalibProgress(p));
                    let _ = self
                        .event_tx
                        .send(UiEvent::AutoCalibFinished(sm.build_report(0.0, 0, 0, false)));
                } else {
                    let tx = self.event_tx.clone();
                    let _ = tx.send(UiEvent::AutoCalibProgress(
                        sm.complete_stage(format!(
                            "Sim pre-flight OK: Vbus={vbus:.1}V, HardwareErrorStatus=0, SensorCrcErrors=0"
                        )),
                    ));
                    let sensor_msg = if options.scan_sensors {
                        let _ = write_bytes_to_target(
                            &mut self.client,
                            &mut self.sim_table,
                            options.node_id,
                            registers::REG_CMD_SCAN_SENSORS,
                            &[registers::CMD_SCAN_SENSORS],
                        );
                        "Simulated sensor scan complete"
                    } else {
                        "Sensor scan skipped"
                    };
                    let _ = tx.send(UiEvent::AutoCalibProgress(sm.complete_stage(sensor_msg)));
                    let _ = tx.send(UiEvent::AutoCalibProgress(sm.complete_stage(
                        "Simulated alignment stage",
                    )));
                    let _ = tx.send(UiEvent::AutoCalibProgress(sm.complete_stage(
                        if options.is_2dof {
                            "2-DOF BoundaryLut2D workspace; HomingMode=CornerAtBoot"
                        } else {
                            "1-DOF ±stop workspace; HomingMode=AbsoluteOnce"
                        },
                    )));
                    let _ = tx.send(UiEvent::AutoCalibProgress(sm.complete_stage(
                        if options.use_adrc {
                            "Suggested ADRC (omega_c=20, omega_o=80, b0=1.0)"
                        } else {
                            "Suggested PID (Kp=12.0, Ki=0.4, Kd=0.05)"
                        },
                    )));
                    if options.commit_flash {
                        let _ = write_bytes_to_target(
                            &mut self.client,
                            &mut self.sim_table,
                            options.node_id,
                            registers::REG_SAVE_CONFIG_CMD,
                            &[registers::CMD_SAVE_CONFIG],
                        );
                    }
                    let ini_path = options.resolved_ini_path();
                    let _ = tx.send(UiEvent::AutoCalibProgress(sm.complete_stage(format!(
                        "Simulated commit & prepared backup target {ini_path}"
                    ))));
                    let _ = tx.send(UiEvent::AutoCalibFinished(sm.build_report(
                        0.0,
                        1,
                        7,
                        options.commit_flash,
                    )));
                }
            }
            WorkerCommand::AbortAutoCalibrate { node_id } => {
                if let Some(client) = &mut self.client {
                    let en_reg = if is_multibus_transport(client.transport_mut()) {
                        registers::MB_ENABLE
                    } else {
                        registers::REG_TORQUE_ENABLE
                    };
                    let _ = client.transport_mut().write(node_id, en_reg, &[0]);
                } else {
                    self.sim_table[registers::REG_TORQUE_ENABLE as usize] = 0;
                }
                let mut sm = crate::engine::auto_calib::AutoCalibStateMachine::new(
                    crate::engine::auto_calib::AutoCalibOptions {
                        node_id,
                        ..Default::default()
                    },
                );
                let p = sm.abort("Aborted by operator (torque disarmed)");
                let _ = self.event_tx.send(UiEvent::AutoCalibProgress(p));
                let _ = self
                    .event_tx
                    .send(UiEvent::AutoCalibFinished(sm.build_report(0.0, 0, 0, false)));
            }
            WorkerCommand::Start2DWorkspaceCalib {
                node_id,
                freedrive,
                probe_limit,
                sweep_vel,
                stall_thresh,
                margin_deg,
            } => {
                if let Some(client) = &mut self.client {
                    if !is_multibus_transport(client.transport_mut()) {
                        let _ = self.event_tx.send(UiEvent::Error(
                            "2-DOF workspace calibration requires a MultiBus (I2C/I3C/Passthrough) connection.".to_string(),
                        ));
                        return;
                    }
                    let margin_rad = margin_deg.max(0.0).to_radians();
                    let cmd: u8 = if freedrive { 10 } else { 9 };
                    let mut preflight_warnings: Vec<String> = Vec::new();
                    let mut selected_coupled_slot: Option<usize> = None;
                    if !freedrive {
                        let mut mask_buf = [0u8; 1];
                        selected_coupled_slot = if client
                            .transport_mut()
                            .read(node_id, registers::MB_COUPLING_MASK, &mut mask_buf)
                            .is_ok()
                        {
                            let mask = mask_buf[0];
                            if let Some(slot) = crate::services::joints::first_coupled_motor_slot(mask) {
                                let _ = client.transport_mut().write(
                                    node_id,
                                    registers::MB_MOTOR_SELECT,
                                    &[slot as u8],
                                );
                                // Let the MCU latch the selected slot before reading limits / dispatching cmd=9.
                                std::thread::sleep(std::time::Duration::from_millis(15));
                                Some(slot)
                            } else {
                                None
                            }
                        } else {
                            None
                        };

                        let motor_lbl = selected_coupled_slot
                            .map(|s| format!("M{s}"))
                            .unwrap_or_else(|| "selected motor".to_string());

                        let mut clim_buf = [0u8; 4];
                        if client
                            .transport_mut()
                            .read(node_id, registers::MB_CURRENT_LIMIT, &mut clim_buf)
                            .is_ok()
                            && clim_buf != [0xFF; 4]
                        {
                            let clim = f32::from_le_bytes(clim_buf);
                            if clim.is_finite() && clim < 0.5 {
                                let warn_msg = format!(
                                    "Warning: {motor_lbl} current limit is {clim:.2} A (< 0.50 A); 2-DOF sweep may not move."
                                );
                                let _ = self.event_tx.send(UiEvent::Status(warn_msg.clone()));
                                preflight_warnings.push(warn_msg);
                            }
                        }

                        let mut vlim_buf = [0u8; 4];
                        if client
                            .transport_mut()
                            .read(node_id, registers::MB_VOLTAGE_LIMIT, &mut vlim_buf)
                            .is_ok()
                            && vlim_buf != [0xFF; 4]
                        {
                            let vlim = f32::from_le_bytes(vlim_buf);
                            if vlim.is_finite() && vlim < 3.0 {
                                let warn_msg = format!(
                                    "Warning: {motor_lbl} voltage limit is {vlim:.2} V (< 3.0 V); 2-DOF sweep may stall early."
                                );
                                let _ = self.event_tx.send(UiEvent::Status(warn_msg.clone()));
                                preflight_warnings.push(warn_msg);
                            }
                        }
                    }
                    let mut writes: Vec<(u16, Vec<u8>)> = Vec::new();
                    if probe_limit.is_finite() && probe_limit > 0.0 {
                        writes.push((registers::MB_CALIB_PROBE_LIMIT, probe_limit.to_le_bytes().to_vec()));
                    }
                    if sweep_vel.is_finite() && sweep_vel > 0.0 {
                        writes.push((registers::MB_CALIB_SWEEP_VEL, sweep_vel.to_le_bytes().to_vec()));
                    }
                    if stall_thresh.is_finite() && stall_thresh > 0.0 {
                        writes.push((registers::MB_CALIB_STALL_THRESH, stall_thresh.to_le_bytes().to_vec()));
                    }
                    if margin_rad.is_finite() && margin_rad > 0.0 {
                        writes.push((registers::MB_BOUNDARY_MARGIN, margin_rad.to_le_bytes().to_vec()));
                    }
                    if let Some(slot) = selected_coupled_slot {
                        // Re-assert the coupled motor slot immediately before MB_CALIB_COMMAND=9
                        // so no interleaved read/write can redirect the command to M0.
                        writes.push((registers::MB_MOTOR_SELECT, vec![slot as u8]));
                    }
                    writes.push((registers::MB_CALIB_COMMAND, vec![cmd]));
                    let mut err = None;
                    for (addr, data) in &writes {
                        if let Err(e) = client.transport_mut().write(node_id, *addr, data) {
                            err = Some(format!("write 0x{addr:04X}: {e}"));
                            break;
                        }
                    }
                    if let Some(e) = err {
                        let _ = self.event_tx.send(UiEvent::Error(format!(
                            "Start 2-DOF calibration failed ({e})"
                        )));
                    } else {
                        self.calib_2d_poll_node = Some(node_id);
                        self.last_calib_2d_poll_s = -1.0;
                        self.calib_2d_last_ray_progress = 0;
                        self.calib_2d_live_center_loaded = false;
                        self.calib_2d_live_center_rad = [0.0; 2];
                        self.calib_2d_live_margin_rad = margin_deg.max(0.0).to_radians();
                        self.calib_2d_live_radii_rad = [0.0; 16];
                        let mode_label = if freedrive { "freedrive trace" } else { "perimeter sweep" };
                        let status_msg = if !preflight_warnings.is_empty() {
                            format!(
                                "Started 2-DOF {mode_label} on 0x{node_id:02X} · {}",
                                preflight_warnings.join(" | ")
                            )
                        } else {
                            format!("Started 2-DOF {mode_label} on 0x{node_id:02X}")
                        };
                        let _ = self.event_tx.send(UiEvent::Status(status_msg));
                    }
                } else {
                    let _ = self.event_tx.send(UiEvent::Error(
                        "Not connected to hardware; 2-DOF calibration requires a live device.".to_string(),
                    ));
                }
            }
            WorkerCommand::Finish2DFreedrive { node_id } => {
                if let Some(client) = &mut self.client {
                    if !is_multibus_transport(client.transport_mut()) {
                        let _ = self.event_tx.send(UiEvent::Error(
                            "Finish 2-DOF freedrive requires a MultiBus connection.".to_string(),
                        ));
                        return;
                    }
                    match client.transport_mut().write(node_id, registers::MB_CALIB_COMMAND, &[7]) {
                        Ok(()) => {
                            let _ = self.event_tx.send(UiEvent::Status(format!(
                                "Finished 2-DOF freedrive trace on 0x{node_id:02X}"
                            )));
                            self.calib_2d_poll_node = None;
                            self.read_boundary_lut_2d(node_id);
                        }
                        Err(e) => {
                            let _ = self.event_tx.send(UiEvent::Error(format!(
                                "Finish 2-DOF freedrive failed: {e}"
                            )));
                        }
                    }
                }
            }
            WorkerCommand::Abort2DWorkspaceCalib { node_id } => {
                self.calib_2d_poll_node = None;
                if let Some(client) = &mut self.client {
                    if is_multibus_transport(client.transport_mut()) {
                        let _ = client.transport_mut().write(node_id, registers::MB_CALIB_COMMAND, &[2]);
                        let _ = client.transport_mut().write(node_id, registers::MB_ENABLE, &[0]);
                    } else {
                        let _ = client.transport_mut().write(node_id, registers::REG_TORQUE_ENABLE, &[0]);
                    }
                }
                let _ = self.event_tx.send(UiEvent::Calib2DStatus {
                    node_id,
                    state: 0,
                    progress: 0.0,
                    rays_done: 0,
                    alpha_rad: 0.0,
                    beta_rad: 0.0,
                });
                let _ = self.event_tx.send(UiEvent::Status(format!(
                    "Aborted 2-DOF calibration on 0x{node_id:02X} (torque disarmed)"
                )));
            }
            WorkerCommand::ReadJointConfig { node_id } => {
                self.read_joint_config(node_id);
            }
            WorkerCommand::ReadBoundaryLut2D { node_id } => {
                self.read_boundary_lut_2d(node_id);
            }
            WorkerCommand::ApplyBoundaryLut2D {
                node_id,
                enabled,
                margin_deg,
                save_to_flash,
            } => {
                if let Some(client) = &mut self.client {
                    if !is_multibus_transport(client.transport_mut()) {
                        let _ = self.event_tx.send(UiEvent::Error(
                            "ApplyBoundaryLut2D requires a MultiBus connection.".to_string(),
                        ));
                        return;
                    }
                    let margin_rad = margin_deg.max(0.0).to_radians();
                    let en_byte: u8 = if enabled { 1 } else { 0 };
                    let mut err = client
                        .transport_mut()
                        .write(node_id, registers::MB_BOUNDARY_MARGIN, &margin_rad.to_le_bytes())
                        .err()
                        .map(|e| format!("margin: {e}"));
                    if err.is_none() {
                        err = client
                            .transport_mut()
                            .write(node_id, registers::MB_BOUNDARY_ENABLED, &[en_byte])
                            .err()
                            .map(|e| format!("enabled: {e}"));
                    }
                    if err.is_none() && save_to_flash {
                        err = client
                            .transport_mut()
                            .write(node_id, registers::MB_SAVE_CONFIG, &[registers::CMD_SAVE_CONFIG])
                            .err()
                            .map(|e| format!("save: {e}"));
                    }
                    if let Some(e) = err {
                        let _ = self.event_tx.send(UiEvent::Error(format!(
                            "Apply 2-DOF boundary failed ({e})"
                        )));
                    } else {
                        let dest = if save_to_flash { "RAM + Flash" } else { "RAM" };
                        let state_str = if enabled { "enabled" } else { "disabled" };
                        let _ = self.event_tx.send(UiEvent::Status(format!(
                            "2-DOF boundary {state_str} (margin {margin_deg:.1}°) in {dest} on 0x{node_id:02X}"
                        )));
                    }
                }
            }
            WorkerCommand::Shutdown => {}
        }
    }

    /// Flash firmware through BareBoot on the *same* already-open transport
    /// handle: extract the transport from the live `barefoc-master` client,
    /// enter BareBoot and stream the image via `bareboot-client` over that
    /// handle (`SharedHostTransport`), then rebuild the client on the same
    /// handle and poll `REG_MODEL_NUMBER` as the reconnect proof. The
    /// device path is never re-opened and the bus is never re-enumerated.
    fn read_joint_config(&mut self, node_id: u8) {
        let Some(client) = &mut self.client else {
            return;
        };
        if !is_multibus_transport(client.transport_mut()) {
            return;
        }

        let mut mask_buf = [0u8; 1];
        if client
            .transport_mut()
            .read(node_id, registers::MB_COUPLING_MASK, &mut mask_buf)
            .is_err()
        {
            return;
        }
        let coupling_mask = if (mask_buf[0] & !0x3F) != 0 {
            0
        } else {
            mask_buf[0]
        };

        let mut sensor_map = [0u8; 4];
        if client
            .transport_mut()
            .read(node_id, registers::MB_SENSOR_MAP, &mut sensor_map)
            .is_err()
        {
            return;
        }

        let mut num_motors_buf = [0u8; 1];
        if client
            .transport_mut()
            .read(node_id, registers::MB_NUM_MOTORS, &mut num_motors_buf)
            .is_err()
        {
            return;
        }
        let num_motors = num_motors_buf[0].clamp(1, 4);

        let name_regs = [
            registers::MB_JOINT0_NAME,
            registers::MB_JOINT1_NAME,
            registers::MB_JOINT2_NAME,
            registers::MB_JOINT3_NAME,
        ];
        let mut joint_names: [String; 4] = Default::default();
        for (slot, &addr) in name_regs.iter().enumerate() {
            let mut buf = [0u8; 12];
            if client.transport_mut().read(node_id, addr, &mut buf).is_err() {
                return;
            }
            let end = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
            let parsed = String::from_utf8_lossy(&buf[..end]).trim().to_string();
            joint_names[slot] = parsed
                .chars()
                .filter(|c| c.is_ascii_graphic() || *c == ' ')
                .collect::<String>()
                .trim()
                .to_string();
        }

        let _ = self.event_tx.send(UiEvent::JointConfigLoaded {
            node_id,
            coupling_mask,
            sensor_map,
            joint_names,
            num_motors,
        });
    }

    fn read_boundary_lut_2d(&mut self, node_id: u8) {
        let Some(client) = &mut self.client else {
            let _ = self.event_tx.send(UiEvent::Error(
                "Not connected to hardware; cannot read BoundaryLut2D.".to_string(),
            ));
            return;
        };
        if !is_multibus_transport(client.transport_mut()) {
            let _ = self.event_tx.send(UiEvent::Error(
                "ReadBoundaryLut2D requires a MultiBus connection.".to_string(),
            ));
            return;
        }
        const MAX_RETRIES: usize = 4;
        let retry_pause = std::time::Duration::from_millis(50);
        let ray_settle = std::time::Duration::from_millis(50);

        let write_u8_retry = |c: &mut ControlTableClient<HardwareTransport>, addr: u16, val: u8| -> Result<(), String> {
            let mut last_err = String::new();
            for attempt in 0..MAX_RETRIES {
                match c.transport_mut().write(node_id, addr, &[val]) {
                    Ok(()) => return Ok(()),
                    Err(e) => {
                        last_err = format!("write 0x{addr:04X}: {e}");
                        if attempt + 1 < MAX_RETRIES {
                            std::thread::sleep(retry_pause);
                        }
                    }
                }
            }
            Err(last_err)
        };
        let read_bool_retry = |c: &mut ControlTableClient<HardwareTransport>, addr: u16| -> Result<bool, String> {
            let mut last_err = String::new();
            for attempt in 0..MAX_RETRIES {
                let mut buf = [0u8; 1];
                match c.transport_mut().read(node_id, addr, &mut buf) {
                    Ok(()) if buf[0] <= 1 => return Ok(buf[0] != 0),
                    Ok(()) => {
                        last_err = format!("read 0x{addr:04X}: transient invalid byte 0x{:02X}", buf[0]);
                    }
                    Err(e) => {
                        last_err = format!("read 0x{addr:04X}: {e}");
                    }
                }
                if attempt + 1 < MAX_RETRIES {
                    std::thread::sleep(retry_pause);
                }
            }
            Err(last_err)
        };
        let read_f32_retry = |c: &mut ControlTableClient<HardwareTransport>, addr: u16| -> Result<f32, String> {
            let mut last_err = String::new();
            for attempt in 0..MAX_RETRIES {
                let mut buf = [0u8; 4];
                match c.transport_mut().read(node_id, addr, &mut buf) {
                    Ok(()) if buf != [0xFF; 4] => {
                        let v = f32::from_le_bytes(buf);
                        if v.is_finite() {
                            return Ok(v);
                        }
                        last_err = format!("read 0x{addr:04X}: non-finite f32");
                    }
                    Ok(()) => {
                        last_err = format!("read 0x{addr:04X}: transient 0xFFFFFFFF");
                    }
                    Err(e) => {
                        last_err = format!("read 0x{addr:04X}: {e}");
                    }
                }
                if attempt + 1 < MAX_RETRIES {
                    std::thread::sleep(retry_pause);
                }
            }
            Err(last_err)
        };

        let enabled = match read_bool_retry(client, registers::MB_BOUNDARY_ENABLED) {
            Ok(v) => v,
            Err(e) => {
                let _ = self.event_tx.send(UiEvent::Error(format!(
                    "ReadBoundaryLut2D failed (enabled): {e}"
                )));
                return;
            }
        };
        let center_alpha_rad = match read_f32_retry(client, registers::MB_BOUNDARY_CENTER_ALPHA) {
            Ok(v) => v,
            Err(e) => {
                let _ = self.event_tx.send(UiEvent::Error(format!("ReadBoundaryLut2D failed: {e}")));
                return;
            }
        };
        let center_beta_rad = match read_f32_retry(client, registers::MB_BOUNDARY_CENTER_BETA) {
            Ok(v) => v,
            Err(e) => {
                let _ = self.event_tx.send(UiEvent::Error(format!("ReadBoundaryLut2D failed: {e}")));
                return;
            }
        };
        let margin_rad = match read_f32_retry(client, registers::MB_BOUNDARY_MARGIN) {
            Ok(v) => v,
            Err(e) => {
                let _ = self.event_tx.send(UiEvent::Error(format!("ReadBoundaryLut2D failed: {e}")));
                return;
            }
        };
        let mut radii_rad = [0.0f32; 16];
        for (i, slot) in radii_rad.iter_mut().enumerate() {
            if let Err(e) = write_u8_retry(client, registers::MB_BOUNDARY_RAY_INDEX, i as u8) {
                let _ = self.event_tx.send(UiEvent::Error(format!(
                    "ReadBoundaryLut2D failed (ray index {i}): {e}"
                )));
                return;
            }
            // Allow firmware to latch the multiplexed ray radius before reading.
            std::thread::sleep(ray_settle);
            match read_f32_retry(client, registers::MB_BOUNDARY_RAY_RADIUS) {
                Ok(r) => *slot = r.max(0.0),
                Err(e) => {
                    let _ = self.event_tx.send(UiEvent::Error(format!(
                        "ReadBoundaryLut2D failed (ray {i}): {e}"
                    )));
                    return;
                }
            }
        }
        let _ = self.event_tx.send(UiEvent::BoundaryLut2DData {
            node_id,
            enabled,
            center_alpha_rad,
            center_beta_rad,
            margin_rad,
            radii_rad,
        });
    }

    fn execute_bareboot_handoff_flash(&mut self, _node_id: u8, firmware_path: &str) {
        let firmware = match std::fs::read(firmware_path) {
            Ok(bytes) => bytes,
            Err(e) => {
                let _ = self.event_tx.send(UiEvent::FlashComplete {
                    success: false,
                    message: format!("Cannot read firmware image {firmware_path}: {e}"),
                });
                return;
            }
        };
        let Some(client) = self.client.take() else {
            let _ = self.event_tx.send(UiEvent::FlashComplete {
                success: false,
                message: "BareBoot handoff flash requires an active transport connection.".to_string(),
            });
            return;
        };
        let node = client.node();
        let _ = self.event_tx.send(UiEvent::Status(format!(
            "Entering BareBoot on the active transport (node {node}) and flashing {firmware_path} on the same handle..."
        )));
        let _ = self.event_tx.send(UiEvent::Progress(5));

        let mut shared = SharedHostTransport::new(client.into_inner());
        let progress_tx = self.event_tx.clone();
        let log_tx = self.event_tx.clone();
        let result = shared.flash_via_bareboot(
            node,
            &firmware,
            20,
            move |pct| {
                let _ = progress_tx.send(UiEvent::Progress(pct));
            },
            move |line| {
                let _ = log_tx.send(UiEvent::Log(line));
            },
        );

        // Restore the client on the same handle in both outcomes: after a
        // successful flash the app answers the reconnect poll; after a
        // failure the device may still be running the previous app.
        let mut restored = ControlTableClient::new(node, SharedHostTransport::into_inner(shared));
        match result {
            Ok(()) => {
                let poll = restored.read_u8(registers::REG_MODEL_NUMBER);
                self.client = Some(restored);
                let _ = self.event_tx.send(UiEvent::FlashComplete {
                    success: true,
                    message: format!(
                        "Flashed {firmware_path} via shared BareBoot handoff; reconnect poll on the same transport: {poll:?}"
                    ),
                });
                let _ = self.event_tx.send(UiEvent::Status(
                    "Reconnected to app on the same transport handle".to_string(),
                ));
                self.scan_nodes();
            }
            Err(e) => {
                self.client = Some(restored);
                let _ = self.event_tx.send(UiEvent::FlashComplete {
                    success: false,
                    message: format!("BareBoot handoff flash failed: {e} (transport handle restored)"),
                });
            }
        }
    }

    fn execute_make_flash(&self, manifest_path: &str, target_bin: Option<&str>, preserve_nvm: bool, chip_name: &str) {
        let _ = self.event_tx.send(UiEvent::Status("Starting MakeFlash deployment pipeline...".to_string()));
        let _ = self.event_tx.send(UiEvent::Progress(15));
        let nvm_info = if preserve_nvm {
            "preserve_nvm requested (not yet passed to probe-rs; sector erase flags unchanged)"
        } else {
            "factory reset requested (not yet passed to probe-rs; erase flags unchanged)"
        };
        let _ = self.event_tx.send(UiEvent::Log(nvm_info.to_string()));

        if let Some(bin_path) = target_bin.filter(|p| !p.trim().is_empty()) {
            let _ = self.event_tx.send(UiEvent::Log(format!("Flashing {bin_path} to {chip_name} via probe-rs...")));
            let args = vec![
                "download".to_string(),
                "--chip".to_string(),
                chip_name.to_string(),
                bin_path.to_string(),
            ];
            let (tx, rx) = mpsc::channel();
            bareboot_engine::run_probe_command(args, tx);
            let mut had_error = false;
            while let Ok(ev) = rx.recv_timeout(std::time::Duration::from_secs(30)) {
                match ev {
                    bareboot_engine::UiEvent::Log { line } => {
                        let _ = self.event_tx.send(UiEvent::Log(line));
                    }
                    bareboot_engine::UiEvent::Error { message } => {
                        had_error = true;
                        let _ = self.event_tx.send(UiEvent::Log(format!("ERROR: {message}")));
                    }
                    _ => {}
                }
            }
            let _ = self.event_tx.send(UiEvent::Progress(100));
            let _ = self.event_tx.send(UiEvent::FlashComplete {
                success: !had_error,
                message: if had_error {
                    format!("probe-rs download reported errors for {bin_path}")
                } else {
                    format!("Flashed {bin_path} to {chip_name}. {nvm_info}.")
                },
            });
            return;
        }

        if std::path::Path::new(manifest_path).is_file() {
            let _ = self.event_tx.send(UiEvent::Log(format!("Building {manifest_path} (build-only; no target binary specified for flashing)...")));
            let (tx, rx) = mpsc::channel();
            bareboot_engine::build::stream_cargo_build(
                bareboot_engine::BuildJob {
                    manifest_path: manifest_path.to_string(),
                    release: true,
                    clean: false,
                },
                tx,
            );
            while let Ok(ev) = rx.recv_timeout(std::time::Duration::from_secs(120)) {
                match ev {
                    bareboot_engine::UiEvent::Log { line } => {
                        let _ = self.event_tx.send(UiEvent::Log(line));
                    }
                    bareboot_engine::UiEvent::Done { message } => {
                        let _ = self.event_tx.send(UiEvent::Progress(100));
                        let _ = self.event_tx.send(UiEvent::FlashComplete {
                            success: true,
                            message: format!("{message} (build-only — no target_bin supplied to flash)."),
                        });
                        return;
                    }
                    bareboot_engine::UiEvent::Error { message } => {
                        let _ = self.event_tx.send(UiEvent::Log(format!("ERROR: {message}")));
                    }
                    _ => {}
                }
            }
        }

        let _ = self.event_tx.send(UiEvent::Progress(100));
        let _ = self.event_tx.send(UiEvent::FlashComplete {
            success: false,
            message: format!("Nothing flashed for {chip_name}: no target binary and manifest '{manifest_path}' not found."),
        });
    }

    fn execute_bringup(&self, bsp_name: &str) {
        let _ = self.event_tx.send(UiEvent::Status(format!("Starting 1-click bring-up for {bsp_name}...")));
        let _ = self.event_tx.send(UiEvent::Progress(20));
        let discovery = BspDiscovery::new();
        let board = discovery.find_board(bsp_name);
        if let Some(cfg) = board {
            let _ = self.event_tx.send(UiEvent::Log(format!("Loaded BSP: {} ({})", cfg.board.name, cfg.board.mcu)));
            let chip = cfg.board.mcu.clone();
            let _ = self.event_tx.send(UiEvent::Progress(60));
            let (tx, rx) = mpsc::channel();
            bareboot_engine::run_probe_command(vec!["info".to_string(), "--chip".to_string(), chip], tx);
            while let Ok(ev) = rx.recv_timeout(std::time::Duration::from_secs(5)) {
                if let bareboot_engine::UiEvent::Log { line } = ev {
                    let _ = self.event_tx.send(UiEvent::Log(line));
                }
            }
            let _ = self.event_tx.send(UiEvent::Progress(100));
            let _ = self.event_tx.send(UiEvent::BringupComplete {
                success: true,
                message: format!("Board bring-up for {} ({}) completed.", cfg.board.name, cfg.board.mcu),
            });
        } else {
            let _ = self.event_tx.send(UiEvent::Progress(100));
            let _ = self.event_tx.send(UiEvent::BringupComplete {
                success: false,
                message: format!("Board '{bsp_name}' not found in BspDiscovery."),
            });
        }
    }

    fn export_live_settings_to_cfg(&mut self, node_id: u8, cfg_path: &str) {
        let read_f32 = |client: &mut Option<ControlTableClient<HardwareTransport>>, sim: &[u8], addr: u16| -> f32 {
            if let Some(c) = client {
                let mut buf = [0u8; 4];
                if c.transport_mut().read(node_id, addr, &mut buf).is_ok() {
                    return f32::from_le_bytes(buf);
                }
            }
            let idx = addr as usize;
            if idx + 4 <= sim.len() {
                let mut buf = [0u8; 4];
                buf.copy_from_slice(&sim[idx..idx + 4]);
                f32::from_le_bytes(buf)
            } else {
                0.0
            }
        };

        let pos_p = read_f32(&mut self.client, &self.sim_table, registers::REG_POS_P_GAIN);
        let pos_i = read_f32(&mut self.client, &self.sim_table, registers::REG_POS_I_GAIN);
        let pos_d = read_f32(&mut self.client, &self.sim_table, registers::REG_POS_D_GAIN);
        let vel_p = read_f32(&mut self.client, &self.sim_table, registers::REG_VEL_P_GAIN);
        let vel_i = read_f32(&mut self.client, &self.sim_table, registers::REG_VEL_I_GAIN);
        let v_lim = read_f32(&mut self.client, &self.sim_table, registers::REG_VOLTAGE_LIMIT);
        let i_lim = read_f32(&mut self.client, &self.sim_table, registers::REG_CURRENT_LIMIT);
        let vel_lim = read_f32(&mut self.client, &self.sim_table, registers::REG_VELOCITY_LIMIT);

        let updated = if let Ok(raw) = std::fs::read_to_string(cfg_path) {
            if let Ok(mut cfg) = crate::bsp::schema::parse_barefoc_cfg(&raw) {
                cfg.defaults.pid_angle_p = pos_p;
                cfg.defaults.pid_angle_i = pos_i;
                cfg.defaults.pid_angle_d = pos_d;
                cfg.defaults.pid_velocity_p = vel_p;
                cfg.defaults.pid_velocity_i = vel_i;
                cfg.defaults.voltage_limit = v_lim;
                cfg.defaults.current_limit = i_lim;
                cfg.defaults.velocity_limit = vel_lim;
                crate::bsp::schema::serialize_barefoc_cfg(&cfg).ok()
            } else {
                None
            }
        } else {
            None
        };

        let msg = if let Some(serialized) = updated {
            match std::fs::write(cfg_path, serialized) {
                Ok(()) => format!("Exported live settings (PosKp={pos_p:.2}, VelKp={vel_p:.2}) to {cfg_path}"),
                Err(e) => format!("Failed to write {cfg_path}: {e}"),
            }
        } else {
            format!("Read live settings (PosKp={pos_p:.2}, VelKp={vel_p:.2}); target file {cfg_path} not updated")
        };

        let _ = self.event_tx.send(UiEvent::SettingsExported {
            path: cfg_path.to_string(),
            message: msg.clone(),
        });
        let _ = self.event_tx.send(UiEvent::Status(msg));
    }

    fn scan_nodes(&mut self) {
        let _ = self.event_tx.send(UiEvent::Status("Scanning bus for actuator nodes...".to_string()));
        if let Some(client) = &mut self.client {
            let mut found = 0usize;
            let candidate_ids: Vec<u8> = match client.transport_mut() {
                #[cfg(not(target_arch = "wasm32"))]
                HardwareTransport::Passthrough(pt) => {
                    let bus_id = pt.bus_id();
                    match pt.scan_bus(bus_id) {
                        Ok(addrs) => addrs,
                        Err(e) => {
                            let _ = self.event_tx.send(UiEvent::Error(format!("Passthrough scan failed: {e}")));
                            vec![pt.default_addr()]
                        }
                    }
                }
                _ => vec![1u8, 2, 3, 4, 0x20, 0x21, 0x30, 0x40],
            };
            let use_mb = matches!(
                client.transport_mut(),
                HardwareTransport::Passthrough(_)
                    | HardwareTransport::I2c(_)
                    | HardwareTransport::I3c(_)
            );
            let mut discovered_ids = Vec::new();
            for node_id in candidate_ids {
                if use_mb {
                    let mut nm = [0u8; 1];
                    let mut addr_b = [0u8; 1];
                    let nm_ok = client.transport_mut().read(node_id, registers::MB_NUM_MOTORS, &mut nm).is_ok();
                    let addr_ok = client.transport_mut().read(node_id, registers::MB_MOTOR_ADDRESS, &mut addr_b).is_ok();
                    if nm_ok || addr_ok {
                        let model = if nm[0] == 4 { 0x0004 } else { 0x0503 };
                        let mut board_name = String::new();
                        for _attempt in 0..3 {
                            let mut name_buf = [0u8; 16];
                            if client
                                .transport_mut()
                                .read(node_id, registers::MB_BOARD_NAME, &mut name_buf)
                                .is_ok()
                            {
                                if let Some(raw) = registers::decode_ascii_board_name(&name_buf) {
                                    if !raw.is_empty() {
                                        board_name = raw;
                                    }
                                    break;
                                }
                            }
                        }
                        let _ = self.event_tx.send(UiEvent::NodeDiscovered(DiscoveredNode {
                            node_id,
                            model_number: model,
                            fw_version: 1,
                            uid: [0u8; 12],
                            board_name,
                        }));
                        discovered_ids.push(node_id);
                        found += 1;
                    }
                    continue;
                }
                let mut model_buf = [0u8; 2];
                if client.transport_mut().read(node_id, registers::REG_MODEL_NUMBER, &mut model_buf).is_ok() {
                    let model = u16::from_le_bytes(model_buf);
                    let mut fw_buf = [0u8; 1];
                    let fw_version = if client.transport_mut().read(node_id, registers::REG_FIRMWARE_VERSION, &mut fw_buf).is_ok() {
                        fw_buf[0]
                    } else {
                        1
                    };
                    let mut uid = [0u8; 12];
                    let _ = client.transport_mut().read(node_id, registers::REG_HARDWARE_UID, &mut uid);
                    let mut name_buf = [0u8; 15];
                    let board_name = if client
                        .transport_mut()
                        .read(node_id, registers::REG_BOARD_NAME, &mut name_buf)
                        .is_ok()
                    {
                        let end = name_buf.iter().position(|&b| b == 0).unwrap_or(name_buf.len());
                        String::from_utf8_lossy(&name_buf[..end]).trim().to_string()
                    } else {
                        String::new()
                    };
                    let _ = self.event_tx.send(UiEvent::NodeDiscovered(DiscoveredNode {
                        node_id,
                        model_number: model,
                        fw_version,
                        uid,
                        board_name,
                    }));
                    discovered_ids.push(node_id);
                    found += 1;
                }
            }
            self.known_bridge_nodes = discovered_ids;
            let _ = self.event_tx.send(UiEvent::BusScanComplete { found_count: found });
            let _ = self.event_tx.send(UiEvent::Status(format!("Bus scan complete: found {found} node(s)")));
        } else if matches!(self.active_transport, Some(TransportConfig::ProbeRs { .. })) {
            // SWD probe connects at the debug/MCU layer where a brand-new board has no BareFOC app yet.
            let _ = self.event_tx.send(UiEvent::BusScanComplete { found_count: 0 });
            let _ = self.event_tx.send(UiEvent::Status(
                "SWD target connected — no BareFOC firmware detected; select a board config to build & flash".to_string(),
            ));
        } else {
            let node = DiscoveredNode {
                node_id: 1,
                model_number: 0x0100,
                fw_version: 0x01,
                uid: [0x32, 0x58, 0x30, 0x36, 0x35, 0x30, 0x18, 0x00, 0x24, 0x00, 0x48, 0x00],
                board_name: String::new(),
            };
            let _ = self.event_tx.send(UiEvent::NodeDiscovered(node));
            let _ = self.event_tx.send(UiEvent::BusScanComplete { found_count: 1 });
            let _ = self.event_tx.send(UiEvent::Status("Found 1 actuator node (Node 1)".to_string()));
            self.record_sniffer(
                PacketDirection::NodeToHost,
                SnifferProtocol::MultiBus,
                &[0xFF, 0xFF, 0xFD, 0x00, 0x01],
                "SCAN_PING_REPLY node=1",
            );
        }
    }

    fn should_pause_bridge_scan(&self) -> bool {
        self.flash_in_progress
            || self.calib_2d_poll_node.is_some()
            || self.active_homing.is_some()
            || !self.armed_nodes.is_empty()
    }

    /// Lightweight periodic multi-drop bridge scan reusing the existing open
    /// transport handle. Automatically pauses when armed, calibrating, homing,
    /// or flashing, and ignores transient read errors without incrementing
    /// `consecutive_read_errors`.
    fn auto_scan_bridge_nodes(&mut self) {
        if self.should_pause_bridge_scan() {
            return;
        }
        let Some(client) = &mut self.client else {
            return;
        };
        let is_multidrop = matches!(
            client.transport_mut(),
            HardwareTransport::Passthrough(_)
                | HardwareTransport::I2c(_)
                | HardwareTransport::I3c(_)
                | HardwareTransport::Can(_)
        );
        if !is_multidrop {
            return;
        }
        let use_mb = matches!(
            client.transport_mut(),
            HardwareTransport::Passthrough(_)
                | HardwareTransport::I2c(_)
                | HardwareTransport::I3c(_)
        );

        // Extra hardware safety check: if the active node reports MB_ENABLE != 0,
        // pause background scanning even if armed externally.
        if use_mb {
            let active = client.node();
            let mut en_buf = [0u8; 1];
            if client
                .transport_mut()
                .read(active, registers::MB_ENABLE, &mut en_buf)
                .is_ok()
                && en_buf[0] != 0
            {
                return;
            }
        }

        let mut candidate_ids: Vec<u8> = match client.transport_mut() {
            #[cfg(not(target_arch = "wasm32"))]
            HardwareTransport::Passthrough(pt) => {
                let bus_id = pt.bus_id();
                match pt.scan_bus(bus_id) {
                    Ok(addrs) => addrs.into_iter().filter(|a| (0x08..=0x77).contains(a)).collect(),
                    Err(_) => return,
                }
            }
            _ => {
                let mut ids = vec![1u8, 2, 3, 4, 0x20, 0x21, 0x30, 0x40];
                for &known in &self.known_bridge_nodes {
                    if !ids.contains(&known) {
                        ids.push(known);
                    }
                }
                if use_mb {
                    ids.retain(|a| (0x08..=0x77).contains(a));
                } else {
                    ids.retain(|a| *a != 0 && *a <= 0x7F);
                }
                ids
            }
        };
        candidate_ids.sort_unstable();
        candidate_ids.dedup();

        let mut nodes = Vec::new();
        let mut seen_ids = Vec::new();
        for node_id in candidate_ids {
            let already_known = self.known_bridge_nodes.contains(&node_id);
            if use_mb {
                let mut nm = [0u8; 1];
                let mut addr_b = [0u8; 1];
                let nm_ok = client
                    .transport_mut()
                    .read(node_id, registers::MB_NUM_MOTORS, &mut nm)
                    .is_ok();
                let addr_ok = client
                    .transport_mut()
                    .read(node_id, registers::MB_MOTOR_ADDRESS, &mut addr_b)
                    .is_ok();
                if nm_ok || addr_ok {
                    let model = if nm[0] == 4 { 0x0004 } else { 0x0503 };
                    let mut board_name = String::new();
                    if !already_known {
                        let mut name_buf = [0u8; 16];
                        if client
                            .transport_mut()
                            .read(node_id, registers::MB_BOARD_NAME, &mut name_buf)
                            .is_ok()
                        {
                            if let Some(raw) = registers::decode_ascii_board_name(&name_buf) {
                                board_name = raw;
                            }
                        }
                    }
                    seen_ids.push(node_id);
                    nodes.push(DiscoveredNode {
                        node_id,
                        model_number: model,
                        fw_version: 1,
                        uid: [0u8; 12],
                        board_name,
                    });
                }
            } else {
                let mut model_buf = [0u8; 2];
                if client
                    .transport_mut()
                    .read(node_id, registers::REG_MODEL_NUMBER, &mut model_buf)
                    .is_ok()
                {
                    let model = u16::from_le_bytes(model_buf);
                    let mut fw_version = 1u8;
                    let mut uid = [0u8; 12];
                    let mut board_name = String::new();
                    if !already_known {
                        let mut fw_buf = [0u8; 1];
                        if client
                            .transport_mut()
                            .read(node_id, registers::REG_FIRMWARE_VERSION, &mut fw_buf)
                            .is_ok()
                        {
                            fw_version = fw_buf[0];
                        }
                        let _ = client
                            .transport_mut()
                            .read(node_id, registers::REG_HARDWARE_UID, &mut uid);
                        let mut name_buf = [0u8; 15];
                        if client
                            .transport_mut()
                            .read(node_id, registers::REG_BOARD_NAME, &mut name_buf)
                            .is_ok()
                        {
                            let end = name_buf
                                .iter()
                                .position(|&b| b == 0)
                                .unwrap_or(name_buf.len());
                            board_name = String::from_utf8_lossy(&name_buf[..end]).trim().to_string();
                        }
                    }
                    seen_ids.push(node_id);
                    nodes.push(DiscoveredNode {
                        node_id,
                        model_number: model,
                        fw_version,
                        uid,
                        board_name,
                    });
                }
            }
        }

        // Preserve previously known IDs that are still tracked by the UI's 3-strike logic
        for &known in &self.known_bridge_nodes {
            if !seen_ids.contains(&known) {
                seen_ids.push(known);
            }
        }
        self.known_bridge_nodes = seen_ids;
        let _ = self.event_tx.send(UiEvent::BridgeNodesRefreshed { nodes });
    }

    fn tick_telemetry(&mut self) {
        let elapsed = self.start_time.elapsed().as_secs_f64();
        let mut finished_calib_2d_node: Option<u8> = None;

        if let Some(client) = &mut self.client {
            let finite = |v: f32| if !v.is_finite() || v.abs() < 1e-6 { 0.0 } else { v };
            let use_multibus_map = matches!(
                client.transport_mut(),
                HardwareTransport::Passthrough(_)
                    | HardwareTransport::I2c(_)
                    | HardwareTransport::I3c(_)
            );
            let (pos_res, vel, cur, iq, id, bus_v, bus_i, temp_mos, temp_mcu, crc_errs, active_n, mag_xyz, mag_norm, slot_mags) =
                if use_multibus_map {
                    let pos_res = client.read_f32(registers::MB_ANGLE);
                    if pos_res.is_err() {
                        (pos_res, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0u16, self.sim_motor_count.clamp(1, 4), None, 0.0, [(None, 0.0f32); 4])
                    } else {
                        let active_node = client.node();
                        // Throttle 3D Hall MB_MAG_SLOT0..3 reads to 5 Hz (200 ms) so
                        // passthrough I2C isn't hammered and Sensors UI stays rock-steady.
                        if self.cached_mag_node != active_node {
                            self.cached_mag_node = active_node;
                            self.cached_slot_mags = [(None, 0.0); 4];
                            self.cached_slot_addrs = [0; 4];
                            self.cached_slot_types = [0; 4];
                            self.cached_sensor_bus_freq_hz = None;
                            self.cached_bus_voltage_v = None;
                            self.cached_scan_addrs = None;
                            self.cached_scan_health = None;
                            self.last_mag_poll_s = -1.0;
                        }
                        let vel = finite(client.read_f32(registers::MB_VELOCITY).unwrap_or(0.0));
                        let iq = finite(client.read_f32(registers::MB_CURRENT_Q).unwrap_or(0.0));
                        let id = finite(client.read_f32(registers::MB_CURRENT_D).unwrap_or(0.0));
                        let bus_v = match client.read_f32(registers::MB_PRESENT_BUS_VOLTAGE) {
                            Ok(v) => {
                                let v = finite(v);
                                if v > 0.1 {
                                    self.cached_bus_voltage_v = Some(v);
                                }
                                v
                            }
                            Err(_) => self.cached_bus_voltage_v.unwrap_or(0.0),
                        };
                        let temp = finite(client.read_f32(registers::MB_PRESENT_TEMPERATURE).unwrap_or(0.0));
                        let n_mot = client.read_u8(registers::MB_NUM_MOTORS).unwrap_or(1) as usize;
                        if self.last_mag_poll_s < 0.0 || (elapsed - self.last_mag_poll_s) >= 0.20 {
                            self.last_mag_poll_s = elapsed;
                            let mut freq_raw = [0u8; 4];
                            if client.transport_mut().read(active_node, registers::MB_SENSOR_BUS_FREQ_HZ, &mut freq_raw).is_ok() {
                                let hz = u32::from_le_bytes(freq_raw);
                                if (10_000..=1_000_000).contains(&hz) {
                                    self.cached_sensor_bus_freq_hz = Some(hz);
                                }
                            }
                            let mut cnt_raw = [0u8; 4];
                            if client.transport_mut().read(active_node, registers::MB_SCAN_SENSOR_COUNT, &mut cnt_raw).is_ok() {
                                let cnt = cnt_raw[0] as usize;
                                if cnt <= 4 {
                                    let mut found = Vec::with_capacity(cnt);
                                    let mut health = Vec::with_capacity(cnt);
                                    for i in 0..cnt {
                                        let mut rec = [0u8; 4];
                                        if client.transport_mut().read(active_node, registers::MB_SCAN_SENSOR0 + (i as u16) * 4, &mut rec).is_ok() {
                                            if (1..=10).contains(&rec[0]) && (0x08..=0x7F).contains(&rec[1]) {
                                                let (_, flags) = registers::unpack_scan_byte2(rec[2]);
                                                found.push(rec[1]);
                                                health.push((rec[1], flags));
                                            }
                                        }
                                    }
                                    self.cached_scan_addrs = Some(found);
                                    self.cached_scan_health = Some(health);
                                }
                            }
                            let slot_offs = [
                                registers::MB_MAG_SLOT0,
                                registers::MB_MAG_SLOT1,
                                registers::MB_MAG_SLOT2,
                                registers::MB_MAG_SLOT3,
                            ];
                            for (idx, &off) in slot_offs.iter().enumerate() {
                                let mut type_raw = [0u8; 4];
                                if client.transport_mut().read(active_node, registers::MB_SENSOR0_TYPE + (idx as u16) * 4, &mut type_raw).is_ok() {
                                    let t = type_raw[0];
                                    if t <= 10 {
                                        self.cached_slot_types[idx] = t;
                                    }
                                }
                                let mut addr_raw = [0u8; 4];
                                if client.transport_mut().read(active_node, registers::MB_SENSOR0_BUS_ADDR + (idx as u16) * 4, &mut addr_raw).is_ok() {
                                    let a = addr_raw[0];
                                    if a == 0 || (0x08..=0x7F).contains(&a) {
                                        self.cached_slot_addrs[idx] = a;
                                    }
                                }
                                let mut mag_raw = [0u8; 16];
                                if client.transport_mut().read(active_node, off, &mut mag_raw).is_ok() {
                                    let bx = finite(f32::from_le_bytes([mag_raw[0], mag_raw[1], mag_raw[2], mag_raw[3]]));
                                    let by = finite(f32::from_le_bytes([mag_raw[4], mag_raw[5], mag_raw[6], mag_raw[7]]));
                                    let bz = finite(f32::from_le_bytes([mag_raw[8], mag_raw[9], mag_raw[10], mag_raw[11]]));
                                    let bn = finite(f32::from_le_bytes([mag_raw[12], mag_raw[13], mag_raw[14], mag_raw[15]]));
                                    let in_range = bn >= 0.0
                                        && bn <= 500.0
                                        && bx.abs() <= 500.0
                                        && by.abs() <= 500.0
                                        && bz.abs() <= 500.0;
                                    if in_range {
                                        self.cached_slot_mags[idx] = (Some([bx, by, bz]), bn);
                                    } else {
                                        self.cached_slot_mags[idx] = (None, 0.0);
                                    }
                                }
                            }
                        }
                        let slot_mags = self.cached_slot_mags;
                        let first_mag = slot_mags
                            .iter()
                            .copied()
                            .find(|(xyz, _)| xyz.is_some())
                            .unwrap_or((None, 0.0));
                        // Poll active 2-DOF calibration progress at ~5 Hz.
                        if let Some(calib_node) = self.calib_2d_poll_node {
                            if self.last_calib_2d_poll_s < 0.0 || (elapsed - self.last_calib_2d_poll_s) >= 0.20 {
                                self.last_calib_2d_poll_s = elapsed;
                                let mut st_buf = [0u8; 1];
                                let mut prog_buf = [0u8; 4];
                                let mut rays_buf = [0u8; 1];
                                let mut a_buf = [0u8; 4];
                                let mut b_buf = [0u8; 4];
                                let state = client
                                    .transport_mut()
                                    .read(calib_node, registers::MB_CALIB_STATE, &mut st_buf)
                                    .map(|_| st_buf[0])
                                    .unwrap_or(0);
                                let progress = client
                                    .transport_mut()
                                    .read(calib_node, registers::MB_CALIB_PROGRESS, &mut prog_buf)
                                    .map(|_| finite(f32::from_le_bytes(prog_buf)))
                                    .unwrap_or(0.0);
                                let rays_done = client
                                    .transport_mut()
                                    .read(calib_node, registers::MB_CALIB_2D_RAY_PROGRESS, &mut rays_buf)
                                    .map(|_| rays_buf[0])
                                    .unwrap_or(0);
                                let alpha_rad = client
                                    .transport_mut()
                                    .read(calib_node, registers::MB_JOINT_ANGLE_ALPHA, &mut a_buf)
                                    .map(|_| finite(f32::from_le_bytes(a_buf)))
                                    .unwrap_or(0.0);
                                let beta_rad = client
                                    .transport_mut()
                                    .read(calib_node, registers::MB_JOINT_ANGLE_BETA, &mut b_buf)
                                    .map(|_| finite(f32::from_le_bytes(b_buf)))
                                    .unwrap_or(0.0);
                                let _ = self.event_tx.send(UiEvent::Calib2DStatus {
                                    node_id: calib_node,
                                    state,
                                    progress,
                                    rays_done,
                                    alpha_rad,
                                    beta_rad,
                                });
                                if rays_done != self.calib_2d_last_ray_progress && rays_done > 0 {
                                    self.calib_2d_last_ray_progress = rays_done;
                                    if !self.calib_2d_live_center_loaded {
                                        let mut ca_buf = [0u8; 4];
                                        let mut cb_buf = [0u8; 4];
                                        let ca_ok = client
                                            .transport_mut()
                                            .read(calib_node, registers::MB_BOUNDARY_CENTER_ALPHA, &mut ca_buf)
                                            .ok()
                                            .filter(|_| ca_buf != [0xFF; 4])
                                            .map(|_| finite(f32::from_le_bytes(ca_buf)));
                                        let cb_ok = client
                                            .transport_mut()
                                            .read(calib_node, registers::MB_BOUNDARY_CENTER_BETA, &mut cb_buf)
                                            .ok()
                                            .filter(|_| cb_buf != [0xFF; 4])
                                            .map(|_| finite(f32::from_le_bytes(cb_buf)));
                                        if let (Some(ca), Some(cb)) = (ca_ok, cb_ok) {
                                            self.calib_2d_live_center_rad = [ca, cb];
                                            self.calib_2d_live_center_loaded = true;
                                        }
                                    }
                                    let mut updated_any = false;
                                    for i in 0..16usize {
                                        if client
                                            .transport_mut()
                                            .write(calib_node, registers::MB_BOUNDARY_RAY_INDEX, &[i as u8])
                                            .is_ok()
                                        {
                                            // Match read_boundary_lut_2d settle delay so live rays read distinctly.
                                            std::thread::sleep(std::time::Duration::from_millis(50));
                                            let mut r_buf = [0u8; 4];
                                            if client
                                                .transport_mut()
                                                .read(calib_node, registers::MB_BOUNDARY_RAY_RADIUS, &mut r_buf)
                                                .is_ok()
                                                && r_buf != [0xFF; 4]
                                            {
                                                let r = finite(f32::from_le_bytes(r_buf)).max(0.0);
                                                if (r - self.calib_2d_live_radii_rad[i]).abs() > 1e-4 {
                                                    self.calib_2d_live_radii_rad[i] = r;
                                                    updated_any = true;
                                                }
                                            }
                                        }
                                    }
                                    if updated_any {
                                        let _ = self.event_tx.send(UiEvent::BoundaryLut2DData {
                                            node_id: calib_node,
                                            enabled: false,
                                            center_alpha_rad: self.calib_2d_live_center_rad[0],
                                            center_beta_rad: self.calib_2d_live_center_rad[1],
                                            margin_rad: self.calib_2d_live_margin_rad,
                                            radii_rad: self.calib_2d_live_radii_rad,
                                        });
                                    }
                                }
                                if state == 0 && (progress >= 0.99 || rays_done >= 16) {
                                    self.calib_2d_poll_node = None;
                                    finished_calib_2d_node = Some(calib_node);
                                }
                            }
                        }
                        (pos_res, vel, iq, iq, id, bus_v, 0.0, temp, temp, 0u16, n_mot.clamp(1, 4), first_mag.0, first_mag.1, slot_mags)
                    }
                } else {
                    let pos_res = client.read_f32(registers::REG_PRESENT_POSITION);
                    if pos_res.is_err() {
                        (pos_res, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0u16, self.sim_motor_count.clamp(1, 4), None, 0.0, [(None, 0.0f32); 4])
                    } else {
                        let vel = finite(client.read_f32(registers::REG_PRESENT_VELOCITY).unwrap_or(0.0));
                        let cur = finite(client.read_f32(registers::REG_PRESENT_CURRENT).unwrap_or(0.0));
                        let iq = finite(client.read_f32(registers::REG_FOC_IQ_MEASURED).unwrap_or(cur));
                        let id = finite(client.read_f32(registers::REG_FOC_ID_MEASURED).unwrap_or(0.0));
                        let bus_v = match client.read_f32(registers::REG_PRESENT_BUS_VOLTAGE) {
                            Ok(v) => {
                                let v = finite(v);
                                if v > 0.1 {
                                    self.cached_bus_voltage_v = Some(v);
                                }
                                v
                            }
                            Err(_) => self.cached_bus_voltage_v.unwrap_or(0.0),
                        };
                        let bus_i = finite(client.read_f32(registers::REG_PRESENT_BUS_CURRENT).unwrap_or(0.0));
                        let temp_mos = client.read_u16(registers::REG_PRESENT_TEMPERATURE).unwrap_or(0) as f32;
                        let temp_mcu = client
                            .read_u16(registers::REG_PRESENT_TEMP_MCU)
                            .map(|v| v as f32)
                            .unwrap_or(temp_mos);
                        let crc_errs = client.read_u16(registers::REG_SENSOR_CRC_ERRORS).unwrap_or(0);
                        (pos_res, vel, cur, iq, id, bus_v, bus_i, temp_mos, temp_mcu, crc_errs, self.sim_motor_count.clamp(1, 4), None, 0.0, [(None, 0.0f32); 4])
                    }
                };

            let pos = match pos_res {
                Ok(v) => {
                    self.consecutive_read_errors = 0;
                    finite(v)
                }
                Err(e) => {
                    self.consecutive_read_errors = self.consecutive_read_errors.saturating_add(1);
                    if self.consecutive_read_errors == 3 {
                        let _ = self.event_tx.send(UiEvent::Error(format!(
                            "Telemetry read failed 3x consecutively (keeping link open): {e}"
                        )));
                    } else if self.consecutive_read_errors == 10 {
                        let _ = self.event_tx.send(UiEvent::Status(format!(
                            "Telemetry link degraded (10 consecutive read errors): {e}"
                        )));
                    }
                    return;
                }
            };
            self.sim_pos = pos;
            self.sim_vel = vel;

            let m_count = active_n.clamp(1, 4);
            let s_count = active_n.max(self.sim_sensor_count).clamp(1, 4);
            let mut sensor_angles = [0.0f32; 4];
            let mut motor_positions = [0.0f32; 4];
            let mut motor_velocities = [0.0f32; 4];
            sensor_angles[0] = pos;
            motor_positions[0] = pos;
            motor_velocities[0] = vel;

            let mut dyn_sensor_angles = vec![0.0f32; s_count];
            dyn_sensor_angles[0] = pos;
            let mut dyn_sensor_mag_fields = vec![0.0f32; s_count];
            let mut dyn_sensor_mag_xyz = vec![None; s_count];
            let mut dyn_sensor_bus_addrs = vec![0u8; s_count];
            let mut dyn_sensor_types = vec![0u8; s_count];
            let mut sensor_mag_fields = [0.0f32; 4];
            for idx in 0..4usize {
                sensor_mag_fields[idx] = slot_mags[idx].1;
                if idx < s_count {
                    dyn_sensor_mag_fields[idx] = slot_mags[idx].1;
                    dyn_sensor_mag_xyz[idx] = slot_mags[idx].0;
                    dyn_sensor_bus_addrs[idx] = self.cached_slot_addrs[idx];
                    dyn_sensor_types[idx] = self.cached_slot_types[idx];
                }
            }
            let mut dyn_sensor_crc_errors = vec![0u16; s_count];
            dyn_sensor_crc_errors[0] = crc_errs;
            let mut dyn_motor_positions = vec![0.0f32; m_count];
            let mut dyn_motor_velocities = vec![0.0f32; m_count];
            let mut dyn_motor_iq = vec![0.0f32; m_count];
            let mut dyn_motor_id = vec![0.0f32; m_count];
            dyn_motor_positions[0] = pos;
            dyn_motor_velocities[0] = vel;
            dyn_motor_iq[0] = iq;
            dyn_motor_id[0] = id;

            let sample = TelemetryData {
                timestamp_s: elapsed,
                node_id: client.node(),
                present_position: pos,
                goal_position: self.sim_target_pos,
                present_velocity: vel,
                goal_velocity: self.sim_target_vel,
                present_current: cur,
                goal_current: 0.0,
                foc_iq: iq,
                foc_id: id,
                phase_u: 0.0,
                phase_v: 0.0,
                phase_w: 0.0,
                bus_voltage: bus_v,
                bus_current: bus_i,
                temp_mosfet: temp_mos,
                temp_mcu,
                mag_field_magnitude: mag_norm,
                mag_xyz,
                mag_status_flags: 0x00,
                sensor_crc_errors: crc_errs,
                sensor_angles,
                sensor_mag_fields,
                motor_positions,
                motor_velocities,
                dyn_sensor_angles,
                dyn_sensor_mag_fields,
                dyn_sensor_mag_xyz,
                dyn_sensor_bus_addrs,
                dyn_sensor_types,
                sensor_bus_freq_hz: self.cached_sensor_bus_freq_hz,
                scanned_sensor_addrs: self.cached_scan_addrs.clone(),
                scanned_sensor_health: self.cached_scan_health.clone(),
                dyn_sensor_crc_errors,
                dyn_motor_positions,
                dyn_motor_velocities,
                dyn_motor_iq,
                dyn_motor_id,
                active_motor_count: m_count,
                active_sensor_count: s_count,
            };
            let _ = self.event_tx.send(UiEvent::Telemetry(sample));
            // Exit client borrow before invoking read_boundary_lut_2d.
            let _ = finished_calib_2d_node;
        }
        if let Some(node) = finished_calib_2d_node {
            self.read_boundary_lut_2d(node);
            return;
        }
        if self.client.is_some() {
            return;
        }

        let is_armed = self.sim_table[registers::REG_TORQUE_ENABLE as usize] != 0;
        let m_count = self.sim_motor_count.max(1).min(self.sim_motor_pos.len());
        let s_count = self.sim_sensor_count.max(1);
        for slot in 0..m_count {
            let enabled = self.sim_motor_enabled.get(slot).copied().unwrap_or(true);
            if enabled && (is_armed || self.sim_motor_open_loop[slot]) {
                if self.sim_motor_vel_mode[slot] {
                    self.sim_motor_vel[slot] +=
                        (self.sim_motor_target_vel[slot] - self.sim_motor_vel[slot]) * 0.2;
                    self.sim_motor_pos[slot] += self.sim_motor_vel[slot] * 0.016;
                    self.sim_motor_target_pos[slot] = self.sim_motor_pos[slot];
                } else {
                    let pos_diff = self.sim_motor_target_pos[slot] - self.sim_motor_pos[slot];
                    self.sim_motor_vel[slot] = (pos_diff * 12.0).clamp(-150.0, 150.0);
                    self.sim_motor_pos[slot] += self.sim_motor_vel[slot] * 0.016;
                }
            } else {
                self.sim_motor_vel[slot] *= 0.95;
                self.sim_motor_pos[slot] += self.sim_motor_vel[slot] * 0.016;
            }
        }
        if let Some(mut job) = self.active_homing.take() {
            if let Some((offset_rad, min_deg, max_deg, msg)) = job.step_sim(
                0.016,
                &mut self.sim_motor_pos,
                &mut self.sim_motor_vel,
                &mut self.sim_motor_target_pos,
                &mut self.sim_motor_target_vel,
                &mut self.sim_motor_vel_mode,
                &self.event_tx,
            ) {
                let _ = write_bytes_to_target(
                    &mut self.client,
                    &mut self.sim_table,
                    1,
                    registers::REG_HOMING_OFFSET,
                    &offset_rad.to_le_bytes(),
                );
                let _ = write_bytes_to_target(
                    &mut self.client,
                    &mut self.sim_table,
                    1,
                    registers::REG_MIN_POSITION_LIMIT,
                    &min_deg.to_radians().to_le_bytes(),
                );
                let _ = write_bytes_to_target(
                    &mut self.client,
                    &mut self.sim_table,
                    1,
                    registers::REG_MAX_POSITION_LIMIT,
                    &max_deg.to_radians().to_le_bytes(),
                );
                let _ = self.event_tx.send(UiEvent::HomingComplete {
                    joint_index: job.joint_index,
                    success: true,
                    homing_offset_rad: offset_rad,
                    min_limit_deg: min_deg,
                    max_limit_deg: max_deg,
                    message: msg,
                });
            } else {
                self.active_homing = Some(job);
            }
        }
        let active = self.sim_active_slot.min(m_count - 1);
        self.sim_pos = self.sim_motor_pos[active];
        self.sim_vel = self.sim_motor_vel[active];

        let pos_idx = registers::REG_PRESENT_POSITION as usize;
        let vel_idx = registers::REG_PRESENT_VELOCITY as usize;
        let cur_idx = registers::REG_PRESENT_CURRENT as usize;
        let iq_idx = registers::REG_FOC_IQ_MEASURED as usize;
        let id_idx = registers::REG_FOC_ID_MEASURED as usize;

        self.sim_table[pos_idx..pos_idx + 4].copy_from_slice(&self.sim_pos.to_le_bytes());
        self.sim_table[vel_idx..vel_idx + 4].copy_from_slice(&self.sim_vel.to_le_bytes());

        let iq = if is_armed { (self.sim_vel * 0.02).clamp(-3.0, 3.0) } else { 0.0 };
        let id: f32 = 0.02;
        self.sim_table[cur_idx..cur_idx + 4].copy_from_slice(&iq.to_le_bytes());
        self.sim_table[iq_idx..iq_idx + 4].copy_from_slice(&iq.to_le_bytes());
        self.sim_table[id_idx..id_idx + 4].copy_from_slice(&id.to_le_bytes());

        let theta_e = self.sim_pos * 7.0;
        let v_mod = if is_armed { 0.45 } else { 0.0 };
        let phase_u = v_mod * theta_e.cos() * 12.0;
        let phase_v = v_mod * (theta_e - 2.09439).cos() * 12.0;
        let phase_w = v_mod * (theta_e + 2.09439).cos() * 12.0;

        let dyn_motor_positions = self.sim_motor_pos[..m_count].to_vec();
        let dyn_motor_velocities = self.sim_motor_vel[..m_count].to_vec();
        let dyn_motor_iq: Vec<f32> = (0..m_count)
            .map(|slot| if is_armed { (self.sim_motor_vel[slot] * 0.02).clamp(-3.0, 3.0) } else { 0.0 })
            .collect();
        let dyn_motor_id = vec![id; m_count];
        let mut dyn_sensor_angles = Vec::with_capacity(s_count);
        let mut dyn_sensor_mag_fields = Vec::with_capacity(s_count);
        let dyn_sensor_crc_errors = vec![0u16; s_count];
        for s in 0..s_count {
            let angle = if s < m_count {
                self.sim_motor_pos[s]
            } else {
                let parent_m = (s - m_count) % m_count;
                self.sim_motor_pos[parent_m] / 3.0
            };
            dyn_sensor_angles.push(angle);
            dyn_sensor_mag_fields.push(43.5 - (s as f32 * 1.4).rem_euclid(7.0));
        }

        let mut sensor_angles = [0.0f32; 4];
        let mut sensor_mag_fields = [42.0f32; 4];
        let mut motor_positions = [0.0f32; 4];
        let mut motor_velocities = [0.0f32; 4];
        for i in 0..4 {
            if let Some(&v) = dyn_sensor_angles.get(i) {
                sensor_angles[i] = v;
            }
            if let Some(&v) = dyn_sensor_mag_fields.get(i) {
                sensor_mag_fields[i] = v;
            }
            if let Some(&v) = dyn_motor_positions.get(i) {
                motor_positions[i] = v;
            }
            if let Some(&v) = dyn_motor_velocities.get(i) {
                motor_velocities[i] = v;
            }
        }

        let sample = TelemetryData {
            timestamp_s: elapsed,
            node_id: 1,
            present_position: self.sim_pos,
            goal_position: self.sim_target_pos,
            present_velocity: self.sim_vel,
            goal_velocity: self.sim_target_vel,
            present_current: iq,
            goal_current: 0.0,
            foc_iq: iq,
            foc_id: id,
            phase_u,
            phase_v,
            phase_w,
            bus_voltage: 12.35,
            bus_current: (iq.abs() * 0.85).max(0.05),
            temp_mosfet: 36.5,
            temp_mcu: 34.0,
            mag_field_magnitude: 42.5,
            mag_xyz: None,
            mag_status_flags: 0x01,
            sensor_crc_errors: 0,
            sensor_angles,
            sensor_mag_fields,
            motor_positions,
            motor_velocities,
            dyn_sensor_angles,
            dyn_sensor_mag_fields,
            dyn_sensor_mag_xyz: Vec::new(),
            dyn_sensor_bus_addrs: Vec::new(),
            dyn_sensor_types: Vec::new(),
            sensor_bus_freq_hz: None,
            scanned_sensor_addrs: None,
            scanned_sensor_health: None,
            dyn_sensor_crc_errors,
            dyn_motor_positions,
            dyn_motor_velocities,
            dyn_motor_iq,
            dyn_motor_id,
            active_motor_count: m_count,
            active_sensor_count: s_count,
        };

        let _ = self.event_tx.send(UiEvent::Telemetry(sample));
    }

    fn record_sniffer(&self, direction: PacketDirection, protocol: SnifferProtocol, raw: &[u8], summary: &str) {
        let packet = SnifferPacket {
            timestamp_s: self.start_time.elapsed().as_secs_f64(),
            protocol,
            direction,
            raw_bytes: raw.to_vec(),
            summary: summary.to_string(),
        };
        let _ = self.event_tx.send(UiEvent::SnifferFrame(packet));
    }
}

#[cfg(not(target_arch = "wasm32"))]
#[inline]
/// Executes the hardened MultiBus emergency-stop write sequence on a single node:
/// 1. `MB_ENABLE_ALL = 0` (`0x0008`)
/// 2. `MB_CALIB_COMMAND = 2` (abort) (`0x0208`)
/// 3. For each slot `0..4`: `MB_MOTOR_SELECT = slot`, `MB_ENABLE = 0`, `MB_TARGET = 0.0`
/// 4. Final `MB_ENABLE_ALL = 0` (`0x0008`)
///
/// Continues executing all remaining writes even if an individual write fails,
/// returning every `(register_addr, error_message)` encountered.
pub fn execute_multibus_estop<F>(node_id: u8, mut write: F) -> Vec<(u16, String)>
where
    F: FnMut(u8, u16, &[u8]) -> Result<(), String>,
{
    let mut errors = Vec::new();
    let zero_target = 0.0f32.to_le_bytes();

    if let Err(e) = write(node_id, registers::MB_ENABLE_ALL, &[0]) {
        errors.push((registers::MB_ENABLE_ALL, e));
    }
    if let Err(e) = write(node_id, registers::MB_CALIB_COMMAND, &[2]) {
        errors.push((registers::MB_CALIB_COMMAND, e));
    }
    for slot in 0u8..4 {
        if let Err(e) = write(node_id, registers::MB_MOTOR_SELECT, &[slot]) {
            errors.push((registers::MB_MOTOR_SELECT, e));
        }
        if let Err(e) = write(node_id, registers::MB_ENABLE, &[0]) {
            errors.push((registers::MB_ENABLE, e));
        }
        if let Err(e) = write(node_id, registers::MB_TARGET, &zero_target) {
            errors.push((registers::MB_TARGET, e));
        }
    }
    if let Err(e) = write(node_id, registers::MB_ENABLE_ALL, &[0]) {
        errors.push((registers::MB_ENABLE_ALL, e));
    }
    errors
}

fn is_multibus_transport(transport: &HardwareTransport) -> bool {
    matches!(
        transport,
        HardwareTransport::Passthrough(_)
            | HardwareTransport::I2c(_)
            | HardwareTransport::I3c(_)
    )
}

#[cfg(not(target_arch = "wasm32"))]
fn read_bytes_from_target(
    client: &mut Option<ControlTableClient<HardwareTransport>>,
    sim_table: &[u8],
    node_id: u8,
    addr: u16,
    out: &mut [u8],
) {
    if let Some(c) = client {
        if c.transport_mut().read(node_id, addr, out).is_err() {
            // Do not silently fabricate data from sim_table on real hardware errors.
            out.fill(0);
        }
        return;
    }
    let idx = addr as usize;
    if idx + out.len() <= sim_table.len() {
        out.copy_from_slice(&sim_table[idx..idx + out.len()]);
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn write_bytes_to_target(
    client: &mut Option<ControlTableClient<HardwareTransport>>,
    sim_table: &mut [u8],
    node_id: u8,
    addr: u16,
    data: &[u8],
) -> Result<(), String> {
    if let Some(c) = client {
        c.transport_mut()
            .write(node_id, addr, data)
            .map_err(|e| format!("Register write 0x{addr:04X} failed: {e}"))?;
    } else {
        let idx = addr as usize;
        if idx + data.len() <= sim_table.len() {
            sim_table[idx..idx + data.len()].copy_from_slice(data);
        }
    }
    Ok(())
}

#[cfg(not(target_arch = "wasm32"))]
fn read_f32_target(
    client: &mut Option<ControlTableClient<HardwareTransport>>,
    sim_table: &[u8],
    node_id: u8,
    addr: u16,
) -> f32 {
    let mut buf = [0u8; 4];
    read_bytes_from_target(client, sim_table, node_id, addr, &mut buf);
    f32::from_le_bytes(buf)
}

#[cfg(not(target_arch = "wasm32"))]
fn read_u32_target(
    client: &mut Option<ControlTableClient<HardwareTransport>>,
    sim_table: &[u8],
    node_id: u8,
    addr: u16,
) -> u32 {
    let mut buf = [0u8; 4];
    read_bytes_from_target(client, sim_table, node_id, addr, &mut buf);
    u32::from_le_bytes(buf)
}

#[cfg(not(target_arch = "wasm32"))]
fn read_u16_target(
    client: &mut Option<ControlTableClient<HardwareTransport>>,
    sim_table: &[u8],
    node_id: u8,
    addr: u16,
) -> u16 {
    let mut buf = [0u8; 2];
    read_bytes_from_target(client, sim_table, node_id, addr, &mut buf);
    u16::from_le_bytes(buf)
}

#[cfg(not(target_arch = "wasm32"))]
fn read_u8_target(
    client: &mut Option<ControlTableClient<HardwareTransport>>,
    sim_table: &[u8],
    node_id: u8,
    addr: u16,
) -> u8 {
    let mut buf = [0u8; 1];
    read_bytes_from_target(client, sim_table, node_id, addr, &mut buf);
    buf[0]
}

#[cfg(not(target_arch = "wasm32"))]
fn read_ascii_z(
    client: &mut Option<ControlTableClient<HardwareTransport>>,
    sim_table: &[u8],
    node_id: u8,
    addr: u16,
    len: usize,
) -> String {
    let mut buf = vec![0u8; len];
    read_bytes_from_target(client, sim_table, node_id, addr, &mut buf);
    let end = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
    String::from_utf8_lossy(&buf[..end]).trim().to_string()
}

/// Read all runtime `ControlTable` registers from a connected board (or simulated
/// table) and serialize them to a `{board_name}-{profile_name}.cfg` INI file.
#[cfg(not(target_arch = "wasm32"))]
pub fn read_runtime_profile_to_ini(
    client: &mut Option<ControlTableClient<HardwareTransport>>,
    sim_table: &[u8],
    node_id: u8,
    fallback_board_name: &str,
    profile_name: &str,
    ini_path: Option<&str>,
) -> Result<(String, bare_bsp::RuntimeProfileCfg), String> {
    use bare_bsp::{
        runtime_profile_filename, serialize_runtime_cfg, RuntimeCalibrationCfg, RuntimeDefaultsCfg,
        RuntimeIdentityCfg, RuntimeProfileCfg,
    };

    let mut board_name = read_ascii_z(client, sim_table, node_id, registers::REG_BOARD_NAME, 15);
    if board_name.is_empty() {
        board_name = fallback_board_name.trim().to_string();
    }
    let model_number = read_u16_target(client, sim_table, node_id, registers::REG_MODEL_NUMBER);
    let fw_version = read_u8_target(client, sim_table, node_id, registers::REG_FIRMWARE_VERSION);
    let tbl_node_id = read_u8_target(client, sim_table, node_id, registers::REG_NODE_ID);

    let mut profile = RuntimeProfileCfg::default();
    profile.identity = RuntimeIdentityCfg {
        board_name: board_name.clone(),
        model_number,
        fw_version,
        node_id: if tbl_node_id == 0 { node_id } else { tbl_node_id },
    };

    profile.defaults = RuntimeDefaultsCfg {
        pole_pairs: read_u16_target(client, sim_table, node_id, registers::REG_MOTOR0_POLE_PAIRS),
        voltage_limit: read_f32_target(client, sim_table, node_id, registers::REG_VOLTAGE_LIMIT),
        current_limit: read_f32_target(client, sim_table, node_id, registers::REG_CURRENT_LIMIT),
        velocity_limit: read_f32_target(client, sim_table, node_id, registers::REG_VELOCITY_LIMIT),
        pid_velocity_p: read_f32_target(client, sim_table, node_id, registers::REG_VEL_P_GAIN),
        pid_velocity_i: read_f32_target(client, sim_table, node_id, registers::REG_VEL_I_GAIN),
        pid_velocity_d: read_f32_target(client, sim_table, node_id, registers::REG_VEL_D_GAIN),
        pid_angle_p: read_f32_target(client, sim_table, node_id, registers::REG_POS_P_GAIN),
        pid_angle_i: read_f32_target(client, sim_table, node_id, registers::REG_POS_I_GAIN),
        pid_angle_d: read_f32_target(client, sim_table, node_id, registers::REG_POS_D_GAIN),
        lpf_velocity_tf: 0.02,
        lpf_angle_tf: 0.0,
        pwm_frequency_hz: read_u32_target(client, sim_table, node_id, registers::REG_PWM_FREQUENCY_HZ),
        bus_freq_hz: read_u32_target(client, sim_table, node_id, registers::REG_SENSOR_BUS_FREQ_HZ),
    };

    let range = read_u8_target(client, sim_table, node_id, registers::REG_SENSOR_RANGE);
    let averaging = read_u8_target(client, sim_table, node_id, registers::REG_SENSOR_AVERAGING);
    let crc_enable =
        read_u8_target(client, sim_table, node_id, registers::REG_SENSOR_CRC_ENABLE) != 0;
    let tempco = read_u8_target(client, sim_table, node_id, registers::REG_SENSOR_TEMPCO);
    let read_mode = read_u8_target(client, sim_table, node_id, registers::REG_SENSOR_READ_MODE);
    let gain_channel =
        read_u8_target(client, sim_table, node_id, registers::REG_SENSOR_GAIN_CHANNEL);
    let gain = read_u8_target(client, sim_table, node_id, registers::REG_SENSOR_GAIN);
    let offset_1 = read_u8_target(client, sim_table, node_id, registers::REG_SENSOR_OFFSET_1) as i8;
    let offset_2 = read_u8_target(client, sim_table, node_id, registers::REG_SENSOR_OFFSET_2) as i8;

    for slot in 0..4 {
        let type_addr = registers::reg_sensor_type(slot).unwrap_or(0) as u16;
        let bus_addr_reg = registers::reg_sensor_bus_addr(slot).unwrap_or(0) as u16;
        let raw_ty = read_u8_target(client, sim_table, node_id, type_addr);
        let ty = registers::SensorType::try_from(raw_ty).unwrap_or(registers::SensorType::None);
        let addr_or_cs = read_u8_target(client, sim_table, node_id, bus_addr_reg);
        profile.sensors[slot] = bare_bsp::RuntimeSensorSlotCfg {
            sensor_type: ty.as_str().to_string(),
            addr_or_cs,
            range,
            averaging,
            crc_enable,
            tempco,
            read_mode,
            gain_channel,
            gain,
            offset_1,
            offset_2,
        };
    }

    let joint_addr_regs = [
        registers::REG_JOINT0_ADDR,
        registers::REG_JOINT1_ADDR,
        registers::REG_JOINT2_ADDR,
        registers::REG_JOINT3_ADDR,
    ];
    let joint_name_regs = [
        registers::REG_JOINT0_NAME,
        registers::REG_JOINT1_NAME,
        registers::REG_JOINT2_NAME,
        registers::REG_JOINT3_NAME,
    ];
    let min_pos = read_f32_target(client, sim_table, node_id, registers::REG_MIN_POSITION_LIMIT);
    let max_pos = read_f32_target(client, sim_table, node_id, registers::REG_MAX_POSITION_LIMIT);
    for slot in 0..4 {
        profile.kinematics[slot] = bare_bsp::RuntimeKinematicsSlotCfg {
            joint_type: "1dof".to_string(),
            addr: read_u8_target(client, sim_table, node_id, joint_addr_regs[slot]),
            name: read_ascii_z(client, sim_table, node_id, joint_name_regs[slot], 3),
            motor: slot as u8,
            sensor: slot as u8,
            gear_ratio: 1.0,
            soft_limit_min_rad: min_pos,
            soft_limit_max_rad: max_pos,
            ..Default::default()
        };
        // Per-joint outer-controller + ADRC tuning (extended registers).
        // The simulated table has no extended space, so an all-zero read
        // keeps the DEFAULT_ADRC_* staging from `Default`.
        let mode_raw = registers::reg_outer_controller_mode(slot)
            .map(|off| read_u8_target(client, sim_table, node_id, off as u16))
            .unwrap_or(0);
        profile.kinematics[slot].outer_controller = registers::OuterControllerMode::try_from(mode_raw)
            .unwrap_or(registers::OuterControllerMode::Pid)
            .as_str()
            .to_string();
        let mut oc = registers::reg_adrc_omega_c(slot)
            .map(|off| read_f32_target(client, sim_table, node_id, off as u16))
            .unwrap_or(0.0);
        let mut oo = registers::reg_adrc_omega_o(slot)
            .map(|off| read_f32_target(client, sim_table, node_id, off as u16))
            .unwrap_or(0.0);
        let mut b0 = registers::reg_adrc_b0(slot)
            .map(|off| read_f32_target(client, sim_table, node_id, off as u16))
            .unwrap_or(0.0);
        let lim = registers::reg_adrc_limit(slot)
            .map(|off| read_f32_target(client, sim_table, node_id, off as u16))
            .unwrap_or(0.0);
        if oc == 0.0 && oo == 0.0 && b0 == 0.0 {
            oc = registers::DEFAULT_ADRC_OMEGA_C;
            oo = registers::DEFAULT_ADRC_OMEGA_O;
            b0 = registers::DEFAULT_ADRC_B0;
        }
        profile.kinematics[slot].adrc_omega_c = oc;
        profile.kinematics[slot].adrc_omega_o = oo;
        profile.kinematics[slot].adrc_b0 = b0;
        profile.kinematics[slot].adrc_limit = lim;
    }

    let mut zero_angles = [0.0f32; 4];
    let mut dirs = [0u8; 4];
    for slot in 0..4 {
        let base = registers::REG_MOTOR0_BASE + (slot as u16) * 32;
        zero_angles[slot] = read_f32_target(client, sim_table, node_id, base + 0x0E);
        dirs[slot] = read_u8_target(client, sim_table, node_id, base + 0x12);
    }
    profile.calibration = RuntimeCalibrationCfg {
        valid: read_u8_target(client, sim_table, node_id, registers::REG_CALIBRATION_VALID) != 0,
        calibration_voltage: read_f32_target(
            client,
            sim_table,
            node_id,
            registers::REG_CALIBRATION_VOLTAGE,
        ),
        homing_offset: read_f32_target(client, sim_table, node_id, registers::REG_HOMING_OFFSET),
        coupling_mask: read_u8_target(client, sim_table, node_id, registers::REG_COUPLING_MASK),
        zero_electric_angle: zero_angles,
        sensor_direction: dirs,
    };

    let target_path = match ini_path {
        Some(p) if !p.trim().is_empty() => p.to_string(),
        _ => runtime_profile_filename(&board_name, profile_name),
    };
    let serialized = serialize_runtime_cfg(&profile);
    std::fs::write(&target_path, &serialized)
        .map_err(|e| format!("Failed to write runtime INI '{target_path}': {e}"))?;

    Ok((target_path, profile))
}

/// Read `Sensor{slot}SupportedMask` (`u16` including bit 15 lock bit) from hardware or simulation.
#[cfg(not(target_arch = "wasm32"))]
pub fn read_slot_supported_mask(
    client: &mut Option<ControlTableClient<HardwareTransport>>,
    sim_sensor_masks: &[u16; 4],
    node_id: u8,
    slot: usize,
) -> u16 {
    if slot >= 4 {
        return registers::SENSOR_MASK_LOCKED_BIT;
    }
    if let Some(c) = client.as_mut() {
        if let Some(reg) = registers::reg_sensor_supported_mask(slot) {
            let mut buf = [0u8; 2];
            if c.transport_mut().read(node_id, reg as u16, &mut buf).is_ok() {
                return u16::from_le_bytes(buf);
            }
        }
    }
    sim_sensor_masks[slot]
}

/// Read all 4 `Sensor{0..3}SupportedMask` values from hardware or simulation.
#[cfg(not(target_arch = "wasm32"))]
pub fn read_slot_supported_masks(
    client: &mut Option<ControlTableClient<HardwareTransport>>,
    sim_sensor_masks: &[u16; 4],
    node_id: u8,
) -> [u16; 4] {
    [
        read_slot_supported_mask(client, sim_sensor_masks, node_id, 0),
        read_slot_supported_mask(client, sim_sensor_masks, node_id, 1),
        read_slot_supported_mask(client, sim_sensor_masks, node_id, 2),
        read_slot_supported_mask(client, sim_sensor_masks, node_id, 3),
    ]
}

/// Validate a candidate `SensorType` assignment against a slot's `Sensor{i}SupportedMask`.
pub fn validate_slot_sensor_assignment(
    slot: usize,
    ty: registers::SensorType,
    raw_mask: u16,
    current_ty: registers::SensorType,
) -> Result<(), String> {
    let (supported_mask, runtime_configurable) = registers::decode_slot_supported_mask(raw_mask);
    if !runtime_configurable {
        if ty != current_ty {
            return Err(format!(
                "Sensor slot {slot} is locked (onboard fixed sensor '{}') and cannot be changed to '{}'",
                current_ty.as_str(),
                ty.as_str()
            ));
        }
        return Ok(());
    }
    if ty != registers::SensorType::None && (supported_mask & ty.bit()) == 0 {
        return Err(format!(
            "Sensor '{}' is incompatible with slot {slot} (supported_mask=0x{supported_mask:04X})",
            ty.as_str()
        ));
    }
    Ok(())
}

/// Patch `bytes` into a burst-block buffer at absolute register `reg`.
///
/// `buf` must hold the full block span (`block.len` bytes starting at
/// `block.offset`); foreign bytes outside the patched registers are
/// preserved by the caller's read-modify-write.
#[cfg(not(target_arch = "wasm32"))]
fn patch_block_bytes(
    buf: &mut [u8],
    block: registers::BurstBlock,
    reg: u16,
    bytes: &[u8],
) -> Result<(), String> {
    let rel = block
        .relative_offset(reg)
        .ok_or_else(|| format!("register 0x{reg:04X} outside burst block '{}'", block.name))?;
    let start = rel as usize;
    let end = start + bytes.len();
    if end > buf.len() {
        return Err(format!(
            "patch at 0x{reg:04X} ({} bytes) overflows burst block '{}' buffer",
            bytes.len(),
            block.name
        ));
    }
    buf[start..end].copy_from_slice(bytes);
    Ok(())
}

/// Parse a runtime INI profile, validate board compatibility and per-slot sensor capabilities
/// against the connected target, write all runtime registers to `ControlTable` in three
/// contiguous burst blocks (`RUNTIME_PROFILE_BURST_BLOCKS`), trigger the transactional
/// `CMD_APPLY_CONFIG`, and optionally commit to Flash via `CMD_SAVE_CONFIG` (`0x55`).
#[cfg(not(target_arch = "wasm32"))]
pub fn apply_runtime_profile_from_ini(
    client: &mut Option<ControlTableClient<HardwareTransport>>,
    sim_table: &mut [u8],
    sim_sensor_masks: &[u16; 4],
    node_id: u8,
    ini_path: &str,
    fallback_target_board_name: &str,
    save_to_flash: bool,
) -> Result<bare_bsp::RuntimeProfileCfg, String> {
    let raw = std::fs::read_to_string(ini_path)
        .map_err(|e| format!("Failed to read runtime INI '{ini_path}': {e}"))?;
    let profile = bare_bsp::parse_runtime_cfg(&raw)?;

    let mut target_board = read_ascii_z(client, sim_table, node_id, registers::REG_BOARD_NAME, 15);
    if target_board.is_empty() {
        target_board = fallback_target_board_name.trim().to_string();
    }
    let target_model = read_u16_target(client, sim_table, node_id, registers::REG_MODEL_NUMBER);
    bare_bsp::validate_board_compatibility(&profile, &target_board, target_model)
        .map_err(|e| e.to_string())?;

    // Validate per-slot sensor lock & supported_mask constraints before mutating target registers.
    for (slot, s) in profile.sensors.iter().enumerate() {
        let ty = registers::SensorType::from_str_name(&s.sensor_type)
            .ok_or_else(|| format!("Unknown sensor_type '{}' in [sensor s{slot}]", s.sensor_type))?;
        let raw_mask = read_slot_supported_mask(client, sim_sensor_masks, node_id, slot);
        let current_ty = registers::reg_sensor_type(slot)
            .and_then(|off| registers::SensorType::try_from(read_u8_target(client, sim_table, node_id, off as u16)).ok())
            .unwrap_or(registers::SensorType::None);
        validate_slot_sensor_assignment(slot, ty, raw_mask, current_ty)?;
    }

    // Write the profile in three contiguous burst blocks
    // (read-modify-write so unrelated bytes in each span survive),
    // then trigger the transactional apply. Patch order mirrors the
    // previous per-register sequence exactly, including the legacy
    // overlapping-register quirks (calibration_valid at 0x25 is
    // overwritten by the calibration_voltage f32 at 0x24; velocity
    // I/D gains share 0x11C, last write wins).
    let mut sensor_block = [0u8; registers::BURST_BLOCK_SENSOR_BUS.len as usize];
    read_bytes_from_target(
        client,
        sim_table,
        node_id,
        registers::BURST_BLOCK_SENSOR_BUS.offset,
        &mut sensor_block,
    );
    let mut motor_block = [0u8; registers::BURST_BLOCK_MOTOR_BANK.len as usize];
    read_bytes_from_target(
        client,
        sim_table,
        node_id,
        registers::BURST_BLOCK_MOTOR_BANK.offset,
        &mut motor_block,
    );
    let mut limits_block = [0u8; registers::BURST_BLOCK_LIMITS_GAINS.len as usize];
    read_bytes_from_target(
        client,
        sim_table,
        node_id,
        registers::BURST_BLOCK_LIMITS_GAINS.offset,
        &mut limits_block,
    );

    // [sensor s0..s3] types/bus addresses (types live in the motor bank).
    for (slot, s) in profile.sensors.iter().enumerate() {
        let ty = registers::SensorType::from_str_name(&s.sensor_type)
            .unwrap_or(registers::SensorType::None);
        if let Some(off) = registers::reg_sensor_type(slot) {
            patch_block_bytes(
                &mut motor_block,
                registers::BURST_BLOCK_MOTOR_BANK,
                off as u16,
                &[ty as u8],
            )?;
        }
        if let Some(off) = registers::reg_sensor_bus_addr(slot) {
            patch_block_bytes(
                &mut sensor_block,
                registers::BURST_BLOCK_SENSOR_BUS,
                off as u16,
                &[s.addr_or_cs],
            )?;
        }
    }
    let s0 = &profile.sensors[0];
    patch_block_bytes(&mut sensor_block, registers::BURST_BLOCK_SENSOR_BUS, registers::REG_SENSOR_RANGE, &[s0.range])?;
    patch_block_bytes(&mut sensor_block, registers::BURST_BLOCK_SENSOR_BUS, registers::REG_SENSOR_AVERAGING, &[s0.averaging])?;
    patch_block_bytes(&mut sensor_block, registers::BURST_BLOCK_SENSOR_BUS, registers::REG_SENSOR_CRC_ENABLE, &[u8::from(s0.crc_enable)])?;
    patch_block_bytes(&mut sensor_block, registers::BURST_BLOCK_SENSOR_BUS, registers::REG_SENSOR_TEMPCO, &[s0.tempco])?;
    patch_block_bytes(&mut sensor_block, registers::BURST_BLOCK_SENSOR_BUS, registers::REG_SENSOR_READ_MODE, &[s0.read_mode])?;
    patch_block_bytes(&mut sensor_block, registers::BURST_BLOCK_SENSOR_BUS, registers::REG_SENSOR_GAIN_CHANNEL, &[s0.gain_channel])?;
    patch_block_bytes(&mut sensor_block, registers::BURST_BLOCK_SENSOR_BUS, registers::REG_SENSOR_GAIN, &[s0.gain])?;
    patch_block_bytes(&mut sensor_block, registers::BURST_BLOCK_SENSOR_BUS, registers::REG_SENSOR_OFFSET_1, &[s0.offset_1 as u8])?;
    patch_block_bytes(&mut sensor_block, registers::BURST_BLOCK_SENSOR_BUS, registers::REG_SENSOR_OFFSET_2, &[s0.offset_2 as u8])?;
    patch_block_bytes(&mut sensor_block, registers::BURST_BLOCK_SENSOR_BUS, registers::REG_SENSOR_BUS_FREQ_HZ, &profile.defaults.bus_freq_hz.to_le_bytes())?;
    patch_block_bytes(&mut sensor_block, registers::BURST_BLOCK_SENSOR_BUS, registers::REG_PWM_FREQUENCY_HZ, &profile.defaults.pwm_frequency_hz.to_le_bytes())?;

    // [kinematics j0..j3] joint addresses live in the sensor-bus span.
    let joint_addr_regs = [
        registers::REG_JOINT0_ADDR,
        registers::REG_JOINT1_ADDR,
        registers::REG_JOINT2_ADDR,
        registers::REG_JOINT3_ADDR,
    ];
    for (slot, k) in profile.kinematics.iter().enumerate() {
        patch_block_bytes(
            &mut sensor_block,
            registers::BURST_BLOCK_SENSOR_BUS,
            joint_addr_regs[slot],
            &[k.addr],
        )?;
    }

    // [calibration] voltage/valid in the sensor-bus span; coupling,
    // homing and per-motor zero/direction in limits/motor spans.
    patch_block_bytes(&mut sensor_block, registers::BURST_BLOCK_SENSOR_BUS, registers::REG_CALIBRATION_VALID, &[u8::from(profile.calibration.valid)])?;
    patch_block_bytes(&mut sensor_block, registers::BURST_BLOCK_SENSOR_BUS, registers::REG_CALIBRATION_VOLTAGE, &profile.calibration.calibration_voltage.to_le_bytes())?;
    patch_block_bytes(&mut limits_block, registers::BURST_BLOCK_LIMITS_GAINS, registers::REG_COUPLING_MASK, &[profile.calibration.coupling_mask])?;
    patch_block_bytes(&mut limits_block, registers::BURST_BLOCK_LIMITS_GAINS, registers::REG_HOMING_OFFSET, &profile.calibration.homing_offset.to_le_bytes())?;
    for slot in 0..4 {
        let base = registers::REG_MOTOR0_BASE + (slot as u16) * 32;
        patch_block_bytes(&mut motor_block, registers::BURST_BLOCK_MOTOR_BANK, base + 0x0E, &profile.calibration.zero_electric_angle[slot].to_le_bytes())?;
        patch_block_bytes(&mut motor_block, registers::BURST_BLOCK_MOTOR_BANK, base + 0x12, &[profile.calibration.sensor_direction[slot]])?;
    }

    // [defaults] limits + gains in the limits/gains span; pole pairs in
    // the motor bank. Soft position limits come from kinematics[0].
    patch_block_bytes(&mut motor_block, registers::BURST_BLOCK_MOTOR_BANK, registers::REG_MOTOR0_POLE_PAIRS, &profile.defaults.pole_pairs.to_le_bytes())?;
    patch_block_bytes(&mut limits_block, registers::BURST_BLOCK_LIMITS_GAINS, registers::REG_VOLTAGE_LIMIT, &profile.defaults.voltage_limit.to_le_bytes())?;
    patch_block_bytes(&mut limits_block, registers::BURST_BLOCK_LIMITS_GAINS, registers::REG_CURRENT_LIMIT, &profile.defaults.current_limit.to_le_bytes())?;
    patch_block_bytes(&mut limits_block, registers::BURST_BLOCK_LIMITS_GAINS, registers::REG_VELOCITY_LIMIT, &profile.defaults.velocity_limit.to_le_bytes())?;
    patch_block_bytes(&mut limits_block, registers::BURST_BLOCK_LIMITS_GAINS, registers::REG_VEL_P_GAIN, &profile.defaults.pid_velocity_p.to_le_bytes())?;
    patch_block_bytes(&mut limits_block, registers::BURST_BLOCK_LIMITS_GAINS, registers::REG_VEL_I_GAIN, &profile.defaults.pid_velocity_i.to_le_bytes())?;
    patch_block_bytes(&mut limits_block, registers::BURST_BLOCK_LIMITS_GAINS, registers::REG_POS_P_GAIN, &profile.defaults.pid_angle_p.to_le_bytes())?;
    patch_block_bytes(&mut limits_block, registers::BURST_BLOCK_LIMITS_GAINS, registers::REG_POS_I_GAIN, &profile.defaults.pid_angle_i.to_le_bytes())?;
    patch_block_bytes(&mut limits_block, registers::BURST_BLOCK_LIMITS_GAINS, registers::REG_POS_D_GAIN, &profile.defaults.pid_angle_d.to_le_bytes())?;
    patch_block_bytes(&mut limits_block, registers::BURST_BLOCK_LIMITS_GAINS, registers::REG_MIN_POSITION_LIMIT, &profile.kinematics[0].soft_limit_min_rad.to_le_bytes())?;
    patch_block_bytes(&mut limits_block, registers::BURST_BLOCK_LIMITS_GAINS, registers::REG_MAX_POSITION_LIMIT, &profile.kinematics[0].soft_limit_max_rad.to_le_bytes())?;

    // [kinematics j0..j3] outer-controller mode + ADRC tuning live in the
    // extended register space (0x264..0x2A8), written per-register before
    // the atomic apply trigger so firmware validates them together with
    // the burst-staged profile. Unknown mode strings reject up front.
    for (slot, k) in profile.kinematics.iter().enumerate() {
        let mode = registers::OuterControllerMode::from_str_name(&k.outer_controller).ok_or_else(|| {
            format!(
                "Unknown outer_controller '{}' in [kinematics j{slot}] (expected pid|adrc)",
                k.outer_controller
            )
        })?;
        if let Some(off) = registers::reg_outer_controller_mode(slot) {
            write_bytes_to_target(client, sim_table, node_id, off as u16, &[mode as u8])?;
        }
        for (off, v) in [
            (registers::reg_adrc_omega_c(slot), k.adrc_omega_c),
            (registers::reg_adrc_omega_o(slot), k.adrc_omega_o),
            (registers::reg_adrc_b0(slot), k.adrc_b0),
            (registers::reg_adrc_limit(slot), k.adrc_limit),
        ] {
            if let Some(off) = off {
                write_bytes_to_target(client, sim_table, node_id, off as u16, &v.to_le_bytes())?;
            }
        }
    }

    // `REG_VEL_D_GAIN` lives in extended non-overlapping space (0x320..0x324)
    // outside `BURST_BLOCK_LIMITS_GAINS`, so write it per-register before apply.
    write_bytes_to_target(
        client,
        sim_table,
        node_id,
        registers::REG_VEL_D_GAIN,
        &profile.defaults.pid_velocity_d.to_le_bytes(),
    )?;

    // Three burst writes, then the atomic apply trigger.
    write_bytes_to_target(
        client,
        sim_table,
        node_id,
        registers::BURST_BLOCK_SENSOR_BUS.offset,
        &sensor_block,
    )?;
    write_bytes_to_target(
        client,
        sim_table,
        node_id,
        registers::BURST_BLOCK_MOTOR_BANK.offset,
        &motor_block,
    )?;
    write_bytes_to_target(
        client,
        sim_table,
        node_id,
        registers::BURST_BLOCK_LIMITS_GAINS.offset,
        &limits_block,
    )?;
    write_bytes_to_target(
        client,
        sim_table,
        node_id,
        registers::REG_CMD_APPLY_CONFIG,
        &[registers::CMD_APPLY_CONFIG],
    )?;

    if save_to_flash {
        write_bytes_to_target(
            client,
            sim_table,
            node_id,
            registers::REG_SAVE_CONFIG_CMD,
            &[registers::CMD_SAVE_CONFIG],
        )?;
    }

    Ok(profile)
}

#[cfg(not(target_arch = "wasm32"))]
impl WorkerState {
    /// Read all runtime registers from the connected target into a `{board_name}-{profile_name}.cfg` INI file.
    pub fn read_runtime_profile_to_ini(
        &mut self,
        node_id: u8,
        board_name: &str,
        profile_name: &str,
        ini_path: Option<&str>,
    ) -> Result<(String, bare_bsp::RuntimeProfileCfg), String> {
        read_runtime_profile_to_ini(
            &mut self.client,
            &self.sim_table,
            node_id,
            board_name,
            profile_name,
            ini_path,
        )
    }

    /// Apply a runtime INI profile to the connected target after verifying board compatibility.
    pub fn apply_runtime_profile_from_ini(
        &mut self,
        node_id: u8,
        ini_path: &str,
        save_to_flash: bool,
    ) -> Result<bare_bsp::RuntimeProfileCfg, String> {
        apply_runtime_profile_from_ini(
            &mut self.client,
            &mut self.sim_table,
            &self.sim_sensor_masks,
            node_id,
            ini_path,
            "simulated",
            save_to_flash,
        )
    }
}

/// Trigger an on-demand sensor bus scan (`CMD_SCAN_SENSORS`) and read the read-only
/// scan result registers without modifying any motor sensor assignments.
#[cfg(not(target_arch = "wasm32"))]
pub fn scan_sensors(
    client: &mut Option<ControlTableClient<HardwareTransport>>,
    sim_table: &mut [u8],
    node_id: u8,
) -> Result<Vec<DiscoveredSensorInfo>, String> {
    let use_mb = client
        .as_mut()
        .map(|c| {
            matches!(
                c.transport_mut(),
                HardwareTransport::Passthrough(_)
                    | HardwareTransport::I2c(_)
                    | HardwareTransport::I3c(_)
            )
        })
        .unwrap_or(false);
    let cmd_reg = if use_mb {
        registers::MB_CMD_SCAN_SENSORS
    } else {
        registers::REG_CMD_SCAN_SENSORS
    };
    let count_reg = if use_mb {
        registers::MB_SCAN_SENSOR_COUNT
    } else {
        registers::REG_SCAN_SENSOR_COUNT
    };

    if let Some(c) = client.as_mut() {
        c.transport_mut()
            .write(node_id, cmd_reg, &[registers::CMD_SCAN_SENSORS])
            .map_err(|e| format!("Failed to trigger CMD_SCAN_SENSORS: {e}"))?;

        for _ in 0..12 {
            std::thread::sleep(std::time::Duration::from_millis(25));
            let mut cmd_buf = [0u8; 1];
            if c.transport_mut()
                .read(node_id, cmd_reg, &mut cmd_buf)
                .is_ok()
                && cmd_buf[0] == 0
            {
                break;
            }
        }
    } else if sim_table.len() >= registers::CONTROL_TABLE_SIZE {
        let count_idx = registers::REG_SCAN_SENSOR_COUNT as usize;
        if sim_table[count_idx] == 0 {
            sim_table[count_idx] = 2;
            let s0 = registers::REG_SCAN_SENSOR0 as usize;
            sim_table[s0..s0 + 3].copy_from_slice(&[
                registers::SensorType::Tmag5273 as u8,
                0x35,
                registers::encode_scan_freq_hz(1_000_000),
            ]);
            let s1 = registers::REG_SCAN_SENSOR1 as usize;
            sim_table[s1..s1 + 3].copy_from_slice(&[
                registers::SensorType::As5600 as u8,
                0x36,
                registers::encode_scan_freq_hz(400_000),
            ]);
        }
        sim_table[registers::REG_CMD_SCAN_SENSORS as usize] = 0;
    }

    let count = (read_u8_target(client, sim_table, node_id, count_reg) as usize)
        .min(registers::SCAN_SENSOR_SLOTS);
    let mut out = Vec::with_capacity(count);
    for slot in 0..count {
        let off_opt = if use_mb {
            Some((registers::MB_SCAN_SENSOR0 + (slot as u16) * 4) as usize)
        } else {
            registers::reg_scan_sensor(slot).map(|o| o as usize)
        };
        if let Some(off) = off_opt {
            let mut buf = [0u8; registers::SCAN_SENSOR_RECORD_SIZE];
            if let Some(c) = client.as_mut() {
                c.transport_mut()
                    .read(node_id, off as u16, &mut buf)
                    .map_err(|e| format!("Failed to read scan slot {slot}: {e}"))?;
            } else if off + registers::SCAN_SENSOR_RECORD_SIZE <= sim_table.len() {
                buf.copy_from_slice(&sim_table[off..off + registers::SCAN_SENSOR_RECORD_SIZE]);
            }
            let ty = registers::SensorType::try_from(buf[0])
                .unwrap_or(registers::SensorType::None);
            let (max_freq_hz, health_flags) = registers::unpack_scan_byte2(buf[2]);
            out.push(DiscoveredSensorInfo {
                sensor_type: ty.as_str().to_string(),
                sensor_type_id: buf[0],
                bus_addr_or_cs: buf[1],
                max_freq_hz,
                health_flags,
            });
        }
    }
    Ok(out)
}

/// Manually assign a discovered sensor `(sensor_type, bus_addr_or_cs)` to `motor_slot` (`0..4`),
/// updating `ControlTable`, optionally committing to Flash, and syncing `{board_name}-{profile_name}.cfg`.
#[cfg(not(target_arch = "wasm32"))]
#[allow(clippy::too_many_arguments)]
pub fn assign_sensor_to_motor(
    client: &mut Option<ControlTableClient<HardwareTransport>>,
    sim_table: &mut [u8],
    sim_sensor_masks: &[u16; 4],
    node_id: u8,
    motor_slot: usize,
    sensor_type: u8,
    bus_addr_or_cs: u8,
    board_name: &str,
    profile_name: &str,
    ini_path: Option<&str>,
    save_to_flash: bool,
) -> Result<(String, String), String> {
    let type_reg = registers::reg_sensor_type(motor_slot)
        .ok_or_else(|| format!("Invalid motor slot {motor_slot} (expected 0..4)"))?;
    let addr_reg = registers::reg_sensor_bus_addr(motor_slot)
        .ok_or_else(|| format!("Invalid motor slot {motor_slot} (expected 0..4)"))?;
    let ty = registers::SensorType::try_from(sensor_type)
        .map_err(|raw| format!("Unknown SensorType {raw}"))?;

    let raw_mask = read_slot_supported_mask(client, sim_sensor_masks, node_id, motor_slot);
    let current_ty = registers::SensorType::try_from(read_u8_target(
        client,
        sim_table,
        node_id,
        type_reg as u16,
    ))
    .unwrap_or(registers::SensorType::None);
    validate_slot_sensor_assignment(motor_slot, ty, raw_mask, current_ty)?;

    write_bytes_to_target(client, sim_table, node_id, type_reg as u16, &[sensor_type])?;
    write_bytes_to_target(client, sim_table, node_id, addr_reg as u16, &[bus_addr_or_cs])?;

    if save_to_flash {
        write_bytes_to_target(
            client,
            sim_table,
            node_id,
            registers::REG_SAVE_CONFIG_CMD,
            &[registers::CMD_SAVE_CONFIG],
        )?;
    }

    let (written_path, _profile) = read_runtime_profile_to_ini(
        client,
        sim_table,
        node_id,
        board_name,
        profile_name,
        ini_path,
    )?;
    Ok((written_path, ty.as_str().to_string()))
}

#[cfg(all(test, not(target_arch = "wasm32")))]
mod tests {
    use super::*;

    #[test]
    fn backup_and_restore_runtime_ini_roundtrip_and_reject_cross_board() {
        let mut sim = vec![0u8; registers::CONTROL_TABLE_SIZE];
        sim[registers::REG_MODEL_NUMBER as usize..registers::REG_MODEL_NUMBER as usize + 2]
            .copy_from_slice(&0x0040u16.to_le_bytes());
        sim[registers::REG_FIRMWARE_VERSION as usize] = 1;
        sim[registers::REG_NODE_ID as usize] = 64;
        let name = b"fishyservo-stm32h5";
        let copy_len = name.len().min(15);
        sim[registers::REG_BOARD_NAME as usize..registers::REG_BOARD_NAME as usize + copy_len]
            .copy_from_slice(&name[..copy_len]);
        sim[registers::REG_SENSOR0_TYPE as usize] = registers::SensorType::Tmag5273 as u8;
        sim[registers::REG_SENSOR0_BUS_ADDR as usize] = 0x35;
        sim[registers::REG_POS_P_GAIN as usize..registers::REG_POS_P_GAIN as usize + 4]
            .copy_from_slice(&33.5f32.to_le_bytes());

        let tmp = std::env::temp_dir().join("fishyservo-lowerleg.cfg");
        let tmp_str = tmp.to_string_lossy().to_string();
        let mut client = None;

        let (written_path, backed_up) = read_runtime_profile_to_ini(
            &mut client,
            &sim,
            64,
            "fishyservo-stm32h5",
            "lowerleg",
            Some(&tmp_str),
        )
        .expect("backup must succeed");
        assert_eq!(written_path, tmp_str);
        assert_eq!(backed_up.sensors[0].sensor_type, "tmag5273");
        assert_eq!(backed_up.sensors[0].addr_or_cs, 0x35);
        assert_eq!(backed_up.defaults.pid_angle_p, 33.5);

        // Restore onto another FishyServo unit succeeds and writes registers + CMD_SAVE_CONFIG.
        let mut sim2 = vec![0u8; registers::CONTROL_TABLE_SIZE];
        sim2[registers::REG_MODEL_NUMBER as usize..registers::REG_MODEL_NUMBER as usize + 2]
            .copy_from_slice(&0x0040u16.to_le_bytes());
        sim2[registers::REG_BOARD_NAME as usize..registers::REG_BOARD_NAME as usize + copy_len]
            .copy_from_slice(&name[..copy_len]);

        // Foreign bytes inside the burst spans (not part of the profile)
        // must survive the read-modify-write bursts.
        sim2[registers::REG_KP_VELOCITY as usize..registers::REG_KP_VELOCITY as usize + 4]
            .copy_from_slice(&9.5f32.to_le_bytes());
        // (Offset +7 avoids the calibration-voltage register at 0x24,
        // which overlaps the joint-name field in the legacy map layout.)
        let joint0_name = registers::REG_JOINT0_NAME as usize + 7;
        sim2[joint0_name..joint0_name + 4].copy_from_slice(b"ank!");

        apply_runtime_profile_from_ini(&mut client, &mut sim2, &[0x7FFF; 4], 64, &tmp_str, "", true)
            .expect("same-board restore must succeed");
        assert_eq!(
            sim2[registers::REG_SENSOR0_TYPE as usize],
            registers::SensorType::Tmag5273 as u8
        );
        assert_eq!(sim2[registers::REG_SENSOR0_BUS_ADDR as usize], 0x35);
        assert_eq!(
            sim2[registers::REG_SAVE_CONFIG_CMD as usize],
            registers::CMD_SAVE_CONFIG
        );
        // Transactional apply trigger fired after the burst writes.
        assert_eq!(
            sim2[registers::REG_CMD_APPLY_CONFIG as usize],
            registers::CMD_APPLY_CONFIG
        );
        // Foreign span bytes preserved by read-modify-write.
        assert_eq!(
            f32::from_le_bytes(
                sim2[registers::REG_KP_VELOCITY as usize..registers::REG_KP_VELOCITY as usize + 4]
                    .try_into()
                    .unwrap()
            ),
            9.5
        );
        assert_eq!(&sim2[joint0_name..joint0_name + 4], b"ank!");

        // Cross-board restore onto Microspora is rejected before writing any registers.
        let mut microspora_sim = vec![0u8; registers::CONTROL_TABLE_SIZE];
        microspora_sim
            [registers::REG_MODEL_NUMBER as usize..registers::REG_MODEL_NUMBER as usize + 2]
            .copy_from_slice(&0x0050u16.to_le_bytes());
        let ms_name = b"microspora";
        microspora_sim
            [registers::REG_BOARD_NAME as usize..registers::REG_BOARD_NAME as usize + ms_name.len()]
            .copy_from_slice(ms_name);

        let err = apply_runtime_profile_from_ini(
            &mut client,
            &mut microspora_sim,
            &[0x7FFF; 4],
            64,
            &tmp_str,
            "microspora",
            true,
        )
        .unwrap_err();
        assert!(err.contains("Board mismatch"));
        assert_eq!(microspora_sim[registers::REG_SENSOR0_TYPE as usize], 0);
        assert_eq!(microspora_sim[registers::REG_SAVE_CONFIG_CMD as usize], 0);

        // Locked slot 0 rejects INI restore changing slot 0 to Tmag5273.
        let mut sim_locked = sim2.clone();
        sim_locked[registers::REG_SENSOR0_TYPE as usize] = registers::SensorType::Mt6701 as u8;
        let locked_masks = [
            registers::encode_slot_supported_mask(registers::SensorType::Mt6701.bit(), false),
            0x7FFF,
            0x7FFF,
            0x7FFF,
        ];
        let lock_err = apply_runtime_profile_from_ini(
            &mut client,
            &mut sim_locked,
            &locked_masks,
            64,
            &tmp_str,
            "",
            false,
        )
        .unwrap_err();
        assert!(lock_err.contains("locked"), "got: {lock_err}");
        assert_eq!(
            sim_locked[registers::REG_SENSOR0_TYPE as usize],
            registers::SensorType::Mt6701 as u8
        );

        let _ = std::fs::remove_file(&tmp);
    }

    #[test]
    fn scan_sensors_does_not_auto_assign_and_manual_assign_updates_table_and_cfg() {
        let mut sim = vec![0u8; registers::CONTROL_TABLE_SIZE];
        sim[registers::REG_MODEL_NUMBER as usize..registers::REG_MODEL_NUMBER as usize + 2]
            .copy_from_slice(&0x0040u16.to_le_bytes());
        sim[registers::REG_NODE_ID as usize] = 64;
        let name = b"fishyservo-stm32h5";
        sim[registers::REG_BOARD_NAME as usize..registers::REG_BOARD_NAME as usize + name.len()]
            .copy_from_slice(name);

        let mut client = None;
        let found = scan_sensors(&mut client, &mut sim, 64).expect("scan_sensors should succeed");
        assert_eq!(found.len(), 2);
        assert_eq!(found[0].sensor_type, "tmag5273");
        assert_eq!(found[0].bus_addr_or_cs, 0x35);
        assert_eq!(found[0].max_freq_hz, 1_000_000);
        assert_eq!(found[1].sensor_type, "as5600");
        assert_eq!(found[1].bus_addr_or_cs, 0x36);
        assert_eq!(found[1].max_freq_hz, 400_000);

        // Scan must NOT auto-assign any motor slot.
        for slot in 0..4 {
            let ty_off = registers::reg_sensor_type(slot).unwrap();
            let addr_off = registers::reg_sensor_bus_addr(slot).unwrap();
            assert_eq!(sim[ty_off], 0);
            assert_eq!(sim[addr_off], 0);
        }

        // Manual assignment to Motor 1 writes ControlTable + {board}-{profile}.cfg.
        let tmp = std::env::temp_dir().join("fishyservo-manual-assign.cfg");
        let tmp_str = tmp.to_string_lossy().to_string();
        let (written, ty_name) = assign_sensor_to_motor(
            &mut client,
            &mut sim,
            &[0x7FFF; 4],
            64,
            1,
            registers::SensorType::As5600 as u8,
            0x36,
            "fishyservo-stm32h5",
            "manual",
            Some(&tmp_str),
            true,
        )
        .expect("manual assign must succeed");

        // Incompatible transport on slot 1 (I2C-only mask) must be rejected.
        let i2c_only_masks = [
            registers::encode_slot_supported_mask(registers::SensorType::Mt6701.bit(), false),
            registers::encode_slot_supported_mask(
                registers::SensorType::default_mask_for_protocol("i2c"),
                true,
            ),
            0x7FFF,
            0x7FFF,
        ];
        let locked_err = assign_sensor_to_motor(
            &mut client,
            &mut sim,
            &i2c_only_masks,
            64,
            0,
            registers::SensorType::As5600 as u8,
            0x36,
            "fishyservo-stm32h5",
            "manual",
            Some(&tmp_str),
            false,
        )
        .unwrap_err();
        assert!(locked_err.contains("locked"), "got: {locked_err}");

        let incompat_err = assign_sensor_to_motor(
            &mut client,
            &mut sim,
            &i2c_only_masks,
            64,
            1,
            registers::SensorType::Mt6701 as u8,
            0,
            "fishyservo-stm32h5",
            "manual",
            Some(&tmp_str),
            false,
        )
        .unwrap_err();
        assert!(incompat_err.contains("incompatible"), "got: {incompat_err}");
        assert_eq!(written, tmp_str);
        assert_eq!(ty_name, "as5600");
        assert_eq!(
            sim[registers::reg_sensor_type(1).unwrap()],
            registers::SensorType::As5600 as u8
        );
        assert_eq!(sim[registers::reg_sensor_bus_addr(1).unwrap()], 0x36);
        assert_eq!(
            sim[registers::REG_SAVE_CONFIG_CMD as usize],
            registers::CMD_SAVE_CONFIG
        );

        let cfg_text = std::fs::read_to_string(&tmp).expect("cfg file must be written");
        let parsed = bare_bsp::parse_runtime_cfg(&cfg_text).expect("cfg must parse");
        assert_eq!(parsed.sensors[0].sensor_type, "none");
        assert_eq!(parsed.sensors[1].sensor_type, "as5600");
        assert_eq!(parsed.sensors[1].addr_or_cs, 0x36);

        let _ = std::fs::remove_file(&tmp);
    }

    #[test]
    fn multibus_estop_writes_full_safety_sequence() {
        let mut writes: Vec<(u8, u16, Vec<u8>)> = Vec::new();
        let errs = execute_multibus_estop(0x30, |node_id, addr, data| {
            writes.push((node_id, addr, data.to_vec()));
            Ok(())
        });
        assert!(errs.is_empty());

        let zero_f32 = 0.0f32.to_le_bytes().to_vec();
        let mut expected: Vec<(u8, u16, Vec<u8>)> = vec![
            (0x30, registers::MB_ENABLE_ALL, vec![0]),
            (0x30, registers::MB_CALIB_COMMAND, vec![2]),
        ];
        for slot in 0u8..4 {
            expected.push((0x30, registers::MB_MOTOR_SELECT, vec![slot]));
            expected.push((0x30, registers::MB_ENABLE, vec![0]));
            expected.push((0x30, registers::MB_TARGET, zero_f32.clone()));
        }
        expected.push((0x30, registers::MB_ENABLE_ALL, vec![0]));
        assert_eq!(writes, expected);
    }

    #[test]
    fn multibus_estop_continues_after_write_error() {
        let mut count = 0usize;
        let errs = execute_multibus_estop(0x31, |_node_id, addr, _data| {
            count += 1;
            if addr == registers::MB_CALIB_COMMAND {
                Err("transient bus error".to_string())
            } else {
                Ok(())
            }
        });
        assert_eq!(errs.len(), 1);
        assert_eq!(errs[0].0, registers::MB_CALIB_COMMAND);
        // 1 (ENABLE_ALL) + 1 (CALIB_CMD) + 4*3 (per-slot) + 1 (final ENABLE_ALL) = 15 writes
        assert_eq!(count, 15);
    }

    #[test]
    fn worker_state_emergency_stop_all_clears_active_state() {
        let (event_tx, event_rx) = std::sync::mpsc::channel();
        let mut worker = WorkerState::new(event_tx);
        worker.sim_table[registers::REG_TORQUE_ENABLE as usize] = 1;
        worker.calib_2d_poll_node = Some(0x30);
        worker.sim_target_vel = 5.0;
        worker.sim_motor_target_vel[0] = 3.5;
        worker.sim_motor_open_loop[1] = true;
        worker.active_homing = Some(ActiveHomingJob::new(
            0,
            vec![0],
            1.0,
            HomingStrategy::BothStopsCenter,
            0.5,
            1.0,
            2.0,
        ));

        worker.handle_command(WorkerCommand::EmergencyStopAll {
            node_ids: vec![0x30, 0x31],
        });

        assert_eq!(worker.sim_table[registers::REG_TORQUE_ENABLE as usize], 0);
        assert_eq!(worker.calib_2d_poll_node, None);
        assert_eq!(worker.sim_target_vel, 0.0);
        assert!(worker.sim_motor_target_vel.iter().all(|&v| v == 0.0));
        assert!(worker.sim_motor_open_loop.iter().all(|&ol| !ol));
        assert!(worker.active_homing.is_none());

        let events: Vec<UiEvent> = std::iter::from_fn(|| event_rx.try_recv().ok()).collect();
        assert!(events.iter().any(|e| matches!(e, UiEvent::HomingComplete { success: false, .. })));
        assert!(events.iter().any(|e| matches!(e, UiEvent::Calib2DStatus { node_id: 0x30, state: 0, .. })));
        assert!(events.iter().any(|e| matches!(e, UiEvent::Calib2DStatus { node_id: 0x31, state: 0, .. })));
    }
}
