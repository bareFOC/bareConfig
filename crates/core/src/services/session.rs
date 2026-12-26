//! Shared, thread-safe `WorkbenchSession` orchestrator.
//!
//! Owns the hardware/simulation worker, `SafetySupervisor`, `MotorService`,
//! `JointService`, discovered BSP catalog, cached control tables, live telemetry,
//! and multi-subscriber `SessionEvent` fan-out so headless CLI, MCP transports,
//! and the desktop/web GUI share one authoritative state machine.

use std::collections::{BTreeMap, VecDeque};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
#[cfg(not(target_arch = "wasm32"))]
use std::thread;
#[cfg(not(target_arch = "wasm32"))]
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use crate::bsp::discovery::{BspDiscovery, DiscoveredBoard};
use crate::bsp::samples::DEFAULT_MINIATA_SAMPLE;
use crate::bsp::schema::{parse_barefoc_cfg, BarefocBoardConfig};
use crate::engine::registers::{self, MotorType, OperatingMode, OuterControllerMode};
use crate::engine::transports::{self, TransportScanReport};
use crate::engine::worker::{
    DiscoveredNode, DiscoveredSensorInfo, HomingStrategy, TelemetryData, TransportConfig, UiEvent,
    WorkerCommand, WorkerHandles,
};
use crate::safety::{
    AuditEntry, MotionGuardKind, SafetyCeilings, SafetyPolicy, SafetyPolicyPatch, SafetyStatus,
    SafetySupervisor,
};
use crate::services::cfg::{
    check_cfg_pins, patch_cfg_section_key, summarize_board_cfg, validate_cfg_text,
    BoardCfgSummary, PinCheckReport,
};
use crate::services::flash::{execute_flash, FlashReport, FlashRequest};
use crate::services::health::{
    decode_board_health, encode_safety_limits_patch, BoardHealthSnapshot, SafetyLimitsPatch,
};
use crate::services::joints::{JointConfigInput, JointDefinition, JointService};
use crate::services::motors::{
    parse_motor_type, LogicalMotorView, MotorBankSnapshot, MotorService, MotorUpdatePatch,
};

const MAX_RECENT_LOGS: usize = 160;
const MAX_TELEMETRY_RING: usize = 300;

/// Startup configuration for `WorkbenchSession`.
#[derive(Debug, Clone)]
pub struct SessionConfig {
    pub safety_policy: SafetyPolicy,
    pub safety_ceilings: SafetyCeilings,
    pub audit_log_path: Option<PathBuf>,
    pub initial_board: Option<String>,
}

impl Default for SessionConfig {
    fn default() -> Self {
        Self {
            safety_policy: SafetyPolicy::default(),
            safety_ceilings: SafetyCeilings::default(),
            audit_log_path: None,
            initial_board: None,
        }
    }
}

/// Broadcast events emitted by `WorkbenchSession` to the GUI and remote MCP subscribers.
#[derive(Debug, Clone)]
pub enum SessionEvent {
    Worker(UiEvent),
    BoardChanged { board_name: String },
    MotorsChanged,
    JointsChanged,
    SafetyChanged(SafetyStatus),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DiscoveredNodeView {
    pub node_id: u8,
    pub model_number: u16,
    pub fw_version: u8,
    pub uid_hex: String,
}

impl From<&DiscoveredNode> for DiscoveredNodeView {
    fn from(n: &DiscoveredNode) -> Self {
        let mut uid_hex = String::with_capacity(24);
        for b in n.uid {
            uid_hex.push_str(&format!("{b:02X}"));
        }
        Self {
            node_id: n.node_id,
            model_number: n.model_number,
            fw_version: n.fw_version,
            uid_hex,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ConnectionSnapshot {
    pub connected: bool,
    pub transport_info: Option<String>,
    pub active_node_id: u8,
    pub active_board: Option<String>,
    pub discovered_nodes: Vec<DiscoveredNodeView>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TelemetrySnapshot {
    pub timestamp_s: f64,
    pub node_id: u8,
    pub present_position_rad: f32,
    pub goal_position_rad: f32,
    pub present_velocity_rad_s: f32,
    pub goal_velocity_rad_s: f32,
    pub present_current_a: f32,
    pub goal_current_a: f32,
    pub foc_iq_a: f32,
    pub foc_id_a: f32,
    pub bus_voltage_v: f32,
    pub bus_current_a: f32,
    pub temp_mosfet_c: f32,
    pub temp_mcu_c: f32,
    pub mag_field_mt: f32,
    pub mag_status_flags: u8,
    pub sensor_crc_errors: u16,
    pub motor_positions_rad: Vec<f32>,
    pub motor_velocities_rad_s: Vec<f32>,
    pub sensor_angles_rad: Vec<f32>,
}

impl From<&TelemetryData> for TelemetrySnapshot {
    fn from(t: &TelemetryData) -> Self {
        Self {
            timestamp_s: t.timestamp_s,
            node_id: t.node_id,
            present_position_rad: t.present_position,
            goal_position_rad: t.goal_position,
            present_velocity_rad_s: t.present_velocity,
            goal_velocity_rad_s: t.goal_velocity,
            present_current_a: t.present_current,
            goal_current_a: t.goal_current,
            foc_iq_a: t.foc_iq,
            foc_id_a: t.foc_id,
            bus_voltage_v: t.bus_voltage,
            bus_current_a: t.bus_current,
            temp_mosfet_c: t.temp_mosfet,
            temp_mcu_c: t.temp_mcu,
            mag_field_mt: t.mag_field_magnitude,
            mag_status_flags: t.mag_status_flags,
            sensor_crc_errors: t.sensor_crc_errors,
            motor_positions_rad: if !t.dyn_motor_positions.is_empty() {
                t.dyn_motor_positions.clone()
            } else {
                t.motor_positions[..t.active_motor_count.clamp(1, 4)].to_vec()
            },
            motor_velocities_rad_s: if !t.dyn_motor_velocities.is_empty() {
                t.dyn_motor_velocities.clone()
            } else {
                t.motor_velocities[..t.active_motor_count.clamp(1, 4)].to_vec()
            },
            sensor_angles_rad: if !t.dyn_sensor_angles.is_empty() {
                t.dyn_sensor_angles.clone()
            } else {
                t.sensor_angles[..t.active_sensor_count.clamp(1, 4)].to_vec()
            },
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SessionStatusSnapshot {
    pub connection: ConnectionSnapshot,
    pub safety: SafetyStatus,
    pub motor_count: usize,
    pub joint_count: usize,
    pub latest_telemetry: Option<TelemetrySnapshot>,
    pub recent_logs: Vec<String>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct LoopTuningPatch {
    pub outer_controller: Option<String>,
    pub joint_index: Option<usize>,
    pub pos_kp: Option<f32>,
    pub pos_ki: Option<f32>,
    pub pos_kd: Option<f32>,
    pub vel_kp: Option<f32>,
    pub vel_ki: Option<f32>,
    pub profile_velocity: Option<f32>,
    pub profile_acceleration: Option<f32>,
    pub adrc_omega_c: Option<f32>,
    pub adrc_omega_o: Option<f32>,
    pub adrc_b0: Option<f32>,
    pub adrc_limit: Option<f32>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MotionCommandInput {
    pub mode: String,
    pub target: f32,
    pub motor_slot: Option<usize>,
    pub open_loop_voltage_v: Option<f32>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct SensorBusPatch {
    pub bus_freq_hz: Option<u32>,
    pub range: Option<u8>,
    pub averaging: Option<u8>,
    pub crc_enable: Option<bool>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AlignmentReport {
    pub node_id: u8,
    pub motor_slot: Option<usize>,
    pub success: bool,
    pub zero_angle_rad: f32,
    pub direction: i8,
    pub measured_pole_pairs: u8,
    pub message: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StepBenchmarkReport {
    pub node_id: u8,
    pub step_rad: f32,
    pub initial_position_rad: f32,
    pub final_position_rad: f32,
    pub peak_position_rad: f32,
    pub rise_time_ms: f32,
    pub settling_time_ms: f32,
    pub overshoot_pct: f32,
    pub steady_state_error_rad: f32,
    pub samples_collected: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RegisterViewEntry {
    pub address: u16,
    pub address_hex: String,
    pub name: String,
    pub description: String,
    pub raw_hex: String,
    pub decoded_u8: Option<u8>,
    pub decoded_u16: Option<u16>,
    pub decoded_u32: Option<u32>,
    pub decoded_f32: Option<f32>,
}

/// Computes step-response dynamics directly from sampled `(timestamp_s, position_rad)` telemetry.
pub fn analyze_step_samples(
    node_id: u8,
    step_rad: f32,
    initial_pos: f32,
    samples: &[(f64, f32)],
) -> StepBenchmarkReport {
    let target = initial_pos + step_rad;
    let sign = if step_rad >= 0.0 { 1.0f32 } else { -1.0f32 };
    let mag = step_rad.abs().max(1e-4);

    if samples.is_empty() {
        return StepBenchmarkReport {
            node_id,
            step_rad,
            initial_position_rad: initial_pos,
            final_position_rad: initial_pos,
            peak_position_rad: initial_pos,
            rise_time_ms: 0.0,
            settling_time_ms: 0.0,
            overshoot_pct: 0.0,
            steady_state_error_rad: step_rad,
            samples_collected: 0,
        };
    }

    let t0 = samples[0].0;
    let mut t10: Option<f64> = None;
    let mut t90: Option<f64> = None;
    let mut max_progress = 0.0f32;
    let mut peak_pos = initial_pos;

    for &(t, pos) in samples {
        let progress = (pos - initial_pos) * sign;
        if progress > max_progress {
            max_progress = progress;
            peak_pos = pos;
        }
        let frac = progress / mag;
        if t10.is_none() && frac >= 0.10 {
            t10 = Some(t);
        }
        if t90.is_none() && frac >= 0.90 {
            t90 = Some(t);
        }
    }

    let rise_time_ms = match (t10, t90) {
        (Some(a), Some(b)) if b >= a => ((b - a) * 1000.0) as f32,
        _ => ((samples.last().unwrap().0 - t0) * 1000.0) as f32,
    };

    let band = (mag * 0.05).max(0.01);
    let mut settling_t = samples.last().unwrap().0 - t0;
    for &(t, pos) in samples.iter().rev() {
        if (pos - target).abs() > band {
            settling_t = (t - t0).max(0.0);
            break;
        }
        settling_t = (t - t0).max(0.0);
    }

    let overshoot_pct = ((max_progress - mag).max(0.0) / mag * 100.0).min(500.0);
    let final_pos = samples.last().unwrap().1;

    StepBenchmarkReport {
        node_id,
        step_rad,
        initial_position_rad: initial_pos,
        final_position_rad: final_pos,
        peak_position_rad: peak_pos,
        rise_time_ms,
        settling_time_ms: (settling_t * 1000.0) as f32,
        overshoot_pct,
        steady_state_error_rad: (target - final_pos).abs(),
        samples_collected: samples.len(),
    }
}

struct SessionState {
    connected: bool,
    transport_info: Option<String>,
    active_node_id: u8,
    active_board: Option<String>,
    active_board_cfg: Option<BarefocBoardConfig>,
    active_board_cfg_text: Option<String>,
    discovered_boards: Vec<DiscoveredBoard>,
    discovered_nodes: Vec<DiscoveredNodeView>,
    control_tables: BTreeMap<u8, Vec<u8>>,
    last_register_read: Option<(u8, u16, Vec<u8>)>,
    latest_telemetry: Option<TelemetrySnapshot>,
    telemetry_ring: VecDeque<TelemetrySnapshot>,
    last_alignment: Option<AlignmentReport>,
    last_step_benchmark: Option<(f32, f32, f32)>,
    bus_scan_gen: u64,
    sensor_scan_gen: u64,
    table_gen: u64,
    reg_read_gen: u64,
    alignment_gen: u64,
    step_gen: u64,
    motors: MotorService,
    joints: JointService,
    recent_logs: VecDeque<String>,
    subscribers: Vec<Sender<SessionEvent>>,
}

impl SessionState {
    fn new(initial_board: Option<String>) -> Self {
        let discovered_boards = BspDiscovery::new().load_examples();
        let mut st = Self {
            connected: false,
            transport_info: None,
            active_node_id: 1,
            active_board: None,
            active_board_cfg: None,
            active_board_cfg_text: None,
            discovered_boards,
            discovered_nodes: Vec::new(),
            control_tables: BTreeMap::new(),
            last_register_read: None,
            latest_telemetry: None,
            telemetry_ring: VecDeque::with_capacity(MAX_TELEMETRY_RING),
            last_alignment: None,
            last_step_benchmark: None,
            bus_scan_gen: 0,
            sensor_scan_gen: 0,
            table_gen: 0,
            reg_read_gen: 0,
            alignment_gen: 0,
            step_gen: 0,
            motors: MotorService::default(),
            joints: JointService::default(),
            recent_logs: VecDeque::with_capacity(MAX_RECENT_LOGS),
            subscribers: Vec::new(),
        };

        let target_board = initial_board.unwrap_or_else(|| "miniata".to_string());
        let _ = st.load_board_by_name(&target_board);
        st
    }

    fn push_log(&mut self, msg: String) {
        if self.recent_logs.len() >= MAX_RECENT_LOGS {
            self.recent_logs.pop_front();
        }
        self.recent_logs.push_back(msg);
    }

    fn broadcast(&mut self, ev: SessionEvent) {
        self.subscribers.retain(|tx| tx.send(ev.clone()).is_ok());
    }

    fn load_board_by_name(&mut self, board_name: &str) -> Result<String, String> {
        let lower = board_name.trim().to_ascii_lowercase();

        if let Some(found) = self
            .discovered_boards
            .iter()
            .find(|b| b.config.board.name.eq_ignore_ascii_case(board_name))
            .cloned()
        {
            let text = found
                .raw_cfg
                .clone()
                .or_else(|| {
                    found
                        .path
                        .as_ref()
                        .and_then(|p| std::fs::read_to_string(p).ok())
                })
                .unwrap_or_else(|| DEFAULT_MINIATA_SAMPLE.to_string());
            let name = found.config.board.name.clone();
            self.apply_parsed_board(name.clone(), found.config, text);
            return Ok(name);
        }

        if matches!(lower.as_str(), "miniata" | "miniata-v1" | "miniata_v1") {
            let cfg = parse_barefoc_cfg(DEFAULT_MINIATA_SAMPLE)?;
            self.apply_parsed_board(
                "miniata".to_string(),
                cfg,
                DEFAULT_MINIATA_SAMPLE.to_string(),
            );
            return Ok("miniata".to_string());
        }

        Err(format!(
            "Board '{board_name}' not found in discovered BSPs or built-in sample (miniata)"
        ))
    }

    fn apply_parsed_board(&mut self, name: String, cfg: BarefocBoardConfig, text: String) {
        self.active_board = Some(name.clone());
        self.motors.sync_from_board_config(&cfg);
        self.joints.reconcile_with_motors(self.motors.motors.len());
        self.active_board_cfg = Some(cfg);
        self.active_board_cfg_text = Some(text);
        self.broadcast(SessionEvent::BoardChanged { board_name: name });
        self.broadcast(SessionEvent::MotorsChanged);
        self.broadcast(SessionEvent::JointsChanged);
    }

    fn ingest_ui_event(&mut self, ev: UiEvent) {
        match &ev {
            UiEvent::Connected { info } => {
                self.connected = true;
                self.transport_info = Some(info.clone());
                self.push_log(format!("Connected: {info}"));
            }
            UiEvent::Disconnected => {
                self.connected = false;
                self.transport_info = None;
                self.push_log("Disconnected".to_string());
            }
            UiEvent::Status(s) | UiEvent::Log(s) => {
                self.push_log(s.clone());
            }
            UiEvent::Error(e) => {
                self.push_log(format!("ERROR: {e}"));
            }
            UiEvent::NodeDiscovered(node) => {
                let view = DiscoveredNodeView::from(node);
                if let Some(existing) = self
                    .discovered_nodes
                    .iter_mut()
                    .find(|n| n.node_id == view.node_id)
                {
                    *existing = view;
                } else {
                    self.discovered_nodes.push(view);
                }
            }
            UiEvent::BusScanComplete { .. } => {
                self.bus_scan_gen = self.bus_scan_gen.saturating_add(1);
            }
            UiEvent::Telemetry(t) => {
                let snap = TelemetrySnapshot::from(t);
                self.latest_telemetry = Some(snap.clone());
                if self.telemetry_ring.len() >= MAX_TELEMETRY_RING {
                    self.telemetry_ring.pop_front();
                }
                self.telemetry_ring.push_back(snap);
            }
            UiEvent::ControlTableData { node_id, table } => {
                self.control_tables.insert(*node_id, table.clone());
                self.motors.sync_from_control_table(table);
                self.table_gen = self.table_gen.saturating_add(1);
            }
            UiEvent::RegisterValue {
                node_id,
                address,
                data,
            } => {
                self.last_register_read = Some((*node_id, *address, data.clone()));
                self.reg_read_gen = self.reg_read_gen.saturating_add(1);
            }
            UiEvent::AlignmentComplete {
                node_id,
                success,
                zero_angle,
                direction,
                measured_pp,
                message,
            } => {
                self.last_alignment = Some(AlignmentReport {
                    node_id: *node_id,
                    motor_slot: None,
                    success: *success,
                    zero_angle_rad: *zero_angle,
                    direction: *direction,
                    measured_pole_pairs: *measured_pp,
                    message: message.clone(),
                });
                if let Some(m) = self.motors.motors.first_mut() {
                    m.zero_electric_angle_rad = *zero_angle;
                    m.sensor_direction = *direction;
                    m.aligned = *success;
                }
                self.alignment_gen = self.alignment_gen.saturating_add(1);
            }
            UiEvent::SlotAlignmentComplete {
                node_id,
                motor_slot,
                success,
                zero_angle,
                direction,
                measured_pp,
                message,
            } => {
                self.last_alignment = Some(AlignmentReport {
                    node_id: *node_id,
                    motor_slot: Some(*motor_slot),
                    success: *success,
                    zero_angle_rad: *zero_angle,
                    direction: *direction,
                    measured_pole_pairs: *measured_pp,
                    message: message.clone(),
                });
                if let Some(m) = self.motors.motors.get_mut(*motor_slot) {
                    m.zero_electric_angle_rad = *zero_angle;
                    m.sensor_direction = *direction;
                    m.aligned = *success;
                }
                self.alignment_gen = self.alignment_gen.saturating_add(1);
            }
            UiEvent::StepBenchmarkFinished {
                rise_time_ms,
                settling_time_ms,
                overshoot_pct,
            } => {
                self.last_step_benchmark = match (*rise_time_ms, *settling_time_ms, *overshoot_pct) {
                    (Some(r), Some(s), Some(o)) => Some((r, s, o)),
                    _ => None,
                };
                self.step_gen = self.step_gen.saturating_add(1);
            }
            UiEvent::SensorsDiscovered { sensors, .. } => {
                self.motors.discovered_sensors = sensors.clone();
                self.sensor_scan_gen = self.sensor_scan_gen.saturating_add(1);
                self.broadcast(SessionEvent::MotorsChanged);
            }
            UiEvent::HomingComplete {
                joint_index,
                success,
                homing_offset_rad,
                min_limit_deg,
                max_limit_deg,
                message,
            } => {
                self.joints.record_homing_complete(
                    *joint_index,
                    *success,
                    *homing_offset_rad,
                    *min_limit_deg,
                    *max_limit_deg,
                    message.clone(),
                );
                self.broadcast(SessionEvent::JointsChanged);
            }
            _ => {}
        }
        self.broadcast(SessionEvent::Worker(ev));
    }
}

/// Thread-safe, headless-first workbench session shared by CLI, MCP, and GUI.
pub struct WorkbenchSession {
    command_tx: Sender<WorkerCommand>,
    #[cfg(target_arch = "wasm32")]
    worker: Mutex<WorkerHandles>,
    state: Arc<Mutex<SessionState>>,
    safety: Arc<SafetySupervisor>,
    stop_flag: Arc<AtomicBool>,
}

impl WorkbenchSession {
    pub fn new(config: SessionConfig) -> Arc<Self> {
        let worker = WorkerHandles::spawn();
        let command_tx = worker.command_tx.clone();
        let state = Arc::new(Mutex::new(SessionState::new(config.initial_board)));
        let safety = Arc::new(SafetySupervisor::new(
            config.safety_policy,
            config.safety_ceilings,
            config.audit_log_path,
        ));
        let stop_flag = Arc::new(AtomicBool::new(false));

        #[cfg(not(target_arch = "wasm32"))]
        {
            let state_bg = Arc::clone(&state);
            let safety_bg = Arc::clone(&safety);
            let stop_bg = Arc::clone(&stop_flag);
            let cmd_bg = command_tx.clone();
            thread::spawn(move || {
                let worker_owned = worker;
                while !stop_bg.load(Ordering::Relaxed) {
                    let mut drained = false;
                    while let Some(ev) = worker_owned.try_recv() {
                        drained = true;
                        if let Ok(mut st) = state_bg.lock() {
                            st.ingest_ui_event(ev);
                        }
                    }

                    if safety_bg.poll_watchdog_expired(0.05) {
                        let node_id = state_bg
                            .lock()
                            .map(|st| st.active_node_id)
                            .unwrap_or(1);
                        let _ = cmd_bg.send(WorkerCommand::SetTorqueEnable {
                            node_id,
                            enable: false,
                        });
                        safety_bg.record_audit(
                            "watchdog",
                            "auto_disarm",
                            format!("Motion lease expired — disarmed node {node_id}"),
                            true,
                        );
                        if let Ok(mut st) = state_bg.lock() {
                            st.push_log(format!(
                                "WATCHDOG: motion lease expired — torque disabled on node {node_id}"
                            ));
                            st.broadcast(SessionEvent::SafetyChanged(safety_bg.status()));
                        }
                    }

                    if !drained {
                        thread::sleep(Duration::from_millis(12));
                    }
                }
            });
        }

        Arc::new(Self {
            command_tx,
            #[cfg(target_arch = "wasm32")]
            worker: Mutex::new(worker),
            state,
            safety,
            stop_flag,
        })
    }

    /// Creates a non-owning `WorkerHandles` command proxy for GUI panels that send `WorkerCommand`s directly.
    pub fn worker_proxy(&self) -> WorkerHandles {
        WorkerHandles::from_sender(self.command_tx.clone())
    }

    /// Sends a raw `WorkerCommand` into the shared engine.
    pub fn send_worker_command(&self, cmd: WorkerCommand) {
        let _ = self.command_tx.send(cmd);
    }

    /// Subscribes to live `SessionEvent`s (used by the desktop/web GUI and MCP SSE streams).
    pub fn subscribe(&self) -> Receiver<SessionEvent> {
        let (tx, rx) = mpsc::channel();
        if let Ok(mut st) = self.state.lock() {
            st.subscribers.push(tx);
        }
        rx
    }

    /// Advances the session on `wasm32` targets (ticks the sim worker, drains events, checks watchdog).
    pub fn tick(&self, dt_s: f64) {
        #[cfg(target_arch = "wasm32")]
        {
            if let Ok(mut w) = self.worker.lock() {
                w.tick(dt_s);
                while let Some(ev) = w.try_recv() {
                    if let Ok(mut st) = self.state.lock() {
                        st.ingest_ui_event(ev);
                    }
                }
            }
            if self.safety.poll_watchdog_expired(dt_s) {
                let node_id = self.active_node_id();
                let _ = self.command_tx.send(WorkerCommand::SetTorqueEnable {
                    node_id,
                    enable: false,
                });
                self.safety.record_audit(
                    "watchdog",
                    "auto_disarm",
                    format!("Motion lease expired — disarmed node {node_id}"),
                    true,
                );
                if let Ok(mut st) = self.state.lock() {
                    st.broadcast(SessionEvent::SafetyChanged(self.safety.status()));
                }
            }
        }
        #[cfg(not(target_arch = "wasm32"))]
        let _ = dt_s;
    }

    pub fn safety(&self) -> &SafetySupervisor {
        &self.safety
    }

    pub fn safety_status(&self) -> SafetyStatus {
        self.safety.status()
    }

    pub fn recent_audit(&self, limit: usize) -> Vec<AuditEntry> {
        self.safety.recent_audit(limit)
    }

    pub fn active_node_id(&self) -> u8 {
        self.state.lock().map(|st| st.active_node_id).unwrap_or(1)
    }

    pub fn set_active_node_id(&self, node_id: u8) {
        if let Ok(mut st) = self.state.lock() {
            st.active_node_id = node_id;
        }
    }

    pub fn notify_remote_client_connected(&self) -> usize {
        let count = self.safety.client_connected();
        if let Ok(mut st) = self.state.lock() {
            st.broadcast(SessionEvent::SafetyChanged(self.safety.status()));
        }
        count
    }

    pub fn notify_remote_client_disconnected(&self, reason: &str) {
        if self.safety.client_disconnected() {
            let node_id = self.active_node_id();
            let _ = self.command_tx.send(WorkerCommand::SetTorqueEnable {
                node_id,
                enable: false,
            });
            self.safety.record_audit(
                "watchdog",
                "disconnect_disarm",
                format!("All remote clients disconnected ({reason}) — disarmed node {node_id}"),
                true,
            );
        }
        if let Ok(mut st) = self.state.lock() {
            st.broadcast(SessionEvent::SafetyChanged(self.safety.status()));
        }
    }

    pub fn set_remote_motion_paused(&self, paused: bool) {
        self.safety.set_remote_motion_paused(paused);
        if paused {
            let node_id = self.active_node_id();
            let _ = self.command_tx.send(WorkerCommand::SetTorqueEnable {
                node_id,
                enable: false,
            });
        }
        self.safety.record_audit(
            "gui",
            if paused {
                "pause_remote_motion"
            } else {
                "resume_remote_motion"
            },
            if paused {
                "Desktop operator paused autonomous motion and disarmed torque"
            } else {
                "Desktop operator resumed autonomous motion"
            },
            true,
        );
        if let Ok(mut st) = self.state.lock() {
            st.broadcast(SessionEvent::SafetyChanged(self.safety.status()));
        }
    }

    // ── Discovery, Connection & Bus Scan ─────────────────────────────────────

    pub fn list_transports(&self) -> TransportScanReport {
        transports::scan_all_transports(1)
    }

    pub fn connect(&self, actor: &str, cfg: TransportConfig) -> Result<ConnectionSnapshot, String> {
        let info_hint = format!("{cfg:?}");
        if let TransportConfig::Simulated { node_id } = &cfg {
            self.set_active_node_id(*node_id);
        }
        let _ = self.command_tx.send(WorkerCommand::Connect(cfg));

        // Wait briefly on native for the worker to emit Connected
        #[cfg(not(target_arch = "wasm32"))]
        {
            let deadline = Instant::now() + Duration::from_millis(1200);
            while Instant::now() < deadline {
                if self.state.lock().map(|s| s.connected).unwrap_or(false) {
                    break;
                }
                thread::sleep(Duration::from_millis(20));
            }
        }

        // Sync active board motor/sensor counts into simulator if connected
        let (mc, sc) = {
            let st = self.state.lock().unwrap();
            (st.motors.motors.len().max(1), st.motors.sensors.len().max(1))
        };
        let _ = self.command_tx.send(WorkerCommand::ConfigureSimBoard {
            motor_count: mc,
            sensor_count: sc,
        });
        let node_id = self.active_node_id();
        let _ = self.command_tx.send(WorkerCommand::ReadControlTable { node_id });

        self.safety
            .record_audit(actor, "connect", info_hint, true);
        Ok(self.connection_snapshot())
    }

    pub fn disconnect(&self, actor: &str) -> Result<ConnectionSnapshot, String> {
        let node_id = self.active_node_id();
        let _ = self.command_tx.send(WorkerCommand::SetTorqueEnable {
            node_id,
            enable: false,
        });
        let _ = self.command_tx.send(WorkerCommand::Disconnect);
        self.safety.clear_lease();
        #[cfg(not(target_arch = "wasm32"))]
        {
            let deadline = Instant::now() + Duration::from_millis(400);
            while Instant::now() < deadline {
                if !self.state.lock().map(|s| s.connected).unwrap_or(false) {
                    break;
                }
                thread::sleep(Duration::from_millis(15));
            }
        }
        self.safety
            .record_audit(actor, "disconnect", "Disconnected and disarmed", true);
        Ok(self.connection_snapshot())
    }

    pub fn scan_nodes(&self, actor: &str) -> Result<Vec<DiscoveredNodeView>, String> {
        let start_gen = self.state.lock().unwrap().bus_scan_gen;
        let _ = self.command_tx.send(WorkerCommand::ScanNodes);

        #[cfg(not(target_arch = "wasm32"))]
        {
            let deadline = Instant::now() + Duration::from_millis(2000);
            while Instant::now() < deadline {
                if self.state.lock().unwrap().bus_scan_gen > start_gen {
                    break;
                }
                thread::sleep(Duration::from_millis(25));
            }
        }
        #[cfg(target_arch = "wasm32")]
        let _ = start_gen;

        let nodes = self.state.lock().unwrap().discovered_nodes.clone();
        self.safety.record_audit(
            actor,
            "scan_nodes",
            format!("Found {} node(s)", nodes.len()),
            true,
        );
        Ok(nodes)
    }

    pub fn connection_snapshot(&self) -> ConnectionSnapshot {
        let st = self.state.lock().unwrap();
        ConnectionSnapshot {
            connected: st.connected,
            transport_info: st.transport_info.clone(),
            active_node_id: st.active_node_id,
            active_board: st.active_board.clone(),
            discovered_nodes: st.discovered_nodes.clone(),
        }
    }

    pub fn status_snapshot(&self) -> SessionStatusSnapshot {
        let st = self.state.lock().unwrap();
        SessionStatusSnapshot {
            connection: ConnectionSnapshot {
                connected: st.connected,
                transport_info: st.transport_info.clone(),
                active_node_id: st.active_node_id,
                active_board: st.active_board.clone(),
                discovered_nodes: st.discovered_nodes.clone(),
            },
            safety: self.safety.status(),
            motor_count: st.motors.motors.len(),
            joint_count: st.joints.joints.len(),
            latest_telemetry: st.latest_telemetry.clone(),
            recent_logs: st.recent_logs.iter().cloned().collect(),
        }
    }

    // ── Board / BSP / `.cfg` Management ──────────────────────────────────────

    pub fn list_boards(&self) -> Vec<serde_json::Value> {
        let st = self.state.lock().unwrap();
        let mut out: Vec<serde_json::Value> = st
            .discovered_boards
            .iter()
            .map(|b| {
                serde_json::json!({
                    "name": b.config.board.name,
                    "source": "discovered",
                    "cfg_path": b.path.as_ref().map(|p| p.display().to_string()),
                    "mcu": b.config.board.mcu,
                    "family": b.config.board.family,
                })
            })
            .collect();
        if !st
            .discovered_boards
            .iter()
            .any(|b| b.config.board.name.eq_ignore_ascii_case("miniata"))
        {
            let mcu = parse_barefoc_cfg(DEFAULT_MINIATA_SAMPLE)
                .map(|c| c.board.mcu)
                .unwrap_or_default();
            out.push(serde_json::json!({
                "name": "miniata",
                "source": "builtin_sample",
                "mcu": mcu,
            }));
        }
        out
    }

    pub fn select_board(&self, actor: &str, board_name: &str) -> Result<BoardCfgSummary, String> {
        let summary = {
            let mut st = self.state.lock().unwrap();
            let canonical = st.load_board_by_name(board_name)?;
            let mc = st.motors.motors.len().max(1);
            let sc = st.motors.sensors.len().max(1);
            let _ = self.command_tx.send(WorkerCommand::ConfigureSimBoard {
                motor_count: mc,
                sensor_count: sc,
            });
            let cfg_text = st.active_board_cfg_text.clone().unwrap_or_default();
            let pin_conflicts = check_cfg_pins(&cfg_text).conflicts.len();
            let mut sum = if let Some(ref parsed) = st.active_board_cfg {
                summarize_board_cfg(parsed, pin_conflicts)
            } else {
                validate_cfg_text(&cfg_text)?
            };
            sum.board_name = canonical;
            sum
        };
        self.safety
            .record_audit(actor, "select_board", board_name, true);
        Ok(summary)
    }

    pub fn active_cfg_text(&self) -> Option<(String, String)> {
        let st = self.state.lock().unwrap();
        Some((
            st.active_board.clone()?,
            st.active_board_cfg_text.clone()?,
        ))
    }

    pub fn validate_cfg(&self, content: &str, _is_bareboot: bool) -> Result<BoardCfgSummary, String> {
        validate_cfg_text(content)
    }

    pub fn check_cfg_pins(&self, content: &str) -> PinCheckReport {
        check_cfg_pins(content)
    }

    pub fn patch_active_cfg(
        &self,
        actor: &str,
        section: &str,
        key: &str,
        value: &str,
    ) -> Result<(String, BoardCfgSummary, PinCheckReport), String> {
        self.safety.check_write_allowed(actor)?;
        let current = self
            .state
            .lock()
            .unwrap()
            .active_board_cfg_text
            .clone()
            .ok_or_else(|| "No active board .cfg loaded".to_string())?;
        let patched = patch_cfg_section_key(&current, section, key, value);
        let summary = validate_cfg_text(&patched)?;
        let pins = check_cfg_pins(&patched);
        let parsed = parse_barefoc_cfg(&patched)?;
        {
            let mut st = self.state.lock().unwrap();
            let name = st
                .active_board
                .clone()
                .unwrap_or_else(|| "custom".to_string());
            st.apply_parsed_board(name, parsed, patched.clone());
        }
        self.safety.record_audit(
            actor,
            "patch_cfg",
            format!("[{section}] {key} = {value}"),
            true,
        );
        Ok((patched, summary, pins))
    }

    // ── Flash Service ────────────────────────────────────────────────────────

    pub fn flash_firmware(&self, actor: &str, req: &FlashRequest) -> Result<FlashReport, String> {
        if !req.dry_run {
            self.safety.check_write_allowed(actor)?;
            let node_id = self.active_node_id();
            let _ = self.command_tx.send(WorkerCommand::SetTorqueEnable {
                node_id,
                enable: false,
            });
            self.safety.clear_lease();
        }
        let report = execute_flash(req)?;
        self.safety.record_audit(
            actor,
            if req.is_bootloader {
                "flash_bootloader"
            } else {
                "flash_firmware"
            },
            format!(
                "{:?} {} ({} bytes, dry_run={})",
                req.backend, req.chip_name, report.bytes_written, req.dry_run
            ),
            true,
        );
        Ok(report)
    }

    // ── Logical Motors & Sensors ─────────────────────────────────────────────

    pub fn motor_bank_snapshot(&self) -> MotorBankSnapshot {
        self.state.lock().unwrap().motors.snapshot()
    }

    pub fn add_motor(
        &self,
        actor: &str,
        node_id: Option<u8>,
        motor_type_str: &str,
        name: Option<String>,
    ) -> Result<LogicalMotorView, String> {
        self.safety.check_write_allowed(actor)?;
        let motor_type: MotorType = parse_motor_type(motor_type_str)?;
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let (motor, cmds) = {
            let mut st = self.state.lock().unwrap();
            let res = st.motors.add_motor(nid, motor_type, name)?;
            let mc = st.motors.motors.len();
            st.joints.reconcile_with_motors(mc);
            st.broadcast(SessionEvent::MotorsChanged);
            st.broadcast(SessionEvent::JointsChanged);
            res
        };
        for c in cmds {
            let _ = self.command_tx.send(c);
        }
        self.safety.record_audit(
            actor,
            "add_motor",
            format!("M{} {} ({})", motor.slot, motor.motor_type, motor.wiring_port),
            true,
        );
        Ok(motor)
    }

    pub fn update_motor(
        &self,
        actor: &str,
        node_id: Option<u8>,
        slot: usize,
        patch: MotorUpdatePatch,
    ) -> Result<LogicalMotorView, String> {
        self.safety.check_write_allowed(actor)?;
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let (motor, cmds) = {
            let mut st = self.state.lock().unwrap();
            let res = st.motors.update_motor(nid, slot, patch)?;
            st.broadcast(SessionEvent::MotorsChanged);
            res
        };
        for c in cmds {
            let _ = self.command_tx.send(c);
        }
        self.safety.record_audit(
            actor,
            "update_motor",
            format!("Updated M{slot} ({})", motor.name),
            true,
        );
        Ok(motor)
    }

    pub fn remove_motor(&self, actor: &str, node_id: Option<u8>, slot: usize) -> Result<(), String> {
        self.safety.check_write_allowed(actor)?;
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let cmds = {
            let mut st = self.state.lock().unwrap();
            let cmds = st.motors.remove_motor(nid, slot)?;
            let mc = st.motors.motors.len();
            st.joints.reconcile_with_motors(mc);
            st.broadcast(SessionEvent::MotorsChanged);
            st.broadcast(SessionEvent::JointsChanged);
            cmds
        };
        for c in cmds {
            let _ = self.command_tx.send(c);
        }
        self.safety
            .record_audit(actor, "remove_motor", format!("Removed M{slot}"), true);
        Ok(())
    }

    pub fn scan_sensors(
        &self,
        actor: &str,
        node_id: Option<u8>,
    ) -> Result<Vec<DiscoveredSensorInfo>, String> {
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let start_gen = self.state.lock().unwrap().sensor_scan_gen;
        let _ = self.command_tx.send(WorkerCommand::ScanSensors { node_id: nid });
        #[cfg(not(target_arch = "wasm32"))]
        {
            let deadline = Instant::now() + Duration::from_millis(1500);
            while Instant::now() < deadline {
                if self.state.lock().unwrap().sensor_scan_gen > start_gen {
                    break;
                }
                thread::sleep(Duration::from_millis(20));
            }
        }
        #[cfg(target_arch = "wasm32")]
        let _ = start_gen;
        let found = self.state.lock().unwrap().motors.discovered_sensors.clone();
        self.safety.record_audit(
            actor,
            "scan_sensors",
            format!("Discovered {} sensor(s) on node {nid}", found.len()),
            true,
        );
        Ok(found)
    }

    pub fn configure_sensor_port(
        &self,
        actor: &str,
        node_id: Option<u8>,
        sensor_slot: usize,
        sensor_type: u8,
        bus_addr_or_cs: u8,
    ) -> Result<(), String> {
        self.safety.check_write_allowed(actor)?;
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let _ = self.command_tx.send(WorkerCommand::ConfigureSensorPort {
            node_id: nid,
            sensor_slot,
            sensor_type,
            bus_addr_or_cs,
        });
        {
            let mut st = self.state.lock().unwrap();
            if let Some(s) = st.motors.sensors.get_mut(sensor_slot) {
                s.bus_addr_or_cs = bus_addr_or_cs;
                s.sensor_type = format!("type_{sensor_type}");
            }
            st.broadcast(SessionEvent::MotorsChanged);
        }
        self.safety.record_audit(
            actor,
            "configure_sensor",
            format!("Slot {sensor_slot} type={sensor_type} addr=0x{bus_addr_or_cs:02X}"),
            true,
        );
        Ok(())
    }

    pub fn configure_sensor_bus(
        &self,
        actor: &str,
        node_id: Option<u8>,
        patch: SensorBusPatch,
    ) -> Result<(), String> {
        self.safety.check_write_allowed(actor)?;
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let mut writes: Vec<(u16, Vec<u8>)> = Vec::new();
        {
            let mut st = self.state.lock().unwrap();
            if let Some(f) = patch.bus_freq_hz {
                st.motors.sensor_bus.bus_freq_hz = f;
                writes.push((0x54, f.to_le_bytes().to_vec()));
            }
            if let Some(r) = patch.range {
                st.motors.sensor_bus.range = r;
                writes.push((0x58, vec![r]));
            }
            if let Some(a) = patch.averaging {
                st.motors.sensor_bus.averaging = a;
                writes.push((0x59, vec![a]));
            }
            if let Some(c) = patch.crc_enable {
                st.motors.sensor_bus.crc_enable = c;
                writes.push((0x5A, vec![u8::from(c)]));
            }
            st.broadcast(SessionEvent::MotorsChanged);
        }
        for (address, data) in writes {
            let _ = self.command_tx.send(WorkerCommand::WriteRegister {
                node_id: nid,
                address,
                data,
            });
        }
        self.safety
            .record_audit(actor, "configure_sensor_bus", format!("Node {nid}"), true);
        Ok(())
    }

    // ── Joints & Kinematics ──────────────────────────────────────────────────

    pub fn list_joints(&self) -> Vec<JointDefinition> {
        self.state.lock().unwrap().joints.joints.clone()
    }

    pub fn configure_joint(
        &self,
        actor: &str,
        node_id: Option<u8>,
        input: JointConfigInput,
    ) -> Result<JointDefinition, String> {
        self.safety.check_write_allowed(actor)?;
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let (def, cmds) = {
            let mut st = self.state.lock().unwrap();
            let mc = st.motors.motors.len();
            let res = st.joints.configure_joint(nid, mc, input)?;
            st.broadcast(SessionEvent::JointsChanged);
            res
        };
        for c in cmds {
            let _ = self.command_tx.send(c);
        }
        self.safety.record_audit(
            actor,
            "configure_joint",
            format!("J{} {} ({:?})", def.index, def.name, def.kind),
            true,
        );
        Ok(def)
    }

    pub fn remove_joint(&self, actor: &str, joint_index: usize) -> Result<JointDefinition, String> {
        self.safety.check_write_allowed(actor)?;
        let removed = {
            let mut st = self.state.lock().unwrap();
            let r = st.joints.remove_joint(joint_index)?;
            st.broadcast(SessionEvent::JointsChanged);
            r
        };
        self.safety.record_audit(
            actor,
            "remove_joint",
            format!("Removed J{joint_index} ({})", removed.name),
            true,
        );
        Ok(removed)
    }

    pub fn home_joint(
        &self,
        actor: &str,
        node_id: Option<u8>,
        joint_index: usize,
        strategy: HomingStrategy,
        current_limit_a: f32,
        speed_rad_s: f32,
        margin_deg: f32,
        abort: bool,
    ) -> Result<(), String> {
        if !abort {
            self.safety
                .check_and_lease_motion(actor, MotionGuardKind::Homing, Some(current_limit_a))?;
            self.safety
                .check_and_lease_motion(actor, MotionGuardKind::Velocity, Some(speed_rad_s))?;
        }
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let cmd = {
            let mut st = self.state.lock().unwrap();
            let c = st.joints.build_homing_command(
                nid,
                joint_index,
                strategy,
                current_limit_a,
                speed_rad_s,
                margin_deg,
                abort,
            )?;
            st.broadcast(SessionEvent::JointsChanged);
            c
        };
        let _ = self.command_tx.send(cmd);
        self.safety.record_audit(
            actor,
            if abort { "abort_homing" } else { "home_joint" },
            format!("J{joint_index} strategy={strategy:?}"),
            true,
        );
        Ok(())
    }

    pub fn drive_joint(
        &self,
        actor: &str,
        node_id: Option<u8>,
        joint_index: usize,
        targets_deg: &[f32],
        velocity_mode: bool,
    ) -> Result<(), String> {
        let max_mag = targets_deg
            .iter()
            .map(|v| v.abs())
            .fold(0.0f32, f32::max);
        let guard = if velocity_mode {
            MotionGuardKind::Velocity
        } else {
            MotionGuardKind::Position
        };
        self.safety
            .check_and_lease_motion(actor, guard, Some(max_mag))?;
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let cmds = self
            .state
            .lock()
            .unwrap()
            .joints
            .build_drive_command(nid, joint_index, targets_deg, velocity_mode)?;
        for c in cmds {
            let _ = self.command_tx.send(c);
        }
        self.safety.record_audit(
            actor,
            "drive_joint",
            format!("J{joint_index} targets={targets_deg:?} vel_mode={velocity_mode}"),
            true,
        );
        Ok(())
    }

    // ── Calibration, Motion Control, Tuning & Benchmarks ─────────────────────

    pub fn run_calibration(
        &self,
        actor: &str,
        node_id: Option<u8>,
        motor_slot: Option<usize>,
        expected_pole_pairs: Option<u16>,
        align_voltage_v: Option<f32>,
    ) -> Result<AlignmentReport, String> {
        let voltage = align_voltage_v.unwrap_or(3.0);
        self.safety
            .check_and_lease_motion(actor, MotionGuardKind::Calibration, Some(voltage))?;
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let start_gen = self.state.lock().unwrap().alignment_gen;

        if let Some(slot) = motor_slot {
            let pp = expected_pole_pairs.unwrap_or(7);
            let _ = self.command_tx.send(WorkerCommand::TriggerSlotAlignment {
                node_id: nid,
                motor_slot: slot,
                expected_pole_pairs: pp,
                align_voltage: voltage,
            });
        } else {
            let _ = self
                .command_tx
                .send(WorkerCommand::TriggerElectricalAlignment { node_id: nid });
        }

        #[cfg(not(target_arch = "wasm32"))]
        {
            let deadline = Instant::now() + Duration::from_secs(4);
            while Instant::now() < deadline {
                if self.state.lock().unwrap().alignment_gen > start_gen {
                    break;
                }
                thread::sleep(Duration::from_millis(25));
            }
        }
        #[cfg(target_arch = "wasm32")]
        let _ = start_gen;

        let report = self
            .state
            .lock()
            .unwrap()
            .last_alignment
            .clone()
            .unwrap_or(AlignmentReport {
                node_id: nid,
                motor_slot,
                success: false,
                zero_angle_rad: 0.0,
                direction: 1,
                measured_pole_pairs: expected_pole_pairs.unwrap_or(7) as u8,
                message: "Alignment command queued (no completion packet yet)".to_string(),
            });
        self.safety.record_audit(
            actor,
            "run_calibration",
            format!(
                "Node {nid} slot={motor_slot:?} success={} zero={:.4}rad",
                report.success, report.zero_angle_rad
            ),
            report.success,
        );
        Ok(report)
    }

    pub fn set_torque_enable(
        &self,
        actor: &str,
        node_id: Option<u8>,
        enable: bool,
    ) -> Result<(), String> {
        if enable {
            self.safety
                .check_and_lease_motion(actor, MotionGuardKind::Position, None)?;
        } else {
            self.safety.clear_lease();
        }
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let _ = self.command_tx.send(WorkerCommand::SetTorqueEnable {
            node_id: nid,
            enable,
        });
        self.safety.record_audit(
            actor,
            "set_torque_enable",
            format!("Node {nid} enable={enable}"),
            true,
        );
        Ok(())
    }

    pub fn drive_motion(
        &self,
        actor: &str,
        node_id: Option<u8>,
        input: MotionCommandInput,
    ) -> Result<f32, String> {
        let mode_low = input.mode.trim().to_ascii_lowercase();
        let nid = node_id.unwrap_or_else(|| self.active_node_id());

        let (guard_kind, op_mode) = match mode_low.as_str() {
            "position" | "pos" => (MotionGuardKind::Position, OperatingMode::Position),
            "velocity" | "vel" => (MotionGuardKind::Velocity, OperatingMode::Velocity),
            "current" | "torque" => (MotionGuardKind::Current, OperatingMode::Torque),
            "voltage" => (MotionGuardKind::Voltage, OperatingMode::OpenLoopVoltage),
            "open_loop" | "open_velocity" => {
                let v = input.open_loop_voltage_v.unwrap_or(2.0);
                self.safety
                    .check_and_lease_motion(actor, MotionGuardKind::Voltage, Some(v))?;
                let lease = self.safety.check_and_lease_motion(
                    actor,
                    MotionGuardKind::Velocity,
                    Some(input.target),
                )?;
                let _ = self.command_tx.send(WorkerCommand::DriveOpenLoop {
                    node_id: nid,
                    motor_slot: input.motor_slot.unwrap_or(0),
                    voltage: v,
                    velocity_rad_s: input.target,
                });
                self.safety.record_audit(
                    actor,
                    "drive_open_loop",
                    format!("Node {nid} v={v:.2}V vel={:.2}rad/s", input.target),
                    true,
                );
                return Ok(lease);
            }
            other => {
                return Err(format!(
                    "Unknown motion mode '{other}'. Expected position, velocity, current, voltage, or open_loop"
                ));
            }
        };

        let lease = self
            .safety
            .check_and_lease_motion(actor, guard_kind, Some(input.target))?;

        let _ = self.command_tx.send(WorkerCommand::WriteRegister {
            node_id: nid,
            address: registers::REG_OPERATING_MODE as u16,
            data: vec![op_mode as u8],
        });
        let _ = self.command_tx.send(WorkerCommand::SetTorqueEnable {
            node_id: nid,
            enable: true,
        });
        match guard_kind {
            MotionGuardKind::Position => {
                let _ = self.command_tx.send(WorkerCommand::SetGoalPosition {
                    node_id: nid,
                    position: input.target,
                });
            }
            MotionGuardKind::Velocity => {
                let _ = self.command_tx.send(WorkerCommand::SetGoalVelocity {
                    node_id: nid,
                    velocity: input.target,
                });
            }
            MotionGuardKind::Current => {
                let _ = self.command_tx.send(WorkerCommand::SetGoalCurrent {
                    node_id: nid,
                    current: input.target,
                });
            }
            MotionGuardKind::Voltage => {
                let _ = self.command_tx.send(WorkerCommand::SetGoalVoltage {
                    node_id: nid,
                    voltage: input.target,
                });
            }
            _ => {}
        }

        self.safety.record_audit(
            actor,
            "drive_motion",
            format!("Node {nid} mode={mode_low} target={:.3}", input.target),
            true,
        );
        Ok(lease)
    }

    pub fn tune_loop(
        &self,
        actor: &str,
        node_id: Option<u8>,
        patch: LoopTuningPatch,
    ) -> Result<Vec<(u16, usize)>, String> {
        self.safety.check_write_allowed(actor)?;
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let joint = patch.joint_index.unwrap_or(0).min(3);
        let mut writes: Vec<(u16, Vec<u8>)> = Vec::new();

        if let Some(ref ctrl) = patch.outer_controller {
            let mode = match ctrl.trim().to_ascii_lowercase().as_str() {
                "pid" => OuterControllerMode::Pid as u8,
                "adrc" => OuterControllerMode::Adrc as u8,
                other => {
                    return Err(format!(
                        "Unknown outer_controller '{other}'. Expected 'pid' or 'adrc'"
                    ));
                }
            };
            if let Some(addr) = registers::reg_outer_controller_mode(joint) {
                writes.push((addr as u16, vec![mode]));
            }
        }
        if let Some(v) = patch.pos_kp {
            writes.push((0x10C, v.to_le_bytes().to_vec()));
        }
        if let Some(v) = patch.pos_ki {
            writes.push((0x110, v.to_le_bytes().to_vec()));
        }
        if let Some(v) = patch.pos_kd {
            writes.push((0x114, v.to_le_bytes().to_vec()));
        }
        if let Some(v) = patch.vel_kp {
            writes.push((0x118, v.to_le_bytes().to_vec()));
        }
        if let Some(v) = patch.vel_ki {
            writes.push((0x11C, v.to_le_bytes().to_vec()));
        }
        if let Some(v) = patch.profile_velocity {
            writes.push((0x124, v.to_le_bytes().to_vec()));
        }
        if let Some(v) = patch.profile_acceleration {
            writes.push((0x128, v.to_le_bytes().to_vec()));
        }
        if let Some(v) = patch.adrc_omega_c {
            if let Some(addr) = registers::reg_adrc_omega_c(joint) {
                writes.push((addr as u16, v.to_le_bytes().to_vec()));
            }
        }
        if let Some(v) = patch.adrc_omega_o {
            if let Some(addr) = registers::reg_adrc_omega_o(joint) {
                writes.push((addr as u16, v.to_le_bytes().to_vec()));
            }
        }
        if let Some(v) = patch.adrc_b0 {
            if let Some(addr) = registers::reg_adrc_b0(joint) {
                writes.push((addr as u16, v.to_le_bytes().to_vec()));
            }
        }
        if let Some(v) = patch.adrc_limit {
            if let Some(addr) = registers::reg_adrc_limit(joint) {
                writes.push((addr as u16, v.to_le_bytes().to_vec()));
            }
        }

        let summary: Vec<(u16, usize)> = writes.iter().map(|(a, d)| (*a, d.len())).collect();
        for (address, data) in writes {
            let _ = self.command_tx.send(WorkerCommand::WriteRegister {
                node_id: nid,
                address,
                data,
            });
        }
        self.safety.record_audit(
            actor,
            "tune_loop",
            format!("Node {nid} wrote {} tuning register(s)", summary.len()),
            true,
        );
        Ok(summary)
    }

    pub fn run_step_benchmark(
        &self,
        actor: &str,
        node_id: Option<u8>,
        step_rad: f32,
        duration_ms: u64,
    ) -> Result<StepBenchmarkReport, String> {
        if !step_rad.is_finite() || step_rad.abs() < 0.01 {
            return Err("step_rad must be finite with |step_rad| >= 0.01".to_string());
        }
        self.safety
            .check_and_lease_motion(actor, MotionGuardKind::Position, Some(step_rad))?;
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let initial_pos = self
            .state
            .lock()
            .unwrap()
            .latest_telemetry
            .as_ref()
            .map(|t| t.present_position_rad)
            .unwrap_or(0.0);

        let _ = self.command_tx.send(WorkerCommand::SetTorqueEnable {
            node_id: nid,
            enable: true,
        });
        let _ = self.command_tx.send(WorkerCommand::SetGoalPosition {
            node_id: nid,
            position: initial_pos + step_rad,
        });

        #[allow(unused_mut)]
        let mut samples: Vec<(f64, f32)> = Vec::new();
        #[cfg(not(target_arch = "wasm32"))]
        {
            let dur = Duration::from_millis(duration_ms.clamp(150, 4000));
            let start = Instant::now();
            while start.elapsed() < dur {
                if let Some(t) = self.state.lock().unwrap().latest_telemetry.as_ref() {
                    let elapsed = start.elapsed().as_secs_f64();
                    samples.push((elapsed, t.present_position_rad));
                }
                thread::sleep(Duration::from_millis(20));
            }
        }
        #[cfg(target_arch = "wasm32")]
        let _ = duration_ms;

        let report = analyze_step_samples(nid, step_rad, initial_pos, &samples);
        self.safety.record_audit(
            actor,
            "run_step_benchmark",
            format!(
                "Node {nid} step={step_rad:.2}rad rise={:.1}ms settle={:.1}ms os={:.1}%",
                report.rise_time_ms, report.settling_time_ms, report.overshoot_pct
            ),
            true,
        );
        Ok(report)
    }

    pub fn latest_telemetry(&self) -> Option<TelemetrySnapshot> {
        self.state.lock().unwrap().latest_telemetry.clone()
    }

    pub fn sample_telemetry(&self, count: usize) -> Vec<TelemetrySnapshot> {
        let st = self.state.lock().unwrap();
        let len = st.telemetry_ring.len();
        let skip = len.saturating_sub(count.max(1));
        st.telemetry_ring.iter().skip(skip).cloned().collect()
    }

    // ── Health, Faults, Registers, NVM, Reboot & Safety Guardrails ───────────

    pub fn refresh_control_table(&self, node_id: Option<u8>) -> Vec<u8> {
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let start_gen = self.state.lock().unwrap().table_gen;
        let _ = self
            .command_tx
            .send(WorkerCommand::ReadControlTable { node_id: nid });
        #[cfg(not(target_arch = "wasm32"))]
        {
            let deadline = Instant::now() + Duration::from_millis(600);
            while Instant::now() < deadline {
                if self.state.lock().unwrap().table_gen > start_gen {
                    break;
                }
                thread::sleep(Duration::from_millis(15));
            }
        }
        #[cfg(target_arch = "wasm32")]
        let _ = start_gen;

        self.state
            .lock()
            .unwrap()
            .control_tables
            .get(&nid)
            .cloned()
            .unwrap_or_else(|| vec![0u8; registers::CONTROL_TABLE_SIZE])
    }

    pub fn board_health(&self, node_id: Option<u8>) -> BoardHealthSnapshot {
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let table = self.refresh_control_table(Some(nid));
        let (v, a, tm, tmc) = self
            .state
            .lock()
            .unwrap()
            .latest_telemetry
            .as_ref()
            .map(|t| (t.bus_voltage_v, t.bus_current_a, t.temp_mosfet_c, t.temp_mcu_c))
            .unwrap_or((0.0, 0.0, 0.0, 0.0));
        decode_board_health(nid, &table, v, a, tm, tmc)
    }

    pub fn configure_hardware_limits(
        &self,
        actor: &str,
        node_id: Option<u8>,
        patch: SafetyLimitsPatch,
    ) -> Result<BoardHealthSnapshot, String> {
        self.safety.check_write_allowed(actor)?;
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let writes = encode_safety_limits_patch(&patch)?;
        for (address, data) in writes {
            let _ = self.command_tx.send(WorkerCommand::WriteRegister {
                node_id: nid,
                address,
                data,
            });
        }
        self.safety.record_audit(
            actor,
            "configure_hardware_limits",
            format!("Updated hardware limit registers on node {nid}"),
            true,
        );
        Ok(self.board_health(Some(nid)))
    }

    pub fn read_register(
        &self,
        node_id: Option<u8>,
        address: u16,
        length: usize,
    ) -> Result<RegisterViewEntry, String> {
        let len = length.clamp(1, 64);
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let start_gen = self.state.lock().unwrap().reg_read_gen;
        let _ = self.command_tx.send(WorkerCommand::ReadRegister {
            node_id: nid,
            address,
            len,
        });
        #[cfg(not(target_arch = "wasm32"))]
        {
            let deadline = Instant::now() + Duration::from_millis(500);
            while Instant::now() < deadline {
                if self.state.lock().unwrap().reg_read_gen > start_gen {
                    break;
                }
                thread::sleep(Duration::from_millis(15));
            }
        }
        #[cfg(target_arch = "wasm32")]
        let _ = start_gen;

        let data = {
            let st = self.state.lock().unwrap();
            if let Some((rn, ra, ref bytes)) = st.last_register_read {
                if rn == nid && ra == address {
                    bytes.clone()
                } else {
                    st.control_tables
                        .get(&nid)
                        .and_then(|t| t.get(address as usize..(address as usize + len)))
                        .map(|s| s.to_vec())
                        .unwrap_or_else(|| vec![0u8; len])
                }
            } else {
                vec![0u8; len]
            }
        };

        let (name, desc) = registers::describe_register(address);
        let raw_hex = data
            .iter()
            .map(|b| format!("{b:02X}"))
            .collect::<Vec<_>>()
            .join(" ");
        Ok(RegisterViewEntry {
            address,
            address_hex: format!("0x{address:03X}"),
            name: name.to_string(),
            description: desc.to_string(),
            raw_hex,
            decoded_u8: data.first().copied(),
            decoded_u16: if data.len() >= 2 {
                Some(u16::from_le_bytes([data[0], data[1]]))
            } else {
                None
            },
            decoded_u32: if data.len() >= 4 {
                Some(u32::from_le_bytes([data[0], data[1], data[2], data[3]]))
            } else {
                None
            },
            decoded_f32: if data.len() >= 4 {
                Some(f32::from_le_bytes([data[0], data[1], data[2], data[3]]))
            } else {
                None
            },
        })
    }

    pub fn write_register(
        &self,
        actor: &str,
        node_id: Option<u8>,
        address: u16,
        data: Vec<u8>,
    ) -> Result<(), String> {
        self.safety.check_write_allowed(actor)?;
        if data.is_empty() || data.len() > 64 {
            return Err("Register write payload must be 1..=64 bytes".to_string());
        }
        // Guard REG_TORQUE_ENABLE direct enable writes through SafetySupervisor
        if address == registers::REG_TORQUE_ENABLE as u16 && data.first().copied().unwrap_or(0) != 0
        {
            self.safety
                .check_and_lease_motion(actor, MotionGuardKind::Position, None)?;
        }
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let len = data.len();
        let _ = self.command_tx.send(WorkerCommand::WriteRegister {
            node_id: nid,
            address,
            data,
        });
        self.safety.record_audit(
            actor,
            "write_register",
            format!("Node {nid} 0x{address:03X} ({len} B)"),
            true,
        );
        Ok(())
    }

    pub fn save_nvm(&self, actor: &str, node_id: Option<u8>) -> Result<(), String> {
        self.safety.check_write_allowed(actor)?;
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let _ = self
            .command_tx
            .send(WorkerCommand::CommitSector15Nvm { node_id: nid });
        self.safety
            .record_audit(actor, "save_nvm", format!("Committed NVM on node {nid}"), true);
        Ok(())
    }

    pub fn set_identify_led(
        &self,
        actor: &str,
        node_id: Option<u8>,
        on: bool,
    ) -> Result<(), String> {
        self.safety.check_write_allowed(actor)?;
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let _ = self.command_tx.send(WorkerCommand::WriteRegister {
            node_id: nid,
            address: registers::REG_LED as u16,
            data: vec![u8::from(on)],
        });
        self.safety.record_audit(
            actor,
            "identify_led",
            format!("Node {nid} LED={}", if on { "ON" } else { "OFF" }),
            true,
        );
        Ok(())
    }

    pub fn reboot_node(
        &self,
        actor: &str,
        node_id: Option<u8>,
        target: &str,
    ) -> Result<String, String> {
        self.safety.check_write_allowed(actor)?;
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let _ = self.command_tx.send(WorkerCommand::SetTorqueEnable {
            node_id: nid,
            enable: false,
        });
        self.safety.clear_lease();
        let (addr, cmd_byte, label) = match target.trim().to_ascii_lowercase().as_str() {
            "bootloader" | "bareboot" | "boot" => {
                (registers::REG_REBOOT_CMD as u16, 0xF0u8, "bootloader")
            }
            "app" | "application" | "normal" => (registers::REG_REBOOT_CMD as u16, 0x01u8, "app"),
            other => {
                return Err(format!(
                    "Unknown reboot target '{other}'. Expected 'app' or 'bootloader'"
                ));
            }
        };
        let _ = self.command_tx.send(WorkerCommand::WriteRegister {
            node_id: nid,
            address: addr,
            data: vec![cmd_byte],
        });
        self.safety.record_audit(
            actor,
            "reboot_node",
            format!("Node {nid} -> {label}"),
            true,
        );
        Ok(label.to_string())
    }

    pub fn configure_safety_guardrails(
        &self,
        actor: &str,
        patch: SafetyPolicyPatch,
    ) -> Result<SafetyStatus, String> {
        let status = self.safety.configure_policy(patch)?;
        self.safety.record_audit(
            actor,
            "configure_safety_guardrails",
            format!(
                "V<={:.1}V I<={:.1}A W<={:.1}rad/s lease={}s ro={}",
                status.policy.max_voltage_v,
                status.policy.max_current_a,
                status.policy.max_velocity_rad_s,
                status.policy.lease_ttl_secs,
                status.policy.read_only
            ),
            true,
        );
        if let Ok(mut st) = self.state.lock() {
            st.broadcast(SessionEvent::SafetyChanged(status.clone()));
        }
        Ok(status)
    }

    pub fn renew_motion_lease(&self, actor: &str) -> Result<SafetyStatus, String> {
        self.safety.renew_lease()?;
        let status = self.safety.status();
        self.safety.record_audit(
            actor,
            "renew_lease",
            format!("Renewed lease for {:.1}s", status.lease_remaining_secs),
            true,
        );
        Ok(status)
    }

    pub fn emergency_stop(&self, actor: &str, node_id: Option<u8>, reason: &str) -> SafetyStatus {
        let nid = node_id.unwrap_or_else(|| self.active_node_id());
        let _ = self.command_tx.send(WorkerCommand::SetTorqueEnable {
            node_id: nid,
            enable: false,
        });
        self.safety.trigger_estop(reason);
        self.safety.record_audit(
            actor,
            "emergency_stop",
            format!("E-STOP latched on node {nid}: {reason}"),
            true,
        );
        let status = self.safety.status();
        if let Ok(mut st) = self.state.lock() {
            st.push_log(format!("E-STOP LATCHED ({actor}): {reason}"));
            st.broadcast(SessionEvent::SafetyChanged(status.clone()));
        }
        status
    }

    pub fn clear_estop(&self, actor: &str, confirm: bool) -> Result<SafetyStatus, String> {
        if !confirm {
            return Err(
                "Clearing E-STOP requires confirm=true after verifying hardware is safe".to_string(),
            );
        }
        self.safety.clear_estop();
        self.safety
            .record_audit(actor, "clear_estop", "E-STOP latch cleared", true);
        let status = self.safety.status();
        if let Ok(mut st) = self.state.lock() {
            st.broadcast(SessionEvent::SafetyChanged(status.clone()));
        }
        Ok(status)
    }
}

impl Drop for WorkbenchSession {
    fn drop(&mut self) {
        self.stop_flag.store(true, Ordering::Relaxed);
        let _ = self.command_tx.send(WorkerCommand::Shutdown);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn step_analyzer_computes_real_dynamics() {
        let samples = vec![
            (0.00, 0.0),
            (0.02, 0.15),
            (0.05, 0.60),
            (0.08, 0.95),
            (0.11, 1.12),
            (0.15, 1.02),
            (0.20, 1.00),
        ];
        let rep = analyze_step_samples(1, 1.0, 0.0, &samples);
        assert_eq!(rep.samples_collected, 7);
        assert!(rep.rise_time_ms > 0.0);
        assert!((rep.overshoot_pct - 12.0).abs() < 0.5);
        assert!(rep.steady_state_error_rad < 0.01);
    }

    #[test]
    fn simulated_session_connects_enforces_guardrails_and_estops() {
        let session = WorkbenchSession::new(SessionConfig::default());
        let conn = session
            .connect("test", TransportConfig::Simulated { node_id: 1 })
            .unwrap();
        assert!(conn.connected);

        // Excess voltage rejected by SafetySupervisor
        let err = session.drive_motion(
            "agent",
            Some(1),
            MotionCommandInput {
                mode: "voltage".to_string(),
                target: 99.0,
                motor_slot: None,
                open_loop_voltage_v: None,
            },
        );
        assert!(err.is_err());

        // Safe position move succeeds
        assert!(session
            .drive_motion(
                "agent",
                Some(1),
                MotionCommandInput {
                    mode: "position".to_string(),
                    target: 1.0,
                    motor_slot: None,
                    open_loop_voltage_v: None,
                }
            )
            .is_ok());

        // E-STOP latches and blocks motion until explicitly confirmed clear
        let st = session.emergency_stop("agent", Some(1), "Bench test");
        assert!(st.estop_latched);
        assert!(session.set_torque_enable("agent", Some(1), true).is_err());
        assert!(session.clear_estop("agent", false).is_err());
        assert!(!session.clear_estop("agent", true).unwrap().estop_latched);
    }
}
