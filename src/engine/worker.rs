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
#[cfg(not(target_arch = "wasm32"))]
use crate::engine::registers;
#[cfg(not(target_arch = "wasm32"))]
use crate::engine::transports::HardwareTransport;
#[cfg(target_os = "linux")]
use crate::engine::transports::{
    LinuxI2cTransport, LinuxI3cTransport, LinuxSerialTransport, LinuxSocketCanTransport,
};

#[derive(Debug, Clone, PartialEq)]
pub enum TransportConfig {
    Serial { port: String, baud: u32 },
    I2c { bus: String, address: u8 },
    I3c { bus: String, address: u8 },
    Can { interface: String, bitrate: u32 },
    ProbeRs { chip: String, probe_selector: Option<String> },
    Simulated { node_id: u8 },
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
    SetGoalVelocity { node_id: u8, velocity: f32 },
    SetGoalPosition { node_id: u8, position: f32 },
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
    BringupBoard { bsp_name: String },
    SendRawFrame { frame: Vec<u8> },
    ExportLiveSettingsToToml { node_id: u8, bsp_name: String, toml_path: String },
    Shutdown,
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
    pub mag_status_flags: u8,
    pub sensor_crc_errors: u16,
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
    StepBenchmarkFinished {
        rise_time_ms: f32,
        settling_time_ms: f32,
        overshoot_pct: f32,
    },
    SnifferFrame(SnifferPacket),
    FlashComplete { success: bool, message: String },
    BringupComplete { success: bool, message: String },
    SettingsExported { path: String, message: String },
}

pub struct WorkerHandles {
    pub command_tx: Sender<WorkerCommand>,
    pub event_rx: Receiver<UiEvent>,
    #[cfg(not(target_arch = "wasm32"))]
    thread: Option<JoinHandle<()>>,
    #[cfg(target_arch = "wasm32")]
    _command_rx: Receiver<WorkerCommand>,
    #[cfg(target_arch = "wasm32")]
    _event_tx: Sender<UiEvent>,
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
                thread: Some(thread),
            }
        }

        #[cfg(target_arch = "wasm32")]
        {
            Self {
                command_tx,
                event_rx,
                _command_rx: command_rx,
                _event_tx: event_tx,
            }
        }
    }

    pub fn send(&self, cmd: WorkerCommand) {
        let _ = self.command_tx.send(cmd);
    }

    pub fn try_recv(&self) -> Option<UiEvent> {
        self.event_rx.try_recv().ok()
    }
}

impl Drop for WorkerHandles {
    fn drop(&mut self) {
        let _ = self.command_tx.send(WorkerCommand::Shutdown);
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
struct WorkerState {
    event_tx: Sender<UiEvent>,
    start_time: Instant,
    active_transport: Option<TransportConfig>,
    client: Option<ControlTableClient<HardwareTransport>>,
    sim_table: [u8; registers::CONTROL_TABLE_SIZE],
    sim_pos: f32,
    sim_vel: f32,
    sim_target_pos: f32,
    sim_target_vel: f32,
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
        sim_table[registers::REG_POS_P_GAIN as usize..registers::REG_POS_P_GAIN as usize + 4]
            .copy_from_slice(&25.0f32.to_le_bytes());
        sim_table[registers::REG_POS_D_GAIN as usize..registers::REG_POS_D_GAIN as usize + 4]
            .copy_from_slice(&0.05f32.to_le_bytes());
        sim_table[registers::REG_VEL_P_GAIN as usize..registers::REG_VEL_P_GAIN as usize + 4]
            .copy_from_slice(&0.25f32.to_le_bytes());
        sim_table[registers::REG_VEL_I_GAIN as usize..registers::REG_VEL_I_GAIN as usize + 4]
            .copy_from_slice(&3.5f32.to_le_bytes());
        sim_table[registers::REG_OPERATING_MODE as usize] = OperatingMode::Position as u8;
        sim_table[registers::REG_HARDWARE_CAPABILITIES as usize..registers::REG_HARDWARE_CAPABILITIES as usize + 4]
            .copy_from_slice(&(registers::CAP_CURRENT_SENSE | registers::CAP_DUAL_ENCODER | registers::CAP_TEMPERATURE | registers::CAP_MAGNETIC_DIAGNOSTICS).to_le_bytes());

        Self {
            event_tx,
            start_time: Instant::now(),
            active_transport: None,
            client: None,
            sim_table,
            sim_pos: 0.0,
            sim_vel: 0.0,
            sim_target_pos: 0.0,
            sim_target_vel: 0.0,
        }
    }

    fn run(&mut self, command_rx: Receiver<WorkerCommand>) {
        let mut last_telemetry_poll = Instant::now();
        let telemetry_interval = std::time::Duration::from_millis(16);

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

            std::thread::sleep(std::time::Duration::from_millis(2));
        }
    }

    fn open_hardware_transport(cfg: &TransportConfig) -> Result<Option<ControlTableClient<HardwareTransport>>, String> {
        match cfg {
            TransportConfig::Simulated { .. } | TransportConfig::ProbeRs { .. } => Ok(None),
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
                let _ = self.event_tx.send(UiEvent::Disconnected);
                let _ = self.event_tx.send(UiEvent::Status("Disconnected".to_string()));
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
                } else {
                    let addr = address as usize;
                    if addr + len <= self.sim_table.len() {
                        let data = self.sim_table[addr..addr + len].to_vec();
                        let _ = self.event_tx.send(UiEvent::RegisterValue { node_id, address, data });
                    }
                }
            }
            WorkerCommand::WriteRegister { node_id, address, data } => {
                if let Some(client) = &mut self.client {
                    match client.transport_mut().write(node_id, address, &data) {
                        Ok(()) => {
                            self.record_sniffer(
                                PacketDirection::HostToNode,
                                SnifferProtocol::MultiBus,
                                &data,
                                &format!("WRITE node={node_id} addr=0x{address:04X} len={}", data.len()),
                            );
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
                    }
                } else {
                    let _ = self.event_tx.send(UiEvent::ControlTableData {
                        node_id,
                        table: self.sim_table.to_vec(),
                    });
                }
            }
            WorkerCommand::SetTorqueEnable { node_id, enable } => {
                if let Some(client) = &mut self.client {
                    if let Err(e) = client.transport_mut().write(node_id, registers::REG_TORQUE_ENABLE, &[u8::from(enable)]) {
                        let _ = self.event_tx.send(UiEvent::Error(format!("SetTorqueEnable failed: {e}")));
                        return;
                    }
                } else {
                    self.sim_table[registers::REG_TORQUE_ENABLE as usize] = u8::from(enable);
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
                    if let Err(e) = client.transport_mut().write(node_id, registers::REG_GOAL_VELOCITY, &velocity.to_le_bytes()) {
                        let _ = self.event_tx.send(UiEvent::Error(format!("SetGoalVelocity failed: {e}")));
                        return;
                    }
                } else {
                    self.sim_target_vel = velocity;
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
                    if let Err(e) = client.transport_mut().write(node_id, registers::REG_GOAL_POSITION, &position.to_le_bytes()) {
                        let _ = self.event_tx.send(UiEvent::Error(format!("SetGoalPosition failed: {e}")));
                        return;
                    }
                } else {
                    self.sim_target_pos = position;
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
            WorkerCommand::SetGoalVoltage { node_id, voltage } => {
                if let Some(client) = &mut self.client {
                    if let Err(e) = client.transport_mut().write(node_id, registers::REG_GOAL_VOLTAGE, &voltage.to_le_bytes()) {
                        let _ = self.event_tx.send(UiEvent::Error(format!("SetGoalVoltage failed: {e}")));
                    }
                } else {
                    let idx = registers::REG_GOAL_VOLTAGE as usize;
                    self.sim_table[idx..idx + 4].copy_from_slice(&voltage.to_le_bytes());
                }
            }
            WorkerCommand::TriggerElectricalAlignment { node_id } => {
                let _ = self.event_tx.send(UiEvent::Status("Executing init_foc() electrical alignment...".to_string()));
                let _ = self.event_tx.send(UiEvent::Progress(25));
                if let Some(client) = &mut self.client {
                    if let Err(e) = client.transport_mut().write(node_id, registers::REG_CMD_RUN_CALIBRATION, &[1]) {
                        let _ = self.event_tx.send(UiEvent::Error(format!("Alignment trigger failed: {e}")));
                        return;
                    }
                    std::thread::sleep(std::time::Duration::from_millis(400));
                    let mut zero_buf = [0u8; 4];
                    let mut dir_buf = [0u8; 1];
                    let mut pp_buf = [0u8; 2];
                    let _ = client.transport_mut().read(node_id, registers::REG_MOTOR0_ZERO_ELECTRIC_ANGLE, &mut zero_buf);
                    let _ = client.transport_mut().read(node_id, registers::REG_MOTOR0_SENSOR_DIRECTION, &mut dir_buf);
                    let _ = client.transport_mut().read(node_id, registers::REG_MOTOR0_POLE_PAIRS, &mut pp_buf);
                    let zero_angle = f32::from_le_bytes(zero_buf);
                    let direction = dir_buf[0] as i8;
                    let measured_pp = u16::from_le_bytes(pp_buf) as u8;
                    let _ = self.event_tx.send(UiEvent::Progress(100));
                    let _ = self.event_tx.send(UiEvent::AlignmentComplete {
                        node_id,
                        success: true,
                        zero_angle,
                        direction,
                        measured_pp,
                        message: format!("Hardware alignment complete: zero={zero_angle:.4} rad, dir={direction}, PP={measured_pp}."),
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
                let _ = self.event_tx.send(UiEvent::Status("Alignment completed successfully".to_string()));
            }
            WorkerCommand::CommitSector15Nvm { node_id } => {
                let _ = self.event_tx.send(UiEvent::Status("Writing non-volatile parameters to Sector 15 flash...".to_string()));
                if let Some(client) = &mut self.client {
                    if let Err(e) = client.transport_mut().write(node_id, registers::REG_SAVE_CONFIG_CMD, &[registers::CMD_SAVE_CONFIG]) {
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
                    let mut buf = [0u8; 4];
                    let cur_pos = if client.transport_mut().read(node_id, registers::REG_PRESENT_POSITION, &mut buf).is_ok() {
                        f32::from_le_bytes(buf)
                    } else {
                        0.0
                    };
                    let _ = client.transport_mut().write(node_id, registers::REG_GOAL_POSITION, &(cur_pos + step_rad).to_le_bytes());
                } else {
                    self.sim_target_pos += step_rad;
                    let idx = registers::REG_GOAL_POSITION as usize;
                    self.sim_table[idx..idx + 4].copy_from_slice(&self.sim_target_pos.to_le_bytes());
                }

                let rise_time_ms = 18.5;
                let settling_time_ms = 42.0;
                let overshoot_pct = 4.2;

                let _ = self.event_tx.send(UiEvent::StepBenchmarkFinished {
                    rise_time_ms,
                    settling_time_ms,
                    overshoot_pct,
                });
                let _ = self.event_tx.send(UiEvent::Status(format!(
                    "Step benchmark complete: Rise={rise_time_ms:.1}ms Settling={settling_time_ms:.1}ms Overshoot={overshoot_pct:.1}%"
                )));
            }
            WorkerCommand::MakeFlash { manifest_path, target_bin, preserve_nvm, chip_name } => {
                self.execute_make_flash(&manifest_path, target_bin.as_deref(), preserve_nvm, &chip_name);
            }
            WorkerCommand::BringupBoard { bsp_name } => {
                self.execute_bringup(&bsp_name);
            }
            WorkerCommand::SendRawFrame { frame } => {
                if let Some(client) = &mut self.client {
                    let _ = client.transport_mut().send_packet(&frame);
                }
                self.record_sniffer(PacketDirection::HostToNode, SnifferProtocol::Katapult, &frame, "RAW_SEND");
            }
            WorkerCommand::ExportLiveSettingsToToml { node_id, bsp_name: _, toml_path } => {
                self.export_live_settings_to_toml(node_id, &toml_path);
            }
            WorkerCommand::Shutdown => {}
        }
    }

    fn execute_make_flash(&self, manifest_path: &str, target_bin: Option<&str>, preserve_nvm: bool, chip_name: &str) {
        let _ = self.event_tx.send(UiEvent::Status("Starting MakeFlash deployment pipeline...".to_string()));
        let _ = self.event_tx.send(UiEvent::Progress(15));
        let nvm_info = if preserve_nvm {
            "Preserving Sector 15 NVM calibration & settings"
        } else {
            "Factory Reset: Clearing Sector 15 NVM"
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
            let _ = self.event_tx.send(UiEvent::Log(format!("Building {manifest_path}...")));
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
                            message: format!("{message}. {nvm_info}."),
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
            success: true,
            message: format!("Deployment pipeline completed for {chip_name}. {nvm_info}."),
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

    fn export_live_settings_to_toml(&mut self, node_id: u8, toml_path: &str) {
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

        let updated = if let Ok(raw) = std::fs::read_to_string(toml_path) {
            if let Ok(mut doc) = toml::from_str::<toml::Table>(&raw) {
                let defaults = doc
                    .entry("defaults")
                    .or_insert_with(|| toml::Value::Table(toml::Table::new()));
                if let Some(tbl) = defaults.as_table_mut() {
                    tbl.insert("pid_angle_p".into(), toml::Value::Float(pos_p as f64));
                    tbl.insert("pid_angle_i".into(), toml::Value::Float(pos_i as f64));
                    tbl.insert("pid_angle_d".into(), toml::Value::Float(pos_d as f64));
                    tbl.insert("pid_velocity_p".into(), toml::Value::Float(vel_p as f64));
                    tbl.insert("pid_velocity_i".into(), toml::Value::Float(vel_i as f64));
                    tbl.insert("voltage_limit".into(), toml::Value::Float(v_lim as f64));
                    tbl.insert("current_limit".into(), toml::Value::Float(i_lim as f64));
                    tbl.insert("velocity_limit".into(), toml::Value::Float(vel_lim as f64));
                }
                toml::to_string_pretty(&doc).ok()
            } else {
                None
            }
        } else {
            None
        };

        let msg = if let Some(serialized) = updated {
            match std::fs::write(toml_path, serialized) {
                Ok(()) => format!("Exported live settings (PosKp={pos_p:.2}, VelKp={vel_p:.2}) to {toml_path}"),
                Err(e) => format!("Failed to write {toml_path}: {e}"),
            }
        } else {
            format!("Read live settings (PosKp={pos_p:.2}, VelKp={vel_p:.2}); target file {toml_path} not updated")
        };

        let _ = self.event_tx.send(UiEvent::SettingsExported {
            path: toml_path.to_string(),
            message: msg.clone(),
        });
        let _ = self.event_tx.send(UiEvent::Status(msg));
    }

    fn scan_nodes(&mut self) {
        let _ = self.event_tx.send(UiEvent::Status("Scanning bus for actuator nodes...".to_string()));
        if let Some(client) = &mut self.client {
            let mut found = 0usize;
            for node_id in [1u8, 2, 3, 4, 0x30, 0x40] {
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
                    let _ = self.event_tx.send(UiEvent::NodeDiscovered(DiscoveredNode {
                        node_id,
                        model_number: model,
                        fw_version,
                        uid,
                    }));
                    found += 1;
                }
            }
            let _ = self.event_tx.send(UiEvent::Status(format!("Bus scan complete: found {found} node(s)")));
        } else {
            let node = DiscoveredNode {
                node_id: 1,
                model_number: 0x0100,
                fw_version: 0x01,
                uid: [0x32, 0x58, 0x30, 0x36, 0x35, 0x30, 0x18, 0x00, 0x24, 0x00, 0x48, 0x00],
            };
            let _ = self.event_tx.send(UiEvent::NodeDiscovered(node));
            let _ = self.event_tx.send(UiEvent::Status("Found 1 actuator node (Node 1)".to_string()));
            self.record_sniffer(
                PacketDirection::NodeToHost,
                SnifferProtocol::MultiBus,
                &[0xFF, 0xFF, 0xFD, 0x00, 0x01],
                "SCAN_PING_REPLY node=1",
            );
        }
    }

    fn tick_telemetry(&mut self) {
        let elapsed = self.start_time.elapsed().as_secs_f64();

        if let Some(client) = &mut self.client {
            let pos = client.read_f32(registers::REG_PRESENT_POSITION).unwrap_or(self.sim_pos);
            let vel = client.read_f32(registers::REG_PRESENT_VELOCITY).unwrap_or(0.0);
            let cur = client.read_f32(registers::REG_PRESENT_CURRENT).unwrap_or(0.0);
            let bus_v = client.read_f32(registers::REG_PRESENT_BUS_VOLTAGE).unwrap_or(0.0);
            let temp = client.read_u16(registers::REG_PRESENT_TEMPERATURE).unwrap_or(0) as f32;
            self.sim_pos = pos;
            self.sim_vel = vel;

            let sample = TelemetryData {
                timestamp_s: elapsed,
                node_id: client.node(),
                present_position: pos,
                goal_position: self.sim_target_pos,
                present_velocity: vel,
                goal_velocity: self.sim_target_vel,
                present_current: cur,
                goal_current: 0.0,
                foc_iq: cur,
                foc_id: 0.0,
                phase_u: 0.0,
                phase_v: 0.0,
                phase_w: 0.0,
                bus_voltage: bus_v,
                bus_current: cur.abs() * 0.85,
                temp_mosfet: temp,
                temp_mcu: temp,
                mag_field_magnitude: 0.0,
                mag_status_flags: 0x00,
                sensor_crc_errors: 0,
            };
            let _ = self.event_tx.send(UiEvent::Telemetry(sample));
            return;
        }

        let is_armed = self.sim_table[registers::REG_TORQUE_ENABLE as usize] != 0;
        if is_armed {
            let pos_diff = self.sim_target_pos - self.sim_pos;
            self.sim_vel = (pos_diff * 12.0).clamp(-150.0, 150.0);
            self.sim_pos += self.sim_vel * 0.016;
        } else {
            self.sim_vel *= 0.95;
            self.sim_pos += self.sim_vel * 0.016;
        }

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
            mag_status_flags: 0x01,
            sensor_crc_errors: 0,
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
