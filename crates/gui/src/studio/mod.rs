//! Stage 3 (Board Setup) & Stage 4 (Joints & Drive Studio).
//!
//! Clean sidebar-driven workspace (no redundant telemetry ribbon or duplicate sub-nav):
//! - Global Top Bar owns live telemetry, connection controls, ARMED, and E-STOP.
//! - Global Left Sidebar owns navigation across Board Setup, Joints & Drive, and Board Tools.
//! - 100% dynamic across 1..N motors, 1..M sensors, and 1..K joints hydrated from any `.cfg`.

pub mod board_health;
pub mod calibration;
pub mod col1_diagram;
pub mod col2_oscilloscope;
pub mod col3_hex_inspector;
pub mod col3_vector_scope;
pub mod joints;
pub mod traffic_sniffer;

use std::f32::consts::PI;

use egui::{CornerRadius, Frame, Margin, Pos2, Rect, RichText, Stroke, Ui, UiBuilder, Vec2};

use bareconfig_core::bsp::schema::BarefocBoardConfig;
use bareconfig_core::engine::registers;
use bareconfig_core::engine::worker::{DiscoveredNode, SnifferPacket, TelemetryData, WorkerCommand, WorkerHandles};
use crate::theme::ThemeMode;
use crate::ui_kit;

pub use board_health::BoardHealthState;
pub use calibration::{CalibrationAction, CalibrationState};
pub use col1_diagram::CascadedDiagramState;
pub use col2_oscilloscope::OscilloscopeState;
pub use col3_hex_inspector::HexInspectorState;
pub use col3_vector_scope::VectorScopeState;
pub use joints::{JointConfig, JointDof, JointSetupAction, JointSetupState};
pub use traffic_sniffer::SnifferState;

/// Sections inside Stage 3 (`HARDWARE SETUP`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum HardwareSection {
    Communication,
    #[default]
    Motors,
    Sensors,
}

/// Workspaces inside Stage 4 (`Joints & Drive`) and `Board Tools`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorWorkspace {
    JointSetup,
    LoopTuning,
    Drive,
    Oscilloscope,
    VectorScope,
    ControlTable,
    BoardHealth,
    BusSniffer,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriveMode {
    Velocity,
    Position,
    Torque,
    Voltage,
    OpenLoop,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TwoDofDriveTab {
    CoupledPose,
    OpenLoopNudge,
}

pub struct StudioState {
    pub active_node_id: u8,
    pub hardware_section: HardwareSection,
    pub active_workspace: MotorWorkspace,
    pub diagram: CascadedDiagramState,
    pub oscilloscope: OscilloscopeState,
    pub vector_scope: VectorScopeState,
    pub hex_inspector: HexInspectorState,
    pub board_health: BoardHealthState,
    pub calibration: CalibrationState,
    pub joints: JointSetupState,
    pub sniffer: SnifferState,

    // Live telemetry mirrored into the unified Top Bar & dynamic visualizers
    pub is_armed: bool,
    pub hero_angle_rad: f32,
    pub hero_velocity_rad_s: f32,
    pub hero_iq: f32,
    pub hero_id: f32,
    pub hero_bus_voltage: f32,
    pub hero_temp_c: f32,
    pub motor_positions: Vec<f32>,
    pub motor_velocities: Vec<f32>,

    // Runtime safety & control limits (hydrated from .cfg defaults & safety)
    pub voltage_limit_v: f32,
    pub max_voltage_v: f32,
    pub max_current_a: f32,
    pub max_velocity_rad_s: f32,
    pub temp_limit_mosfet_c: f32,
    pub temp_limit_mcu_c: f32,
    pub temp_limit_motor_c: f32,
    pub min_bus_voltage_v: f32,
    pub max_bus_voltage_v: f32,
    pub brake_chopper_duty_pct: u8,
    pub watchdog_timeout_ms: u16,
    pub profile_velocity_rad_s: f32,
    pub in_position_band_rad: f32,
    pub position_deadband_rad: f32,
    pub tuning_save_status: String,

    // Drive & Live Scope state
    pub show_docked_scope: bool,
    pub drive_mode: DriveMode,
    pub two_dof_tab: TwoDofDriveTab,
    pub drive_target_vel: f32,
    pub drive_target_pos: f32,
    pub drive_target_current: f32,
    pub drive_torque_ff: f32,
    pub drive_target_voltage: f32,
    pub drive_pitch_deg: f32,
    pub drive_roll_deg: f32,
    pub drive_open_loop_v: f32,
    pub drive_open_loop_vel: f32,
    pub drive_open_loop_active: bool,
    pub drive_2dof_nudge_motor: Option<usize>,
}

impl Default for StudioState {
    fn default() -> Self {
        Self {
            active_node_id: 1,
            hardware_section: HardwareSection::Motors,
            active_workspace: MotorWorkspace::JointSetup,
            diagram: CascadedDiagramState::default(),
            oscilloscope: OscilloscopeState::default(),
            vector_scope: VectorScopeState::default(),
            hex_inspector: HexInspectorState::default(),
            board_health: BoardHealthState::default(),
            calibration: CalibrationState::default(),
            joints: JointSetupState::default(),
            sniffer: SnifferState::default(),
            is_armed: true,
            hero_angle_rad: 0.0,
            hero_velocity_rad_s: 0.0,
            hero_iq: 0.0,
            hero_id: 0.0,
            hero_bus_voltage: 12.0,
            hero_temp_c: 34.0,
            motor_positions: vec![0.0; 2],
            motor_velocities: vec![0.0; 2],
            voltage_limit_v: 12.0,
            max_voltage_v: 24.0,
            max_current_a: 5.0,
            max_velocity_rad_s: 200.0,
            temp_limit_mosfet_c: 85.0,
            temp_limit_mcu_c: 85.0,
            temp_limit_motor_c: 100.0,
            min_bus_voltage_v: 8.0,
            max_bus_voltage_v: 28.0,
            brake_chopper_duty_pct: 0,
            watchdog_timeout_ms: 500,
            profile_velocity_rad_s: 80.0,
            in_position_band_rad: 0.02,
            position_deadband_rad: 0.005,
            tuning_save_status: String::new(),
            show_docked_scope: true,
            drive_mode: DriveMode::Velocity,
            two_dof_tab: TwoDofDriveTab::CoupledPose,
            drive_target_vel: 0.0,
            drive_target_pos: 0.0,
            drive_target_current: 0.0,
            drive_torque_ff: 0.0,
            drive_target_voltage: 0.0,
            drive_pitch_deg: 0.0,
            drive_roll_deg: 0.0,
            drive_open_loop_v: 2.0,
            drive_open_loop_vel: 4.0,
            drive_open_loop_active: false,
            drive_2dof_nudge_motor: None,
        }
    }
}

impl StudioState {
    /// Dynamically hydrates Board Setup (motors & sensors), Joints & Kinematics,
    /// Control Loop PID/safety defaults, and the offline simulator from any parsed `.cfg`.
    pub fn sync_from_board_config(&mut self, cfg: &BarefocBoardConfig, worker: &WorkerHandles) {
        self.stop_all_open_loop(worker);
        self.calibration.sync_from_board_config(cfg);
        self.joints.sync_from_board_config(cfg, &self.calibration);

        let motor_count = self.calibration.motors.len().max(1);
        let sensor_count = self.calibration.sensors.len().max(1);
        self.motor_positions.resize(motor_count, 0.0);
        self.motor_velocities.resize(motor_count, 0.0);

        // Hydrate PID gains and runtime limits from [defaults] and [safety]
        self.diagram.pos_p = cfg.defaults.pid_angle_p;
        self.diagram.pos_i = cfg.defaults.pid_angle_i;
        self.diagram.pos_d = cfg.defaults.pid_angle_d;
        self.diagram.vel_p = cfg.defaults.pid_velocity_p;
        self.diagram.vel_i = cfg.defaults.pid_velocity_i;
        self.diagram.vel_d = cfg.defaults.pid_velocity_d;
        self.diagram.vel_ramp = cfg.defaults.pid_velocity_output_ramp;
        self.diagram.vel_limit = cfg.defaults.velocity_limit;
        self.diagram.current_limit = cfg.defaults.current_limit;

        self.voltage_limit_v = cfg.defaults.voltage_limit;
        self.max_voltage_v = cfg.safety.max_voltage_v.max(6.0);
        self.max_current_a = cfg.safety.max_current_a.max(0.5);
        self.max_velocity_rad_s = cfg.safety.max_velocity_rad_s.max(10.0);
        self.max_bus_voltage_v = (cfg.safety.max_voltage_v + 4.0).max(16.0);
        self.profile_velocity_rad_s = cfg.defaults.velocity_limit.clamp(5.0, self.max_velocity_rad_s);

        // Resize simulator / worker channel geometry to match the loaded board
        worker.send(WorkerCommand::ConfigureSimBoard {
            motor_count,
            sensor_count,
        });
    }

    pub fn set_active_node(&mut self, node_id: u8) {
        self.active_node_id = node_id;
        self.calibration.active_node_id = node_id;
        self.joints.active_node_id = node_id;
    }

    pub fn update_control_table(&mut self, table: Vec<u8>) {
        self.calibration.sync_from_control_table(&table);
        self.joints.reconcile_with_calibration(&self.calibration);
        self.board_health.sync_from_control_table(&table);
        self.hex_inspector.table_bytes = table;
    }

    pub fn motor_pos(&self, slot: usize) -> f32 {
        self.motor_positions.get(slot).copied().unwrap_or(0.0)
    }

    pub fn motor_vel(&self, slot: usize) -> f32 {
        self.motor_velocities.get(slot).copied().unwrap_or(0.0)
    }

    pub fn update_telemetry(&mut self, data: &TelemetryData) {
        self.hero_angle_rad = data.present_position;
        self.hero_velocity_rad_s = data.present_velocity;
        self.hero_iq = data.foc_iq;
        self.hero_id = data.foc_id;
        self.hero_bus_voltage = data.bus_voltage;
        self.hero_temp_c = data.temp_mosfet;

        if !data.dyn_motor_positions.is_empty() {
            let needed = data.dyn_motor_positions.len().max(self.calibration.motors.len());
            if self.motor_positions.len() < needed {
                self.motor_positions.resize(needed, 0.0);
            }
            for (i, &val) in data.dyn_motor_positions.iter().enumerate() {
                self.motor_positions[i] = val;
            }
        } else {
            if self.motor_positions.len() < 4 {
                self.motor_positions.resize(4, 0.0);
            }
            for i in 0..4 {
                self.motor_positions[i] = data.motor_positions[i];
            }
        }

        if !data.dyn_motor_velocities.is_empty() {
            let needed = data.dyn_motor_velocities.len().max(self.calibration.motors.len());
            if self.motor_velocities.len() < needed {
                self.motor_velocities.resize(needed, 0.0);
            }
            for (i, &val) in data.dyn_motor_velocities.iter().enumerate() {
                self.motor_velocities[i] = val;
            }
        } else {
            if self.motor_velocities.len() < 4 {
                self.motor_velocities.resize(4, 0.0);
            }
            for i in 0..4 {
                self.motor_velocities[i] = data.motor_velocities[i];
            }
        }

        self.oscilloscope.push_sample(data);
        self.vector_scope.update_from_telemetry(data);
        self.calibration.update_from_telemetry(data);
        self.board_health.update_from_telemetry(data);
    }

    pub fn update_node(&mut self, _node: &DiscoveredNode) {}

    pub fn update_sniffer(&mut self, pkt: SnifferPacket) {
        self.sniffer.push_packet(pkt);
    }

    pub fn stop_all_open_loop(&mut self, worker: &WorkerHandles) {
        self.stop_drive_open_loop(worker);
        self.calibration.stop_open_loop(worker);
        self.joints.stop_inline_nudge(worker);
    }

    pub fn toggle_armed(&mut self, worker: &WorkerHandles) {
        let node_id = self.active_node_id;
        self.is_armed = !self.is_armed;
        if !self.is_armed {
            self.drive_target_vel = 0.0;
            self.drive_target_current = 0.0;
            self.drive_target_voltage = 0.0;
            self.stop_all_open_loop(worker);
        }
        worker.send(WorkerCommand::SetTorqueEnable {
            node_id,
            enable: self.is_armed,
        });
    }

    pub fn trigger_emergency_stop(&mut self, worker: &WorkerHandles) {
        let node_id = self.active_node_id;
        self.trigger_emergency_stop_all(worker, vec![node_id]);
    }

    pub fn trigger_emergency_stop_all(&mut self, worker: &WorkerHandles, mut node_ids: Vec<u8>) {
        let node_id = self.active_node_id;
        if !node_ids.contains(&node_id) {
            node_ids.push(node_id);
        }
        self.is_armed = false;
        self.drive_target_vel = 0.0;
        self.drive_target_current = 0.0;
        self.drive_target_voltage = 0.0;
        self.stop_all_open_loop(worker);
        if let Some(h_idx) = self.joints.homing_in_progress_joint.take() {
            self.joints.homing_status = "Homing aborted by E-STOP".to_string();
            let slots = self
                .joints
                .joints
                .get(h_idx)
                .map(|j| {
                    if j.dof == JointDof::TwoDof {
                        vec![j.motor_a, j.motor_b]
                    } else {
                        vec![j.motor_a]
                    }
                })
                .unwrap_or_else(|| vec![0]);
            worker.send(WorkerCommand::AbortJointHoming {
                node_id,
                joint_index: h_idx,
                motor_slots: slots,
            });
        }
        self.joints.manual_coast_active = false;
        worker.send(WorkerCommand::EmergencyStopAll { node_ids });
    }

    fn stop_drive_open_loop(&mut self, worker: &WorkerHandles) {
        let node_id = self.active_node_id;
        if let Some(slot) = self.drive_2dof_nudge_motor.take() {
            worker.send(WorkerCommand::DriveOpenLoop {
                node_id,
                motor_slot: slot,
                voltage: 0.0,
                velocity_rad_s: 0.0,
            });
        }
        if self.drive_open_loop_active {
            self.drive_open_loop_active = false;
            let max_slot = self.calibration.motors.len().saturating_sub(1);
            let slot = self.joints.active_joint().motor_a.min(max_slot);
            worker.send(WorkerCommand::DriveOpenLoop {
                node_id,
                motor_slot: slot,
                voltage: 0.0,
                velocity_rad_s: 0.0,
            });
        }
    }

    /// Renders Stage 3: Hardware Setup (Drivers, Sensors, or Motors).
    pub fn render_calibrate_stage(
        &mut self,
        ui: &mut Ui,
        worker: &WorkerHandles,
        theme: &ThemeMode,
    ) -> CalibrationAction {
        let action = match self.hardware_section {
            HardwareSection::Communication => CalibrationAction::None,
            HardwareSection::Motors => calibration::render_motors_setup(
                &mut self.calibration,
                &mut self.vector_scope,
                ui,
                worker,
                theme,
            ),
            HardwareSection::Sensors => calibration::render_sensors_setup(
                &mut self.calibration,
                ui,
                worker,
                theme,
            ),
        };
        self.joints.reconcile_with_calibration(&self.calibration);
        action
    }

    /// Renders Stage 4 (`Joints & Drive`) or `Board Tools` full-height (navigation lives in Global Sidebar).
    pub fn render(
        &mut self,
        ui: &mut Ui,
        _available_boards: &[BarefocBoardConfig],
        worker: &WorkerHandles,
        theme: &ThemeMode,
    ) {
        self.render_active_workspace(ui, worker, theme);
    }

    fn render_active_workspace(&mut self, ui: &mut Ui, worker: &WorkerHandles, theme: &ThemeMode) {
        let node_id = self.active_node_id;
        match self.active_workspace {
            MotorWorkspace::JointSetup => {
                let action = joints::render_joint_setup(
                    &mut self.joints,
                    &mut self.calibration,
                    &self.motor_positions,
                    ui,
                    worker,
                    theme,
                );
                if action == JointSetupAction::OpenDrive {
                    self.active_workspace = MotorWorkspace::Drive;
                }
            }
            MotorWorkspace::LoopTuning => {
                self.render_control_and_tuning(ui, worker, theme);
            }
            MotorWorkspace::Drive => {
                self.render_drive_and_scope(ui, worker, theme);
            }
            MotorWorkspace::Oscilloscope => {
                col2_oscilloscope::render_oscilloscope(&mut self.oscilloscope, ui, worker, theme, node_id);
            }
            MotorWorkspace::VectorScope => {
                col3_vector_scope::render_vector_scopes(&mut self.vector_scope, ui, theme);
            }
            MotorWorkspace::ControlTable => {
                col3_hex_inspector::render_hex_inspector(&mut self.hex_inspector, ui, worker, theme, node_id);
            }
            MotorWorkspace::BoardHealth => {
                board_health::render_board_health(&mut self.board_health, ui, worker, theme, node_id);
            }
            MotorWorkspace::BusSniffer => {
                traffic_sniffer::render_traffic_sniffer(&mut self.sniffer, ui, theme);
            }
        }
    }

    /// Stage 4 -> Control & Tuning: Cascaded PID + Safety Limits + Save to Board & INI.
    fn render_control_and_tuning(&mut self, ui: &mut Ui, worker: &WorkerHandles, theme: &ThemeMode) {
        let text_muted = theme.text_muted();

        let active_joint_name = self.joints.active_joint().name.clone();
        let active_motor = self.joints.active_joint().motor_a;
        let board_name = if self.calibration.assign_board_name.trim().is_empty() {
            "barefoc".to_string()
        } else {
            self.calibration.assign_board_name.clone()
        };

        let outer_w = (ui.available_width() - 4.0).max(260.0);
        let title = format!("Control & Tuning · {active_joint_name} (M{active_motor})");
        let status_text = self.tuning_save_status.clone();
        let mut do_save = false;
        let mut go_drive = false;

        ui_kit::workspace_header(
            ui,
            theme,
            outer_w,
            "tuning-square",
            &title,
            "Tune cascaded Position, Velocity, and FOC Current loops live in RAM, then persist to board flash & INI.",
            if status_text.is_empty() {
                None
            } else {
                Some((status_text.as_str(), theme.success()))
            },
            |_| {},
        );
        if do_save {
            let node_id = self.active_node_id;
            for (address, data) in [
                (registers::REG_VOLTAGE_LIMIT, self.voltage_limit_v.to_le_bytes().to_vec()),
                (registers::REG_CURRENT_LIMIT, self.diagram.current_limit.to_le_bytes().to_vec()),
                (registers::REG_VELOCITY_LIMIT, self.diagram.vel_limit.to_le_bytes().to_vec()),
                (registers::REG_PROFILE_VELOCITY, self.profile_velocity_rad_s.to_le_bytes().to_vec()),
                (registers::REG_PROFILE_ACCELERATION, self.diagram.vel_ramp.to_le_bytes().to_vec()),
                (registers::REG_TEMPERATURE_LIMIT, self.temp_limit_mosfet_c.to_le_bytes().to_vec()),
                (registers::REG_TEMP_LIMIT_MCU, self.temp_limit_mcu_c.to_le_bytes().to_vec()),
                (registers::REG_TEMP_LIMIT_MOTOR, self.temp_limit_motor_c.to_le_bytes().to_vec()),
                (registers::REG_MIN_BUS_VOLTAGE, self.min_bus_voltage_v.to_le_bytes().to_vec()),
                (registers::REG_MAX_BUS_VOLTAGE, self.max_bus_voltage_v.to_le_bytes().to_vec()),
                (registers::REG_BRAKE_CHOPPER_DUTY, vec![self.brake_chopper_duty_pct]),
                (registers::REG_WATCHDOG_TIMEOUT_MS, self.watchdog_timeout_ms.to_le_bytes().to_vec()),
                (registers::REG_IN_POSITION_BAND, self.in_position_band_rad.to_le_bytes().to_vec()),
                (registers::REG_POSITION_DEADBAND, self.position_deadband_rad.to_le_bytes().to_vec()),
            ] {
                worker.send(WorkerCommand::WriteRegister {
                    node_id,
                    address,
                    data,
                });
            }
            worker.send(WorkerCommand::CommitSector15Nvm { node_id });
            let ini_path = bare_bsp::runtime_profile_filename(&board_name, "default");
            worker.send(WorkerCommand::BackupRuntimeProfileIni {
                node_id,
                board_name: board_name.clone(),
                profile_name: "default".to_string(),
                ini_path: Some(ini_path),
            });
            self.tuning_save_status =
                "Saved PID gains & safety limits to board flash + runtime INI".to_string();
        }
        if go_drive {
            self.active_workspace = MotorWorkspace::Drive;
            self.show_docked_scope = true;
        }

        let joint_count = self.joints.joints.len();
        if joint_count > 1 {
            ui.add_space(8.0);
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                ui.label(RichText::new("Target Joint").size(12.0).color(text_muted));
                for idx in 0..joint_count {
                    let j = &self.joints.joints[idx];
                    let sel = self.joints.selected_joint == idx;
                    let lbl = format!("J{idx} · {}", j.name);
                    if ui_kit::compact_button(ui, theme, &lbl, sel).clicked() {
                        self.joints.selected_joint = idx;
                    }
                }
            });
        }

        ui.add_space(10.0);

        egui::ScrollArea::vertical()
            .id_salt("control_tuning_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                let content_w = (ui.available_width() - 4.0).max(260.0);
                ui.set_max_width(content_w);

                let selected_joint_idx = self.joints.selected_joint;
                let node_id = self.active_node_id;
                ui_kit::two_column_split_with(
                    ui,
                    content_w,
                    0.62,
                    self,
                    |this, ui, left_w| {
                        ui_kit::section_card(ui, theme, left_w, |ui, _inner_w| {
                            col1_diagram::render_cascaded_diagram(
                                &mut this.diagram,
                                ui,
                                worker,
                                theme,
                                selected_joint_idx,
                                node_id,
                            );
                        });
                    },
                    |this, ui, right_w| {
                        this.render_safety_limits_card(ui, worker, theme, right_w);
                    },
                );
            });
    }

    fn render_safety_limits_card(
        &mut self,
        ui: &mut Ui,
        worker: &WorkerHandles,
        theme: &ThemeMode,
        outer_w: f32,
    ) {
        let text_muted = theme.text_muted();
        let text_main = theme.base_content();
        let node_id = self.active_node_id;

        ui_kit::section_card_titled(
            ui,
            theme,
            outer_w,
            "Actuator Limits & Protection",
            "Runtime electrical, thermal, bus voltage, watchdog, and motion ceilings.",
            |_| {},
            |ui, inner_w| {
                ui.spacing_mut().slider_width = (inner_w - 110.0).clamp(88.0, 210.0);

                let v_max = self.max_voltage_v.max(6.0);
                let i_max = self.max_current_a.max(0.5);
                let vel_max = self.max_velocity_rad_s.max(20.0);

                ui.label(RichText::new("Electrical & Motion Ceilings").size(12.5).strong().color(text_main));
                ui.add_space(4.0);

                ui.label(RichText::new("Phase Voltage Limit (V)").size(12.0).color(text_muted));
                if ui
                    .add(egui::Slider::new(&mut self.voltage_limit_v, 1.0..=v_max).suffix(" V"))
                    .changed()
                {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::REG_VOLTAGE_LIMIT,
                        data: self.voltage_limit_v.to_le_bytes().to_vec(),
                    });
                }

                ui.add_space(6.0);
                ui.label(RichText::new("Phase Current Limit (A)").size(12.0).color(text_muted));
                if ui
                    .add(egui::Slider::new(&mut self.diagram.current_limit, 0.2..=i_max).suffix(" A"))
                    .changed()
                {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::REG_CURRENT_LIMIT,
                        data: self.diagram.current_limit.to_le_bytes().to_vec(),
                    });
                }

                ui.add_space(6.0);
                ui.label(RichText::new("Velocity Ceiling (rad/s)").size(12.0).color(text_muted));
                if ui
                    .add(egui::Slider::new(&mut self.diagram.vel_limit, 5.0..=vel_max).suffix(" rad/s"))
                    .changed()
                {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::REG_VELOCITY_LIMIT,
                        data: self.diagram.vel_limit.to_le_bytes().to_vec(),
                    });
                }

                ui.add_space(6.0);
                ui.label(RichText::new("Profile Velocity (rad/s)").size(12.0).color(text_muted));
                if ui
                    .add(egui::Slider::new(&mut self.profile_velocity_rad_s, 2.0..=vel_max).suffix(" rad/s"))
                    .changed()
                {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::REG_PROFILE_VELOCITY,
                        data: self.profile_velocity_rad_s.to_le_bytes().to_vec(),
                    });
                }

                ui.add_space(6.0);
                ui.label(RichText::new("Profile Acceleration Ramp (rad/s²)").size(12.0).color(text_muted));
                if ui
                    .add(egui::Slider::new(&mut self.diagram.vel_ramp, 10.0..=1000.0).suffix(" rad/s²"))
                    .changed()
                {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::REG_PROFILE_ACCELERATION,
                        data: self.diagram.vel_ramp.to_le_bytes().to_vec(),
                    });
                }

                ui.add_space(12.0);
                ui.separator();
                ui.add_space(8.0);
                ui.label(RichText::new("Thermal Protection").size(12.5).strong().color(text_main));
                ui.add_space(4.0);

                ui.label(RichText::new("MOSFET Thermal Limit (°C)").size(12.0).color(text_muted));
                if ui
                    .add(egui::Slider::new(&mut self.temp_limit_mosfet_c, 45.0..=125.0).suffix(" °C"))
                    .changed()
                {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::REG_TEMPERATURE_LIMIT,
                        data: self.temp_limit_mosfet_c.to_le_bytes().to_vec(),
                    });
                }

                ui.add_space(6.0);
                ui.label(RichText::new("MCU Silicon Thermal Limit (°C)").size(12.0).color(text_muted));
                if ui
                    .add(egui::Slider::new(&mut self.temp_limit_mcu_c, 50.0..=115.0).suffix(" °C"))
                    .changed()
                {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::REG_TEMP_LIMIT_MCU,
                        data: self.temp_limit_mcu_c.to_le_bytes().to_vec(),
                    });
                }

                ui.add_space(6.0);
                ui.label(RichText::new("Motor Stator Thermal Limit (°C)").size(12.0).color(text_muted));
                if ui
                    .add(egui::Slider::new(&mut self.temp_limit_motor_c, 50.0..=140.0).suffix(" °C"))
                    .changed()
                {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::REG_TEMP_LIMIT_MOTOR,
                        data: self.temp_limit_motor_c.to_le_bytes().to_vec(),
                    });
                }

                ui.add_space(12.0);
                ui.separator();
                ui.add_space(8.0);
                ui.label(RichText::new("Bus Voltage, Brake & Watchdog").size(12.5).strong().color(text_main));
                ui.add_space(4.0);

                ui.label(RichText::new("Min Bus Voltage UVLO (V)").size(12.0).color(text_muted));
                if ui
                    .add(egui::Slider::new(&mut self.min_bus_voltage_v, 4.0..=24.0).suffix(" V"))
                    .changed()
                {
                    if self.min_bus_voltage_v > self.max_bus_voltage_v - 1.0 {
                        self.max_bus_voltage_v = self.min_bus_voltage_v + 1.0;
                    }
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::REG_MIN_BUS_VOLTAGE,
                        data: self.min_bus_voltage_v.to_le_bytes().to_vec(),
                    });
                }

                ui.add_space(6.0);
                ui.label(RichText::new("Max Bus Voltage OVLO (V)").size(12.0).color(text_muted));
                if ui
                    .add(egui::Slider::new(&mut self.max_bus_voltage_v, 10.0..=60.0).suffix(" V"))
                    .changed()
                {
                    if self.max_bus_voltage_v < self.min_bus_voltage_v + 1.0 {
                        self.min_bus_voltage_v = (self.max_bus_voltage_v - 1.0).max(4.0);
                    }
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::REG_MAX_BUS_VOLTAGE,
                        data: self.max_bus_voltage_v.to_le_bytes().to_vec(),
                    });
                }

                ui.add_space(6.0);
                ui.label(RichText::new("Brake Chopper Duty (%)").size(12.0).color(text_muted));
                if ui
                    .add(egui::Slider::new(&mut self.brake_chopper_duty_pct, 0..=100).suffix(" %"))
                    .changed()
                {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::REG_BRAKE_CHOPPER_DUTY,
                        data: vec![self.brake_chopper_duty_pct],
                    });
                }

                ui.add_space(6.0);
                ui.label(RichText::new("Host Watchdog Timeout (ms, 0 = Off)").size(12.0).color(text_muted));
                if ui
                    .add(egui::Slider::new(&mut self.watchdog_timeout_ms, 0..=5000).suffix(" ms"))
                    .changed()
                {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::REG_WATCHDOG_TIMEOUT_MS,
                        data: self.watchdog_timeout_ms.to_le_bytes().to_vec(),
                    });
                }

                ui.add_space(12.0);
                ui.separator();
                ui.add_space(8.0);
                ui.label(RichText::new("Precision & Deadband").size(12.5).strong().color(text_main));
                ui.add_space(4.0);

                ui.label(RichText::new("In-Position Tolerance Band (°)").size(12.0).color(text_muted));
                let mut band_deg = self.in_position_band_rad.to_degrees();
                if ui
                    .add(
                        egui::Slider::new(&mut band_deg, 0.05..=30.0)
                            .fixed_decimals(2)
                            .suffix("°"),
                    )
                    .changed()
                {
                    self.in_position_band_rad = band_deg.to_radians();
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::REG_IN_POSITION_BAND,
                        data: self.in_position_band_rad.to_le_bytes().to_vec(),
                    });
                }

                ui.add_space(6.0);
                ui.label(RichText::new("Position Deadband (°)").size(12.0).color(text_muted));
                let mut deadband_deg = self.position_deadband_rad.to_degrees();
                if ui
                    .add(
                        egui::Slider::new(&mut deadband_deg, 0.0..=6.0)
                            .fixed_decimals(2)
                            .suffix("°"),
                    )
                    .changed()
                {
                    self.position_deadband_rad = deadband_deg.to_radians();
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::REG_POSITION_DEADBAND,
                        data: self.position_deadband_rad.to_le_bytes().to_vec(),
                    });
                }

                ui.add_space(12.0);
                ui.separator();
                ui.add_space(8.0);
                ui.label(
                    RichText::new(format!(
                        "Board [safety] hard ceiling: {:.1} V  ·  {:.1} A  ·  {:.0} rad/s",
                        self.max_voltage_v, self.max_current_a, self.max_velocity_rad_s
                    ))
                    .monospace()
                    .size(11.0)
                    .color(text_muted),
                );
            },
        );
    }

    /// Stage 4 -> Drive & Live Scope: Unified Header + Joint switcher + 2-pane Drive Cockpit + docked Oscilloscope.
    fn render_drive_and_scope(&mut self, ui: &mut Ui, worker: &WorkerHandles, theme: &ThemeMode) {
        let surface = theme.base_200();
        let border = theme.base_300();
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let accent = theme.accent_barefoc();

        let active_joint = self.joints.active_joint().clone();
        let outer_w = (ui.available_width() - 4.0).max(260.0);
        let scope_lbl = if self.show_docked_scope {
            "Hide Live Scope"
        } else {
            "Show Live Scope"
        };
        let header_title = format!("Drive & Live Scope · {}", active_joint.name);
        let mut toggle_scope = false;
        let mut edit_kinematics = false;

        ui_kit::workspace_header(
            ui,
            theme,
            outer_w,
            "chart-square",
            &header_title,
            "Command velocity, position, or open-loop spin while inspecting live telemetry.",
            None,
            |ui| {
                if ui_kit::accent_button(ui, theme, scope_lbl, true).clicked() {
                    toggle_scope = true;
                }
                if ui_kit::secondary_button(ui, theme, "Edit Joints", true).clicked() {
                    edit_kinematics = true;
                }
            },
        );
        if toggle_scope {
            self.show_docked_scope = !self.show_docked_scope;
        }
        if edit_kinematics {
            self.stop_drive_open_loop(worker);
            self.active_workspace = MotorWorkspace::JointSetup;
        }

        if self.joints.joints.len() > 1 {
            ui.add_space(8.0);
            egui::ScrollArea::horizontal()
                .id_salt("drive_joint_tabs_scroll")
                .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::VisibleWhenNeeded)
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 6.0;
                        for idx in 0..self.joints.joints.len() {
                            let j = &self.joints.joints[idx];
                            let active = self.joints.selected_joint == idx;
                            let tag = if j.dof == JointDof::TwoDof { "2-DOF" } else { "1-DOF" };
                            let lbl = format!("J{idx} · {} ({tag})", j.name);
                            if ui_kit::compact_button(ui, theme, &lbl, active).clicked() {
                                self.stop_drive_open_loop(worker);
                                self.joints.selected_joint = idx;
                            }
                        }
                    });
                });
        }

        ui.add_space(10.0);

        let total_rect = ui.available_rect_before_wrap();
        let gap = 10.0;
        let can_dock_scope = self.show_docked_scope && total_rect.height() >= 480.0;
        let scope_h = if can_dock_scope {
            (total_rect.height() * 0.36).clamp(200.0, 280.0)
        } else {
            0.0
        };

        let body_bottom = if can_dock_scope {
            total_rect.bottom() - scope_h - gap
        } else {
            total_rect.bottom()
        };
        let body_rect = Rect::from_min_size(
            total_rect.min,
            Vec2::new(total_rect.width(), (body_bottom - total_rect.top()).max(180.0)),
        );
        let scope_rect = if can_dock_scope {
            Some(Rect::from_min_size(
                Pos2::new(total_rect.left(), body_rect.bottom() + gap),
                Vec2::new(total_rect.width(), scope_h),
            ))
        } else {
            None
        };
        ui.allocate_rect(total_rect, egui::Sense::hover());

        let active_joint = self.joints.active_joint().clone();
        let two_pane = body_rect.width() >= 760.0;

        if two_pane {
            let col_gap = 12.0;
            let left_w = ((body_rect.width() - col_gap) * 0.42).floor().clamp(280.0, 440.0);
            let right_w = (body_rect.width() - col_gap - left_w).floor().max(300.0);
            let left_rect = Rect::from_min_size(body_rect.min, Vec2::new(left_w, body_rect.height()));
            let right_rect = Rect::from_min_size(
                Pos2::new(left_rect.right() + col_gap, body_rect.top()),
                Vec2::new(right_w, body_rect.height()),
            );

            ui.scope_builder(UiBuilder::new().max_rect(left_rect), |ui| {
                Frame::new()
                    .fill(surface)
                    .stroke(Stroke::new(1.0, border))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::same(16))
                    .show(ui, |ui| {
                        let inner_w = (left_w - 34.0).max(160.0);
                        ui.set_min_size(Vec2::new(inner_w, (body_rect.height() - 34.0).max(160.0)));
                        ui.set_max_width(inner_w);
                        egui::ScrollArea::vertical()
                            .id_salt("drive_left_vis_scroll")
                            .auto_shrink([false, false])
                            .show(ui, |ui| {
                                ui.set_max_width((inner_w - 4.0).max(150.0));
                                if active_joint.dof == JointDof::TwoDof {
                                    self.render_2dof_visualizer(
                                        &active_joint,
                                        ui,
                                        worker,
                                        theme,
                                        border,
                                        text_main,
                                        text_muted,
                                        accent,
                                    );
                                } else {
                                    self.render_1dof_visualizer(
                                        &active_joint,
                                        ui,
                                        theme,
                                        border,
                                        text_main,
                                        text_muted,
                                        accent,
                                    );
                                }
                            });
                    });
            });

            ui.scope_builder(UiBuilder::new().max_rect(right_rect), |ui| {
                Frame::new()
                    .fill(surface)
                    .stroke(Stroke::new(1.0, border))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::same(16))
                    .show(ui, |ui| {
                        let inner_w = (right_w - 34.0).max(160.0);
                        ui.set_min_size(Vec2::new(inner_w, (body_rect.height() - 34.0).max(160.0)));
                        ui.set_max_width(inner_w);
                        egui::ScrollArea::vertical()
                            .id_salt("drive_right_scroll")
                            .auto_shrink([false, false])
                            .show(ui, |ui| {
                                ui.set_max_width((inner_w - 4.0).max(150.0));
                                if active_joint.dof == JointDof::TwoDof {
                                    self.render_2dof_command_deck(
                                        &active_joint,
                                        ui,
                                        worker,
                                        theme,
                                        border,
                                        text_main,
                                        text_muted,
                                        accent,
                                    );
                                } else {
                                    self.render_1dof_command_deck(
                                        &active_joint,
                                        ui,
                                        worker,
                                        theme,
                                        border,
                                        text_main,
                                        text_muted,
                                        accent,
                                    );
                                }
                            });
                    });
            });
        } else {
            ui.scope_builder(UiBuilder::new().max_rect(body_rect), |ui| {
                egui::ScrollArea::vertical()
                    .id_salt("drive_compact_scroll")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        let content_w = (body_rect.width() - 4.0).max(240.0);
                        let card_inner_w = (content_w - 30.0).max(200.0);
                        ui.set_max_width(content_w);
                        Frame::new()
                            .fill(surface)
                            .stroke(Stroke::new(1.0, border))
                            .corner_radius(CornerRadius::same(8))
                            .inner_margin(Margin::same(14))
                            .show(ui, |ui| {
                                ui.set_width(card_inner_w);
                                ui.set_max_width(card_inner_w);
                                if active_joint.dof == JointDof::TwoDof {
                                    self.render_2dof_visualizer(
                                        &active_joint,
                                        ui,
                                        worker,
                                        theme,
                                        border,
                                        text_main,
                                        text_muted,
                                        accent,
                                    );
                                } else {
                                    self.render_1dof_visualizer(
                                        &active_joint,
                                        ui,
                                        theme,
                                        border,
                                        text_main,
                                        text_muted,
                                        accent,
                                    );
                                }
                            });
                        ui.add_space(10.0);
                        Frame::new()
                            .fill(surface)
                            .stroke(Stroke::new(1.0, border))
                            .corner_radius(CornerRadius::same(8))
                            .inner_margin(Margin::same(14))
                            .show(ui, |ui| {
                                ui.set_width(card_inner_w);
                                ui.set_max_width(card_inner_w);
                                if active_joint.dof == JointDof::TwoDof {
                                    self.render_2dof_command_deck(
                                        &active_joint,
                                        ui,
                                        worker,
                                        theme,
                                        border,
                                        text_main,
                                        text_muted,
                                        accent,
                                    );
                                } else {
                                    self.render_1dof_command_deck(
                                        &active_joint,
                                        ui,
                                        worker,
                                        theme,
                                        border,
                                        text_main,
                                        text_muted,
                                        accent,
                                    );
                                }
                            });
                    });
            });
        }

        // Docked Live Oscilloscope & Step Benchmark Drawer
        if let Some(s_rect) = scope_rect {
            let node_id = self.active_node_id;
            ui.scope_builder(UiBuilder::new().max_rect(s_rect), |ui| {
                Frame::new()
                    .fill(surface)
                    .stroke(Stroke::new(1.0, border))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::symmetric(12, 8))
                    .show(ui, |ui| {
                        let inner_w = (s_rect.width() - 26.0).max(200.0);
                        ui.set_min_size(Vec2::new(inner_w, (s_rect.height() - 18.0).max(120.0)));
                        ui.set_max_width(inner_w);
                        if col2_oscilloscope::render_oscilloscope_ex(
                            &mut self.oscilloscope,
                            ui,
                            worker,
                            theme,
                            true,
                            node_id,
                        ) {
                            self.active_workspace = MotorWorkspace::Oscilloscope;
                        }
                    });
            });
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn render_1dof_visualizer(
        &self,
        joint: &JointConfig,
        ui: &mut Ui,
        theme: &ThemeMode,
        border: egui::Color32,
        text_main: egui::Color32,
        text_muted: egui::Color32,
        accent: egui::Color32,
    ) {
        let is_sensorless = JointSetupState::joint_is_sensorless(joint, &self.calibration);
        let (joint_pos, _) = joint.forward_kinematics(&self.motor_positions);
        let ratio = if is_sensorless { 1.0 } else { joint.gear_ratio.max(0.05) };
        let m_pos = self.motor_pos(joint.motor_a);
        let joint_vel = self.motor_vel(joint.motor_a) / ratio;
        let output_angle = joint
            .output_sensor
            .and_then(|s| self.calibration.sensors.get(s))
            .map(|ch| ch.angle_rad);

        ui.vertical_centered(|ui| {
            let heading = if is_sensorless {
                format!("{} · Open-Loop / Sensorless", joint.name)
            } else {
                format!("{} · {}", joint.name, joint.preset.label())
            };
            ui.label(RichText::new(heading).size(14.5).strong().color(text_main));
            let dual_lbl = if is_sensorless {
                format!(
                    "M{} · Ramp {:.0} rad/s² · Limit {:.0} rad/s",
                    joint.motor_a, joint.accel_ramp_rad_s2, joint.velocity_limit_rad_s
                )
            } else {
                match joint.output_sensor {
                    Some(s) => format!("M{} · Ratio {:.1}:1 · Dual-Enc S{s}", joint.motor_a, ratio),
                    None => format!("Motor {} · Ratio {:.1}:1", joint.motor_a, ratio),
                }
            };
            ui.label(RichText::new(dual_lbl).monospace().size(11.5).color(text_muted));
            ui.add_space(10.0);

            let dial_size = if self.show_docked_scope { 168.0 } else { 212.0 };
            let (rect, _) = ui.allocate_exact_size(Vec2::splat(dial_size), egui::Sense::hover());
            let painter = ui.painter();
            let c = rect.center();
            let r = dial_size * 0.45;

            painter.circle_filled(c, r, theme.base_100());
            painter.circle_stroke(c, r, Stroke::new(1.5, border));
            painter.circle_stroke(c, r * 0.65, Stroke::new(1.0, border));

            for i in 0..12 {
                let a = (i as f32) * (PI / 6.0);
                let inner = if i % 3 == 0 { r - 10.0 } else { r - 5.0 };
                painter.line_segment(
                    [
                        Pos2::new(c.x + inner * a.cos(), c.y + inner * a.sin()),
                        Pos2::new(c.x + r * a.cos(), c.y + r * a.sin()),
                    ],
                    Stroke::new(if i % 3 == 0 { 1.6 } else { 1.0 }, border),
                );
            }

            if !is_sensorless {
                // Soft travel limit ticks
                for lim in [joint.soft_limit_min_deg.to_radians(), joint.soft_limit_max_deg.to_radians()] {
                    let p0 = Pos2::new(c.x + (r - 11.0) * lim.cos(), c.y + (r - 11.0) * lim.sin());
                    let p1 = Pos2::new(c.x + (r + 3.0) * lim.cos(), c.y + (r + 3.0) * lim.sin());
                    painter.line_segment([p0, p1], Stroke::new(2.0, theme.warning()));
                }

                // Target marker when in Position mode
                if self.drive_mode == DriveMode::Position {
                    let t_pt = Pos2::new(
                        c.x + (r - 10.0) * self.drive_target_pos.cos(),
                        c.y + (r - 10.0) * self.drive_target_pos.sin(),
                    );
                    painter.circle_stroke(t_pt, 5.5, Stroke::new(2.0, theme.warning()));
                }

                // Optional external output sensor needle (Dual-Encoder)
                if let Some(out_a) = output_angle {
                    let out_tip = Pos2::new(c.x + (r - 6.0) * out_a.cos(), c.y + (r - 6.0) * out_a.sin());
                    painter.line_segment([c, out_tip], Stroke::new(2.4, theme.success()));
                    painter.circle_filled(out_tip, 4.0, theme.success());
                }
            }

            // Computed joint / phase vector
            let needle_angle = if is_sensorless { m_pos } else { joint_pos };
            let tip = Pos2::new(
                c.x + (r - 12.0) * needle_angle.cos(),
                c.y + (r - 12.0) * needle_angle.sin(),
            );
            painter.line_segment([c, tip], Stroke::new(3.0, accent));
            painter.circle_filled(c, 5.0, text_main);

            ui.add_space(10.0);
            if is_sensorless {
                ui.label(
                    RichText::new(format!("{:+.1} rad/s", joint_vel))
                        .monospace()
                        .size(21.0)
                        .strong()
                        .color(text_main),
                );
                ui.label(
                    RichText::new(format!(
                        "No encoder · Limits {:.1} V · {:.1} A",
                        joint.voltage_limit_v, joint.current_limit_a
                    ))
                    .monospace()
                    .size(11.5)
                    .color(accent),
                );
            } else {
                let deg = joint_pos.to_degrees().rem_euclid(360.0);
                ui.label(
                    RichText::new(format!("{deg:5.1}°"))
                        .monospace()
                        .size(22.0)
                        .strong()
                        .color(text_main),
                );
                ui.label(
                    RichText::new(format!(
                        "{:+.2} rad/s  ·  Motor {:+.1}°",
                        joint_vel,
                        m_pos.to_degrees()
                    ))
                    .monospace()
                    .size(11.5)
                    .color(accent),
                );
                if let Some(out_a) = output_angle {
                    let mut diff = (out_a - joint_pos).to_degrees();
                    while diff > 180.0 {
                        diff -= 360.0;
                    }
                    while diff < -180.0 {
                        diff += 360.0;
                    }
                    ui.label(
                        RichText::new(format!(
                            "Ext Output {:5.1}°  ·  Deflection {:+.2}°",
                            out_a.to_degrees().rem_euclid(360.0),
                            diff
                        ))
                        .monospace()
                        .size(11.0)
                        .color(theme.success()),
                    );
                }
            }
        });
    }

    #[allow(clippy::too_many_arguments)]
    fn render_2dof_visualizer(
        &mut self,
        joint: &JointConfig,
        ui: &mut Ui,
        worker: &WorkerHandles,
        theme: &ThemeMode,
        border: egui::Color32,
        text_main: egui::Color32,
        text_muted: egui::Color32,
        accent: egui::Color32,
    ) {
        let (meas_pitch, meas_roll) = joint.forward_kinematics(&self.motor_positions);
        let max_deg = joint.soft_limit_max_deg.max(30.0);

        ui.vertical_centered(|ui| {
            ui.label(
                RichText::new(format!("{} · Interactive Pitch / Roll", joint.name))
                    .size(14.5)
                    .strong()
                    .color(text_main),
            );
            ui.label(
                RichText::new("Click or drag inside pad to command coupled axes")
                    .size(11.5)
                    .color(text_muted),
            );
            ui.add_space(10.0);

            let pad_size = if self.show_docked_scope { 168.0 } else { 212.0 };
            let (rect, resp) = ui.allocate_exact_size(Vec2::splat(pad_size), egui::Sense::click_and_drag());
            let c = rect.center();
            let r = pad_size * 0.45;

            if resp.dragged() || resp.clicked() {
                if let Some(pointer) = resp.interact_pointer_pos() {
                    let dx = ((pointer.x - c.x) / r).clamp(-1.0, 1.0);
                    let dy = (-(pointer.y - c.y) / r).clamp(-1.0, 1.0);
                    self.drive_roll_deg = joints::clamp_joint_deg(dx * max_deg, joint);
                    self.drive_pitch_deg = joints::clamp_joint_deg(dy * max_deg, joint);
                    self.send_2dof_joint_target(joint, worker);
                }
            }

            let painter = ui.painter();
            painter.circle_filled(c, r, theme.base_100());
            painter.circle_stroke(c, r, Stroke::new(1.5, border));
            painter.circle_stroke(c, r * 0.5, Stroke::new(1.0, border));
            painter.line_segment([Pos2::new(c.x - r, c.y), Pos2::new(c.x + r, c.y)], Stroke::new(1.0, border));
            painter.line_segment([Pos2::new(c.x, c.y - r), Pos2::new(c.x, c.y + r)], Stroke::new(1.0, border));

            painter.text(
                Pos2::new(c.x, c.y - r + 6.0),
                egui::Align2::CENTER_TOP,
                "+PITCH",
                egui::FontId::monospace(9.5),
                text_muted,
            );
            painter.text(
                Pos2::new(c.x + r - 6.0, c.y - 4.0),
                egui::Align2::RIGHT_BOTTOM,
                "+ROLL",
                egui::FontId::monospace(9.5),
                text_muted,
            );

            let tx = (self.drive_roll_deg / max_deg).clamp(-1.0, 1.0);
            let ty = -(self.drive_pitch_deg / max_deg).clamp(-1.0, 1.0);
            let target_pt = Pos2::new(c.x + tx * (r - 8.0), c.y + ty * (r - 8.0));
            painter.circle_stroke(target_pt, 6.5, Stroke::new(2.0, theme.warning()));

            let mx = (meas_roll.to_degrees() / max_deg).clamp(-1.0, 1.0);
            let my = -(meas_pitch.to_degrees() / max_deg).clamp(-1.0, 1.0);
            let meas_pt = Pos2::new(c.x + mx * (r - 8.0), c.y + my * (r - 8.0));
            painter.line_segment([c, meas_pt], Stroke::new(2.4, accent));
            painter.circle_filled(meas_pt, 5.5, accent);

            ui.add_space(10.0);
            ui.label(
                RichText::new(format!(
                    "Pitch {:+.1}°   ·   Roll {:+.1}°",
                    meas_pitch.to_degrees(),
                    meas_roll.to_degrees()
                ))
                .monospace()
                .size(15.0)
                .strong()
                .color(text_main),
            );
            ui.label(
                RichText::new(format!(
                    "M{}: {:+.1}°   ·   M{}: {:+.1}°",
                    joint.motor_a,
                    self.motor_pos(joint.motor_a).to_degrees(),
                    joint.motor_b,
                    self.motor_pos(joint.motor_b).to_degrees()
                ))
                .monospace()
                .size(11.5)
                .color(text_muted),
            );
        });
    }

    #[allow(clippy::too_many_arguments)]
    fn render_1dof_command_deck(
        &mut self,
        joint: &JointConfig,
        ui: &mut Ui,
        worker: &WorkerHandles,
        theme: &ThemeMode,
        border: egui::Color32,
        text_main: egui::Color32,
        text_muted: egui::Color32,
        accent: egui::Color32,
    ) {
        let node_id = self.active_node_id;
        let max_slot = self.calibration.motors.len().saturating_sub(1);
        let motor_slot = joint.motor_a.min(max_slot);
        let is_sensorless = JointSetupState::joint_is_sensorless(joint, &self.calibration);
        let ratio = if is_sensorless { 1.0 } else { joint.gear_ratio.max(0.05) };
        let pane_w = (ui.available_width() - 4.0).max(220.0);
        ui.set_max_width(pane_w);

        if is_sensorless && self.drive_mode == DriveMode::Position {
            self.drive_mode = DriveMode::OpenLoop;
        }

        let sp = ui.spacing().item_spacing.x;
        let mode_w = ((pane_w - sp * 4.0 - 2.0) / 5.0).floor().clamp(64.0, 128.0);
        ui.horizontal_wrapped(|ui| {
            let vel_label = if is_sensorless { "Sens. Vel" } else { "Velocity" };
            for (mode, label, allowed) in [
                (DriveMode::Velocity, vel_label, true),
                (DriveMode::Position, "Position", !is_sensorless),
                (DriveMode::Torque, "Torque (Iq)", true),
                (DriveMode::Voltage, "Voltage (Vq)", true),
                (DriveMode::OpenLoop, "Open-Loop", true),
            ] {
                let active = self.drive_mode == mode;
                let btn = egui::Button::new(
                    RichText::new(label)
                        .size(12.0)
                        .strong()
                        .color(if active {
                            theme.primary_content()
                        } else if allowed {
                            text_main
                        } else {
                            text_muted
                        }),
                )
                .fill(if active { theme.primary() } else { theme.base_100() })
                .stroke(Stroke::new(1.0, if active { theme.primary() } else { border }))
                .corner_radius(CornerRadius::same(6));
                let resp = ui.add_enabled_ui(allowed, |ui| ui.add_sized([mode_w, 34.0], btn)).inner;
                if !allowed {
                    resp.clone().on_disabled_hover_text(
                        "Closed-loop Position requires a rotor encoder (Board Setup) or an attached External Joint Sensor",
                    );
                }
                if resp.clicked() && !active {
                    self.stop_drive_open_loop(worker);
                    self.drive_mode = mode;
                }
            }
        });

        if is_sensorless {
            ui.add_space(6.0);
            ui.label(
                RichText::new(format!(
                    "Sensorless / Open-Loop active · Ramp {:.0} rad/s² · Vel Limit {:.0} rad/s · {:.1} V / {:.1} A",
                    joint.accel_ramp_rad_s2, joint.velocity_limit_rad_s, joint.voltage_limit_v, joint.current_limit_a
                ))
                .monospace()
                .size(11.0)
                .color(accent),
            );
        }

        ui.add_space(12.0);
        ui.separator();
        ui.add_space(12.0);

        match self.drive_mode {
            DriveMode::Velocity => {
                let vel_title = if is_sensorless {
                    "Target Sensorless Velocity"
                } else {
                    "Target Joint Velocity"
                };
                ui.label(RichText::new(vel_title).size(13.5).strong().color(text_main));
                ui.add_space(6.0);
                ui.spacing_mut().slider_width = (pane_w - 110.0).clamp(100.0, 360.0);
                let vel_lim = joint.velocity_limit_rad_s.clamp(10.0, 200.0);
                if ui
                    .add(egui::Slider::new(&mut self.drive_target_vel, -vel_lim..=vel_lim).suffix(" rad/s"))
                    .changed()
                {
                    if !self.is_armed && self.drive_target_vel.abs() > 0.01 {
                        self.is_armed = true;
                        worker.send(WorkerCommand::SetTorqueEnable { node_id, enable: true });
                    }
                    worker.send(WorkerCommand::DriveJointTarget {
                        node_id,
                        joint_index: self.joints.selected_joint,
                        motor_slots: vec![motor_slot],
                        targets_rad: vec![self.drive_target_vel * ratio],
                        velocity_mode: true,
                    });
                }

                ui.add_space(12.0);
                let btn_w = ((pane_w - sp * 4.0 - 2.0) / 5.0).floor().max(42.0);
                ui.horizontal(|ui| {
                    for (label, vel) in [
                        ("-30", -30.0f32),
                        ("-10", -10.0f32),
                        ("STOP", 0.0f32),
                        ("+10", 10.0f32),
                        ("+30", 30.0f32),
                    ] {
                        let is_stop = vel == 0.0;
                        let btn = egui::Button::new(
                            RichText::new(label)
                                .size(12.5)
                                .strong()
                                .color(if is_stop { theme.error_content() } else { text_main }),
                        )
                        .fill(if is_stop { theme.error() } else { theme.base_100() })
                        .stroke(Stroke::new(1.0, if is_stop { theme.error() } else { border }))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([btn_w, 34.0], btn).clicked() {
                            self.drive_target_vel = vel;
                            if !is_stop && !self.is_armed {
                                self.is_armed = true;
                                worker.send(WorkerCommand::SetTorqueEnable { node_id, enable: true });
                            }
                            worker.send(WorkerCommand::DriveJointTarget {
                                node_id,
                                joint_index: self.joints.selected_joint,
                                motor_slots: vec![motor_slot],
                                targets_rad: vec![vel * ratio],
                                velocity_mode: true,
                            });
                        }
                    }
                });
            }
            DriveMode::Position => {
                let min_rad = joint.soft_limit_min_deg.to_radians().min(-0.5);
                let max_rad = joint.soft_limit_max_deg.to_radians().max(0.5);
                let min_deg = min_rad.to_degrees();
                let max_deg = max_rad.to_degrees();
                let mut target_deg = self.drive_target_pos.to_degrees();
                ui.label(RichText::new("Target Joint Position").size(13.5).strong().color(text_main));
                ui.add_space(6.0);
                ui.spacing_mut().slider_width = (pane_w - 110.0).clamp(100.0, 360.0);
                if ui
                    .add(
                        egui::Slider::new(&mut target_deg, min_deg..=max_deg)
                            .fixed_decimals(1)
                            .suffix("°"),
                    )
                    .changed()
                {
                    self.drive_target_pos = target_deg.to_radians();
                    if !self.is_armed {
                        self.is_armed = true;
                        worker.send(WorkerCommand::SetTorqueEnable { node_id, enable: true });
                    }
                    let targets = joint.inverse_kinematics(self.drive_target_pos, 0.0);
                    worker.send(WorkerCommand::DriveJointTarget {
                        node_id,
                        joint_index: self.joints.selected_joint,
                        motor_slots: vec![motor_slot],
                        targets_rad: vec![targets[0].1],
                        velocity_mode: false,
                    });
                }

                ui.add_space(12.0);
                let btn_w = ((pane_w - sp * 4.0 - 2.0) / 5.0).floor().max(44.0);
                ui.horizontal(|ui| {
                    for (label, delta_opt) in [
                        ("-90°", Some(-PI / 2.0)),
                        ("-45°", Some(-PI / 4.0)),
                        ("Home 0°", None),
                        ("+45°", Some(PI / 4.0)),
                        ("+90°", Some(PI / 2.0)),
                    ] {
                        let btn = egui::Button::new(RichText::new(label).size(12.0).strong().color(text_main))
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, border))
                            .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([btn_w, 34.0], btn).clicked() {
                            self.drive_target_pos = match delta_opt {
                                Some(d) => (self.drive_target_pos + d).clamp(min_rad, max_rad),
                                None => 0.0,
                            };
                            if !self.is_armed {
                                self.is_armed = true;
                                worker.send(WorkerCommand::SetTorqueEnable { node_id, enable: true });
                            }
                            let targets = joint.inverse_kinematics(self.drive_target_pos, 0.0);
                            worker.send(WorkerCommand::DriveJointTarget {
                                node_id,
                                joint_index: self.joints.selected_joint,
                                motor_slots: vec![motor_slot],
                                targets_rad: vec![targets[0].1],
                                velocity_mode: false,
                            });
                        }
                    }
                });

                ui.add_space(8.0);
                let (cur_joint, _) = joint.forward_kinematics(&self.motor_positions);
                let err = self.drive_target_pos - cur_joint;
                ui.label(
                    RichText::new(format!(
                        "Goal {:+.1}°  ·  Tracking Error {:+.2}°",
                        self.drive_target_pos.to_degrees(),
                        err.to_degrees()
                    ))
                    .monospace()
                    .size(11.5)
                    .color(text_muted),
                );
            }
            DriveMode::Torque => {
                let i_lim = self.diagram.current_limit.min(self.max_current_a).max(0.5);
                ui.label(RichText::new("Target Q-Axis Current (Torque Mode)").size(13.5).strong().color(text_main));
                ui.label(
                    RichText::new("Commands closed-loop Iq directly (REG_GOAL_CURRENT) with optional torque feedforward.")
                        .size(11.5)
                        .color(text_muted),
                );
                ui.add_space(8.0);
                ui.spacing_mut().slider_width = (pane_w - 110.0).clamp(100.0, 360.0);
                if ui
                    .add(
                        egui::Slider::new(&mut self.drive_target_current, -i_lim..=i_lim)
                            .fixed_decimals(2)
                            .suffix(" A"),
                    )
                    .changed()
                {
                    if !self.is_armed && self.drive_target_current.abs() > 0.01 {
                        self.is_armed = true;
                        worker.send(WorkerCommand::SetTorqueEnable { node_id, enable: true });
                    }
                    worker.send(WorkerCommand::SetGoalCurrent {
                        node_id,
                        current: self.drive_target_current,
                    });
                }

                ui.add_space(10.0);
                let btn_w = ((pane_w - sp * 4.0 - 2.0) / 5.0).floor().max(44.0);
                let p_hi = (i_lim * 0.5).min(2.0);
                let p_lo = (i_lim * 0.2).min(0.5);
                ui.horizontal(|ui| {
                    for (label, cur) in [
                        (format!("-{p_hi:.1}A"), -p_hi),
                        (format!("-{p_lo:.1}A"), -p_lo),
                        ("0 A".to_string(), 0.0f32),
                        (format!("+{p_lo:.1}A"), p_lo),
                        (format!("+{p_hi:.1}A"), p_hi),
                    ] {
                        let is_zero = cur == 0.0;
                        let btn = egui::Button::new(
                            RichText::new(label)
                                .size(12.0)
                                .strong()
                                .color(if is_zero { theme.error_content() } else { text_main }),
                        )
                        .fill(if is_zero { theme.error() } else { theme.base_100() })
                        .stroke(Stroke::new(1.0, if is_zero { theme.error() } else { border }))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([btn_w, 34.0], btn).clicked() {
                            self.drive_target_current = cur;
                            if !is_zero && !self.is_armed {
                                self.is_armed = true;
                                worker.send(WorkerCommand::SetTorqueEnable { node_id, enable: true });
                            }
                            worker.send(WorkerCommand::SetGoalCurrent {
                                node_id,
                                current: cur,
                            });
                        }
                    }
                });

                ui.add_space(12.0);
                ui.label(RichText::new("Torque Feedforward (REG_GOAL_TORQUE_FF)").size(12.0).color(text_muted));
                if ui
                    .add(
                        egui::Slider::new(&mut self.drive_torque_ff, -2.0..=2.0)
                            .fixed_decimals(2)
                            .suffix(" Nm"),
                    )
                    .changed()
                {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::REG_GOAL_TORQUE_FF,
                        data: self.drive_torque_ff.to_le_bytes().to_vec(),
                    });
                }

                ui.add_space(6.0);
                ui.label(
                    RichText::new(format!(
                        "Measured Iq {:+.2} A  ·  Id {:+.2} A  ·  Limit ±{:.1} A",
                        self.hero_iq, self.hero_id, i_lim
                    ))
                    .monospace()
                    .size(11.5)
                    .color(text_muted),
                );
            }
            DriveMode::Voltage => {
                let v_lim = self.voltage_limit_v.min(self.max_voltage_v).max(1.0);
                ui.label(RichText::new("Direct Phase Voltage Vq (Voltage Mode)").size(13.5).strong().color(text_main));
                ui.label(
                    RichText::new("Bypasses the current controller and applies Vq directly (REG_GOAL_VOLTAGE). Ideal for shuntless boards.")
                        .size(11.5)
                        .color(text_muted),
                );
                ui.add_space(8.0);
                ui.spacing_mut().slider_width = (pane_w - 110.0).clamp(100.0, 360.0);
                if ui
                    .add(
                        egui::Slider::new(&mut self.drive_target_voltage, -v_lim..=v_lim)
                            .fixed_decimals(2)
                            .suffix(" V"),
                    )
                    .changed()
                {
                    if !self.is_armed && self.drive_target_voltage.abs() > 0.05 {
                        self.is_armed = true;
                        worker.send(WorkerCommand::SetTorqueEnable { node_id, enable: true });
                    }
                    worker.send(WorkerCommand::SetGoalVoltage {
                        node_id,
                        voltage: self.drive_target_voltage,
                    });
                }

                ui.add_space(10.0);
                let btn_w = ((pane_w - sp * 4.0 - 2.0) / 5.0).floor().max(44.0);
                let v_hi = (v_lim * 0.4).min(4.0);
                let v_lo = (v_lim * 0.15).min(1.5);
                ui.horizontal(|ui| {
                    for (label, volts) in [
                        (format!("-{v_hi:.1}V"), -v_hi),
                        (format!("-{v_lo:.1}V"), -v_lo),
                        ("0 V".to_string(), 0.0f32),
                        (format!("+{v_lo:.1}V"), v_lo),
                        (format!("+{v_hi:.1}V"), v_hi),
                    ] {
                        let is_zero = volts == 0.0;
                        let btn = egui::Button::new(
                            RichText::new(label)
                                .size(12.0)
                                .strong()
                                .color(if is_zero { theme.error_content() } else { text_main }),
                        )
                        .fill(if is_zero { theme.error() } else { theme.base_100() })
                        .stroke(Stroke::new(1.0, if is_zero { theme.error() } else { border }))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([btn_w, 34.0], btn).clicked() {
                            self.drive_target_voltage = volts;
                            if !is_zero && !self.is_armed {
                                self.is_armed = true;
                                worker.send(WorkerCommand::SetTorqueEnable { node_id, enable: true });
                            }
                            worker.send(WorkerCommand::SetGoalVoltage {
                                node_id,
                                voltage: volts,
                            });
                        }
                    }
                });

                ui.add_space(8.0);
                ui.label(
                    RichText::new(format!(
                        "Bus {:.1} V  ·  Voltage Ceiling ±{:.1} V  ·  Velocity {:+.1} rad/s",
                        self.hero_bus_voltage, v_lim, self.hero_velocity_rad_s
                    ))
                    .monospace()
                    .size(11.5)
                    .color(text_muted),
                );
            }
            DriveMode::OpenLoop => {
                ui.label(
                    RichText::new(format!("Open-Loop Test Spin (Motor {motor_slot})"))
                        .size(13.5)
                        .strong()
                        .color(text_main),
                );
                ui.label(
                    RichText::new("Spins directly by voltage without encoder feedback. Release button to stop.")
                        .size(11.5)
                        .color(text_muted),
                );
                ui.add_space(10.0);

                egui::Grid::new("drive_ol_grid")
                    .num_columns(2)
                    .spacing([14.0, 8.0])
                    .show(ui, |ui| {
                        ui.label(RichText::new("Voltage").size(12.0).color(text_muted));
                        ui.horizontal(|ui| {
                            ui.spacing_mut().slider_width = (pane_w - 170.0).clamp(80.0, 320.0);
                            ui.add(egui::Slider::new(&mut self.drive_open_loop_v, 0.5..=6.0).step_by(0.1).suffix(" V"));
                        });
                        ui.end_row();
                        ui.label(RichText::new("Speed").size(12.0).color(text_muted));
                        ui.horizontal(|ui| {
                            ui.spacing_mut().slider_width = (pane_w - 170.0).clamp(80.0, 320.0);
                            ui.add(
                                egui::Slider::new(&mut self.drive_open_loop_vel, 0.5..=15.0)
                                    .step_by(0.5)
                                    .suffix(" rad/s"),
                            );
                        });
                        ui.end_row();
                    });

                ui.add_space(10.0);
                let mut held_dir: i8 = 0;
                let stop_w = 72.0;
                let dir_w = ((pane_w - stop_w - sp * 2.0 - 2.0) / 2.0).floor().max(68.0);
                ui.horizontal(|ui| {
                    let ccw = egui::Button::new(RichText::new("Hold CCW").size(12.5).strong().color(text_main))
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([dir_w, 36.0], ccw).is_pointer_button_down_on() {
                        held_dir = -1;
                    }
                    let stop = egui::Button::new(RichText::new("STOP").size(12.5).strong().color(theme.error()))
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, theme.error()))
                        .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([stop_w, 36.0], stop).clicked() {
                        held_dir = 0;
                        self.stop_drive_open_loop(worker);
                    }
                    let cw = egui::Button::new(RichText::new("Hold CW").size(12.5).strong().color(text_main))
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([dir_w, 36.0], cw).is_pointer_button_down_on() {
                        held_dir = 1;
                    }
                });

                if held_dir != 0 {
                    self.drive_open_loop_active = true;
                    worker.send(WorkerCommand::DriveOpenLoop {
                        node_id,
                        motor_slot,
                        voltage: self.drive_open_loop_v,
                        velocity_rad_s: self.drive_open_loop_vel * (held_dir as f32),
                    });
                } else if self.drive_open_loop_active {
                    self.stop_drive_open_loop(worker);
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn render_2dof_command_deck(
        &mut self,
        joint: &JointConfig,
        ui: &mut Ui,
        worker: &WorkerHandles,
        theme: &ThemeMode,
        border: egui::Color32,
        text_main: egui::Color32,
        text_muted: egui::Color32,
        accent: egui::Color32,
    ) {
        let pane_w = (ui.available_width() - 4.0).max(220.0);
        ui.set_max_width(pane_w);
        let sp = ui.spacing().item_spacing.x;
        let tab_w = ((pane_w - sp - 2.0) / 2.0).floor().clamp(96.0, 210.0);

        ui.horizontal(|ui| {
            for (tab, label) in [
                (TwoDofDriveTab::CoupledPose, "Coupled Pitch / Roll"),
                (TwoDofDriveTab::OpenLoopNudge, "Open-Loop Motor Nudge"),
            ] {
                let active = self.two_dof_tab == tab;
                let btn = egui::Button::new(
                    RichText::new(label)
                        .size(12.5)
                        .strong()
                        .color(if active { theme.primary_content() } else { text_main }),
                )
                .fill(if active { theme.primary() } else { theme.base_100() })
                .stroke(Stroke::new(1.0, if active { theme.primary() } else { border }))
                .corner_radius(CornerRadius::same(6));
                if ui.add_sized([tab_w, 34.0], btn).clicked() && !active {
                    self.stop_drive_open_loop(worker);
                    self.two_dof_tab = tab;
                }
            }
        });

        ui.add_space(12.0);
        ui.separator();
        ui.add_space(12.0);

        match self.two_dof_tab {
            TwoDofDriveTab::CoupledPose => {
                let min_d = joint.soft_limit_min_deg.min(-10.0);
                let max_d = joint.soft_limit_max_deg.max(10.0);
                let mut changed = false;

                ui.spacing_mut().slider_width = (pane_w - 110.0).clamp(100.0, 360.0);
                ui.label(RichText::new("Target Pitch").size(12.5).strong().color(text_main));
                ui.add_space(4.0);
                if ui.add(egui::Slider::new(&mut self.drive_pitch_deg, min_d..=max_d).suffix("°")).changed() {
                    changed = true;
                }

                ui.add_space(10.0);
                ui.label(RichText::new("Target Roll").size(12.5).strong().color(text_main));
                ui.add_space(4.0);
                if ui.add(egui::Slider::new(&mut self.drive_roll_deg, min_d..=max_d).suffix("°")).changed() {
                    changed = true;
                }

                if changed {
                    self.send_2dof_joint_target(joint, worker);
                }

                ui.add_space(10.0);
                let pose_w = ((pane_w - sp * 4.0 - 2.0) / 5.0).floor().max(44.0);
                ui.horizontal(|ui| {
                    for (label, p, r) in [
                        ("Center", 0.0f32, 0.0f32),
                        ("Pitch +30°", 30.0, 0.0),
                        ("Pitch -30°", -30.0, 0.0),
                        ("Roll +30°", 0.0, 30.0),
                        ("Roll -30°", 0.0, -30.0),
                    ] {
                        let btn = egui::Button::new(RichText::new(label).size(11.0).strong().color(text_main))
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, border))
                            .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([pose_w, 32.0], btn).clicked() {
                            self.drive_pitch_deg = joints::clamp_joint_deg(p, joint);
                            self.drive_roll_deg = joints::clamp_joint_deg(r, joint);
                            self.send_2dof_joint_target(joint, worker);
                        }
                    }
                });

                ui.add_space(10.0);
                let resolved = joint.inverse_kinematics(self.drive_pitch_deg.to_radians(), self.drive_roll_deg.to_radians());
                if resolved.len() == 2 {
                    ui.label(
                        RichText::new(format!(
                            "Resolved targets:  M{} = {:+.1}°   ·   M{} = {:+.1}°   ·   Mask 0x{:02X}",
                            resolved[0].0,
                            resolved[0].1.to_degrees(),
                            resolved[1].0,
                            resolved[1].1.to_degrees(),
                            joint.coupling_bit()
                        ))
                        .monospace()
                        .size(11.0)
                        .color(accent),
                    );
                }
            }
            TwoDofDriveTab::OpenLoopNudge => {
                ui.label(
                    RichText::new("Independent Open-Loop Motor Nudge")
                        .size(13.5)
                        .strong()
                        .color(text_main),
                );
                ui.label(
                    RichText::new("Hold either motor button to test individual cable/bevel direction without closed-loop coupling.")
                        .size(11.5)
                        .color(text_muted),
                );
                ui.add_space(10.0);

                let max_slot = self.calibration.motors.len().saturating_sub(1);
                let mut held: Option<usize> = None;
                let ma = joint.motor_a.min(max_slot);
                let mb = joint.motor_b.min(max_slot);
                let stop_w = 72.0;
                let btn_w = ((pane_w - stop_w - sp * 2.0 - 2.0) / 2.0).floor().max(76.0);
                ui.horizontal(|ui| {
                    let a_active = self.drive_2dof_nudge_motor == Some(ma);
                    let btn_a = egui::Button::new(
                        RichText::new(format!("Hold Nudge M{ma}"))
                            .size(12.0)
                            .strong()
                            .color(if a_active { theme.primary_content() } else { text_main }),
                    )
                    .fill(if a_active { accent } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if a_active { accent } else { border }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([btn_w, 38.0], btn_a).is_pointer_button_down_on() {
                        held = Some(ma);
                    }

                    let b_active = self.drive_2dof_nudge_motor == Some(mb);
                    let btn_b = egui::Button::new(
                        RichText::new(format!("Hold Nudge M{mb}"))
                            .size(12.0)
                            .strong()
                            .color(if b_active { theme.primary_content() } else { text_main }),
                    )
                    .fill(if b_active { accent } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if b_active { accent } else { border }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([btn_w, 38.0], btn_b).is_pointer_button_down_on() {
                        held = Some(mb);
                    }

                    let stop = egui::Button::new(RichText::new("STOP").size(12.0).strong().color(theme.error()))
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, theme.error()))
                        .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([stop_w, 38.0], stop).clicked() {
                        held = None;
                        self.stop_drive_open_loop(worker);
                    }
                });

                if let Some(slot) = held {
                    if self.drive_2dof_nudge_motor != Some(slot) {
                        self.stop_drive_open_loop(worker);
                        self.drive_2dof_nudge_motor = Some(slot);
                        worker.send(WorkerCommand::DriveOpenLoop {
                            node_id: self.active_node_id,
                            motor_slot: slot,
                            voltage: self.drive_open_loop_v,
                            velocity_rad_s: self.drive_open_loop_vel,
                        });
                    }
                } else if self.drive_2dof_nudge_motor.is_some() {
                    self.stop_drive_open_loop(worker);
                }
            }
        }
    }

    fn send_2dof_joint_target(&mut self, joint: &JointConfig, worker: &WorkerHandles) {
        let node_id = self.active_node_id;
        if !self.is_armed {
            self.is_armed = true;
            worker.send(WorkerCommand::SetTorqueEnable { node_id, enable: true });
        }
        let targets = joint.inverse_kinematics(self.drive_pitch_deg.to_radians(), self.drive_roll_deg.to_radians());
        let motor_slots: Vec<usize> = targets.iter().map(|(s, _)| *s).collect();
        let targets_rad: Vec<f32> = targets.iter().map(|(_, v)| *v).collect();
        worker.send(WorkerCommand::DriveJointTarget {
            node_id,
            joint_index: self.joints.selected_joint,
            motor_slots,
            targets_rad,
            velocity_mode: false,
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn studio_defaults_to_joint_setup_and_estop_disarms_cleanly() {
        let mut studio = StudioState::default();
        assert_eq!(studio.active_workspace, MotorWorkspace::JointSetup);
        assert_eq!(studio.drive_mode, DriveMode::Velocity);

        studio.is_armed = true;
        studio.drive_target_vel = 25.0;
        studio.calibration.jog_active = 1;

        let worker = WorkerHandles::spawn();
        studio.trigger_emergency_stop(&worker);

        assert!(!studio.is_armed);
        assert_eq!(studio.drive_target_vel, 0.0);
        assert_eq!(studio.calibration.jog_active, 0);
    }
}
