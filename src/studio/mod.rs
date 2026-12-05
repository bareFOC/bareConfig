//! Stage 4: Joints & Drive Studio + Shared Persistent Telemetry & Safety Ribbon.
//!
//! Organizes Tab 4 into two clean Actuators views (`Joint Setup` for 1-DOF/2-DOF
//! kinematics + sensor mapping, and `Drive` for live 1-DOF rotary & 2-DOF Pitch/Roll
//! actuator control) alongside the five Diagnostics instruments (`Oscilloscope`,
//! `Loop Tuning`, `Vector Scope`, `Control Table`, `Bus Sniffer`).

pub mod calibration;
pub mod col1_cockpit;
pub mod col1_diagram;
pub mod col2_oscilloscope;
pub mod col3_hex_inspector;
pub mod col3_vector_scope;
pub mod joints;
pub mod traffic_sniffer;

use std::f32::consts::PI;
use egui::{CornerRadius, Frame, Margin, Pos2, RichText, Stroke, Ui, Vec2};
use crate::bsp::schema::BarefocBoardConfig;
use crate::engine::worker::{DiscoveredNode, SnifferPacket, TelemetryData, WorkerCommand, WorkerHandles};
use crate::icons;
use crate::theme::ThemeMode;

pub use calibration::{CalibrationAction, CalibrationState};
pub use col1_cockpit::CockpitState;
pub use col1_diagram::CascadedDiagramState;
pub use col2_oscilloscope::OscilloscopeState;
pub use col3_hex_inspector::HexInspectorState;
pub use col3_vector_scope::VectorScopeState;
pub use joints::{JointConfig, JointDof, JointSetupAction, JointSetupState, TransmissionPreset};
pub use traffic_sniffer::SnifferState;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DriveMode {
    #[default]
    Velocity,
    Position,
    OpenLoop,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MotorWorkspace {
    #[default]
    JointSetup,
    Drive,
    Oscilloscope,
    LoopTuning,
    VectorScope,
    ControlTable,
    BusSniffer,
}

pub struct StudioState {
    pub active_workspace: MotorWorkspace,
    pub drive_mode: DriveMode,
    pub drive_target_vel: f32,
    pub drive_target_pos: f32,
    pub drive_pitch_deg: f32,
    pub drive_roll_deg: f32,
    pub drive_open_loop_v: f32,
    pub drive_open_loop_vel: f32,
    pub drive_open_loop_active: bool,

    pub calibration: CalibrationState,
    pub joints: JointSetupState,
    pub oscilloscope: OscilloscopeState,
    pub diagram: CascadedDiagramState,
    pub vector_scope: VectorScopeState,
    pub hex_inspector: HexInspectorState,
    pub sniffer: SnifferState,
    pub cockpit: CockpitState,

    // Live Multi-Axis & Telemetry Ribbon values
    pub hero_angle_rad: f32,
    pub hero_velocity_rad_s: f32,
    pub hero_iq: f32,
    pub hero_id: f32,
    pub hero_bus_voltage: f32,
    pub hero_temp_c: f32,
    pub is_armed: bool,
    pub motor_positions: [f32; 4],
    pub motor_velocities: [f32; 4],
}

impl Default for StudioState {
    fn default() -> Self {
        Self {
            active_workspace: MotorWorkspace::JointSetup,
            drive_mode: DriveMode::Velocity,
            drive_target_vel: 0.0,
            drive_target_pos: 0.0,
            drive_pitch_deg: 0.0,
            drive_roll_deg: 0.0,
            drive_open_loop_v: 1.5,
            drive_open_loop_vel: 3.0,
            drive_open_loop_active: false,

            calibration: CalibrationState::default(),
            joints: JointSetupState::default(),
            oscilloscope: OscilloscopeState::default(),
            diagram: CascadedDiagramState::default(),
            vector_scope: VectorScopeState::default(),
            hex_inspector: HexInspectorState::default(),
            sniffer: SnifferState::default(),
            cockpit: CockpitState::default(),

            hero_angle_rad: 0.0,
            hero_velocity_rad_s: 0.0,
            hero_iq: 0.0,
            hero_id: 0.0,
            hero_bus_voltage: 12.0,
            hero_temp_c: 28.5,
            is_armed: true,
            motor_positions: [0.0; 4],
            motor_velocities: [0.0; 4],
        }
    }
}

impl StudioState {
    pub fn update_telemetry(&mut self, data: &TelemetryData) {
        self.hero_angle_rad = data.present_position;
        self.hero_velocity_rad_s = data.present_velocity;
        self.hero_iq = data.foc_iq;
        self.hero_id = data.foc_id;
        self.hero_bus_voltage = data.bus_voltage;
        self.hero_temp_c = data.temp_mosfet;
        self.motor_positions = data.motor_positions;
        self.motor_velocities = data.motor_velocities;

        self.calibration.update_from_telemetry(data);
        self.oscilloscope.push_sample(data);
        self.vector_scope.update_from_telemetry(data);
        self.cockpit
            .update_telemetry(data.node_id, data.present_position, data.bus_voltage, data.temp_mosfet);
    }

    pub fn update_node(&mut self, node: &DiscoveredNode) {
        self.cockpit.update_from_discovery(node);
    }

    pub fn update_sniffer(&mut self, packet: SnifferPacket) {
        self.sniffer.push_packet(packet);
    }

    /// Immediately zeroes target velocity, cancels open-loop nudging, and disarms torque.
    pub fn trigger_emergency_stop(&mut self, worker: &WorkerHandles) {
        self.is_armed = false;
        self.drive_target_vel = 0.0;
        self.drive_open_loop_active = false;
        self.calibration.stop_open_loop(worker);
        self.joints.stop_inline_nudge(worker);
        worker.send(WorkerCommand::SetGoalVelocity {
            node_id: 1,
            velocity: 0.0,
        });
        worker.send(WorkerCommand::SetTorqueEnable {
            node_id: 1,
            enable: false,
        });
    }

    /// Renders the persistent Safety & Telemetry Ribbon shared across Stage 3 (Board Setup) and Stage 4 (Joints & Drive).
    pub fn render_telemetry_ribbon(
        &mut self,
        ui: &mut Ui,
        worker: &WorkerHandles,
        theme: &ThemeMode,
    ) {
        let bg_card = theme.base_200();
        let border_color = theme.base_300();
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let accent_cyan = theme.accent_barefoc();
        let error_color = theme.error();
        let success_color = theme.success();

        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::symmetric(12, 8))
            .show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    // Compact Rotor Angle Dial
                    let (dial_rect, _) = ui.allocate_exact_size(Vec2::splat(30.0), egui::Sense::hover());
                    let painter = ui.painter();
                    let center = dial_rect.center();
                    let radius = 13.0;
                    painter.circle_stroke(center, radius, Stroke::new(1.5, border_color));
                    let angle = self.hero_angle_rad;
                    let tip = Pos2::new(center.x + radius * angle.cos(), center.y + radius * angle.sin());
                    painter.line_segment([center, tip], Stroke::new(2.0, accent_cyan));

                    let deg = self.hero_angle_rad.to_degrees().rem_euclid(360.0);
                    ui.vertical(|ui| {
                        ui.label(RichText::new("Angle").size(10.5).color(text_muted));
                        ui.label(RichText::new(format!("{deg:5.1} deg")).monospace().size(12.5).strong().color(text_main));
                    });

                    ui.separator();

                    let rpm = (self.hero_velocity_rad_s * 60.0) / (2.0 * PI);
                    ui.vertical(|ui| {
                        ui.label(RichText::new("Speed").size(10.5).color(text_muted));
                        ui.label(
                            RichText::new(format!("{rpm:5.0} RPM ({:.1} rad/s)", self.hero_velocity_rad_s))
                                .monospace()
                                .size(12.5)
                                .strong()
                                .color(text_main),
                        );
                    });

                    ui.separator();

                    ui.vertical(|ui| {
                        ui.label(RichText::new("Current (Iq / Id)").size(10.5).color(text_muted));
                        ui.label(
                            RichText::new(format!("{:+.2} A / {:+.2} A", self.hero_iq, self.hero_id))
                                .monospace()
                                .size(12.5)
                                .strong()
                                .color(text_main),
                        );
                    });

                    ui.separator();

                    ui.vertical(|ui| {
                        ui.label(RichText::new("Supply / Temp").size(10.5).color(text_muted));
                        ui.label(
                            RichText::new(format!("{:.1} V / {:.1} C", self.hero_bus_voltage, self.hero_temp_c))
                                .monospace()
                                .size(12.5)
                                .strong()
                                .color(text_main),
                        );
                    });

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let estop_btn = egui::Button::new(
                            RichText::new("EMERGENCY STOP")
                                .size(12.0)
                                .strong()
                                .color(theme.error_content()),
                        )
                        .fill(error_color)
                        .stroke(Stroke::new(1.0, error_color))
                        .corner_radius(CornerRadius::same(6));

                        if ui.add_sized([142.0, 34.0], estop_btn).clicked() {
                            self.trigger_emergency_stop(worker);
                        }

                        let status_label = if self.is_armed { "ARMED" } else { "DISARMED" };
                        let status_color = if self.is_armed { success_color } else { text_muted };
                        let arm_btn = egui::Button::new(
                            RichText::new(status_label).size(12.0).strong().color(status_color),
                        )
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, if self.is_armed { success_color } else { border_color }))
                        .corner_radius(CornerRadius::same(6));

                        if ui.add_sized([92.0, 34.0], arm_btn).clicked() {
                            self.is_armed = !self.is_armed;
                            if !self.is_armed {
                                self.drive_target_vel = 0.0;
                                self.drive_open_loop_active = false;
                                self.calibration.stop_open_loop(worker);
                                self.joints.stop_inline_nudge(worker);
                            }
                            worker.send(WorkerCommand::SetTorqueEnable {
                                node_id: 1,
                                enable: self.is_armed,
                            });
                        }
                    });
                });
            });
    }

    /// Renders Stage 3: Board Setup (Motor Drivers, Live Sensors, Open-Loop Test & Auto-Alignment).
    pub fn render_calibrate_stage(
        &mut self,
        ui: &mut Ui,
        worker: &WorkerHandles,
        theme: &ThemeMode,
    ) -> CalibrationAction {
        let mut action = CalibrationAction::None;
        ui.vertical(|ui| {
            self.render_telemetry_ribbon(ui, worker, theme);
            ui.add_space(10.0);
            action = calibration::render_calibration(&mut self.calibration, ui, worker, theme);
        });
        action
    }

    /// Renders Stage 4: Joints & Drive Studio.
    pub fn render(
        &mut self,
        ui: &mut Ui,
        _available_boards: &[BarefocBoardConfig],
        worker: &WorkerHandles,
        theme: &ThemeMode,
    ) {
        let bg_card = theme.base_200();
        let border_color = theme.base_300();
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let accent_cyan = theme.accent_barefoc();

        ui.vertical(|ui| {
            self.render_telemetry_ribbon(ui, worker, theme);
            ui.add_space(10.0);

            let actuator_items: &[(MotorWorkspace, &str, &str)] = &[
                (MotorWorkspace::JointSetup, "Joint Setup", "settings"),
                (MotorWorkspace::Drive, "Drive", "play"),
            ];
            let diag_items: &[(MotorWorkspace, &str, &str)] = &[
                (MotorWorkspace::Oscilloscope, "Oscilloscope", "chart-square"),
                (MotorWorkspace::LoopTuning, "Loop Tuning", "tuning-square"),
                (MotorWorkspace::VectorScope, "Vector Scope", "compass"),
                (MotorWorkspace::ControlTable, "Control Table", "clipboard-list"),
                (MotorWorkspace::BusSniffer, "Bus Sniffer", "code"),
            ];

            let is_compact = ui.available_width() < 900.0;

            if is_compact {
                Frame::new()
                    .fill(bg_card)
                    .stroke(Stroke::new(1.0, border_color))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::symmetric(8, 8))
                    .show(ui, |ui| {
                        ui.horizontal_wrapped(|ui| {
                            for (ws, label, icon_name) in actuator_items.iter().chain(diag_items.iter()) {
                                let is_active = self.active_workspace == *ws;
                                let btn_fill = if is_active { theme.primary() } else { theme.base_100() };
                                let text_col = if is_active { theme.primary_content() } else { text_main };
                                let icon_tint = if is_active { theme.primary_content() } else { text_muted };

                                let btn = egui::Button::new(
                                    RichText::new(*label).size(12.5).strong().color(text_col),
                                )
                                .fill(btn_fill)
                                .stroke(Stroke::new(1.0, if is_active { theme.primary() } else { border_color }))
                                .corner_radius(CornerRadius::same(6));

                                ui.horizontal(|ui| {
                                    icons::render_icon(ui, icon_name, 15.0, icon_tint);
                                    if ui.add_sized([104.0, 32.0], btn).clicked() {
                                        self.joints.stop_inline_nudge(worker);
                                        self.active_workspace = *ws;
                                    }
                                });
                            }
                        });
                    });
                ui.add_space(8.0);
                self.render_active_workspace(ui, worker, theme);
            } else {
                let full_h = ui.available_height();
                let sidebar_inner_h = (full_h - 26.0).max(200.0);
                ui.horizontal(|ui| {
                    Frame::new()
                        .fill(bg_card)
                        .stroke(Stroke::new(1.0, border_color))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::symmetric(8, 12))
                        .show(ui, |ui| {
                            ui.set_width(196.0);
                            ui.set_min_height(sidebar_inner_h);
                            ui.vertical(|ui| {
                                ui.horizontal(|ui| {
                                    icons::render_icon(ui, "cpu", 15.0, accent_cyan);
                                    ui.add_space(4.0);
                                    ui.label(RichText::new("Actuators").size(12.5).strong().color(accent_cyan));
                                });
                                ui.add_space(6.0);

                                for (ws, label, icon_name) in actuator_items {
                                    self.render_sidebar_item(ui, *ws, label, icon_name, worker, theme, border_color, text_main, text_muted);
                                }

                                ui.add_space(10.0);
                                ui.separator();
                                ui.add_space(8.0);
                                ui.label(RichText::new("Diagnostics").size(12.0).strong().color(text_muted));
                                ui.add_space(6.0);

                                for (ws, label, icon_name) in diag_items {
                                    self.render_sidebar_item(ui, *ws, label, icon_name, worker, theme, border_color, text_main, text_muted);
                                }
                            });
                        });

                    ui.add_space(10.0);
                    self.render_active_workspace(ui, worker, theme);
                });
            }
        });
    }

    #[allow(clippy::too_many_arguments)]
    fn render_sidebar_item(
        &mut self,
        ui: &mut Ui,
        ws: MotorWorkspace,
        label: &str,
        icon_name: &str,
        worker: &WorkerHandles,
        theme: &ThemeMode,
        border_color: egui::Color32,
        text_main: egui::Color32,
        text_muted: egui::Color32,
    ) {
        let is_active = self.active_workspace == ws;
        let btn_fill = if is_active { theme.primary() } else { theme.base_200() };
        let text_col = if is_active { theme.primary_content() } else { text_main };
        let icon_tint = if is_active { theme.primary_content() } else { text_muted };

        let btn = egui::Button::new(
            RichText::new(format!("  {label}"))
                .size(13.0)
                .strong()
                .color(text_col),
        )
        .fill(btn_fill)
        .stroke(Stroke::new(1.0, if is_active { theme.primary() } else { border_color }))
        .corner_radius(CornerRadius::same(6));

        ui.horizontal(|ui| {
            icons::render_icon(ui, icon_name, 16.0, icon_tint);
            if ui.add_sized([158.0, 34.0], btn).clicked() {
                self.joints.stop_inline_nudge(worker);
                self.active_workspace = ws;
            }
        });
        ui.add_space(4.0);
    }

    fn render_active_workspace(&mut self, ui: &mut Ui, worker: &WorkerHandles, theme: &ThemeMode) {
        let avail_w = ui.available_width();
        let avail_h = ui.available_height();
        Frame::new()
            .fill(theme.base_100())
            .inner_margin(Margin::same(4))
            .show(ui, |ui| {
                ui.set_min_width((avail_w - 8.0).max(200.0));
                ui.set_min_height((avail_h - 8.0).max(200.0));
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
                    MotorWorkspace::Drive => {
                        self.render_drive_cockpit(ui, worker, theme);
                    }
                    MotorWorkspace::Oscilloscope => {
                        col2_oscilloscope::render_oscilloscope(&mut self.oscilloscope, ui, worker, theme);
                    }
                    MotorWorkspace::LoopTuning => {
                        col1_diagram::render_cascaded_diagram(&mut self.diagram, ui, worker, theme);
                    }
                    MotorWorkspace::VectorScope => {
                        col3_vector_scope::render_vector_scopes(&mut self.vector_scope, ui, theme);
                    }
                    MotorWorkspace::ControlTable => {
                        col3_hex_inspector::render_hex_inspector(&mut self.hex_inspector, ui, worker, theme);
                    }
                    MotorWorkspace::BusSniffer => {
                        traffic_sniffer::render_traffic_sniffer(&mut self.sniffer, ui, theme);
                    }
                }
            });
    }

    fn render_drive_cockpit(&mut self, ui: &mut Ui, worker: &WorkerHandles, theme: &ThemeMode) {
        let bg_card = theme.base_200();
        let border_color = theme.base_300();
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let accent_cyan = theme.accent_barefoc();

        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    icons::render_icon(ui, "play", 20.0, theme.primary());
                    ui.add_space(4.0);
                    ui.label(RichText::new("Drive Actuators").size(19.0).strong().color(text_main));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let edit_btn = egui::Button::new(
                            RichText::new("Edit Joints & Kinematics").size(12.0).color(text_main),
                        )
                        .fill(theme.base_200())
                        .stroke(Stroke::new(1.0, border_color))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([168.0, 30.0], edit_btn).clicked() {
                            self.active_workspace = MotorWorkspace::JointSetup;
                        }
                    });
                });
                ui.add_space(2.0);
                ui.label(
                    RichText::new("Select any configured 1-DOF or 2-DOF joint below to drive velocity, target angle, coupled Pitch/Roll, or open-loop test spin.")
                        .size(12.5)
                        .color(text_muted),
                );
                ui.add_space(10.0);

                // Active Joint Selector Strip
                Frame::new()
                    .fill(bg_card)
                    .stroke(Stroke::new(1.0, border_color))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::symmetric(12, 8))
                    .show(ui, |ui| {
                        ui.set_min_width(ui.available_width());
                        ui.horizontal_wrapped(|ui| {
                            ui.label(RichText::new("Active Joint").size(12.5).strong().color(text_muted));
                            ui.add_space(4.0);
                            for idx in 0..self.joints.joints.len() {
                                let j = &self.joints.joints[idx];
                                let active = self.joints.selected_joint == idx;
                                let tag = if j.dof == JointDof::TwoDof { "2-DOF" } else { "1-DOF" };
                                let btn = egui::Button::new(
                                    RichText::new(format!("J{idx}: {} ({tag})", j.name))
                                        .size(12.0)
                                        .strong()
                                        .color(if active { theme.primary_content() } else { text_main }),
                                )
                                .fill(if active { theme.primary() } else { theme.base_100() })
                                .stroke(Stroke::new(1.0, if active { theme.primary() } else { border_color }))
                                .corner_radius(CornerRadius::same(6));
                                if ui.add_sized([160.0, 32.0], btn).clicked() {
                                    self.joints.selected_joint = idx;
                                }
                            }
                        });
                    });

                ui.add_space(10.0);

                if !self.calibration.any_motor_calibrated() {
                    Frame::new()
                        .fill(bg_card)
                        .stroke(Stroke::new(1.0, theme.warning()))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::symmetric(12, 8))
                        .show(ui, |ui| {
                            ui.horizontal_wrapped(|ui| {
                                icons::render_icon(ui, "danger-circle", 16.0, theme.warning());
                                ui.label(
                                    RichText::new("Note: motor alignment has not been run yet. For physical hardware, complete 3. Board Setup first or use Open-Loop mode safely.")
                                        .size(12.0)
                                        .color(text_muted),
                                );
                            });
                        });
                    ui.add_space(10.0);
                }

                let active_joint = self.joints.active_joint().clone();
                let avail_w = ui.available_width().max(280.0);
                let two_col = avail_w >= 680.0;

                if active_joint.dof == JointDof::TwoDof {
                    if two_col {
                        let left_w = 290.0f32.min(avail_w * 0.42);
                        let right_w = (avail_w - left_w - 12.0).max(260.0);
                        ui.horizontal_top(|ui| {
                            ui.allocate_ui(Vec2::new(left_w, 0.0), |ui| {
                                self.render_2dof_joystick_card(&active_joint, ui, worker, theme, bg_card, border_color, text_main, text_muted, accent_cyan);
                            });
                            ui.add_space(12.0);
                            ui.allocate_ui(Vec2::new(right_w, 0.0), |ui| {
                                self.render_2dof_controls_card(&active_joint, ui, worker, theme, bg_card, border_color, text_main, text_muted, accent_cyan);
                            });
                        });
                    } else {
                        self.render_2dof_joystick_card(&active_joint, ui, worker, theme, bg_card, border_color, text_main, text_muted, accent_cyan);
                        ui.add_space(10.0);
                        self.render_2dof_controls_card(&active_joint, ui, worker, theme, bg_card, border_color, text_main, text_muted, accent_cyan);
                    }
                } else if two_col {
                    let left_w = 270.0f32.min(avail_w * 0.38);
                    let right_w = (avail_w - left_w - 12.0).max(260.0);
                    ui.horizontal_top(|ui| {
                        ui.allocate_ui(Vec2::new(left_w, 0.0), |ui| {
                            self.render_drive_dial_card(&active_joint, ui, theme, bg_card, border_color, text_main, text_muted, accent_cyan);
                        });
                        ui.add_space(12.0);
                        ui.allocate_ui(Vec2::new(right_w, 0.0), |ui| {
                            self.render_drive_controls_card(&active_joint, ui, worker, theme, bg_card, border_color, text_main, text_muted);
                        });
                    });
                } else {
                    self.render_drive_dial_card(&active_joint, ui, theme, bg_card, border_color, text_main, text_muted, accent_cyan);
                    ui.add_space(10.0);
                    self.render_drive_controls_card(&active_joint, ui, worker, theme, bg_card, border_color, text_main, text_muted);
                }
            });
    }

    #[allow(clippy::too_many_arguments)]
    fn render_2dof_joystick_card(
        &mut self,
        joint: &JointConfig,
        ui: &mut Ui,
        worker: &WorkerHandles,
        theme: &ThemeMode,
        bg_card: egui::Color32,
        border_color: egui::Color32,
        text_main: egui::Color32,
        text_muted: egui::Color32,
        accent_cyan: egui::Color32,
    ) {
        let (meas_pitch, meas_roll) = joint.forward_kinematics(&self.motor_positions);
        let max_deg = joint.soft_limit_max_deg.max(30.0);

        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(16))
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                ui.vertical_centered(|ui| {
                    ui.label(
                        RichText::new(format!("{} · 2-DOF Pad", joint.name))
                            .size(13.5)
                            .strong()
                            .color(text_main),
                    );
                    ui.label(
                        RichText::new("Drag inside circle to command Pitch & Roll")
                            .size(11.0)
                            .color(text_muted),
                    );
                    ui.add_space(8.0);

                    let (rect, resp) = ui.allocate_exact_size(Vec2::splat(176.0), egui::Sense::click_and_drag());
                    let center = rect.center();
                    let radius = 78.0;

                    if resp.dragged() || resp.clicked() {
                        if let Some(pointer) = resp.interact_pointer_pos() {
                            let dx = ((pointer.x - center.x) / radius).clamp(-1.0, 1.0);
                            let dy = (-(pointer.y - center.y) / radius).clamp(-1.0, 1.0);
                            self.drive_roll_deg = joints::clamp_joint_deg(dx * max_deg, joint);
                            self.drive_pitch_deg = joints::clamp_joint_deg(dy * max_deg, joint);
                            self.send_2dof_joint_target(joint, worker);
                        }
                    }

                    let painter = ui.painter();
                    painter.circle_filled(center, radius, theme.base_100());
                    painter.circle_stroke(center, radius, Stroke::new(1.5, border_color));
                    painter.circle_stroke(center, radius * 0.5, Stroke::new(1.0, border_color));
                    painter.line_segment(
                        [Pos2::new(center.x - radius, center.y), Pos2::new(center.x + radius, center.y)],
                        Stroke::new(1.0, border_color),
                    );
                    painter.line_segment(
                        [Pos2::new(center.x, center.y - radius), Pos2::new(center.x, center.y + radius)],
                        Stroke::new(1.0, border_color),
                    );

                    // Target marker
                    let tx = (self.drive_roll_deg / max_deg).clamp(-1.0, 1.0);
                    let ty = -(self.drive_pitch_deg / max_deg).clamp(-1.0, 1.0);
                    let target_pt = Pos2::new(center.x + tx * (radius - 6.0), center.y + ty * (radius - 6.0));
                    painter.circle_stroke(target_pt, 7.0, Stroke::new(1.8, theme.warning()));

                    // Live measured marker
                    let mx = (meas_roll.to_degrees() / max_deg).clamp(-1.0, 1.0);
                    let my = -(meas_pitch.to_degrees() / max_deg).clamp(-1.0, 1.0);
                    let meas_pt = Pos2::new(center.x + mx * (radius - 6.0), center.y + my * (radius - 6.0));
                    painter.line_segment([center, meas_pt], Stroke::new(2.2, accent_cyan));
                    painter.circle_filled(meas_pt, 5.5, accent_cyan);

                    ui.add_space(10.0);
                    ui.label(
                        RichText::new(format!(
                            "Pitch {:+.1}°  ·  Roll {:+.1}°",
                            meas_pitch.to_degrees(),
                            meas_roll.to_degrees()
                        ))
                        .monospace()
                        .size(13.5)
                        .strong()
                        .color(accent_cyan),
                    );
                    ui.label(
                        RichText::new(format!(
                            "M{}: {:+.1}°  ·  M{}: {:+.1}°",
                            joint.motor_a,
                            self.motor_positions[joint.motor_a.min(3)].to_degrees(),
                            joint.motor_b,
                            self.motor_positions[joint.motor_b.min(3)].to_degrees()
                        ))
                        .monospace()
                        .size(11.5)
                        .color(text_muted),
                    );
                });
            });
    }

    #[allow(clippy::too_many_arguments)]
    fn render_2dof_controls_card(
        &mut self,
        joint: &JointConfig,
        ui: &mut Ui,
        worker: &WorkerHandles,
        theme: &ThemeMode,
        bg_card: egui::Color32,
        border_color: egui::Color32,
        text_main: egui::Color32,
        text_muted: egui::Color32,
        accent_cyan: egui::Color32,
    ) {
        let min_d = joint.soft_limit_min_deg.min(-10.0);
        let max_d = joint.soft_limit_max_deg.max(10.0);

        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(16))
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                ui.label(
                    RichText::new(format!(
                        "Coupled Control · {} (Ratio {:.1}:1)",
                        joint.preset.label(),
                        joint.gear_ratio
                    ))
                    .size(13.5)
                    .strong()
                    .color(text_main),
                );
                ui.add_space(10.0);

                let mut changed = false;
                ui.label(RichText::new("Target Pitch (deg)").size(12.5).color(text_muted));
                if ui
                    .add(egui::Slider::new(&mut self.drive_pitch_deg, min_d..=max_d).suffix(" deg"))
                    .changed()
                {
                    changed = true;
                }
                ui.add_space(8.0);
                ui.label(RichText::new("Target Roll (deg)").size(12.5).color(text_muted));
                if ui
                    .add(egui::Slider::new(&mut self.drive_roll_deg, min_d..=max_d).suffix(" deg"))
                    .changed()
                {
                    changed = true;
                }

                if changed {
                    self.send_2dof_joint_target(joint, worker);
                }

                ui.add_space(10.0);
                ui.horizontal_wrapped(|ui| {
                    for (lbl, p, r) in [
                        ("Center (0, 0)", 0.0f32, 0.0f32),
                        ("Pitch +30°", 30.0, 0.0),
                        ("Roll +30°", 0.0, 30.0),
                        ("Diagonal", 25.0, -25.0),
                    ] {
                        let btn = egui::Button::new(RichText::new(lbl).size(12.0).color(text_main))
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, border_color))
                            .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([96.0, 32.0], btn).clicked() {
                            self.drive_pitch_deg = joints::clamp_joint_deg(p, joint);
                            self.drive_roll_deg = joints::clamp_joint_deg(r, joint);
                            self.send_2dof_joint_target(joint, worker);
                        }
                    }
                });

                ui.add_space(10.0);
                let resolved = joint.inverse_kinematics(
                    self.drive_pitch_deg.to_radians(),
                    self.drive_roll_deg.to_radians(),
                );
                if resolved.len() == 2 {
                    ui.label(
                        RichText::new(format!(
                            "Resolved Motor Targets:  M{} = {:+.1}°   ·   M{} = {:+.1}°",
                            resolved[0].0,
                            resolved[0].1.to_degrees(),
                            resolved[1].0,
                            resolved[1].1.to_degrees()
                        ))
                        .monospace()
                        .size(11.5)
                        .color(accent_cyan),
                    );
                }

                ui.add_space(12.0);
                ui.separator();
                ui.add_space(10.0);
                self.render_diagnostic_shortcuts(ui, theme, border_color, text_muted);
            });
    }

    fn send_2dof_joint_target(&mut self, joint: &JointConfig, worker: &WorkerHandles) {
        if !self.is_armed {
            self.is_armed = true;
            worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: true });
        }
        let resolved = joint.inverse_kinematics(
            self.drive_pitch_deg.to_radians(),
            self.drive_roll_deg.to_radians(),
        );
        let motor_slots: Vec<usize> = resolved.iter().map(|(m, _)| *m).collect();
        let targets_rad: Vec<f32> = resolved.iter().map(|(_, t)| *t).collect();
        worker.send(WorkerCommand::DriveJointTarget {
            node_id: 1,
            joint_index: self.joints.selected_joint,
            motor_slots,
            targets_rad,
            velocity_mode: false,
        });
    }

    #[allow(clippy::too_many_arguments)]
    fn render_drive_dial_card(
        &self,
        joint: &JointConfig,
        ui: &mut Ui,
        theme: &ThemeMode,
        bg_card: egui::Color32,
        border_color: egui::Color32,
        text_main: egui::Color32,
        text_muted: egui::Color32,
        accent_cyan: egui::Color32,
    ) {
        let (joint_angle, _) = joint.forward_kinematics(&self.motor_positions);
        let motor_vel = self.motor_velocities[joint.motor_a.min(3)];
        let joint_vel = motor_vel / joint.gear_ratio.max(0.05);

        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(16))
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                ui.vertical_centered(|ui| {
                    ui.label(
                        RichText::new(format!("{} · Output Position", joint.name))
                            .size(13.5)
                            .strong()
                            .color(text_main),
                    );
                    ui.add_space(8.0);

                    let (rect, _) = ui.allocate_exact_size(Vec2::splat(144.0), egui::Sense::hover());
                    let painter = ui.painter();
                    let center = rect.center();
                    let radius = 64.0;
                    painter.circle_filled(center, radius, theme.base_100());
                    painter.circle_stroke(center, radius, Stroke::new(1.5, border_color));
                    painter.circle_stroke(center, radius * 0.5, Stroke::new(1.0, border_color));

                    for i in 0..12 {
                        let a = (i as f32) * (PI / 6.0);
                        let inner = if i % 3 == 0 { radius - 9.0 } else { radius - 5.0 };
                        let p0 = Pos2::new(center.x + inner * a.cos(), center.y + inner * a.sin());
                        let p1 = Pos2::new(center.x + radius * a.cos(), center.y + radius * a.sin());
                        painter.line_segment([p0, p1], Stroke::new(1.0, border_color));
                    }

                    if self.drive_mode == DriveMode::Position {
                        let t = self.drive_target_pos;
                        let target_tip = Pos2::new(center.x + (radius - 6.0) * t.cos(), center.y + (radius - 6.0) * t.sin());
                        painter.line_segment([center, target_tip], Stroke::new(1.5, theme.warning()));
                        painter.circle_filled(target_tip, 4.0, theme.warning());
                    }

                    let tip = Pos2::new(center.x + (radius - 8.0) * joint_angle.cos(), center.y + (radius - 8.0) * joint_angle.sin());
                    painter.line_segment([center, tip], Stroke::new(3.0, accent_cyan));
                    painter.circle_filled(tip, 4.5, accent_cyan);
                    painter.circle_filled(center, 4.0, text_main);

                    ui.add_space(10.0);
                    let deg = joint_angle.to_degrees().rem_euclid(360.0);
                    let rpm = (joint_vel * 60.0) / (2.0 * PI);
                    ui.label(
                        RichText::new(format!("{deg:5.1} deg"))
                            .monospace()
                            .size(18.0)
                            .strong()
                            .color(accent_cyan),
                    );
                    ui.label(
                        RichText::new(format!(
                            "{rpm:+.0} RPM  ·  Ratio {:.1}:1  ·  M{}",
                            joint.gear_ratio, joint.motor_a
                        ))
                        .monospace()
                        .size(11.5)
                        .color(text_muted),
                    );
                });
            });
    }

    #[allow(clippy::too_many_arguments)]
    fn render_drive_controls_card(
        &mut self,
        joint: &JointConfig,
        ui: &mut Ui,
        worker: &WorkerHandles,
        theme: &ThemeMode,
        bg_card: egui::Color32,
        border_color: egui::Color32,
        text_main: egui::Color32,
        text_muted: egui::Color32,
    ) {
        let motor_slot = joint.motor_a.min(3);
        let ratio = joint.gear_ratio.max(0.05);

        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(16))
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());

                // Mode Switch (Velocity / Position / Open-Loop)
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new("Control Mode").size(13.0).strong().color(text_main));
                    ui.add_space(4.0);
                    for (mode, label) in [
                        (DriveMode::Velocity, "Velocity"),
                        (DriveMode::Position, "Position"),
                        (DriveMode::OpenLoop, "Open-Loop"),
                    ] {
                        let active = self.drive_mode == mode;
                        let btn = egui::Button::new(
                            RichText::new(label)
                                .size(12.5)
                                .strong()
                                .color(if active { theme.primary_content() } else { text_main }),
                        )
                        .fill(if active { theme.primary() } else { theme.base_100() })
                        .stroke(Stroke::new(1.0, if active { theme.primary() } else { border_color }))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([96.0, 32.0], btn).clicked() {
                            self.drive_mode = mode;
                            self.drive_open_loop_active = false;
                            match mode {
                                DriveMode::Position => {
                                    let (cur_joint, _) = joint.forward_kinematics(&self.motor_positions);
                                    self.drive_target_pos = cur_joint;
                                    if self.is_armed {
                                        let targets = joint.inverse_kinematics(self.drive_target_pos, 0.0);
                                        worker.send(WorkerCommand::DriveJointTarget {
                                            node_id: 1,
                                            joint_index: self.joints.selected_joint,
                                            motor_slots: vec![motor_slot],
                                            targets_rad: vec![targets[0].1],
                                            velocity_mode: false,
                                        });
                                    }
                                }
                                DriveMode::Velocity | DriveMode::OpenLoop => {
                                    self.drive_target_vel = 0.0;
                                    worker.send(WorkerCommand::DriveOpenLoop {
                                        node_id: 1,
                                        motor_slot,
                                        voltage: 0.0,
                                        velocity_rad_s: 0.0,
                                    });
                                }
                            }
                        }
                    }
                });

                if !self.is_armed {
                    ui.add_space(10.0);
                    ui.horizontal_wrapped(|ui| {
                        ui.label(
                            RichText::new("Motor is currently DISARMED (coasting).")
                                .size(12.5)
                                .color(theme.warning()),
                        );
                        let arm_btn = egui::Button::new(
                            RichText::new("Arm Motor").size(12.5).strong().color(theme.primary_content()),
                        )
                        .fill(theme.primary())
                        .stroke(Stroke::new(1.0, theme.primary()))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([104.0, 30.0], arm_btn).clicked() {
                            self.is_armed = true;
                            worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: true });
                        }
                    });
                }

                ui.add_space(12.0);
                ui.separator();
                ui.add_space(12.0);

                match self.drive_mode {
                    DriveMode::Velocity => {
                        ui.label(RichText::new("Target Joint Velocity (rad/s)").size(13.0).strong().color(text_main));
                        ui.add_space(6.0);
                        if ui
                            .add(egui::Slider::new(&mut self.drive_target_vel, -60.0..=60.0).suffix(" rad/s"))
                            .changed()
                        {
                            if !self.is_armed && self.drive_target_vel.abs() > 0.01 {
                                self.is_armed = true;
                                worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: true });
                            }
                            worker.send(WorkerCommand::DriveJointTarget {
                                node_id: 1,
                                joint_index: self.joints.selected_joint,
                                motor_slots: vec![motor_slot],
                                targets_rad: vec![self.drive_target_vel * ratio],
                                velocity_mode: true,
                            });
                        }

                        ui.add_space(10.0);
                        ui.horizontal_wrapped(|ui| {
                            for (label, vel) in [
                                ("-30", -30.0f32),
                                ("-10", -10.0f32),
                                ("Stop (0)", 0.0f32),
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
                                .stroke(Stroke::new(1.0, if is_stop { theme.error() } else { border_color }))
                                .corner_radius(CornerRadius::same(6));
                                if ui.add_sized([74.0, 34.0], btn).clicked() {
                                    self.drive_target_vel = vel;
                                    if !is_stop && !self.is_armed {
                                        self.is_armed = true;
                                        worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: true });
                                    }
                                    worker.send(WorkerCommand::DriveJointTarget {
                                        node_id: 1,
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
                        ui.label(RichText::new("Target Joint Angle (rad)").size(13.0).strong().color(text_main));
                        ui.add_space(6.0);
                        if ui
                            .add(egui::Slider::new(&mut self.drive_target_pos, min_rad..=max_rad).suffix(" rad"))
                            .changed()
                        {
                            if !self.is_armed {
                                self.is_armed = true;
                                worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: true });
                            }
                            let targets = joint.inverse_kinematics(self.drive_target_pos, 0.0);
                            worker.send(WorkerCommand::DriveJointTarget {
                                node_id: 1,
                                joint_index: self.joints.selected_joint,
                                motor_slots: vec![motor_slot],
                                targets_rad: vec![targets[0].1],
                                velocity_mode: false,
                            });
                        }

                        ui.add_space(10.0);
                        ui.horizontal_wrapped(|ui| {
                            for (label, delta_opt) in [
                                ("-90 deg", Some(-PI / 2.0)),
                                ("-45 deg", Some(-PI / 4.0)),
                                ("Home 0 deg", None),
                                ("+45 deg", Some(PI / 4.0)),
                                ("+90 deg", Some(PI / 2.0)),
                            ] {
                                let btn = egui::Button::new(RichText::new(label).size(12.5).color(text_main))
                                    .fill(theme.base_100())
                                    .stroke(Stroke::new(1.0, border_color))
                                    .corner_radius(CornerRadius::same(6));
                                if ui.add_sized([82.0, 34.0], btn).clicked() {
                                    self.drive_target_pos = match delta_opt {
                                        Some(d) => (self.drive_target_pos + d).clamp(min_rad, max_rad),
                                        None => 0.0,
                                    };
                                    if !self.is_armed {
                                        self.is_armed = true;
                                        worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: true });
                                    }
                                    let targets = joint.inverse_kinematics(self.drive_target_pos, 0.0);
                                    worker.send(WorkerCommand::DriveJointTarget {
                                        node_id: 1,
                                        joint_index: self.joints.selected_joint,
                                        motor_slots: vec![motor_slot],
                                        targets_rad: vec![targets[0].1],
                                        velocity_mode: false,
                                    });
                                }
                            }
                        });
                        ui.add_space(6.0);
                        let (cur_joint, _) = joint.forward_kinematics(&self.motor_positions);
                        let err = self.drive_target_pos - cur_joint;
                        ui.label(
                            RichText::new(format!(
                                "Goal: {:.1} deg  ·  Tracking Error: {:+.2} deg",
                                self.drive_target_pos.to_degrees(),
                                err.to_degrees()
                            ))
                            .monospace()
                            .size(11.5)
                            .color(text_muted),
                        );
                    }
                    DriveMode::OpenLoop => {
                        ui.label(
                            RichText::new(format!("Open-Loop Drive (Motor {motor_slot})"))
                                .size(13.0)
                                .strong()
                                .color(text_main),
                        );
                        ui.label(
                            RichText::new("Spins without encoder feedback—useful for verifying mechanical travel or sensor response.")
                                .size(11.5)
                                .color(text_muted),
                        );
                        ui.add_space(8.0);
                        ui.horizontal_wrapped(|ui| {
                            ui.label(RichText::new("Voltage").size(12.0).color(text_muted));
                            ui.add(
                                egui::Slider::new(&mut self.drive_open_loop_v, 0.5..=6.0)
                                    .step_by(0.1)
                                    .suffix(" V"),
                            );
                            ui.add_space(8.0);
                            ui.label(RichText::new("Speed").size(12.0).color(text_muted));
                            ui.add(
                                egui::Slider::new(&mut self.drive_open_loop_vel, 0.5..=15.0)
                                    .step_by(0.5)
                                    .suffix(" rad/s"),
                            );
                        });
                        ui.add_space(10.0);
                        let mut held_dir: i8 = 0;
                        ui.horizontal_wrapped(|ui| {
                            let ccw = egui::Button::new(RichText::new("Hold CCW").size(12.5).strong().color(text_main))
                                .fill(theme.base_100())
                                .stroke(Stroke::new(1.0, border_color))
                                .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([110.0, 36.0], ccw).is_pointer_button_down_on() {
                                held_dir = -1;
                            }
                            let stop = egui::Button::new(RichText::new("STOP").size(12.5).strong().color(theme.error()))
                                .fill(theme.base_100())
                                .stroke(Stroke::new(1.0, theme.error()))
                                .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([76.0, 36.0], stop).clicked() {
                                held_dir = 0;
                                self.drive_open_loop_active = false;
                                worker.send(WorkerCommand::DriveOpenLoop {
                                    node_id: 1,
                                    motor_slot,
                                    voltage: 0.0,
                                    velocity_rad_s: 0.0,
                                });
                            }
                            let cw = egui::Button::new(RichText::new("Hold CW").size(12.5).strong().color(text_main))
                                .fill(theme.base_100())
                                .stroke(Stroke::new(1.0, border_color))
                                .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([110.0, 36.0], cw).is_pointer_button_down_on() {
                                held_dir = 1;
                            }
                        });
                        if held_dir != 0 {
                            self.drive_open_loop_active = true;
                            worker.send(WorkerCommand::DriveOpenLoop {
                                node_id: 1,
                                motor_slot,
                                voltage: self.drive_open_loop_v,
                                velocity_rad_s: self.drive_open_loop_vel * (held_dir as f32),
                            });
                        } else if self.drive_open_loop_active {
                            self.drive_open_loop_active = false;
                            worker.send(WorkerCommand::DriveOpenLoop {
                                node_id: 1,
                                motor_slot,
                                voltage: 0.0,
                                velocity_rad_s: 0.0,
                            });
                        }
                    }
                }

                ui.add_space(14.0);
                ui.separator();
                ui.add_space(10.0);
                self.render_diagnostic_shortcuts(ui, theme, border_color, text_muted);
            });
    }

    fn render_diagnostic_shortcuts(
        &mut self,
        ui: &mut Ui,
        theme: &ThemeMode,
        border_color: egui::Color32,
        text_muted: egui::Color32,
    ) {
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Inspect & tune:").size(12.0).color(text_muted));
            if ui
                .add(
                    egui::Button::new(RichText::new("Open Oscilloscope").size(12.0).color(theme.info()))
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, border_color))
                        .corner_radius(CornerRadius::same(6)),
                )
                .clicked()
            {
                self.active_workspace = MotorWorkspace::Oscilloscope;
            }
            if ui
                .add(
                    egui::Button::new(RichText::new("Open Loop Tuning").size(12.0).color(theme.info()))
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, border_color))
                        .corner_radius(CornerRadius::same(6)),
                )
                .clicked()
            {
                self.active_workspace = MotorWorkspace::LoopTuning;
            }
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
