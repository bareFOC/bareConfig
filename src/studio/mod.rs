//! Stage 3 (Board Setup) & Stage 4 (Joints & Drive Studio).
//!
//! Overhauled full-width architecture:
//! - Crisp 40px single-row live telemetry & E-STOP ribbon (zero wrapping collisions)
//! - Stage 4 horizontal workspace bar: Primary (`Joints & Kinematics`, `Drive Cockpit`) on left,
//!   Diagnostics (`Oscilloscope`, `PID Tuning`, `Vector`, `Registers`, `Sniffer`) on right
//! - Full-width 2-pane Drive Cockpit with 220px live rotary dial / draggable 2-DOF Pitch-Roll pad

pub mod calibration;
pub mod col1_diagram;
pub mod col2_oscilloscope;
pub mod col3_hex_inspector;
pub mod col3_vector_scope;
pub mod joints;
pub mod traffic_sniffer;

use std::f32::consts::PI;

use egui::{Align, CornerRadius, Frame, Layout, Margin, Pos2, Rect, RichText, Stroke, Ui, UiBuilder, Vec2};

use crate::bsp::schema::BarefocBoardConfig;
use crate::engine::worker::{DiscoveredNode, SnifferPacket, TelemetryData, WorkerCommand, WorkerHandles};
use crate::theme::ThemeMode;

pub use calibration::{CalibrationAction, CalibrationState};
pub use col1_diagram::CascadedDiagramState;
pub use col2_oscilloscope::OscilloscopeState;
pub use col3_hex_inspector::HexInspectorState;
pub use col3_vector_scope::VectorScopeState;
pub use joints::{JointConfig, JointDof, JointSetupAction, JointSetupState};
pub use traffic_sniffer::SnifferState;

/// Sub-workspaces inside Stage 4 (`4. Joints & Drive`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorWorkspace {
    JointSetup,
    Drive,
    Oscilloscope,
    LoopTuning,
    VectorScope,
    ControlTable,
    BusSniffer,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriveMode {
    Velocity,
    Position,
    OpenLoop,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TwoDofDriveTab {
    CoupledPose,
    OpenLoopNudge,
}

pub struct StudioState {
    pub active_workspace: MotorWorkspace,
    pub diagram: CascadedDiagramState,
    pub oscilloscope: OscilloscopeState,
    pub vector_scope: VectorScopeState,
    pub hex_inspector: HexInspectorState,
    pub calibration: CalibrationState,
    pub joints: JointSetupState,
    pub sniffer: SnifferState,

    // Live telemetry ribbon
    pub is_armed: bool,
    pub hero_angle_rad: f32,
    pub hero_velocity_rad_s: f32,
    pub hero_iq: f32,
    pub hero_id: f32,
    pub hero_bus_voltage: f32,
    pub hero_temp_c: f32,
    pub motor_positions: [f32; 4],
    pub motor_velocities: [f32; 4],

    // Drive Cockpit state
    pub drive_mode: DriveMode,
    pub two_dof_tab: TwoDofDriveTab,
    pub drive_target_vel: f32,
    pub drive_target_pos: f32,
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
            active_workspace: MotorWorkspace::JointSetup,
            diagram: CascadedDiagramState::default(),
            oscilloscope: OscilloscopeState::default(),
            vector_scope: VectorScopeState::default(),
            hex_inspector: HexInspectorState::default(),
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
            motor_positions: [0.0; 4],
            motor_velocities: [0.0; 4],
            drive_mode: DriveMode::Velocity,
            two_dof_tab: TwoDofDriveTab::CoupledPose,
            drive_target_vel: 0.0,
            drive_target_pos: 0.0,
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
    pub fn update_telemetry(&mut self, data: &TelemetryData) {
        self.hero_angle_rad = data.present_position;
        self.hero_velocity_rad_s = data.present_velocity;
        self.hero_iq = data.foc_iq;
        self.hero_id = data.foc_id;
        self.hero_bus_voltage = data.bus_voltage;
        self.hero_temp_c = data.temp_mosfet;
        self.motor_positions = data.motor_positions;
        self.motor_velocities = data.motor_velocities;
        self.oscilloscope.push_sample(data);
        self.vector_scope.update_from_telemetry(data);
        self.calibration.update_from_telemetry(data);
    }

    pub fn update_node(&mut self, _node: &DiscoveredNode) {}

    pub fn update_sniffer(&mut self, pkt: SnifferPacket) {
        self.sniffer.push_packet(pkt);
    }

    pub fn trigger_emergency_stop(&mut self, worker: &WorkerHandles) {
        self.is_armed = false;
        self.drive_target_vel = 0.0;
        self.drive_open_loop_active = false;
        self.drive_2dof_nudge_motor = None;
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

    fn stop_drive_open_loop(&mut self, worker: &WorkerHandles) {
        if let Some(slot) = self.drive_2dof_nudge_motor.take() {
            worker.send(WorkerCommand::DriveOpenLoop {
                node_id: 1,
                motor_slot: slot,
                voltage: 0.0,
                velocity_rad_s: 0.0,
            });
        }
        if self.drive_open_loop_active {
            self.drive_open_loop_active = false;
            let slot = self.joints.active_joint().motor_a.min(3);
            worker.send(WorkerCommand::DriveOpenLoop {
                node_id: 1,
                motor_slot: slot,
                voltage: 0.0,
                velocity_rad_s: 0.0,
            });
        }
    }

    /// Crisp 40px single-row live telemetry & safety bar (never wraps onto a second row).
    pub fn render_telemetry_ribbon(
        &mut self,
        ui: &mut Ui,
        worker: &WorkerHandles,
        theme: &ThemeMode,
    ) {
        let surface = theme.base_200();
        let border = theme.base_300();
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let accent = theme.accent_barefoc();
        let error_col = theme.error();
        let success_col = theme.success();

        let width = ui.available_width().max(320.0);
        Frame::new()
            .fill(surface)
            .stroke(Stroke::new(1.0, border))
            .corner_radius(CornerRadius::same(7))
            .inner_margin(Margin::symmetric(12, 6))
            .show(ui, |ui| {
                ui.set_min_width((width - 24.0).max(200.0));
                ui.horizontal(|ui| {
                    // Compact live shaft indicator
                    let (dial_rect, _) = ui.allocate_exact_size(Vec2::splat(24.0), egui::Sense::hover());
                    let painter = ui.painter();
                    let c = dial_rect.center();
                    painter.circle_stroke(c, 10.0, Stroke::new(1.4, border));
                    let tip = Pos2::new(
                        c.x + 9.0 * self.hero_angle_rad.cos(),
                        c.y + 9.0 * self.hero_angle_rad.sin(),
                    );
                    painter.line_segment([c, tip], Stroke::new(2.0, accent));

                    let deg = self.hero_angle_rad.to_degrees().rem_euclid(360.0);
                    let rpm = (self.hero_velocity_rad_s * 60.0) / (2.0 * PI);

                    ui.label(
                        RichText::new(format!("{deg:5.1}°"))
                            .monospace()
                            .size(12.5)
                            .strong()
                            .color(text_main),
                    );
                    ui.label(RichText::new("·").size(12.0).color(text_muted));
                    ui.label(
                        RichText::new(format!("{rpm:5.0} RPM"))
                            .monospace()
                            .size(12.0)
                            .color(text_main),
                    );

                    if width >= 720.0 {
                        ui.label(RichText::new("·").size(12.0).color(text_muted));
                        ui.label(
                            RichText::new(format!("Iq {:+.2} A", self.hero_iq))
                                .monospace()
                                .size(12.0)
                                .color(text_main),
                        );
                        ui.label(RichText::new("·").size(12.0).color(text_muted));
                        ui.label(
                            RichText::new(format!("{:.1} V · {:.0}°C", self.hero_bus_voltage, self.hero_temp_c))
                                .monospace()
                                .size(12.0)
                                .color(text_muted),
                        );
                    }

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let estop_btn = egui::Button::new(
                            RichText::new("E-STOP")
                                .size(12.0)
                                .strong()
                                .color(theme.error_content()),
                        )
                        .fill(error_col)
                        .stroke(Stroke::new(1.0, error_col))
                        .corner_radius(CornerRadius::same(5));
                        if ui.add_sized([82.0, 28.0], estop_btn).clicked() {
                            self.trigger_emergency_stop(worker);
                        }

                        let arm_lbl = if self.is_armed { "ARMED" } else { "DISARMED" };
                        let arm_col = if self.is_armed { success_col } else { text_muted };
                        let arm_btn = egui::Button::new(RichText::new(arm_lbl).size(11.5).strong().color(arm_col))
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, if self.is_armed { success_col } else { border }))
                            .corner_radius(CornerRadius::same(5));
                        if ui.add_sized([84.0, 28.0], arm_btn).clicked() {
                            self.is_armed = !self.is_armed;
                            if !self.is_armed {
                                self.drive_target_vel = 0.0;
                                self.stop_drive_open_loop(worker);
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

    /// Renders Stage 3: Board Setup.
    pub fn render_calibrate_stage(
        &mut self,
        ui: &mut Ui,
        worker: &WorkerHandles,
        theme: &ThemeMode,
    ) -> CalibrationAction {
        let mut action = CalibrationAction::None;
        let full_rect = ui.available_rect_before_wrap();
        let ribbon_h = 42.0;
        let gap = 10.0;

        let ribbon_rect = Rect::from_min_size(full_rect.min, Vec2::new(full_rect.width(), ribbon_h));
        let stage_rect = Rect::from_min_size(
            Pos2::new(full_rect.left(), ribbon_rect.bottom() + gap),
            Vec2::new(full_rect.width(), (full_rect.height() - ribbon_h - gap).max(200.0)),
        );
        ui.allocate_rect(full_rect, egui::Sense::hover());

        ui.scope_builder(UiBuilder::new().max_rect(ribbon_rect), |ui| {
            self.render_telemetry_ribbon(ui, worker, theme);
        });
        ui.scope_builder(UiBuilder::new().max_rect(stage_rect), |ui| {
            action = calibration::render_calibration(&mut self.calibration, ui, worker, theme);
        });
        action
    }

    /// Renders Stage 4: Joints & Drive Studio with clean horizontal sub-navigation (no cramped sidebar).
    pub fn render(
        &mut self,
        ui: &mut Ui,
        _available_boards: &[BarefocBoardConfig],
        worker: &WorkerHandles,
        theme: &ThemeMode,
    ) {
        let full_rect = ui.available_rect_before_wrap();
        let ribbon_h = 42.0;
        let subnav_h = 38.0;
        let gap = 10.0;

        let ribbon_rect = Rect::from_min_size(full_rect.min, Vec2::new(full_rect.width(), ribbon_h));
        let subnav_rect = Rect::from_min_size(
            Pos2::new(full_rect.left(), ribbon_rect.bottom() + gap),
            Vec2::new(full_rect.width(), subnav_h),
        );
        let body_top = subnav_rect.bottom() + gap;
        let body_rect = Rect::from_min_size(
            Pos2::new(full_rect.left(), body_top),
            Vec2::new(full_rect.width(), (full_rect.bottom() - body_top).max(200.0)),
        );
        ui.allocate_rect(full_rect, egui::Sense::hover());

        ui.scope_builder(UiBuilder::new().max_rect(ribbon_rect), |ui| {
            self.render_telemetry_ribbon(ui, worker, theme);
        });

        ui.scope_builder(UiBuilder::new().max_rect(subnav_rect), |ui| {
            self.render_stage4_subnav(ui, worker, theme);
        });

        ui.scope_builder(UiBuilder::new().max_rect(body_rect), |ui| {
            self.render_active_workspace(ui, worker, theme);
        });
    }

    fn render_stage4_subnav(&mut self, ui: &mut Ui, worker: &WorkerHandles, theme: &ThemeMode) {
        let surface = theme.base_200();
        let border = theme.base_300();
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let accent = theme.accent_barefoc();

        let primary_tabs: &[(MotorWorkspace, &str)] = &[
            (MotorWorkspace::JointSetup, "Joints & Kinematics"),
            (MotorWorkspace::Drive, "Drive Cockpit"),
        ];
        let diag_tabs: &[(MotorWorkspace, &str)] = &[
            (MotorWorkspace::Oscilloscope, "Scope"),
            (MotorWorkspace::LoopTuning, "PID Tuning"),
            (MotorWorkspace::VectorScope, "Vector"),
            (MotorWorkspace::ControlTable, "Registers"),
            (MotorWorkspace::BusSniffer, "Sniffer"),
        ];

        ui.horizontal(|ui| {
            // Left: Primary Actuator tabs
            for &(ws, label) in primary_tabs {
                let active = self.active_workspace == ws;
                let btn = egui::Button::new(
                    RichText::new(label)
                        .size(13.0)
                        .strong()
                        .color(if active { theme.primary_content() } else { text_main }),
                )
                .fill(if active { theme.primary() } else { surface })
                .stroke(Stroke::new(1.0, if active { theme.primary() } else { border }))
                .corner_radius(CornerRadius::same(6))
                .min_size(Vec2::new(136.0, 34.0));
                if ui.add(btn).clicked() && !active {
                    self.joints.stop_inline_nudge(worker);
                    self.stop_drive_open_loop(worker);
                    self.active_workspace = ws;
                }
            }

            // Right: Compact Diagnostic tabs (order reversed inside right_to_left)
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                for &(ws, label) in diag_tabs.iter().rev() {
                    let active = self.active_workspace == ws;
                    let btn = egui::Button::new(
                        RichText::new(label)
                            .size(12.0)
                            .strong()
                            .color(if active { accent } else { text_muted }),
                    )
                    .fill(if active { surface } else { egui::Color32::TRANSPARENT })
                    .stroke(Stroke::new(
                        1.0,
                        if active { accent } else { egui::Color32::TRANSPARENT },
                    ))
                    .corner_radius(CornerRadius::same(6))
                    .min_size(Vec2::new(66.0, 30.0));
                    if ui.add(btn).clicked() && !active {
                        self.joints.stop_inline_nudge(worker);
                        self.stop_drive_open_loop(worker);
                        self.active_workspace = ws;
                    }
                }
            });
        });
    }

    fn render_active_workspace(&mut self, ui: &mut Ui, worker: &WorkerHandles, theme: &ThemeMode) {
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
    }

    fn render_drive_cockpit(&mut self, ui: &mut Ui, worker: &WorkerHandles, theme: &ThemeMode) {
        let surface = theme.base_200();
        let border = theme.base_300();
        let text_main = theme.base_content();
        let text_muted = theme.text_muted();
        let accent = theme.accent_barefoc();

        let total_rect = ui.available_rect_before_wrap();
        let rail_h = 38.0;
        let gap = 12.0;

        let rail_rect = Rect::from_min_size(total_rect.min, Vec2::new(total_rect.width(), rail_h));
        let body_top = rail_rect.bottom() + gap;
        let body_rect = Rect::from_min_size(
            Pos2::new(total_rect.left(), body_top),
            Vec2::new(total_rect.width(), (total_rect.bottom() - body_top).max(200.0)),
        );
        ui.allocate_rect(total_rect, egui::Sense::hover());

        // Top Joint Switcher Strip
        ui.scope_builder(UiBuilder::new().max_rect(rail_rect), |ui| {
            ui.horizontal(|ui| {
                for idx in 0..self.joints.joints.len() {
                    let j = &self.joints.joints[idx];
                    let active = self.joints.selected_joint == idx;
                    let tag = if j.dof == JointDof::TwoDof { "2-DOF" } else { "1-DOF" };
                    let btn = egui::Button::new(
                        RichText::new(format!("J{idx} · {} ({tag})", j.name))
                            .size(12.5)
                            .strong()
                            .color(if active { theme.primary_content() } else { text_main }),
                    )
                    .fill(if active { theme.primary() } else { surface })
                    .stroke(Stroke::new(1.0, if active { theme.primary() } else { border }))
                    .corner_radius(CornerRadius::same(6))
                    .min_size(Vec2::new(124.0, 34.0));
                    if ui.add(btn).clicked() {
                        self.stop_drive_open_loop(worker);
                        self.joints.selected_joint = idx;
                    }
                }

                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    let edit_btn = egui::Button::new(RichText::new("Edit Kinematics").size(12.0).color(text_main))
                        .fill(surface)
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([124.0, 32.0], edit_btn).clicked() {
                        self.stop_drive_open_loop(worker);
                        self.active_workspace = MotorWorkspace::JointSetup;
                    }
                });
            });
        });

        let active_joint = self.joints.active_joint().clone();
        let two_pane = body_rect.width() >= 760.0;

        if two_pane {
            let col_gap = 14.0;
            let left_w = ((body_rect.width() - col_gap) * 0.42).clamp(290.0, 440.0);
            let right_w = (body_rect.width() - col_gap - left_w).max(300.0);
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
                    .inner_margin(Margin::same(20))
                    .show(ui, |ui| {
                        ui.set_min_size(Vec2::new((left_w - 40.0).max(160.0), (body_rect.height() - 40.0).max(160.0)));
                        if active_joint.dof == JointDof::TwoDof {
                            self.render_2dof_visualizer(&active_joint, ui, worker, theme, border, text_main, text_muted, accent);
                        } else {
                            self.render_1dof_visualizer(&active_joint, ui, theme, border, text_main, text_muted, accent);
                        }
                    });
            });

            ui.scope_builder(UiBuilder::new().max_rect(right_rect), |ui| {
                Frame::new()
                    .fill(surface)
                    .stroke(Stroke::new(1.0, border))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::same(20))
                    .show(ui, |ui| {
                        ui.set_min_size(Vec2::new((right_w - 40.0).max(160.0), (body_rect.height() - 40.0).max(160.0)));
                        egui::ScrollArea::vertical()
                            .id_salt("drive_right_scroll")
                            .auto_shrink([false, false])
                            .show(ui, |ui| {
                                if active_joint.dof == JointDof::TwoDof {
                                    self.render_2dof_command_deck(&active_joint, ui, worker, theme, border, text_main, text_muted, accent);
                                } else {
                                    self.render_1dof_command_deck(&active_joint, ui, worker, theme, border, text_main, text_muted, accent);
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
                        Frame::new()
                            .fill(surface)
                            .stroke(Stroke::new(1.0, border))
                            .corner_radius(CornerRadius::same(8))
                            .inner_margin(Margin::same(16))
                            .show(ui, |ui| {
                                if active_joint.dof == JointDof::TwoDof {
                                    self.render_2dof_visualizer(&active_joint, ui, worker, theme, border, text_main, text_muted, accent);
                                } else {
                                    self.render_1dof_visualizer(&active_joint, ui, theme, border, text_main, text_muted, accent);
                                }
                            });
                        ui.add_space(12.0);
                        Frame::new()
                            .fill(surface)
                            .stroke(Stroke::new(1.0, border))
                            .corner_radius(CornerRadius::same(8))
                            .inner_margin(Margin::same(16))
                            .show(ui, |ui| {
                                if active_joint.dof == JointDof::TwoDof {
                                    self.render_2dof_command_deck(&active_joint, ui, worker, theme, border, text_main, text_muted, accent);
                                } else {
                                    self.render_1dof_command_deck(&active_joint, ui, worker, theme, border, text_main, text_muted, accent);
                                }
                            });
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
        let (joint_pos, _) = joint.forward_kinematics(&self.motor_positions);
        let ratio = joint.gear_ratio.max(0.05);
        let joint_vel = self.motor_velocities[joint.motor_a.min(3)] / ratio;

        ui.vertical_centered(|ui| {
            ui.label(
                RichText::new(format!("{} · {}", joint.name, joint.preset.label()))
                    .size(14.5)
                    .strong()
                    .color(text_main),
            );
            ui.label(
                RichText::new(format!("Motor {} · Ratio {:.1}:1", joint.motor_a, ratio))
                    .monospace()
                    .size(11.5)
                    .color(text_muted),
            );
            ui.add_space(16.0);

            let dial_size = 216.0;
            let (rect, _) = ui.allocate_exact_size(Vec2::splat(dial_size), egui::Sense::hover());
            let painter = ui.painter();
            let c = rect.center();
            let r = 98.0;

            painter.circle_filled(c, r, theme.base_100());
            painter.circle_stroke(c, r, Stroke::new(1.5, border));
            painter.circle_stroke(c, r * 0.65, Stroke::new(1.0, border));

            // 12 radial ticks
            for i in 0..12 {
                let a = (i as f32) * (PI / 6.0);
                let inner = if i % 3 == 0 { r - 11.0 } else { r - 6.0 };
                painter.line_segment(
                    [Pos2::new(c.x + inner * a.cos(), c.y + inner * a.sin()), Pos2::new(c.x + r * a.cos(), c.y + r * a.sin())],
                    Stroke::new(if i % 3 == 0 { 1.6 } else { 1.0 }, border),
                );
            }

            // Soft travel limit ticks
            for lim in [joint.soft_limit_min_deg.to_radians(), joint.soft_limit_max_deg.to_radians()] {
                let p0 = Pos2::new(c.x + (r - 12.0) * lim.cos(), c.y + (r - 12.0) * lim.sin());
                let p1 = Pos2::new(c.x + (r + 3.0) * lim.cos(), c.y + (r + 3.0) * lim.sin());
                painter.line_segment([p0, p1], Stroke::new(2.2, theme.warning()));
            }

            // Target marker when in Position mode
            if self.drive_mode == DriveMode::Position {
                let t_pt = Pos2::new(
                    c.x + (r - 12.0) * self.drive_target_pos.cos(),
                    c.y + (r - 12.0) * self.drive_target_pos.sin(),
                );
                painter.circle_stroke(t_pt, 6.0, Stroke::new(2.0, theme.warning()));
            }

            // Live shaft vector
            let tip = Pos2::new(c.x + (r - 10.0) * joint_pos.cos(), c.y + (r - 10.0) * joint_pos.sin());
            painter.line_segment([c, tip], Stroke::new(3.2, accent));
            painter.circle_filled(c, 5.5, text_main);

            ui.add_space(16.0);
            let deg = joint_pos.to_degrees().rem_euclid(360.0);
            ui.label(
                RichText::new(format!("{deg:5.1}°"))
                    .monospace()
                    .size(26.0)
                    .strong()
                    .color(text_main),
            );
            ui.label(
                RichText::new(format!(
                    "{:+.2} rad/s  ·  Motor {:+.1}°",
                    joint_vel,
                    self.motor_positions[joint.motor_a.min(3)].to_degrees()
                ))
                .monospace()
                .size(12.0)
                .color(accent),
            );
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
            ui.add_space(14.0);

            let pad_size = 216.0;
            let (rect, resp) = ui.allocate_exact_size(Vec2::splat(pad_size), egui::Sense::click_and_drag());
            let c = rect.center();
            let r = 98.0;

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

            // Axis micro-labels
            painter.text(Pos2::new(c.x, c.y - r + 8.0), egui::Align2::CENTER_TOP, "+PITCH", egui::FontId::monospace(9.5), text_muted);
            painter.text(Pos2::new(c.x + r - 8.0, c.y - 4.0), egui::Align2::RIGHT_BOTTOM, "+ROLL", egui::FontId::monospace(9.5), text_muted);

            // Target ring
            let tx = (self.drive_roll_deg / max_deg).clamp(-1.0, 1.0);
            let ty = -(self.drive_pitch_deg / max_deg).clamp(-1.0, 1.0);
            let target_pt = Pos2::new(c.x + tx * (r - 8.0), c.y + ty * (r - 8.0));
            painter.circle_stroke(target_pt, 7.5, Stroke::new(2.0, theme.warning()));

            // Measured vector
            let mx = (meas_roll.to_degrees() / max_deg).clamp(-1.0, 1.0);
            let my = -(meas_pitch.to_degrees() / max_deg).clamp(-1.0, 1.0);
            let meas_pt = Pos2::new(c.x + mx * (r - 8.0), c.y + my * (r - 8.0));
            painter.line_segment([c, meas_pt], Stroke::new(2.6, accent));
            painter.circle_filled(meas_pt, 6.0, accent);

            ui.add_space(14.0);
            ui.label(
                RichText::new(format!(
                    "Pitch {:+.1}°   ·   Roll {:+.1}°",
                    meas_pitch.to_degrees(),
                    meas_roll.to_degrees()
                ))
                .monospace()
                .size(16.0)
                .strong()
                .color(text_main),
            );
            ui.label(
                RichText::new(format!(
                    "M{}: {:+.1}°   ·   M{}: {:+.1}°",
                    joint.motor_a,
                    self.motor_positions[joint.motor_a.min(3)].to_degrees(),
                    joint.motor_b,
                    self.motor_positions[joint.motor_b.min(3)].to_degrees()
                ))
                .monospace()
                .size(12.0)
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
        let motor_slot = joint.motor_a.min(3);
        let ratio = joint.gear_ratio.max(0.05);
        let pane_w = ui.available_width().max(260.0);

        // Mode Switcher Row
        let mode_w = ((pane_w - 16.0) / 3.0).clamp(90.0, 165.0);
        ui.horizontal(|ui| {
            for (mode, label) in [
                (DriveMode::Velocity, "Velocity"),
                (DriveMode::Position, "Position"),
                (DriveMode::OpenLoop, "Open-Loop"),
            ] {
                let active = self.drive_mode == mode;
                let btn = egui::Button::new(
                    RichText::new(label)
                        .size(13.0)
                        .strong()
                        .color(if active { theme.primary_content() } else { text_main }),
                )
                .fill(if active { theme.primary() } else { theme.base_100() })
                .stroke(Stroke::new(1.0, if active { theme.primary() } else { border }))
                .corner_radius(CornerRadius::same(6));
                if ui.add_sized([mode_w, 36.0], btn).clicked() && !active {
                    self.stop_drive_open_loop(worker);
                    self.drive_mode = mode;
                }
            }
        });

        ui.add_space(16.0);
        ui.separator();
        ui.add_space(16.0);

        match self.drive_mode {
            DriveMode::Velocity => {
                ui.label(RichText::new("Target Joint Velocity").size(14.0).strong().color(text_main));
                ui.add_space(8.0);
                ui.spacing_mut().slider_width = (pane_w - 110.0).max(160.0);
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

                ui.add_space(14.0);
                let btn_w = ((pane_w - 32.0) / 5.0).max(58.0);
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
                        if ui.add_sized([btn_w, 36.0], btn).clicked() {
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
                ui.label(RichText::new("Target Joint Position").size(14.0).strong().color(text_main));
                ui.add_space(8.0);
                ui.spacing_mut().slider_width = (pane_w - 110.0).max(160.0);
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

                ui.add_space(14.0);
                let btn_w = ((pane_w - 32.0) / 5.0).max(60.0);
                ui.horizontal(|ui| {
                    for (label, delta_opt) in [
                        ("-90°", Some(-PI / 2.0)),
                        ("-45°", Some(-PI / 4.0)),
                        ("Home 0°", None),
                        ("+45°", Some(PI / 4.0)),
                        ("+90°", Some(PI / 2.0)),
                    ] {
                        let btn = egui::Button::new(RichText::new(label).size(12.5).strong().color(text_main))
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, border))
                            .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([btn_w, 36.0], btn).clicked() {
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

                ui.add_space(10.0);
                let (cur_joint, _) = joint.forward_kinematics(&self.motor_positions);
                let err = self.drive_target_pos - cur_joint;
                ui.label(
                    RichText::new(format!(
                        "Goal {:+.1}°  ·  Tracking Error {:+.2}°",
                        self.drive_target_pos.to_degrees(),
                        err.to_degrees()
                    ))
                    .monospace()
                    .size(12.0)
                    .color(text_muted),
                );
            }
            DriveMode::OpenLoop => {
                ui.label(
                    RichText::new(format!("Open-Loop Test Spin (Motor {motor_slot})"))
                        .size(14.0)
                        .strong()
                        .color(text_main),
                );
                ui.label(
                    RichText::new("Spins directly by voltage without encoder feedback. Release button to stop.")
                        .size(12.0)
                        .color(text_muted),
                );
                ui.add_space(12.0);

                egui::Grid::new("drive_ol_grid")
                    .num_columns(2)
                    .spacing([14.0, 10.0])
                    .show(ui, |ui| {
                        ui.label(RichText::new("Voltage").size(12.5).color(text_muted));
                        ui.horizontal(|ui| {
                            ui.spacing_mut().slider_width = (pane_w - 190.0).max(120.0);
                            ui.add(egui::Slider::new(&mut self.drive_open_loop_v, 0.5..=6.0).step_by(0.1).suffix(" V"));
                        });
                        ui.end_row();
                        ui.label(RichText::new("Speed").size(12.5).color(text_muted));
                        ui.horizontal(|ui| {
                            ui.spacing_mut().slider_width = (pane_w - 190.0).max(120.0);
                            ui.add(egui::Slider::new(&mut self.drive_open_loop_vel, 0.5..=15.0).step_by(0.5).suffix(" rad/s"));
                        });
                        ui.end_row();
                    });

                ui.add_space(14.0);
                let mut held_dir: i8 = 0;
                let stop_w = 88.0;
                let dir_w = ((pane_w - stop_w - 16.0) / 2.0).max(96.0);
                ui.horizontal(|ui| {
                    let ccw = egui::Button::new(RichText::new("Hold CCW").size(13.0).strong().color(text_main))
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([dir_w, 40.0], ccw).is_pointer_button_down_on() {
                        held_dir = -1;
                    }
                    let stop = egui::Button::new(RichText::new("STOP").size(13.0).strong().color(theme.error()))
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, theme.error()))
                        .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([stop_w, 40.0], stop).clicked() {
                        held_dir = 0;
                        self.stop_drive_open_loop(worker);
                    }
                    let cw = egui::Button::new(RichText::new("Hold CW").size(13.0).strong().color(text_main))
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([dir_w, 40.0], cw).is_pointer_button_down_on() {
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
                    self.stop_drive_open_loop(worker);
                }
            }
        }

        ui.add_space(18.0);
        ui.separator();
        ui.add_space(12.0);
        self.render_diagnostic_shortcuts(ui, theme, border, accent, text_muted);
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
        let pane_w = ui.available_width().max(260.0);
        let tab_w = ((pane_w - 8.0) / 2.0).clamp(110.0, 210.0);

        ui.horizontal(|ui| {
            for (tab, label) in [
                (TwoDofDriveTab::CoupledPose, "Coupled Pitch / Roll"),
                (TwoDofDriveTab::OpenLoopNudge, "Open-Loop Motor Nudge"),
            ] {
                let active = self.two_dof_tab == tab;
                let btn = egui::Button::new(
                    RichText::new(label)
                        .size(13.0)
                        .strong()
                        .color(if active { theme.primary_content() } else { text_main }),
                )
                .fill(if active { theme.primary() } else { theme.base_100() })
                .stroke(Stroke::new(1.0, if active { theme.primary() } else { border }))
                .corner_radius(CornerRadius::same(6));
                if ui.add_sized([tab_w, 36.0], btn).clicked() && !active {
                    self.stop_drive_open_loop(worker);
                    self.two_dof_tab = tab;
                }
            }
        });

        ui.add_space(16.0);
        ui.separator();
        ui.add_space(16.0);

        match self.two_dof_tab {
            TwoDofDriveTab::CoupledPose => {
                let min_d = joint.soft_limit_min_deg.min(-10.0);
                let max_d = joint.soft_limit_max_deg.max(10.0);
                let mut changed = false;

                ui.spacing_mut().slider_width = (pane_w - 110.0).max(160.0);
                ui.label(RichText::new("Target Pitch").size(13.0).strong().color(text_main));
                ui.add_space(4.0);
                if ui.add(egui::Slider::new(&mut self.drive_pitch_deg, min_d..=max_d).suffix("°")).changed() {
                    changed = true;
                }

                ui.add_space(12.0);
                ui.label(RichText::new("Target Roll").size(13.0).strong().color(text_main));
                ui.add_space(4.0);
                if ui.add(egui::Slider::new(&mut self.drive_roll_deg, min_d..=max_d).suffix("°")).changed() {
                    changed = true;
                }

                if changed {
                    self.send_2dof_joint_target(joint, worker);
                }

                ui.add_space(14.0);
                let pose_w = ((pane_w - 32.0) / 5.0).max(62.0);
                ui.horizontal(|ui| {
                    for (label, p, r) in [
                        ("Center", 0.0f32, 0.0f32),
                        ("Pitch +30°", 30.0, 0.0),
                        ("Pitch -30°", -30.0, 0.0),
                        ("Roll +30°", 0.0, 30.0),
                        ("Roll -30°", 0.0, -30.0),
                    ] {
                        let btn = egui::Button::new(RichText::new(label).size(11.5).strong().color(text_main))
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, border))
                            .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([pose_w, 34.0], btn).clicked() {
                            self.drive_pitch_deg = joints::clamp_joint_deg(p, joint);
                            self.drive_roll_deg = joints::clamp_joint_deg(r, joint);
                            self.send_2dof_joint_target(joint, worker);
                        }
                    }
                });

                ui.add_space(12.0);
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
                        .size(11.5)
                        .color(accent),
                    );
                }
            }
            TwoDofDriveTab::OpenLoopNudge => {
                ui.label(
                    RichText::new("Independent Open-Loop Motor Nudge")
                        .size(14.0)
                        .strong()
                        .color(text_main),
                );
                ui.label(
                    RichText::new("Hold either motor button to test individual cable/bevel direction without closed-loop coupling.")
                        .size(12.0)
                        .color(text_muted),
                );
                ui.add_space(12.0);

                let mut held: Option<usize> = None;
                let ma = joint.motor_a.min(3);
                let mb = joint.motor_b.min(3);
                let btn_w = ((pane_w - 104.0) / 2.0).max(100.0);
                ui.horizontal(|ui| {
                    let a_active = self.drive_2dof_nudge_motor == Some(ma);
                    let btn_a = egui::Button::new(
                        RichText::new(format!("Hold Nudge M{ma}"))
                            .size(13.0)
                            .strong()
                            .color(if a_active { theme.primary_content() } else { text_main }),
                    )
                    .fill(if a_active { accent } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if a_active { accent } else { border }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([btn_w, 40.0], btn_a).is_pointer_button_down_on() {
                        held = Some(ma);
                    }

                    let b_active = self.drive_2dof_nudge_motor == Some(mb);
                    let btn_b = egui::Button::new(
                        RichText::new(format!("Hold Nudge M{mb}"))
                            .size(13.0)
                            .strong()
                            .color(if b_active { theme.primary_content() } else { text_main }),
                    )
                    .fill(if b_active { accent } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if b_active { accent } else { border }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([btn_w, 40.0], btn_b).is_pointer_button_down_on() {
                        held = Some(mb);
                    }

                    let stop = egui::Button::new(RichText::new("STOP").size(13.0).strong().color(theme.error()))
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, theme.error()))
                        .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([84.0, 40.0], stop).clicked() {
                        held = None;
                        self.stop_drive_open_loop(worker);
                    }
                });

                if let Some(slot) = held {
                    if self.drive_2dof_nudge_motor != Some(slot) {
                        self.stop_drive_open_loop(worker);
                        self.drive_2dof_nudge_motor = Some(slot);
                        worker.send(WorkerCommand::DriveOpenLoop {
                            node_id: 1,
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

        ui.add_space(18.0);
        ui.separator();
        ui.add_space(12.0);
        self.render_diagnostic_shortcuts(ui, theme, border, accent, text_muted);
    }

    fn send_2dof_joint_target(&mut self, joint: &JointConfig, worker: &WorkerHandles) {
        if !self.is_armed {
            self.is_armed = true;
            worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: true });
        }
        let targets = joint.inverse_kinematics(self.drive_pitch_deg.to_radians(), self.drive_roll_deg.to_radians());
        let motor_slots: Vec<usize> = targets.iter().map(|(s, _)| *s).collect();
        let targets_rad: Vec<f32> = targets.iter().map(|(_, v)| *v).collect();
        worker.send(WorkerCommand::DriveJointTarget {
            node_id: 1,
            joint_index: self.joints.selected_joint,
            motor_slots,
            targets_rad,
            velocity_mode: false,
        });
    }

    fn render_diagnostic_shortcuts(
        &mut self,
        ui: &mut Ui,
        theme: &ThemeMode,
        border: egui::Color32,
        accent: egui::Color32,
        text_muted: egui::Color32,
    ) {
        ui.horizontal(|ui| {
            ui.label(RichText::new("Tune & inspect:").size(12.0).color(text_muted));
            let scope_btn = egui::Button::new(RichText::new("Oscilloscope").size(12.0).color(accent))
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(5));
            if ui.add_sized([102.0, 28.0], scope_btn).clicked() {
                self.active_workspace = MotorWorkspace::Oscilloscope;
            }
            let pid_btn = egui::Button::new(RichText::new("PID Tuning").size(12.0).color(accent))
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(5));
            if ui.add_sized([92.0, 28.0], pid_btn).clicked() {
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
