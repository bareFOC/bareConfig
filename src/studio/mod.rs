//! Stage 4: Unified Drive & Tune Workspace + Persistent Telemetry & Safety Ribbon.
//!
//! Beginners land directly on the intuitive `Drive` cockpit (large live rotor dial,
//! Velocity / Position control, quick presets, and persistent Emergency Stop), while
//! diagnostic instruments (`Oscilloscope`, `Loop Tuning`, `Vector Scope`,
//! `Control Table`, `Bus Sniffer`) sit cleanly beside it in one unified sidebar.

pub mod calibration;
pub mod col1_cockpit;
pub mod col1_diagram;
pub mod col2_oscilloscope;
pub mod col3_hex_inspector;
pub mod col3_vector_scope;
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
pub use traffic_sniffer::SnifferState;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DriveMode {
    #[default]
    Velocity,
    Position,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MotorWorkspace {
    #[default]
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

    pub calibration: CalibrationState,
    pub oscilloscope: OscilloscopeState,
    pub diagram: CascadedDiagramState,
    pub vector_scope: VectorScopeState,
    pub hex_inspector: HexInspectorState,
    pub sniffer: SnifferState,
    pub cockpit: CockpitState,

    // Live Telemetry Ribbon values
    pub hero_angle_rad: f32,
    pub hero_velocity_rad_s: f32,
    pub hero_iq: f32,
    pub hero_id: f32,
    pub hero_bus_voltage: f32,
    pub hero_temp_c: f32,
    pub is_armed: bool,
}

impl Default for StudioState {
    fn default() -> Self {
        Self {
            active_workspace: MotorWorkspace::Drive,
            drive_mode: DriveMode::Velocity,
            drive_target_vel: 0.0,
            drive_target_pos: 0.0,

            calibration: CalibrationState::default(),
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

        self.calibration.sensor_angle_rad = data.present_position;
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

    /// Immediately zeroes target velocity, cancels jog, and disarms torque.
    pub fn trigger_emergency_stop(&mut self, worker: &WorkerHandles) {
        self.is_armed = false;
        self.calibration.jog_active = 0;
        self.drive_target_vel = 0.0;
        worker.send(WorkerCommand::SetGoalVelocity {
            node_id: 1,
            velocity: 0.0,
        });
        worker.send(WorkerCommand::SetTorqueEnable {
            node_id: 1,
            enable: false,
        });
    }

    /// Renders the persistent Safety & Telemetry Ribbon shared across Stage 3 (Calibrate) and Stage 4 (Drive & Tune).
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
                        // Emergency Stop Button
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

                        // Arm/Disarm Toggle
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
                                self.calibration.jog_active = 0;
                                self.drive_target_vel = 0.0;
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

    /// Renders Stage 3: Calibrate (with persistent telemetry & safety ribbon).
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

    /// Renders Stage 4: Unified Drive & Tune workspace.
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

            let workspaces: &[(MotorWorkspace, &str, &str)] = &[
                (MotorWorkspace::Drive, "Drive", "play"),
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
                            for (ws, label, icon_name) in workspaces {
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
                                    icons::render_icon(ui, "cpu", 16.0, accent_cyan);
                                    ui.add_space(4.0);
                                    ui.label(RichText::new("Drive & Diagnostics").size(13.0).strong().color(accent_cyan));
                                });
                                ui.add_space(8.0);
                                ui.separator();
                                ui.add_space(8.0);

                                for (ws, label, icon_name) in workspaces {
                                    let is_active = self.active_workspace == *ws;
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
                                            self.active_workspace = *ws;
                                        }
                                    });
                                    ui.add_space(4.0);
                                }
                            });
                        });

                    ui.add_space(10.0);
                    self.render_active_workspace(ui, worker, theme);
                });
            }
        });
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
                    ui.label(RichText::new("Drive Motor").size(19.0).strong().color(text_main));
                });
                ui.add_space(2.0);
                ui.label(
                    RichText::new("Command smooth velocity or target angle directly. Use the sidebar anytime for live plots, PID tuning, or register inspection.")
                        .size(12.5)
                        .color(text_muted),
                );
                ui.add_space(12.0);

                if !self.calibration.align_complete {
                    Frame::new()
                        .fill(bg_card)
                        .stroke(Stroke::new(1.0, theme.warning()))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::symmetric(12, 8))
                        .show(ui, |ui| {
                            ui.horizontal_wrapped(|ui| {
                                icons::render_icon(ui, "danger-circle", 16.0, theme.warning());
                                ui.label(
                                    RichText::new("Reminder: motor alignment hasn't been run in this session yet. For real hardware, run Step 3 (Calibrate) first.")
                                        .size(12.0)
                                        .color(text_muted),
                                );
                            });
                        });
                    ui.add_space(10.0);
                }

                let avail_w = ui.available_width().max(280.0);
                let two_col = avail_w >= 680.0;

                if two_col {
                    let left_w = 270.0f32.min(avail_w * 0.38);
                    let right_w = (avail_w - left_w - 12.0).max(260.0);
                    ui.horizontal_top(|ui| {
                        ui.allocate_ui(Vec2::new(left_w, 0.0), |ui| {
                            self.render_drive_dial_card(ui, theme, bg_card, border_color, text_main, text_muted, accent_cyan);
                        });
                        ui.add_space(12.0);
                        ui.allocate_ui(Vec2::new(right_w, 0.0), |ui| {
                            self.render_drive_controls_card(ui, worker, theme, bg_card, border_color, text_main, text_muted);
                        });
                    });
                } else {
                    self.render_drive_dial_card(ui, theme, bg_card, border_color, text_main, text_muted, accent_cyan);
                    ui.add_space(10.0);
                    self.render_drive_controls_card(ui, worker, theme, bg_card, border_color, text_main, text_muted);
                }
            });
    }

    #[allow(clippy::too_many_arguments)]
    fn render_drive_dial_card(
        &self,
        ui: &mut Ui,
        theme: &ThemeMode,
        bg_card: egui::Color32,
        border_color: egui::Color32,
        text_main: egui::Color32,
        text_muted: egui::Color32,
        accent_cyan: egui::Color32,
    ) {
        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(16))
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());
                ui.vertical_centered(|ui| {
                    ui.label(RichText::new("Live Rotor Position").size(13.5).strong().color(text_main));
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

                    // Show target marker in Position mode
                    if self.drive_mode == DriveMode::Position {
                        let t = self.drive_target_pos;
                        let target_tip = Pos2::new(center.x + (radius - 6.0) * t.cos(), center.y + (radius - 6.0) * t.sin());
                        painter.line_segment([center, target_tip], Stroke::new(1.5, theme.warning()));
                        painter.circle_filled(target_tip, 4.0, theme.warning());
                    }

                    // Live rotor angle needle
                    let a = self.hero_angle_rad;
                    let tip = Pos2::new(center.x + (radius - 8.0) * a.cos(), center.y + (radius - 8.0) * a.sin());
                    painter.line_segment([center, tip], Stroke::new(3.0, accent_cyan));
                    painter.circle_filled(tip, 4.5, accent_cyan);
                    painter.circle_filled(center, 4.0, text_main);

                    ui.add_space(10.0);
                    let deg = self.hero_angle_rad.to_degrees().rem_euclid(360.0);
                    let rpm = (self.hero_velocity_rad_s * 60.0) / (2.0 * PI);
                    ui.label(
                        RichText::new(format!("{deg:5.1} deg"))
                            .monospace()
                            .size(18.0)
                            .strong()
                            .color(accent_cyan),
                    );
                    ui.label(
                        RichText::new(format!("{rpm:+.0} RPM  ·  {:+.2} A", self.hero_iq))
                            .monospace()
                            .size(12.0)
                            .color(text_muted),
                    );
                });
            });
    }

    #[allow(clippy::too_many_arguments)]
    fn render_drive_controls_card(
        &mut self,
        ui: &mut Ui,
        worker: &WorkerHandles,
        theme: &ThemeMode,
        bg_card: egui::Color32,
        border_color: egui::Color32,
        text_main: egui::Color32,
        text_muted: egui::Color32,
    ) {
        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(16))
            .show(ui, |ui| {
                ui.set_min_width(ui.available_width());

                // Mode Switch
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new("Control Mode:").size(13.0).strong().color(text_main));
                    ui.add_space(4.0);
                    for (mode, label) in [(DriveMode::Velocity, "Velocity"), (DriveMode::Position, "Position")] {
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
                        if ui.add_sized([104.0, 32.0], btn).clicked() {
                            self.drive_mode = mode;
                            if mode == DriveMode::Position {
                                self.drive_target_pos = self.hero_angle_rad;
                                if self.is_armed {
                                    worker.send(WorkerCommand::SetGoalPosition {
                                        node_id: 1,
                                        position: self.drive_target_pos,
                                    });
                                }
                            } else {
                                self.drive_target_vel = 0.0;
                                if self.is_armed {
                                    worker.send(WorkerCommand::SetGoalVelocity {
                                        node_id: 1,
                                        velocity: 0.0,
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
                        ui.label(RichText::new("Target Velocity (rad/s)").size(13.0).strong().color(text_main));
                        ui.add_space(6.0);
                        if ui
                            .add(egui::Slider::new(&mut self.drive_target_vel, -60.0..=60.0).suffix(" rad/s"))
                            .changed()
                        {
                            if !self.is_armed && self.drive_target_vel.abs() > 0.01 {
                                self.is_armed = true;
                                worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: true });
                            }
                            worker.send(WorkerCommand::SetGoalVelocity {
                                node_id: 1,
                                velocity: self.drive_target_vel,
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
                                    worker.send(WorkerCommand::SetGoalVelocity {
                                        node_id: 1,
                                        velocity: vel,
                                    });
                                }
                            }
                        });
                    }
                    DriveMode::Position => {
                        ui.label(RichText::new("Target Angle (rad)").size(13.0).strong().color(text_main));
                        ui.add_space(6.0);
                        if ui
                            .add(egui::Slider::new(&mut self.drive_target_pos, -6.283..=6.283).suffix(" rad"))
                            .changed()
                        {
                            if !self.is_armed {
                                self.is_armed = true;
                                worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: true });
                            }
                            worker.send(WorkerCommand::SetGoalPosition {
                                node_id: 1,
                                position: self.drive_target_pos,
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
                                        Some(d) => (self.drive_target_pos + d).clamp(-6.283, 6.283),
                                        None => 0.0,
                                    };
                                    if !self.is_armed {
                                        self.is_armed = true;
                                        worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: true });
                                    }
                                    worker.send(WorkerCommand::SetGoalPosition {
                                        node_id: 1,
                                        position: self.drive_target_pos,
                                    });
                                }
                            }
                        });
                        ui.add_space(6.0);
                        let err = self.drive_target_pos - self.hero_angle_rad;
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
                }

                ui.add_space(14.0);
                ui.separator();
                ui.add_space(10.0);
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
            });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn studio_defaults_to_drive_and_estop_disarms_cleanly() {
        let mut studio = StudioState::default();
        assert_eq!(studio.active_workspace, MotorWorkspace::Drive);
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
