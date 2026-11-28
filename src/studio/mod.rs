//! Responsive Motor Workbench with Universal Hero Bar & Sub-Navigation.
//!
//! Persistent top Universal Hero Telemetry Bar across all sub-pages with
//! live angle dial, velocity (RPM / rad/s), phase currents (Iq, Id), bus voltage,
//! MOSFET temperature, Arm/Disarm toggle, and Emergency Stop.
//!
//! Sub-navigation adapts between a 200px left sidebar (>= 900px) and
//! horizontal pill tabs (< 900px) for:
//! 1. Calibration
//! 2. Oscilloscope
//! 3. Loop Tuning
//! 4. Vector Scope
//! 5. Control Table
//! 6. Bus Sniffer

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

pub use calibration::CalibrationState;
pub use col1_cockpit::CockpitState;
pub use col1_diagram::CascadedDiagramState;
pub use col2_oscilloscope::OscilloscopeState;
pub use col3_hex_inspector::HexInspectorState;
pub use col3_vector_scope::VectorScopeState;
pub use traffic_sniffer::SnifferState;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MotorWorkspace {
    #[default]
    Calibration,
    Oscilloscope,
    LoopTuning,
    VectorScope,
    ControlTable,
    BusSniffer,
}

pub struct StudioState {
    pub active_workspace: MotorWorkspace,
    pub calibration: CalibrationState,
    pub oscilloscope: OscilloscopeState,
    pub diagram: CascadedDiagramState,
    pub vector_scope: VectorScopeState,
    pub hex_inspector: HexInspectorState,
    pub sniffer: SnifferState,
    pub cockpit: CockpitState,

    // Live Universal Hero Telemetry Bar values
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
            active_workspace: MotorWorkspace::Calibration,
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
        self.cockpit.update_telemetry(data.node_id, data.present_position, data.bus_voltage, data.temp_mosfet);
    }

    pub fn update_node(&mut self, node: &DiscoveredNode) {
        self.cockpit.update_from_discovery(node);
    }

    pub fn update_sniffer(&mut self, packet: SnifferPacket) {
        self.sniffer.push_packet(packet);
    }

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
        let error_color = theme.error();
        let success_color = theme.success();

        ui.vertical(|ui| {
            // =================================================================
            // 1. UNIVERSAL HERO MOTOR TELEMETRY BAR (Wrapping)
            // =================================================================
            Frame::new()
                .fill(bg_card)
                .stroke(Stroke::new(1.0, border_color))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::symmetric(12, 10))
                .show(ui, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        // Mini Angle Dial
                        let (dial_rect, _) = ui.allocate_exact_size(Vec2::new(32.0, 32.0), egui::Sense::hover());
                        let painter = ui.painter();
                        let center = dial_rect.center();
                        let radius = 14.0;
                        painter.circle_stroke(center, radius, Stroke::new(1.5, border_color));
                        let angle = self.hero_angle_rad;
                        let tip = Pos2::new(center.x + radius * angle.cos(), center.y + radius * angle.sin());
                        painter.line_segment([center, tip], Stroke::new(2.0, accent_cyan));

                        let deg = self.hero_angle_rad.to_degrees().rem_euclid(360.0);
                        ui.vertical(|ui| {
                            ui.label(RichText::new("Rotor Angle").size(11.0).color(text_muted));
                            ui.label(RichText::new(format!("{deg:.1} deg")).size(13.0).strong().color(text_main));
                        });

                        ui.separator();

                        let rpm = (self.hero_velocity_rad_s * 60.0) / (2.0 * PI);
                        ui.vertical(|ui| {
                            ui.label(RichText::new("Velocity").size(11.0).color(text_muted));
                            ui.label(RichText::new(format!("{rpm:.0} RPM ({:.1} rad/s)", self.hero_velocity_rad_s)).size(13.0).strong().color(text_main));
                        });

                        ui.separator();

                        ui.vertical(|ui| {
                            ui.label(RichText::new("Currents (Iq / Id)").size(11.0).color(text_muted));
                            ui.label(RichText::new(format!("{:.2} A / {:.2} A", self.hero_iq, self.hero_id)).size(13.0).strong().color(text_main));
                        });

                        ui.separator();

                        ui.vertical(|ui| {
                            ui.label(RichText::new("Vbus / Temp").size(11.0).color(text_muted));
                            ui.label(RichText::new(format!("{:.1} V / {:.1} C", self.hero_bus_voltage, self.hero_temp_c)).size(13.0).strong().color(text_main));
                        });

                        ui.separator();

                        // Arm/Disarm Status Toggle
                        let status_label = if self.is_armed { "ARMED" } else { "DISARMED" };
                        let status_color = if self.is_armed { success_color } else { text_muted };
                        let arm_btn = egui::Button::new(
                            RichText::new(status_label).size(12.0).strong().color(status_color),
                        )
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, border_color))
                        .corner_radius(CornerRadius::same(6));

                        if ui.add_sized([92.0, 34.0], arm_btn).clicked() {
                            self.is_armed = !self.is_armed;
                            worker.send(WorkerCommand::SetTorqueEnable {
                                node_id: 1,
                                enable: self.is_armed,
                            });
                        }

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

                        ui.horizontal(|ui| {
                            icons::render_icon(ui, "danger-circle", 18.0, error_color);
                            if ui.add_sized([148.0, 34.0], estop_btn).clicked() {
                                self.is_armed = false;
                                self.calibration.jog_active = 0;
                                worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: false });
                                worker.send(WorkerCommand::SetGoalVelocity { node_id: 1, velocity: 0.0 });
                            }
                        });
                    });
                });

            ui.add_space(8.0);

            let workspaces: &[(MotorWorkspace, &str, &str)] = &[
                (MotorWorkspace::Calibration, "Calibration", "check-circle"),
                (MotorWorkspace::Oscilloscope, "Oscilloscope", "chart-square"),
                (MotorWorkspace::LoopTuning, "Loop Tuning", "tuning-square"),
                (MotorWorkspace::VectorScope, "Vector Scope", "compass"),
                (MotorWorkspace::ControlTable, "Control Table", "clipboard-list"),
                (MotorWorkspace::BusSniffer, "Bus Sniffer", "code"),
            ];

            let is_compact = ui.available_width() < 900.0;

            if is_compact {
                // Compact Horizontal Pill Tabs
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
                                .stroke(Stroke::new(1.0, border_color))
                                .corner_radius(CornerRadius::same(6));

                                ui.horizontal(|ui| {
                                    icons::render_icon(ui, icon_name, 16.0, icon_tint);
                                    if ui.add_sized([108.0, 34.0], btn).clicked() {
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
                    // Left Workbench Sidebar (Width: 200px)
                    Frame::new()
                        .fill(bg_card)
                        .stroke(Stroke::new(1.0, border_color))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::symmetric(8, 12))
                        .show(ui, |ui| {
                            ui.set_width(200.0);
                            ui.set_min_height(sidebar_inner_h);
                            ui.vertical(|ui| {
                                ui.horizontal(|ui| {
                                    icons::render_icon(ui, "cpu", 18.0, accent_cyan);
                                    ui.add_space(4.0);
                                    ui.label(RichText::new("Workspaces").size(14.0).strong().color(accent_cyan));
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
                                        if ui.add_sized([164.0, 34.0], btn).clicked() {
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
                    MotorWorkspace::Calibration => {
                        calibration::render_calibration(&mut self.calibration, ui, worker, theme);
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
}
