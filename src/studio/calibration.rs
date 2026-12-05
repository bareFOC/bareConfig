//! Stage 3: Board Setup — Motor Drivers, Live 4-Sensor Monitor, Open-Loop Test & Auto-Alignment.
//!
//! Designed as a clean, single-elevation 2-pane hardware bring-up console:
//! - Top channel rail (`M0`..`M3`) with live readiness state
//! - Left pane (55%): Driver specs, deadman Open-Loop test spin, and per-motor Auto-Alignment
//! - Right pane (45%): 2x2 Live Sensor Dial Monitor with motion highlight & one-click assignment
//! - Pinned bottom bar: Save to Board & Profile (flash NVM + runtime INI) & Continue to Stage 4

use std::f32::consts::{PI, TAU};

use egui::{Align, CornerRadius, Frame, Layout, Margin, Pos2, Rect, RichText, Stroke, Ui, UiBuilder, Vec2};

use crate::engine::worker::{DiscoveredSensorInfo, TelemetryData, WorkerCommand, WorkerHandles};
use crate::icons;
use crate::theme::ThemeMode;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalibrationAction {
    None,
    ContinueToDrive,
}

#[derive(Debug, Clone)]
pub struct MotorSlotConfig {
    pub slot: usize,
    pub pole_pairs: u16,
    pub phase_resistance: f32,
    pub phase_inductance_mh: f32,
    pub kv_rating: f32,
    pub voltage_align: f32,
    pub pwm_frequency_hz: u32,
    pub assigned_sensor_slot: Option<usize>,
    pub assigned_sensor_label: String,
    pub align_in_progress: bool,
    pub align_complete: bool,
    pub zero_angle_rad: f32,
    pub direction: i8,
    pub validated_pole_pairs: u8,
    pub align_message: String,
}

impl MotorSlotConfig {
    pub fn default_for(slot: usize) -> Self {
        let default_sensor = match slot {
            0 => "MT6701 (CS0)",
            1 => "AS5600 (0x36)",
            2 => "TMAG5273 (0x35)",
            _ => "MT6701 (CS1)",
        };
        Self {
            slot,
            pole_pairs: 7,
            phase_resistance: 0.42,
            phase_inductance_mh: 0.18,
            kv_rating: 320.0,
            voltage_align: 1.5,
            pwm_frequency_hz: 24_000,
            assigned_sensor_slot: Some(slot),
            assigned_sensor_label: format!("S{slot} · {default_sensor}"),
            align_in_progress: false,
            align_complete: false,
            zero_angle_rad: 0.0,
            direction: 1,
            validated_pole_pairs: 7,
            align_message: "Not yet aligned".to_string(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct LiveSensorChannel {
    pub slot: usize,
    pub label: String,
    pub short_chip: String,
    pub bus_tag: String,
    pub sensor_type_id: u8,
    pub bus_addr_or_cs: u8,
    pub angle_rad: f32,
    pub prev_angle_rad: f32,
    pub activity_delta_rad: f32,
    pub mag_field_mt: f32,
    pub present: bool,
}

impl LiveSensorChannel {
    pub fn default_for(slot: usize) -> Self {
        let (chip, bus, ty, addr, mag) = match slot {
            0 => ("MT6701", "SPI CS0", 3u8, 0u8, 44.2f32),
            1 => ("AS5600", "I2C 0x36", 1u8, 0x36u8, 41.8f32),
            2 => ("TMAG5273", "I2C 0x35", 5u8, 0x35u8, 39.5f32),
            _ => ("MT6701", "SPI CS1", 3u8, 1u8, 43.0f32),
        };
        Self {
            slot,
            label: format!("{chip} ({bus})"),
            short_chip: chip.to_string(),
            bus_tag: bus.to_string(),
            sensor_type_id: ty,
            bus_addr_or_cs: addr,
            angle_rad: 0.0,
            prev_angle_rad: 0.0,
            activity_delta_rad: 0.0,
            mag_field_mt: mag,
            present: true,
        }
    }

    pub fn is_moving(&self) -> bool {
        self.activity_delta_rad > 0.035
    }
}

pub struct CalibrationState {
    pub selected_motor_slot: usize,
    pub motors: [MotorSlotConfig; 4],
    pub sensors: [LiveSensorChannel; 4],
    pub show_advanced_driver: bool,

    // Open-loop test spin parameters
    pub open_loop_voltage: f32,
    pub open_loop_speed: f32,
    pub active_open_loop_motor: Option<usize>,
    pub active_open_loop_dir: i8,

    // Sensor bus scan & profile metadata
    pub scan_in_progress: bool,
    pub discovered_sensors: Vec<DiscoveredSensorInfo>,
    pub slot_supported_masks: [u16; 4],
    pub assign_motor_slot: usize,
    pub assign_board_name: String,
    pub assign_profile_name: String,
    pub scan_status: String,

    // Legacy compatibility fields
    pub sensor_angle_rad: f32,
    pub sensor_mag_field: f32,
    pub sensor_mag_ok: bool,
    pub safety_gate_confirmed: bool,
    pub align_in_progress: bool,
    pub align_complete: bool,
    pub discovered_zero_angle: f32,
    pub discovered_direction: i8,
    pub validated_pole_pairs: u8,
    pub expected_pole_pairs: u16,
    pub align_message: String,
    pub jog_velocity: f32,
    pub jog_active: i8,

    // Persistence state
    pub nvm_committed: bool,
    pub nvm_message: String,
    pub dirty: bool,
    pub save_status: String,
}

impl Default for CalibrationState {
    fn default() -> Self {
        Self {
            selected_motor_slot: 0,
            motors: [
                MotorSlotConfig::default_for(0),
                MotorSlotConfig::default_for(1),
                MotorSlotConfig::default_for(2),
                MotorSlotConfig::default_for(3),
            ],
            sensors: [
                LiveSensorChannel::default_for(0),
                LiveSensorChannel::default_for(1),
                LiveSensorChannel::default_for(2),
                LiveSensorChannel::default_for(3),
            ],
            show_advanced_driver: false,
            open_loop_voltage: 2.0,
            open_loop_speed: 4.0,
            active_open_loop_motor: None,
            active_open_loop_dir: 0,
            scan_in_progress: false,
            discovered_sensors: Vec::new(),
            slot_supported_masks: [0x7FFF; 4],
            assign_motor_slot: 0,
            assign_board_name: "miniata".to_string(),
            assign_profile_name: "default".to_string(),
            scan_status: "4 live channels streaming · hold CCW/CW to see which encoder moves".to_string(),
            sensor_angle_rad: 0.0,
            sensor_mag_field: 42.5,
            sensor_mag_ok: true,
            safety_gate_confirmed: false,
            align_in_progress: false,
            align_complete: false,
            discovered_zero_angle: 0.0,
            discovered_direction: 1,
            validated_pole_pairs: 7,
            expected_pole_pairs: 7,
            align_message: "Ready to align".to_string(),
            jog_velocity: 10.0,
            jog_active: 0,
            nvm_committed: false,
            nvm_message: String::new(),
            dirty: false,
            save_status: String::new(),
        }
    }
}

impl CalibrationState {
    pub fn update_from_telemetry(&mut self, data: &TelemetryData) {
        self.sensor_angle_rad = data.present_position;
        if data.mag_field_magnitude > 0.0 {
            self.sensor_mag_field = data.mag_field_magnitude;
            self.sensor_mag_ok = data.mag_field_magnitude >= 15.0;
        }
        for i in 0..4 {
            let s = &mut self.sensors[i];
            let new_angle = data.sensor_angles[i];
            let mut diff = (new_angle - s.prev_angle_rad).abs();
            if diff > PI {
                diff = (TAU - diff).abs();
            }
            s.prev_angle_rad = new_angle;
            s.angle_rad = new_angle;
            s.activity_delta_rad = (s.activity_delta_rad * 0.92 + diff).min(TAU);
            if data.sensor_mag_fields[i] > 0.0 {
                s.mag_field_mt = data.sensor_mag_fields[i];
            }
        }
    }

    pub fn apply_discovered_sensors(&mut self, discovered: Vec<DiscoveredSensorInfo>) {
        self.scan_in_progress = false;
        self.scan_status = format!(
            "Found {} sensor(s) on bus · nudge a motor to confirm mapping",
            discovered.len()
        );
        for (idx, info) in discovered.iter().take(4).enumerate() {
            let s = &mut self.sensors[idx];
            s.short_chip = info.sensor_type.clone();
            s.bus_tag = format!("0x{:02X}", info.bus_addr_or_cs);
            s.label = format!("{} (0x{:02X})", info.sensor_type, info.bus_addr_or_cs);
            s.sensor_type_id = info.sensor_type_id;
            s.bus_addr_or_cs = info.bus_addr_or_cs;
            s.present = true;
        }
        self.discovered_sensors = discovered;
    }

    pub fn handle_slot_alignment(
        &mut self,
        slot: usize,
        success: bool,
        zero_angle: f32,
        direction: i8,
        measured_pp: u8,
        message: String,
    ) {
        let idx = slot.min(3);
        let m = &mut self.motors[idx];
        m.align_in_progress = false;
        m.align_complete = success;
        m.zero_angle_rad = zero_angle;
        m.direction = direction;
        m.validated_pole_pairs = measured_pp;
        m.align_message = message.clone();

        self.align_in_progress = false;
        if success {
            self.align_complete = true;
        }
        self.discovered_zero_angle = zero_angle;
        self.discovered_direction = direction;
        self.validated_pole_pairs = measured_pp;
        self.align_message = message;
        self.dirty = true;
    }

    pub fn any_motor_calibrated(&self) -> bool {
        self.align_complete || self.motors.iter().any(|m| m.align_complete)
    }

    pub fn stop_open_loop(&mut self, worker: &WorkerHandles) {
        if let Some(slot) = self.active_open_loop_motor.take() {
            worker.send(WorkerCommand::DriveOpenLoop {
                node_id: 1,
                motor_slot: slot,
                voltage: 0.0,
                velocity_rad_s: 0.0,
            });
        }
        self.active_open_loop_dir = 0;
        self.jog_active = 0;
    }

    pub fn save_board_and_profile(&mut self, worker: &WorkerHandles) {
        for (slot, m) in self.motors.iter().enumerate() {
            worker.send(WorkerCommand::WriteMotorSlotConfig {
                node_id: 1,
                motor_slot: slot,
                pole_pairs: m.pole_pairs,
                phase_resistance: m.phase_resistance,
                phase_inductance: m.phase_inductance_mh * 1e-3,
                kv_rating: m.kv_rating,
                voltage_align: m.voltage_align,
                pwm_frequency_hz: m.pwm_frequency_hz,
            });
        }
        worker.send(WorkerCommand::CommitSector15Nvm { node_id: 1 });
        worker.send(WorkerCommand::BackupRuntimeProfileIni {
            node_id: 1,
            board_name: self.assign_board_name.clone(),
            profile_name: self.assign_profile_name.clone(),
            ini_path: None,
        });
        self.nvm_committed = true;
        self.dirty = false;
        self.save_status = format!(
            "Saved to flash NVM & {}.{}.ini",
            self.assign_board_name, self.assign_profile_name
        );
        self.nvm_message = self.save_status.clone();
    }
}

/// Renders Stage 3: Board Setup with a clean 2-pane console + pinned bottom persistence bar.
pub fn render_calibration(
    state: &mut CalibrationState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
) -> CalibrationAction {
    let mut action = CalibrationAction::None;
    let surface = theme.base_200();
    let border = theme.base_300();
    let text_main = theme.base_content();
    let text_muted = theme.text_muted();
    let accent = theme.accent_barefoc();
    let success = theme.success();
    let warning = theme.warning();

    let total_rect = ui.available_rect_before_wrap();
    let footer_h = 54.0;
    let rail_h = 46.0;
    let gap = 12.0;

    let rail_rect = Rect::from_min_size(total_rect.min, Vec2::new(total_rect.width(), rail_h));
    let footer_rect = Rect::from_min_size(
        Pos2::new(total_rect.left(), (total_rect.bottom() - footer_h).max(rail_rect.bottom() + 120.0)),
        Vec2::new(total_rect.width(), footer_h),
    );
    let body_top = rail_rect.bottom() + gap;
    let body_h = (footer_rect.top() - gap - body_top).max(200.0);
    let body_rect = Rect::from_min_size(Pos2::new(total_rect.left(), body_top), Vec2::new(total_rect.width(), body_h));

    // Reserve the entire area so parent layouts stay cleanly bounded
    ui.allocate_rect(total_rect, egui::Sense::hover());

    // -------------------------------------------------------------------------
    // 1. TOP MOTOR CHANNEL RAIL (M0..M3)
    // -------------------------------------------------------------------------
    ui.scope_builder(UiBuilder::new().max_rect(rail_rect), |ui| {
        render_motor_channel_rail(state, ui, worker, theme, surface, border, text_main, text_muted, success);
    });

    // -------------------------------------------------------------------------
    // 2. MAIN 2-PANE CONSOLE (Left 54% Motor Bring-Up | Right 46% 2x2 Sensors)
    // -------------------------------------------------------------------------
    let two_pane = body_rect.width() >= 820.0;
    if two_pane {
        let col_gap = 14.0;
        let left_w = ((body_rect.width() - col_gap) * 0.54).floor();
        let right_w = (body_rect.width() - col_gap - left_w).max(280.0);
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
                .inner_margin(Margin::same(18))
                .show(ui, |ui| {
                    ui.set_min_size(Vec2::new((left_w - 36.0).max(100.0), (body_rect.height() - 36.0).max(100.0)));
                    egui::ScrollArea::vertical()
                        .id_salt("board_setup_left_scroll")
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            render_motor_bringup_pane(
                                state, ui, worker, theme, border, text_main, text_muted, accent, success, warning,
                            );
                        });
                });
        });

        ui.scope_builder(UiBuilder::new().max_rect(right_rect), |ui| {
            Frame::new()
                .fill(surface)
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::same(18))
                .show(ui, |ui| {
                    ui.set_min_size(Vec2::new((right_w - 36.0).max(100.0), (body_rect.height() - 36.0).max(100.0)));
                    egui::ScrollArea::vertical()
                        .id_salt("board_setup_right_scroll")
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            render_sensor_bench_pane(
                                state, ui, worker, theme, surface, border, text_main, text_muted, accent, success, warning,
                            );
                        });
                });
        });
    } else {
        ui.scope_builder(UiBuilder::new().max_rect(body_rect), |ui| {
            egui::ScrollArea::vertical()
                .id_salt("board_setup_compact_scroll")
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    Frame::new()
                        .fill(surface)
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::same(16))
                        .show(ui, |ui| {
                            render_motor_bringup_pane(
                                state, ui, worker, theme, border, text_main, text_muted, accent, success, warning,
                            );
                        });
                    ui.add_space(12.0);
                    Frame::new()
                        .fill(surface)
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::same(16))
                        .show(ui, |ui| {
                            render_sensor_bench_pane(
                                state, ui, worker, theme, surface, border, text_main, text_muted, accent, success, warning,
                            );
                        });
                });
        });
    }

    // -------------------------------------------------------------------------
    // 3. PINNED BOTTOM ACTION BAR
    // -------------------------------------------------------------------------
    ui.scope_builder(UiBuilder::new().max_rect(footer_rect), |ui| {
        Frame::new()
            .fill(surface)
            .stroke(Stroke::new(1.0, border))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::symmetric(16, 9))
            .show(ui, |ui| {
                ui.set_min_width((footer_rect.width() - 32.0).max(200.0));
                ui.horizontal(|ui| {
                    let save_label = if state.dirty {
                        "Save to Board & Profile *"
                    } else {
                        "Save to Board & Profile"
                    };
                    let save_btn = egui::Button::new(
                        RichText::new(save_label)
                            .size(13.0)
                            .strong()
                            .color(if state.dirty { theme.primary_content() } else { text_main }),
                    )
                    .fill(if state.dirty { theme.primary() } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if state.dirty { theme.primary() } else { border }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([200.0, 34.0], save_btn).clicked() {
                        state.save_board_and_profile(worker);
                    }

                    ui.add_space(10.0);
                    if !state.save_status.is_empty() {
                        ui.label(RichText::new(&state.save_status).size(12.0).color(success));
                    } else {
                        ui.label(
                            RichText::new("Commits motor setup & alignment to flash NVM and runtime INI")
                                .size(11.5)
                                .color(text_muted),
                        );
                    }

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let next_btn = egui::Button::new(
                            RichText::new("Continue to 4. Joints & Drive")
                                .size(13.0)
                                .strong()
                                .color(theme.primary_content()),
                        )
                        .fill(theme.primary())
                        .stroke(Stroke::new(1.0, theme.primary()))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([214.0, 34.0], next_btn).clicked() {
                            state.stop_open_loop(worker);
                            action = CalibrationAction::ContinueToDrive;
                        }
                    });
                });
            });
    });

    action
}

#[allow(clippy::too_many_arguments)]
fn render_motor_channel_rail(
    state: &mut CalibrationState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
    surface: egui::Color32,
    border: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    success: egui::Color32,
) {
    let avail_w = ui.available_width().max(300.0);
    let slot_gap = 8.0;
    let cal_count = state.motors.iter().filter(|m| m.align_complete).count();

    ui.horizontal(|ui| {
        let tabs_w = (avail_w - 220.0).max(260.0);
        let tab_w = ((tabs_w - slot_gap * 3.0) / 4.0).clamp(88.0, 175.0);

        for slot in 0..4 {
            let m = &state.motors[slot];
            let selected = state.selected_motor_slot == slot;
            let sensor_short = m
                .assigned_sensor_slot
                .map(|s| format!("S{s}"))
                .unwrap_or_else(|| "No sensor".to_string());
            let status_txt = if m.align_complete { "Ready" } else { &sensor_short };

            let (rect, resp) = ui.allocate_exact_size(Vec2::new(tab_w, 42.0), egui::Sense::click());
            let fill = if selected {
                theme.primary()
            } else if resp.hovered() {
                theme.base_300()
            } else {
                surface
            };
            let stroke_col = if selected {
                theme.primary()
            } else if m.align_complete {
                success
            } else {
                border
            };

            let painter = ui.painter();
            painter.rect_filled(rect, CornerRadius::same(7), fill);
            painter.rect_stroke(rect, CornerRadius::same(7), Stroke::new(1.0, stroke_col), egui::StrokeKind::Inside);

            let title_col = if selected { theme.primary_content() } else { text_main };
            let sub_col = if selected {
                theme.primary_content()
            } else if m.align_complete {
                success
            } else {
                text_muted
            };

            painter.text(
                Pos2::new(rect.left() + 12.0, rect.top() + 8.0),
                egui::Align2::LEFT_TOP,
                format!("Motor {slot}"),
                egui::FontId::proportional(13.0),
                title_col,
            );
            painter.text(
                Pos2::new(rect.left() + 12.0, rect.top() + 24.0),
                egui::Align2::LEFT_TOP,
                format!("{status_txt} · {} PP", m.pole_pairs),
                egui::FontId::monospace(10.5),
                sub_col,
            );

            if resp.clicked() && state.selected_motor_slot != slot {
                state.stop_open_loop(worker);
                state.selected_motor_slot = slot;
                state.assign_motor_slot = slot;
            }
            if slot < 3 {
                ui.add_space(slot_gap - 4.0);
            }
        }

        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let summary = format!("{cal_count} / 4 motors aligned");
            ui.label(
                RichText::new(summary)
                    .monospace()
                    .size(12.0)
                    .strong()
                    .color(if cal_count > 0 { success } else { text_muted }),
            );
        });
    });
}

#[allow(clippy::too_many_arguments)]
fn render_motor_bringup_pane(
    state: &mut CalibrationState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
    border: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    accent: egui::Color32,
    success: egui::Color32,
    warning: egui::Color32,
) {
    let slot = state.selected_motor_slot.min(3);
    let pane_w = ui.available_width().max(260.0);

    // -------------------------------------------------------------------------
    // SECTION 1: DRIVER & MOTOR PARAMETERS
    // -------------------------------------------------------------------------
    ui.horizontal(|ui| {
        ui.label(
            RichText::new(format!("Motor {slot} Driver"))
                .size(16.0)
                .strong()
                .color(text_main),
        );
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            ui.label(
                RichText::new(&state.motors[slot].assigned_sensor_label)
                    .monospace()
                    .size(11.5)
                    .color(accent),
            );
        });
    });
    ui.add_space(10.0);

    let mut changed = false;
    egui::Grid::new(format!("m_basic_grid_{slot}"))
        .num_columns(2)
        .spacing([16.0, 10.0])
        .show(ui, |ui| {
            ui.label(RichText::new("Pole Pairs").size(12.5).color(text_muted));
            ui.horizontal(|ui| {
                if ui
                    .add(
                        egui::DragValue::new(&mut state.motors[slot].pole_pairs)
                            .range(1..=64)
                            .speed(0.1),
                    )
                    .changed()
                {
                    changed = true;
                }
                ui.add_space(6.0);
                for preset_pp in [7u16, 11, 14, 21] {
                    let active = state.motors[slot].pole_pairs == preset_pp;
                    let b = egui::Button::new(
                        RichText::new(format!("{preset_pp}"))
                            .monospace()
                            .size(11.5)
                            .color(if active { theme.primary_content() } else { text_main }),
                    )
                    .fill(if active { theme.primary() } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if active { theme.primary() } else { border }))
                    .corner_radius(CornerRadius::same(5));
                    if ui.add_sized([34.0, 24.0], b).clicked() {
                        state.motors[slot].pole_pairs = preset_pp;
                        changed = true;
                    }
                }
            });
            ui.end_row();

            ui.label(RichText::new("Align Voltage").size(12.5).color(text_muted));
            ui.horizontal(|ui| {
                ui.spacing_mut().slider_width = (pane_w - 200.0).clamp(110.0, 220.0);
                if ui
                    .add(
                        egui::Slider::new(&mut state.motors[slot].voltage_align, 0.5..=6.0)
                            .step_by(0.1)
                            .suffix(" V"),
                    )
                    .changed()
                {
                    changed = true;
                }
            });
            ui.end_row();
        });

    ui.add_space(8.0);
    let adv_lbl = if state.show_advanced_driver {
        "Hide electrical specs (R, L, KV, PWM)"
    } else {
        "Show electrical specs (R, L, KV, PWM)"
    };
    if ui
        .add(
            egui::Button::new(RichText::new(adv_lbl).size(11.5).color(text_muted))
                .fill(egui::Color32::TRANSPARENT)
                .stroke(Stroke::NONE),
        )
        .clicked()
    {
        state.show_advanced_driver = !state.show_advanced_driver;
    }

    if state.show_advanced_driver {
        ui.add_space(6.0);
        egui::Grid::new(format!("m_adv_grid_{slot}"))
            .num_columns(4)
            .spacing([12.0, 8.0])
            .show(ui, |ui| {
                ui.label(RichText::new("Phase R").size(12.0).color(text_muted));
                if ui
                    .add(
                        egui::DragValue::new(&mut state.motors[slot].phase_resistance)
                            .range(0.01..=50.0)
                            .speed(0.02)
                            .suffix(" Ohm"),
                    )
                    .changed()
                {
                    changed = true;
                }
                ui.label(RichText::new("Phase L").size(12.0).color(text_muted));
                if ui
                    .add(
                        egui::DragValue::new(&mut state.motors[slot].phase_inductance_mh)
                            .range(0.01..=20.0)
                            .speed(0.01)
                            .suffix(" mH"),
                    )
                    .changed()
                {
                    changed = true;
                }
                ui.end_row();

                ui.label(RichText::new("KV Rating").size(12.0).color(text_muted));
                if ui
                    .add(
                        egui::DragValue::new(&mut state.motors[slot].kv_rating)
                            .range(10.0..=5000.0)
                            .speed(5.0)
                            .suffix(" RPM/V"),
                    )
                    .changed()
                {
                    changed = true;
                }
                ui.label(RichText::new("PWM Freq").size(12.0).color(text_muted));
                if ui
                    .add(
                        egui::DragValue::new(&mut state.motors[slot].pwm_frequency_hz)
                            .range(10_000..=100_000)
                            .speed(500.0)
                            .suffix(" Hz"),
                    )
                    .changed()
                {
                    changed = true;
                }
                ui.end_row();
            });
    }

    if changed {
        state.dirty = true;
        let m = &state.motors[slot];
        worker.send(WorkerCommand::WriteMotorSlotConfig {
            node_id: 1,
            motor_slot: slot,
            pole_pairs: m.pole_pairs,
            phase_resistance: m.phase_resistance,
            phase_inductance: m.phase_inductance_mh * 1e-3,
            kv_rating: m.kv_rating,
            voltage_align: m.voltage_align,
            pwm_frequency_hz: m.pwm_frequency_hz,
        });
    }

    ui.add_space(14.0);
    ui.separator();
    ui.add_space(14.0);

    // -------------------------------------------------------------------------
    // SECTION 2: OPEN-LOOP TEST SPIN (DEADMAN HOLD)
    // -------------------------------------------------------------------------
    let is_spinning = state.active_open_loop_motor == Some(slot);
    ui.horizontal(|ui| {
        ui.label(
            RichText::new("Open-Loop Test Spin")
                .size(15.0)
                .strong()
                .color(text_main),
        );
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let status = if is_spinning {
                if state.active_open_loop_dir < 0 {
                    "Spinning CCW — watch Sensors"
                } else {
                    "Spinning CW — watch Sensors"
                }
            } else {
                "Hold button to spin without encoder"
            };
            ui.label(
                RichText::new(status)
                    .size(11.5)
                    .color(if is_spinning { accent } else { text_muted }),
            );
        });
    });
    ui.add_space(10.0);

    egui::Grid::new(format!("m_ol_sliders_{slot}"))
        .num_columns(2)
        .spacing([16.0, 8.0])
        .show(ui, |ui| {
            ui.label(RichText::new("Drive Voltage").size(12.5).color(text_muted));
            ui.horizontal(|ui| {
                ui.spacing_mut().slider_width = (pane_w - 200.0).clamp(110.0, 220.0);
                ui.add(
                    egui::Slider::new(&mut state.open_loop_voltage, 0.5..=6.0)
                        .step_by(0.1)
                        .suffix(" V"),
                );
            });
            ui.end_row();

            ui.label(RichText::new("Test Speed").size(12.5).color(text_muted));
            ui.horizontal(|ui| {
                ui.spacing_mut().slider_width = (pane_w - 200.0).clamp(110.0, 220.0);
                ui.add(
                    egui::Slider::new(&mut state.open_loop_speed, 0.5..=15.0)
                        .step_by(0.5)
                        .suffix(" rad/s"),
                );
            });
            ui.end_row();
        });

    ui.add_space(12.0);

    // Full-width 3-button deadman transport bar
    let mut desired_dir: i8 = 0;
    let stop_w = 88.0;
    let dir_w = ((pane_w - stop_w - 16.0) / 2.0).max(96.0);
    ui.horizontal(|ui| {
        let ccw_active = is_spinning && state.active_open_loop_dir == -1;
        let ccw_btn = egui::Button::new(
            RichText::new("Hold CCW")
                .size(13.0)
                .strong()
                .color(if ccw_active { theme.primary_content() } else { text_main }),
        )
        .fill(if ccw_active { accent } else { theme.base_100() })
        .stroke(Stroke::new(1.0, if ccw_active { accent } else { border }))
        .corner_radius(CornerRadius::same(6));
        if ui.add_sized([dir_w, 40.0], ccw_btn).is_pointer_button_down_on() {
            desired_dir = -1;
        }

        let stop_btn = egui::Button::new(
            RichText::new("STOP").size(13.0).strong().color(theme.error()),
        )
        .fill(theme.base_100())
        .stroke(Stroke::new(1.0, theme.error()))
        .corner_radius(CornerRadius::same(6));
        if ui.add_sized([stop_w, 40.0], stop_btn).clicked() {
            desired_dir = 0;
            state.stop_open_loop(worker);
        }

        let cw_active = is_spinning && state.active_open_loop_dir == 1;
        let cw_btn = egui::Button::new(
            RichText::new("Hold CW")
                .size(13.0)
                .strong()
                .color(if cw_active { theme.primary_content() } else { text_main }),
        )
        .fill(if cw_active { accent } else { theme.base_100() })
        .stroke(Stroke::new(1.0, if cw_active { accent } else { border }))
        .corner_radius(CornerRadius::same(6));
        if ui.add_sized([dir_w, 40.0], cw_btn).is_pointer_button_down_on() {
            desired_dir = 1;
        }
    });

    if desired_dir != 0 {
        if state.active_open_loop_motor != Some(slot) || state.active_open_loop_dir != desired_dir {
            state.active_open_loop_motor = Some(slot);
            state.active_open_loop_dir = desired_dir;
            state.jog_active = desired_dir;
            worker.send(WorkerCommand::DriveOpenLoop {
                node_id: 1,
                motor_slot: slot,
                voltage: state.open_loop_voltage,
                velocity_rad_s: state.open_loop_speed * (desired_dir as f32),
            });
        }
    } else if state.active_open_loop_motor == Some(slot) && state.active_open_loop_dir != 0 {
        state.stop_open_loop(worker);
    }

    ui.add_space(14.0);
    ui.separator();
    ui.add_space(14.0);

    // -------------------------------------------------------------------------
    // SECTION 3: ELECTRICAL AUTO-ALIGNMENT
    // -------------------------------------------------------------------------
    ui.horizontal(|ui| {
        ui.label(
            RichText::new("Electrical Auto-Alignment")
                .size(15.0)
                .strong()
                .color(text_main),
        );
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let (badge, col) = if state.motors[slot].align_complete {
                ("Aligned", success)
            } else if state.motors[slot].align_in_progress {
                ("Aligning...", warning)
            } else {
                ("Not aligned", text_muted)
            };
            ui.label(RichText::new(badge).size(12.0).strong().color(col));
        });
    });
    ui.add_space(6.0);

    ui.checkbox(
        &mut state.safety_gate_confirmed,
        RichText::new("Motor shaft is unobstructed and safe to spin freely")
            .size(12.5)
            .color(text_main),
    );
    ui.add_space(10.0);

    ui.horizontal(|ui| {
        let align_enabled = state.safety_gate_confirmed && !state.motors[slot].align_in_progress;
        let align_label = if state.motors[slot].align_in_progress {
            "Aligning..."
        } else if state.motors[slot].align_complete {
            "Re-Run Alignment"
        } else {
            "Run Auto-Alignment"
        };
        let align_btn = egui::Button::new(
            RichText::new(align_label)
                .size(13.0)
                .strong()
                .color(if align_enabled { theme.primary_content() } else { text_muted }),
        )
        .fill(if align_enabled { theme.primary() } else { theme.base_100() })
        .stroke(Stroke::new(1.0, if align_enabled { theme.primary() } else { border }))
        .corner_radius(CornerRadius::same(6));

        if ui
            .add_enabled(align_enabled, align_btn)
            .clicked()
        {
            state.stop_open_loop(worker);
            state.motors[slot].align_in_progress = true;
            state.align_in_progress = true;
            worker.send(WorkerCommand::TriggerSlotAlignment {
                node_id: 1,
                motor_slot: slot,
                expected_pole_pairs: state.motors[slot].pole_pairs,
                align_voltage: state.motors[slot].voltage_align,
            });
        }

        let m = &state.motors[slot];
        if m.align_complete {
            ui.add_space(10.0);
            let dir_str = if m.direction >= 0 { "CW (+1)" } else { "CCW (-1)" };
            ui.label(
                RichText::new(format!(
                    "Zero {:.1}° · {} · {} PP",
                    m.zero_angle_rad.to_degrees(),
                    dir_str,
                    m.validated_pole_pairs
                ))
                .monospace()
                .size(12.0)
                .color(success),
            );
        }
    });
}

#[allow(clippy::too_many_arguments)]
fn render_sensor_bench_pane(
    state: &mut CalibrationState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
    surface: egui::Color32,
    border: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    accent: egui::Color32,
    success: egui::Color32,
    warning: egui::Color32,
) {
    let target_motor = state.selected_motor_slot.min(3);

    ui.horizontal(|ui| {
        icons::render_icon(ui, "compass", 17.0, accent);
        ui.add_space(4.0);
        ui.label(
            RichText::new("Live Sensor Monitor")
                .size(16.0)
                .strong()
                .color(text_main),
        );
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let scan_lbl = if state.scan_in_progress { "Scanning..." } else { "Scan Buses" };
            let scan_btn = egui::Button::new(RichText::new(scan_lbl).size(12.0).color(text_main))
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(6));
            if ui.add_enabled(!state.scan_in_progress, scan_btn).clicked() {
                state.scan_in_progress = true;
                state.scan_status = "Scanning I2C & SPI buses...".to_string();
                worker.send(WorkerCommand::ScanSensors { node_id: 1 });
            }
        });
    });
    ui.add_space(4.0);
    ui.label(RichText::new(&state.scan_status).size(11.5).color(text_muted));
    ui.add_space(12.0);

    // 2x2 Encoder Instrument Grid — all 4 sensors cleanly visible side by side
    let avail_w = ui.available_width().max(260.0);
    let tile_gap = 10.0;
    let two_col = avail_w >= 320.0;
    let tile_w = if two_col {
        ((avail_w - tile_gap) / 2.0).floor()
    } else {
        avail_w
    };

    let pairs: &[(usize, Option<usize>)] = if two_col {
        &[(0, Some(1)), (2, Some(3))]
    } else {
        &[(0, None), (1, None), (2, None), (3, None)]
    };

    for &(first, second_opt) in pairs {
        ui.horizontal_top(|ui| {
            render_sensor_dial_tile(
                state, first, target_motor, tile_w, ui, worker, theme, surface, border, text_main, text_muted, accent, success, warning,
            );
            if let Some(second) = second_opt {
                ui.add_space(tile_gap - 4.0);
                render_sensor_dial_tile(
                    state, second, target_motor, tile_w, ui, worker, theme, surface, border, text_main, text_muted, accent, success, warning,
                );
            }
        });
        ui.add_space(tile_gap);
    }
}

#[allow(clippy::too_many_arguments)]
fn render_sensor_dial_tile(
    state: &mut CalibrationState,
    idx: usize,
    target_motor: usize,
    tile_w: f32,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
    surface: egui::Color32,
    border: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    accent: egui::Color32,
    success: egui::Color32,
    warning: egui::Color32,
) {
    let sensor = state.sensors[idx].clone();
    let is_moving = sensor.is_moving();
    let is_linked = state.motors[target_motor].assigned_sensor_slot == Some(idx);
    let tile_border = if is_moving {
        accent
    } else if is_linked {
        success
    } else {
        border
    };

    let tile_h = 176.0;
    let (outer_rect, _) = ui.allocate_exact_size(Vec2::new(tile_w, tile_h), egui::Sense::hover());

    ui.scope_builder(UiBuilder::new().max_rect(outer_rect), |ui| {
        Frame::new()
            .fill(theme.base_100())
            .stroke(Stroke::new(if is_moving { 1.5 } else { 1.0 }, tile_border))
            .corner_radius(CornerRadius::same(7))
            .inner_margin(Margin::same(12))
            .show(ui, |ui| {
                let inner_w = (tile_w - 24.0).max(80.0);
                ui.set_min_size(Vec2::new(inner_w, tile_h - 24.0));

                // Top header: S0 · MT6701 + Magnet mT
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!("S{idx}"))
                            .monospace()
                            .size(13.0)
                            .strong()
                            .color(if is_moving { accent } else { text_main }),
                    );
                    ui.label(RichText::new(&sensor.short_chip).size(11.5).color(text_muted));
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let mag_ok = sensor.mag_field_mt >= 15.0;
                        ui.label(
                            RichText::new(format!("{:.0} mT", sensor.mag_field_mt))
                                .monospace()
                                .size(10.5)
                                .color(if mag_ok { text_muted } else { warning }),
                        );
                    });
                });

                ui.add_space(6.0);

                // Center: Crisp 64px Live Dial + Degree & Motion Readout
                ui.horizontal(|ui| {
                    let (dial_rect, _) = ui.allocate_exact_size(Vec2::splat(64.0), egui::Sense::hover());
                    let painter = ui.painter();
                    let c = dial_rect.center();
                    let r = 28.0;
                    painter.circle_filled(c, r, surface);
                    painter.circle_stroke(c, r, Stroke::new(1.5, tile_border));

                    // Subtle cardinal tick marks
                    for k in 0..4 {
                        let a = (k as f32) * (PI * 0.5);
                        let p0 = Pos2::new(c.x + (r - 4.0) * a.cos(), c.y + (r - 4.0) * a.sin());
                        let p1 = Pos2::new(c.x + r * a.cos(), c.y + r * a.sin());
                        painter.line_segment([p0, p1], Stroke::new(1.0, border));
                    }

                    // Needle
                    let tip = Pos2::new(
                        c.x + (r - 5.0) * sensor.angle_rad.cos(),
                        c.y + (r - 5.0) * sensor.angle_rad.sin(),
                    );
                    painter.line_segment([c, tip], Stroke::new(2.5, if is_moving { accent } else { theme.primary() }));
                    painter.circle_filled(c, 3.0, text_main);

                    ui.add_space(8.0);

                    ui.vertical(|ui| {
                        let deg = sensor.angle_rad.to_degrees().rem_euclid(360.0);
                        ui.label(
                            RichText::new(format!("{deg:5.1}°"))
                                .monospace()
                                .size(18.0)
                                .strong()
                                .color(text_main),
                        );
                        if is_moving {
                            ui.label(
                                RichText::new(format!("MOVING +{:.0}°", sensor.activity_delta_rad.to_degrees()))
                                    .monospace()
                                    .size(11.0)
                                    .strong()
                                    .color(accent),
                            );
                        } else {
                            ui.label(RichText::new(&sensor.bus_tag).monospace().size(11.0).color(text_muted));
                        }
                    });
                });

                ui.add_space(10.0);

                // Bottom full-width one-click assign button
                let highlight = is_moving && !is_linked;
                let btn_label = if is_linked {
                    format!("Linked to M{target_motor}")
                } else {
                    format!("Assign to M{target_motor}")
                };
                let btn = egui::Button::new(
                    RichText::new(btn_label).size(12.0).strong().color(if highlight {
                        theme.primary_content()
                    } else if is_linked {
                        success
                    } else {
                        text_main
                    }),
                )
                .fill(if highlight { theme.primary() } else { surface })
                .stroke(Stroke::new(
                    1.0,
                    if highlight {
                        theme.primary()
                    } else if is_linked {
                        success
                    } else {
                        border
                    },
                ))
                .corner_radius(CornerRadius::same(6));

                if ui.add_sized([inner_w, 30.0], btn).clicked() {
                    state.motors[target_motor].assigned_sensor_slot = Some(idx);
                    state.motors[target_motor].assigned_sensor_label = format!("S{idx} · {}", sensor.label);
                    state.dirty = true;
                    worker.send(WorkerCommand::AssignSensorToMotor {
                        node_id: 1,
                        motor_slot: target_motor,
                        sensor_type: sensor.sensor_type_id,
                        bus_addr_or_cs: sensor.bus_addr_or_cs,
                        board_name: state.assign_board_name.clone(),
                        profile_name: state.assign_profile_name.clone(),
                        ini_path: None,
                        save_to_flash: false,
                    });
                }
            });
    });
}
