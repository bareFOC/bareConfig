//! Stage 3: Board Setup (Motor Drivers, Live Sensor Bus Monitor, Open-Loop Test & Auto-Alignment).
//!
//! Asymmetric split console separating physical hardware bring-up on the left
//! (per-channel driver settings, deadman open-loop motor nudging, and safety-gated
//! electrical auto-alignment) from a live 4-channel sensor monitor on the right
//! that highlights whichever encoder moves during an open-loop nudge.

use std::f32::consts::{PI, TAU};
use egui::{CornerRadius, Frame, Margin, Pos2, RichText, Stroke, Ui, Vec2};
use crate::engine::registers;
use crate::engine::worker::{DiscoveredSensorInfo, TelemetryData, WorkerCommand, WorkerHandles};
use crate::icons;
use crate::theme::ThemeMode;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalibrationAction {
    None,
    ContinueToDrive,
}

#[derive(Debug, Clone)]
pub struct MotorSlotSetup {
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

impl MotorSlotSetup {
    fn for_slot(slot: usize) -> Self {
        Self {
            pole_pairs: 7,
            phase_resistance: 0.35,
            phase_inductance_mh: 0.18,
            kv_rating: 180.0,
            voltage_align: 1.5,
            pwm_frequency_hz: 24_000,
            assigned_sensor_slot: Some(slot),
            assigned_sensor_label: match slot {
                0 => "S0 · MT6701 (SPI CS0)".to_string(),
                1 => "S1 · AS5600 (I2C 0x36)".to_string(),
                2 => "S2 · TMAG5273 (I2C 0x35)".to_string(),
                _ => "S3 · MT6701 (SPI CS1)".to_string(),
            },
            align_in_progress: false,
            align_complete: false,
            zero_angle_rad: 0.0,
            direction: 1,
            validated_pole_pairs: 7,
            align_message: format!("Ready to align Motor {slot}."),
        }
    }
}

#[derive(Debug, Clone)]
pub struct SensorChannelLive {
    pub slot: usize,
    pub label: String,
    pub sensor_type_id: u8,
    pub bus_addr_or_cs: u8,
    pub present: bool,
    pub angle_rad: f32,
    pub prev_angle_rad: f32,
    pub activity_delta_rad: f32,
    pub mag_field_mt: f32,
}

impl SensorChannelLive {
    fn default_slot(slot: usize) -> Self {
        let (label, sensor_type_id, bus_addr_or_cs, mag_field_mt) = match slot {
            0 => ("MT6701 (SPI CS0)", registers::SensorType::Mt6701 as u8, 0x00, 44.2),
            1 => ("AS5600 (I2C 0x36)", registers::SensorType::As5600 as u8, 0x36, 41.8),
            2 => ("TMAG5273 (I2C 0x35)", registers::SensorType::Tmag5273 as u8, 0x35, 39.5),
            _ => ("MT6701 (SPI CS1)", registers::SensorType::Mt6701 as u8, 0x01, 43.0),
        };
        Self {
            slot,
            label: label.to_string(),
            sensor_type_id,
            bus_addr_or_cs,
            present: true,
            angle_rad: 0.0,
            prev_angle_rad: 0.0,
            activity_delta_rad: 0.0,
            mag_field_mt,
        }
    }

    pub fn is_moving(&self) -> bool {
        self.activity_delta_rad.to_degrees() >= 2.5
    }
}

#[derive(Debug, Clone)]
pub struct CalibrationState {
    pub selected_motor_slot: usize,
    pub motors: [MotorSlotSetup; 4],
    pub sensors: [SensorChannelLive; 4],
    pub show_advanced_driver: bool,
    pub open_loop_voltage: f32,
    pub open_loop_speed: f32,
    pub active_open_loop_motor: Option<usize>,
    pub active_open_loop_dir: i8,

    // Legacy & shared fields used across App / Studio
    pub discovered_sensors: Vec<DiscoveredSensorInfo>,
    pub scan_in_progress: bool,
    pub scan_status: String,
    pub show_manual_sensor_scan: bool,
    pub assign_motor_slot: usize,
    pub assign_board_name: String,
    pub assign_profile_name: String,
    pub slot_supported_masks: [u16; 4],
    pub sensor_angle_rad: f32,
    pub sensor_mag_field: f32,
    pub sensor_mag_ok: bool,
    pub safety_gate_confirmed: bool,
    pub align_in_progress: bool,
    pub align_complete: bool,
    pub discovered_zero_angle: f32,
    pub discovered_direction: i8,
    pub validated_pole_pairs: u8,
    pub expected_pole_pairs: u8,
    pub align_message: String,
    pub jog_velocity: f32,
    pub jog_active: i8,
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
                MotorSlotSetup::for_slot(0),
                MotorSlotSetup::for_slot(1),
                MotorSlotSetup::for_slot(2),
                MotorSlotSetup::for_slot(3),
            ],
            sensors: [
                SensorChannelLive::default_slot(0),
                SensorChannelLive::default_slot(1),
                SensorChannelLive::default_slot(2),
                SensorChannelLive::default_slot(3),
            ],
            show_advanced_driver: false,
            open_loop_voltage: 1.5,
            open_loop_speed: 3.0,
            active_open_loop_motor: None,
            active_open_loop_dir: 0,

            discovered_sensors: Vec::new(),
            scan_in_progress: false,
            scan_status: "Nudge a motor on the left or scan buses to inspect connected encoders.".to_string(),
            show_manual_sensor_scan: false,
            assign_motor_slot: 0,
            assign_board_name: "miniata-stm32h5".to_string(),
            assign_profile_name: "default".to_string(),
            slot_supported_masks: [0x7FFF; 4],
            sensor_angle_rad: 0.0,
            sensor_mag_field: 44.2,
            sensor_mag_ok: true,
            safety_gate_confirmed: false,
            align_in_progress: false,
            align_complete: false,
            discovered_zero_angle: 0.0,
            discovered_direction: 1,
            validated_pole_pairs: 7,
            expected_pole_pairs: 7,
            align_message: "Ready to run auto-alignment.".to_string(),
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
            // Accumulate visible movement with smooth decay (~0.8s persistence)
            s.activity_delta_rad = (s.activity_delta_rad * 0.93 + diff).min(TAU);
            if data.sensor_mag_fields[i] > 0.0 {
                s.mag_field_mt = data.sensor_mag_fields[i];
            }
        }
    }

    pub fn apply_discovered_sensors(&mut self, discovered: Vec<DiscoveredSensorInfo>) {
        self.scan_in_progress = false;
        self.scan_status = format!(
            "Detected {} encoder(s). Nudge a motor to verify which sensor moves.",
            discovered.len()
        );
        for (idx, info) in discovered.iter().take(4).enumerate() {
            let s = &mut self.sensors[idx];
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

    pub fn most_active_sensor(&self) -> Option<usize> {
        self.sensors
            .iter()
            .filter(|s| s.present && s.is_moving())
            .max_by(|a, b| {
                a.activity_delta_rad
                    .partial_cmp(&b.activity_delta_rad)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .map(|s| s.slot)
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
            "Saved driver setup to board flash and {}.{}.ini",
            self.assign_board_name, self.assign_profile_name
        );
        self.nvm_message = self.save_status.clone();
    }
}

pub fn render_calibration(
    state: &mut CalibrationState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
) -> CalibrationAction {
    let mut action = CalibrationAction::None;
    let bg_card = theme.base_200();
    let border_color = theme.base_300();
    let text_main = theme.base_content();
    let text_muted = theme.text_muted();
    let accent_cyan = theme.accent_barefoc();
    let success_color = theme.success();
    let warning_color = theme.warning();

    egui::ScrollArea::vertical()
        .auto_shrink([false, false])
        .show(ui, |ui| {
            // Stage Header
            ui.horizontal_wrapped(|ui| {
                icons::render_icon(ui, "settings", 20.0, theme.primary());
                ui.add_space(4.0);
                ui.label(
                    RichText::new("Board Setup")
                        .size(19.0)
                        .strong()
                        .color(text_main),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let cal_count = state.motors.iter().filter(|m| m.align_complete).count();
                    let summary = if cal_count > 0 {
                        format!("{cal_count} of 4 motors calibrated")
                    } else {
                        "Select a motor below to test and align".to_string()
                    };
                    ui.label(
                        RichText::new(summary)
                            .size(12.0)
                            .color(if cal_count > 0 { success_color } else { text_muted }),
                    );
                });
            });
            ui.add_space(2.0);
            ui.label(
                RichText::new("Set up motor drivers, nudge each motor in open-loop to verify which sensor responds, and run electrical auto-alignment before building joints.")
                    .size(12.5)
                    .color(text_muted),
            );
            ui.add_space(12.0);

            // Asymmetric Split Console (58% Left Motor Bring-up / 42% Right Live 4-Sensor Monitor)
            let avail_w = ui.available_width().max(320.0);
            let split_two_col = avail_w >= 860.0;

            if split_two_col {
                let left_w = (avail_w * 0.57).max(440.0);
                let right_w = (avail_w - left_w - 14.0).max(320.0);
                ui.horizontal_top(|ui| {
                    ui.allocate_ui(Vec2::new(left_w, 0.0), |ui| {
                        render_motor_driver_column(
                            state,
                            ui,
                            worker,
                            theme,
                            bg_card,
                            border_color,
                            text_main,
                            text_muted,
                            accent_cyan,
                            success_color,
                            warning_color,
                        );
                    });
                    ui.add_space(14.0);
                    ui.allocate_ui(Vec2::new(right_w, 0.0), |ui| {
                        render_live_sensor_monitor_column(
                            state,
                            ui,
                            worker,
                            theme,
                            bg_card,
                            border_color,
                            text_main,
                            text_muted,
                            accent_cyan,
                            success_color,
                            warning_color,
                        );
                    });
                });
            } else {
                render_motor_driver_column(
                    state,
                    ui,
                    worker,
                    theme,
                    bg_card,
                    border_color,
                    text_main,
                    text_muted,
                    accent_cyan,
                    success_color,
                    warning_color,
                );
                ui.add_space(12.0);
                render_live_sensor_monitor_column(
                    state,
                    ui,
                    worker,
                    theme,
                    bg_card,
                    border_color,
                    text_main,
                    text_muted,
                    accent_cyan,
                    success_color,
                    warning_color,
                );
            }

            ui.add_space(14.0);

            // Unified Footer Bar: Save to Board & Profile + Continue to 4. Joints & Drive
            Frame::new()
                .fill(bg_card)
                .stroke(Stroke::new(1.0, border_color))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::symmetric(16, 12))
                .show(ui, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        let save_label = if state.dirty {
                            "Save to Board & Profile *"
                        } else {
                            "Save to Board & Profile"
                        };
                        let save_btn = egui::Button::new(
                            RichText::new(save_label)
                                .size(13.0)
                                .strong()
                                .color(if state.dirty {
                                    theme.primary_content()
                                } else {
                                    text_main
                                }),
                        )
                        .fill(if state.dirty {
                            theme.primary()
                        } else {
                            theme.base_100()
                        })
                        .stroke(Stroke::new(
                            1.0,
                            if state.dirty { theme.primary() } else { border_color },
                        ))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([200.0, 36.0], save_btn).clicked() {
                            state.save_board_and_profile(worker);
                        }

                        if !state.save_status.is_empty() {
                            ui.add_space(8.0);
                            ui.label(
                                RichText::new(&state.save_status)
                                    .size(12.0)
                                    .color(success_color),
                            );
                        } else {
                            ui.add_space(8.0);
                            ui.label(
                                RichText::new("Writes motor parameters & calibration to flash NVM and runtime INI.")
                                    .size(11.5)
                                    .color(text_muted),
                            );
                        }

                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            let next_btn = egui::Button::new(
                                RichText::new("Continue to 4. Joints & Drive")
                                    .size(13.0)
                                    .strong()
                                    .color(theme.primary_content()),
                            )
                            .fill(theme.primary())
                            .stroke(Stroke::new(1.0, theme.primary()))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([210.0, 36.0], next_btn).clicked() {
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
fn render_motor_driver_column(
    state: &mut CalibrationState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
    bg_card: egui::Color32,
    border_color: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    accent_cyan: egui::Color32,
    success_color: egui::Color32,
    warning_color: egui::Color32,
) {
    // Motor Slot Selector Strip (M0..M3)
    Frame::new()
        .fill(bg_card)
        .stroke(Stroke::new(1.0, border_color))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::symmetric(12, 10))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new("Motor Channel")
                        .size(12.5)
                        .strong()
                        .color(text_muted),
                );
                ui.add_space(6.0);
                for slot in 0..4 {
                    let selected = state.selected_motor_slot == slot;
                    let calibrated = state.motors[slot].align_complete;
                    let label = if calibrated {
                        format!("M{slot} · Ready")
                    } else {
                        format!("M{slot}")
                    };
                    let fill = if selected { theme.primary() } else { theme.base_100() };
                    let fg = if selected {
                        theme.primary_content()
                    } else if calibrated {
                        success_color
                    } else {
                        text_main
                    };
                    let btn = egui::Button::new(RichText::new(label).size(12.5).strong().color(fg))
                        .fill(fill)
                        .stroke(Stroke::new(1.0, if selected { theme.primary() } else { border_color }))
                        .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([92.0, 32.0], btn).clicked() {
                        if state.selected_motor_slot != slot {
                            state.stop_open_loop(worker);
                            state.selected_motor_slot = slot;
                            state.assign_motor_slot = slot;
                        }
                    }
                }
            });
        });

    ui.add_space(10.0);

    let slot = state.selected_motor_slot.min(3);

    // CARD 1: MOTOR & DRIVER BASICS
    Frame::new()
        .fill(bg_card)
        .stroke(Stroke::new(1.0, border_color))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::same(16))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.horizontal(|ui| {
                icons::render_icon(ui, "cpu", 17.0, accent_cyan);
                ui.add_space(4.0);
                ui.label(
                    RichText::new(format!("1. Motor {slot} Driver Basics"))
                        .size(14.5)
                        .strong()
                        .color(text_main),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(
                        RichText::new(&state.motors[slot].assigned_sensor_label)
                            .size(11.5)
                            .monospace()
                            .color(text_muted),
                    );
                });
            });
            ui.add_space(10.0);

            let mut changed = false;
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("Pole Pairs").size(12.5).color(text_muted));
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
                for preset_pp in [7u16, 11, 14] {
                    let active = state.motors[slot].pole_pairs == preset_pp;
                    let b = egui::Button::new(
                        RichText::new(format!("{preset_pp} PP"))
                            .size(11.5)
                            .color(if active { theme.primary_content() } else { text_main }),
                    )
                    .fill(if active { theme.primary() } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if active { theme.primary() } else { border_color }))
                    .corner_radius(CornerRadius::same(5));
                    if ui.add_sized([50.0, 26.0], b).clicked() {
                        state.motors[slot].pole_pairs = preset_pp;
                        changed = true;
                    }
                }

                ui.add_space(10.0);
                ui.label(RichText::new("Align Voltage").size(12.5).color(text_muted));
                if ui
                    .add(
                        egui::DragValue::new(&mut state.motors[slot].voltage_align)
                            .range(0.5..=6.0)
                            .speed(0.1)
                            .suffix(" V"),
                    )
                    .changed()
                {
                    changed = true;
                }
            });

            ui.add_space(8.0);
            let adv_label = if state.show_advanced_driver {
                "Hide Advanced Driver Settings"
            } else {
                "Advanced Driver Settings (R, L, KV, PWM)"
            };
            if ui
                .button(RichText::new(adv_label).size(11.5).color(text_muted))
                .clicked()
            {
                state.show_advanced_driver = !state.show_advanced_driver;
            }

            if state.show_advanced_driver {
                ui.add_space(8.0);
                egui::Grid::new(format!("motor_adv_grid_{slot}"))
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
        });

    ui.add_space(10.0);

    // CARD 2: OPEN-LOOP TEST SPIN (DEADMAN HOLD)
    Frame::new()
        .fill(bg_card)
        .stroke(Stroke::new(
            1.0,
            if state.active_open_loop_motor == Some(slot) {
                accent_cyan
            } else {
                border_color
            },
        ))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::same(16))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.horizontal(|ui| {
                icons::render_icon(ui, "bolt", 17.0, warning_color);
                ui.add_space(4.0);
                ui.label(
                    RichText::new(format!("2. Open-Loop Test Spin (Motor {slot})"))
                        .size(14.5)
                        .strong()
                        .color(text_main),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let status = if state.active_open_loop_motor == Some(slot) {
                        if state.active_open_loop_dir < 0 {
                            "Spinning CCW"
                        } else {
                            "Spinning CW"
                        }
                    } else {
                        "Idle · Hold button to nudge"
                    };
                    ui.label(
                        RichText::new(status)
                            .size(11.5)
                            .color(if state.active_open_loop_motor == Some(slot) {
                                accent_cyan
                            } else {
                                text_muted
                            }),
                    );
                });
            });
            ui.add_space(4.0);
            ui.label(
                RichText::new("Spin the motor gently without an encoder. Watch the Live Sensor Monitor on the right to see which encoder moves and assign it in one click.")
                    .size(12.0)
                    .color(text_muted),
            );
            ui.add_space(10.0);

            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("Voltage").size(12.0).color(text_muted));
                ui.add(
                    egui::Slider::new(&mut state.open_loop_voltage, 0.5..=6.0)
                        .step_by(0.1)
                        .suffix(" V"),
                );
                ui.add_space(8.0);
                ui.label(RichText::new("Speed").size(12.0).color(text_muted));
                ui.add(
                    egui::Slider::new(&mut state.open_loop_speed, 0.5..=15.0)
                        .step_by(0.5)
                        .suffix(" rad/s"),
                );
            });
            ui.add_space(10.0);

            let mut desired_dir: i8 = 0;
            ui.horizontal_wrapped(|ui| {
                let ccw_active = state.active_open_loop_motor == Some(slot) && state.active_open_loop_dir == -1;
                let ccw_btn = egui::Button::new(
                    RichText::new("Hold CCW")
                        .size(12.5)
                        .strong()
                        .color(if ccw_active { theme.primary_content() } else { text_main }),
                )
                .fill(if ccw_active { accent_cyan } else { theme.base_100() })
                .stroke(Stroke::new(1.0, if ccw_active { accent_cyan } else { border_color }))
                .corner_radius(CornerRadius::same(6));
                let ccw_resp = ui.add_sized([118.0, 36.0], ccw_btn);
                if ccw_resp.is_pointer_button_down_on() {
                    desired_dir = -1;
                }

                let stop_btn = egui::Button::new(
                    RichText::new("STOP")
                        .size(12.5)
                        .strong()
                        .color(theme.error()),
                )
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, theme.error()))
                .corner_radius(CornerRadius::same(6));
                if ui.add_sized([82.0, 36.0], stop_btn).clicked() {
                    desired_dir = 0;
                    state.stop_open_loop(worker);
                }

                let cw_active = state.active_open_loop_motor == Some(slot) && state.active_open_loop_dir == 1;
                let cw_btn = egui::Button::new(
                    RichText::new("Hold CW")
                        .size(12.5)
                        .strong()
                        .color(if cw_active { theme.primary_content() } else { text_main }),
                )
                .fill(if cw_active { accent_cyan } else { theme.base_100() })
                .stroke(Stroke::new(1.0, if cw_active { accent_cyan } else { border_color }))
                .corner_radius(CornerRadius::same(6));
                let cw_resp = ui.add_sized([118.0, 36.0], cw_btn);
                if cw_resp.is_pointer_button_down_on() {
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
        });

    ui.add_space(10.0);

    // CARD 3: ELECTRICAL AUTO-ALIGNMENT
    Frame::new()
        .fill(bg_card)
        .stroke(Stroke::new(
            1.0,
            if state.motors[slot].align_complete {
                success_color
            } else {
                border_color
            },
        ))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::same(16))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.horizontal(|ui| {
                icons::render_icon(ui, "shield-check", 17.0, theme.primary());
                ui.add_space(4.0);
                ui.label(
                    RichText::new(format!("3. Electrical Auto-Alignment (Motor {slot})"))
                        .size(14.5)
                        .strong()
                        .color(text_main),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let (badge, col) = if state.motors[slot].align_complete {
                        ("Calibrated", success_color)
                    } else if state.motors[slot].align_in_progress {
                        ("Aligning...", warning_color)
                    } else {
                        ("Needs Alignment", text_muted)
                    };
                    ui.label(RichText::new(badge).size(12.0).strong().color(col));
                });
            });
            ui.add_space(4.0);
            ui.label(
                RichText::new("Finds the electrical zero offset, checks encoder direction, and verifies pole pairs for this motor.")
                    .size(12.0)
                    .color(text_muted),
            );
            ui.add_space(10.0);

            ui.checkbox(
                &mut state.safety_gate_confirmed,
                RichText::new("I confirm the motor shaft is clear and safe to spin freely.")
                    .size(12.5)
                    .color(text_main),
            );
            ui.add_space(8.0);

            ui.horizontal_wrapped(|ui| {
                let align_enabled = state.safety_gate_confirmed && !state.motors[slot].align_in_progress;
                let align_label = if state.motors[slot].align_in_progress {
                    "Aligning Motor..."
                } else if state.motors[slot].align_complete {
                    "Re-Run Auto-Alignment"
                } else {
                    "Run Auto-Alignment"
                };
                let align_btn = egui::Button::new(
                    RichText::new(align_label)
                        .size(13.0)
                        .strong()
                        .color(if align_enabled {
                            theme.primary_content()
                        } else {
                            text_muted
                        }),
                )
                .fill(if align_enabled {
                    theme.primary()
                } else {
                    theme.base_100()
                })
                .stroke(Stroke::new(
                    1.0,
                    if align_enabled { theme.primary() } else { border_color },
                ))
                .corner_radius(CornerRadius::same(6));

                if ui.add_enabled(align_enabled, align_btn).clicked() {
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
                            "Zero: {:.1} deg  ·  Dir: {}  ·  {} PP",
                            m.zero_angle_rad.to_degrees(),
                            dir_str,
                            m.validated_pole_pairs
                        ))
                        .monospace()
                        .size(12.0)
                        .color(success_color),
                    );
                }
            });
        });
}

#[allow(clippy::too_many_arguments)]
fn render_live_sensor_monitor_column(
    state: &mut CalibrationState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
    bg_card: egui::Color32,
    border_color: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    accent_cyan: egui::Color32,
    success_color: egui::Color32,
    warning_color: egui::Color32,
) {
    let target_motor = state.selected_motor_slot.min(3);

    Frame::new()
        .fill(bg_card)
        .stroke(Stroke::new(1.0, border_color))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::same(16))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.horizontal(|ui| {
                icons::render_icon(ui, "compass", 18.0, accent_cyan);
                ui.add_space(4.0);
                ui.label(
                    RichText::new("Live Sensor Monitor")
                        .size(15.0)
                        .strong()
                        .color(text_main),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let scan_label = if state.scan_in_progress {
                        "Scanning..."
                    } else {
                        "Scan Buses"
                    };
                    let scan_btn = egui::Button::new(
                        RichText::new(scan_label).size(12.0).strong().color(text_main),
                    )
                    .fill(theme.base_100())
                    .stroke(Stroke::new(1.0, border_color))
                    .corner_radius(CornerRadius::same(6));
                    if ui
                        .add_enabled(!state.scan_in_progress, scan_btn)
                        .clicked()
                    {
                        state.scan_in_progress = true;
                        state.scan_status = "Scanning I2C & SPI sensor buses...".to_string();
                        worker.send(WorkerCommand::ScanSensors { node_id: 1 });
                    }
                });
            });
            ui.add_space(4.0);
            ui.label(RichText::new(&state.scan_status).size(11.5).color(text_muted));
            ui.add_space(10.0);

            for idx in 0..4 {
                let sensor = state.sensors[idx].clone();
                let is_moving = sensor.is_moving();
                let is_assigned_here = state.motors[target_motor].assigned_sensor_slot == Some(idx);
                let row_border = if is_moving {
                    accent_cyan
                } else if is_assigned_here {
                    success_color
                } else {
                    border_color
                };

                Frame::new()
                    .fill(theme.base_100())
                    .stroke(Stroke::new(1.0, row_border))
                    .corner_radius(CornerRadius::same(6))
                    .inner_margin(Margin::symmetric(12, 10))
                    .show(ui, |ui| {
                        ui.set_min_width(ui.available_width());
                        ui.horizontal(|ui| {
                            // 48x48 Live Encoder Dial
                            let (dial_rect, _) =
                                ui.allocate_exact_size(Vec2::splat(48.0), egui::Sense::hover());
                            let painter = ui.painter();
                            let center = dial_rect.center();
                            let radius = 21.0;
                            painter.circle_filled(center, radius, bg_card);
                            painter.circle_stroke(center, radius, Stroke::new(1.5, row_border));
                            let needle_col = if is_moving { accent_cyan } else { theme.primary() };
                            let tip = Pos2::new(
                                center.x + (radius - 3.0) * sensor.angle_rad.cos(),
                                center.y + (radius - 3.0) * sensor.angle_rad.sin(),
                            );
                            painter.line_segment([center, tip], Stroke::new(2.2, needle_col));
                            painter.circle_filled(center, 2.5, text_main);

                            ui.add_space(6.0);

                            ui.vertical(|ui| {
                                ui.horizontal_wrapped(|ui| {
                                    ui.label(
                                        RichText::new(format!("Sensor {idx}"))
                                            .size(13.0)
                                            .strong()
                                            .color(text_main),
                                    );
                                    ui.label(
                                        RichText::new(format!("· {}", sensor.label))
                                            .size(11.5)
                                            .color(text_muted),
                                    );
                                });

                                let deg = sensor.angle_rad.to_degrees().rem_euclid(360.0);
                                let mag_ok = sensor.mag_field_mt >= 15.0;
                                ui.horizontal_wrapped(|ui| {
                                    ui.label(
                                        RichText::new(format!("{deg:5.1} deg"))
                                            .monospace()
                                            .size(13.0)
                                            .strong()
                                            .color(text_main),
                                    );
                                    ui.label(
                                        RichText::new(format!(
                                            "· {:.1} mT {}",
                                            sensor.mag_field_mt,
                                            if mag_ok { "Good" } else { "Weak" }
                                        ))
                                        .size(11.5)
                                        .color(if mag_ok { text_muted } else { warning_color }),
                                    );
                                });

                                if is_moving {
                                    ui.label(
                                        RichText::new(format!(
                                            "Moving  Delta {:.1} deg",
                                            sensor.activity_delta_rad.to_degrees()
                                        ))
                                        .monospace()
                                        .size(11.5)
                                        .strong()
                                        .color(accent_cyan),
                                    );
                                } else if is_assigned_here {
                                    ui.label(
                                        RichText::new(format!("Assigned to Motor {target_motor}"))
                                            .size(11.5)
                                            .strong()
                                            .color(success_color),
                                    );
                                }
                            });

                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    let btn_label = if is_assigned_here {
                                        format!("Linked M{target_motor}")
                                    } else {
                                        format!("Assign M{target_motor}")
                                    };
                                    let highlight = is_moving && !is_assigned_here;
                                    let btn = egui::Button::new(
                                        RichText::new(btn_label).size(11.5).strong().color(
                                            if highlight {
                                                theme.primary_content()
                                            } else if is_assigned_here {
                                                success_color
                                            } else {
                                                text_main
                                            },
                                        ),
                                    )
                                    .fill(if highlight {
                                        theme.primary()
                                    } else {
                                        bg_card
                                    })
                                    .stroke(Stroke::new(
                                        1.0,
                                        if highlight {
                                            theme.primary()
                                        } else if is_assigned_here {
                                            success_color
                                        } else {
                                            border_color
                                        },
                                    ))
                                    .corner_radius(CornerRadius::same(6));

                                    if ui.add_sized([86.0, 30.0], btn).clicked() {
                                        state.motors[target_motor].assigned_sensor_slot = Some(idx);
                                        state.motors[target_motor].assigned_sensor_label =
                                            format!("S{idx} · {}", sensor.label);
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
                                },
                            );
                        });
                    });
                ui.add_space(6.0);
            }
        });
}
