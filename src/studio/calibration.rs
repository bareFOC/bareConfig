//! Motor Calibration Workspace for Motor Workbench.
//!
//! Provides dedicated routines for:
//! 1. Sensor integrity check (angle dial, magnetic field strength)
//! 2. Automated electrical zero angle alignment (init_foc, pole pairs, direction)
//! 3. Safe closed-loop jog testing (CW / CCW / Stop)
//! 4. Non-volatile calibration persistence (Sector 15 Flash commit)

use egui::{CornerRadius, Frame, Margin, RichText, Stroke, Ui, Vec2};
use crate::engine::worker::{DiscoveredSensorInfo, WorkerCommand, WorkerHandles};
use crate::icons;
use crate::theme::ThemeMode;

#[derive(Debug, Clone)]
pub struct CalibrationState {
    pub discovered_sensors: Vec<DiscoveredSensorInfo>,
    pub scan_in_progress: bool,
    pub scan_status: String,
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
    pub jog_active: i8, // -1 = CCW, 0 = stopped, 1 = CW
    pub nvm_committed: bool,
    pub nvm_message: String,
}

impl Default for CalibrationState {
    fn default() -> Self {
        Self {
            discovered_sensors: Vec::new(),
            scan_in_progress: false,
            scan_status: "Click 'Scan Sensors' to probe I2C/SPI sensors without modifying motor assignments.".to_string(),
            assign_motor_slot: 0,
            assign_board_name: "miniata-stm32h5".to_string(),
            assign_profile_name: "default".to_string(),
            slot_supported_masks: [0x7FFF; 4],
            sensor_angle_rad: 0.0,
            sensor_mag_field: 0.75,
            sensor_mag_ok: true,
            safety_gate_confirmed: false,
            align_in_progress: false,
            align_complete: false,
            discovered_zero_angle: 0.0,
            discovered_direction: 1,
            validated_pole_pairs: 7,
            expected_pole_pairs: 7,
            align_message: "Ready to run automated electrical alignment.".to_string(),
            jog_velocity: 10.0,
            jog_active: 0,
            nvm_committed: false,
            nvm_message: String::new(),
        }
    }
}

pub fn render_calibration(
    state: &mut CalibrationState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
) {
    let bg_card = theme.bg_surface();
    let border_color = theme.border();
    let text_main = theme.text_primary();
    let text_muted = theme.text_muted();
    let accent_cyan = theme.accent_barefoc();
    let success_color = theme.success();
    let warning_color = theme.warning();

    egui::ScrollArea::vertical().show(ui, |ui| {
        ui.horizontal(|ui| {
            icons::render_icon(ui, "check-circle", 20.0, accent_cyan);
            ui.add_space(6.0);
            ui.heading(
                RichText::new("Motor Calibration & Alignment Suite")
                    .size(18.0)
                    .strong()
                    .color(text_main),
            );
        });
        ui.label(
            RichText::new("Automated electrical zero discovery, pole pair validation, safe jog verification, and Sector 15 flash commit.")
                .size(12.0)
                .color(text_muted),
        );
        ui.add_space(10.0);

        // =====================================================================
        // 0. ON-DEMAND SENSOR DISCOVERY & MANUAL SLOT ASSIGNMENT
        // =====================================================================
        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(14))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "radar", 18.0, accent_cyan);
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new("0. On-Demand Sensor Discovery & Slot Assignment")
                            .size(14.0)
                            .strong()
                            .color(text_main),
                    );
                });
                ui.add_space(4.0);
                ui.label(
                    RichText::new(&state.scan_status)
                        .size(11.0)
                        .color(text_muted),
                );
                ui.add_space(8.0);

                ui.horizontal_wrapped(|ui| {
                    let scan_btn = egui::Button::new(
                        RichText::new(if state.scan_in_progress {
                            "Scanning Sensors..."
                        } else {
                            "Scan Sensors"
                        })
                        .strong()
                        .color(theme.primary_content()),
                    )
                    .fill(theme.primary())
                    .stroke(Stroke::new(1.0, border_color))
                    .corner_radius(CornerRadius::same(6));

                    if ui.add_enabled(!state.scan_in_progress, scan_btn).clicked() {
                        state.scan_in_progress = true;
                        state.scan_status = "Probing sensor bus across 50 kHz, 100 kHz, 400 kHz, and 1 MHz...".to_string();
                        worker.send(WorkerCommand::ScanSensors { node_id: 1 });
                    }

                    ui.label(RichText::new("Target Motor Slot:").color(text_muted));
                    let selected_raw_mask = state
                        .slot_supported_masks
                        .get(state.assign_motor_slot)
                        .copied()
                        .unwrap_or(0x7FFF);
                    let (_selected_mask, selected_unlocked) =
                        crate::engine::registers::decode_slot_supported_mask(selected_raw_mask);
                    let selected_label = if selected_unlocked {
                        format!("Motor {}", state.assign_motor_slot)
                    } else {
                        format!("Motor {} (Locked)", state.assign_motor_slot)
                    };
                    egui::ComboBox::from_id_salt("assign_motor_slot_combo")
                        .selected_text(selected_label)
                        .show_ui(ui, |ui| {
                            for slot in 0..4 {
                                let raw = state.slot_supported_masks.get(slot).copied().unwrap_or(0x7FFF);
                                let (_mask, unlocked) =
                                    crate::engine::registers::decode_slot_supported_mask(raw);
                                let label = if unlocked {
                                    format!("Motor {slot}")
                                } else {
                                    format!("Motor {slot} (Locked)")
                                };
                                ui.selectable_value(&mut state.assign_motor_slot, slot, label);
                            }
                        });
                });

                if !state.discovered_sensors.is_empty() {
                    ui.add_space(8.0);
                    let selected_raw_mask = state
                        .slot_supported_masks
                        .get(state.assign_motor_slot)
                        .copied()
                        .unwrap_or(0x7FFF);
                    let (selected_mask, selected_unlocked) =
                        crate::engine::registers::decode_slot_supported_mask(selected_raw_mask);
                    egui::Grid::new("discovered_sensors_grid")
                        .num_columns(4)
                        .spacing(Vec2::new(16.0, 6.0))
                        .show(ui, |ui| {
                            ui.label(RichText::new("Driver").strong().color(text_muted));
                            ui.label(RichText::new("Addr / CS").strong().color(text_muted));
                            ui.label(RichText::new("Max Freq").strong().color(text_muted));
                            ui.label(RichText::new("Manual Action").strong().color(text_muted));
                            ui.end_row();

                            for sensor in &state.discovered_sensors {
                                ui.label(RichText::new(&sensor.sensor_type).strong().color(text_main));
                                ui.label(RichText::new(format!("0x{:02X}", sensor.bus_addr_or_cs)).color(accent_cyan));
                                ui.label(RichText::new(format!("{} kHz", sensor.max_freq_hz / 1000)).color(text_main));
                                let bit = crate::engine::registers::SensorType::try_from(sensor.sensor_type_id)
                                    .map(|t| t.bit())
                                    .unwrap_or(0);
                                let compatible = selected_unlocked && (selected_mask & bit) != 0;
                                let btn_label = if !selected_unlocked {
                                    format!("Motor {} Locked", state.assign_motor_slot)
                                } else if !compatible {
                                    format!("Incompatible (Motor {})", state.assign_motor_slot)
                                } else {
                                    format!("Assign to Motor {}", state.assign_motor_slot)
                                };
                                let assign_btn = egui::Button::new(
                                    RichText::new(btn_label)
                                        .size(11.0)
                                        .strong(),
                                )
                                .corner_radius(CornerRadius::same(4));
                                if ui.add_enabled(compatible, assign_btn).clicked() {
                                    worker.send(WorkerCommand::AssignSensorToMotor {
                                        node_id: 1,
                                        motor_slot: state.assign_motor_slot,
                                        sensor_type: sensor.sensor_type_id,
                                        bus_addr_or_cs: sensor.bus_addr_or_cs,
                                        board_name: state.assign_board_name.clone(),
                                        profile_name: state.assign_profile_name.clone(),
                                        ini_path: None,
                                        save_to_flash: true,
                                    });
                                }
                                ui.end_row();
                            }
                        });
                }
            });

        ui.add_space(10.0);

        // =====================================================================
        // 1. SENSOR INTEGRITY CHECK
        // =====================================================================
        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(14))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "compass", 18.0, accent_cyan);
                    ui.add_space(4.0);
                    ui.label(RichText::new("1. Sensor Integrity Check").size(14.0).strong().color(text_main));
                });
                ui.add_space(6.0);

                egui::Grid::new("sensor_check_grid")
                    .num_columns(4)
                    .spacing(Vec2::new(18.0, 8.0))
                    .show(ui, |ui| {
                        ui.label(RichText::new("Rotor Angle (Rad):").color(text_muted));
                        ui.label(RichText::new(format!("{:.4} rad", state.sensor_angle_rad)).strong().color(text_main));

                        ui.label(RichText::new("Angle (Deg):").color(text_muted));
                        let deg = state.sensor_angle_rad.to_degrees().rem_euclid(360.0);
                        ui.label(RichText::new(format!("{:.1} deg", deg)).strong().color(accent_cyan));
                        ui.end_row();

                        ui.label(RichText::new("Magnetic Field Strength:").color(text_muted));
                        let mag_pct = (state.sensor_mag_field * 100.0).clamp(0.0, 100.0);
                        ui.label(RichText::new(format!("{:.0}%", mag_pct)).strong().color(text_main));

                        ui.label(RichText::new("Magnet Airgap Status:").color(text_muted));
                        let status_text = if state.sensor_mag_ok { "OPTIMAL (OK)" } else { "WEAK / TOO FAR" };
                        let status_col = if state.sensor_mag_ok { success_color } else { warning_color };
                        ui.label(RichText::new(status_text).strong().color(status_col));
                        ui.end_row();
                    });
            });

        ui.add_space(10.0);

        // =====================================================================
        // 2. AUTOMATED ELECTRICAL ZERO ALIGNMENT
        // =====================================================================
        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(14))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "cpu", 18.0, accent_cyan);
                    ui.add_space(4.0);
                    ui.label(RichText::new("2. Automated Electrical Zero Alignment (init_foc)").size(14.0).strong().color(text_main));
                });
                ui.add_space(6.0);
                ui.label(
                    RichText::new("Locks rotor to 0 deg electrical, measures mechanical offset, steps one electrical cycle to discover direction and pole pairs.")
                        .size(11.0)
                        .color(text_muted),
                );
                ui.add_space(8.0);

                ui.checkbox(
                    &mut state.safety_gate_confirmed,
                    RichText::new("Safety Gate: I confirm rotor is free to rotate with zero load attached.").color(text_main),
                );

                ui.add_space(8.0);
                ui.horizontal(|ui| {
                    let btn_text = if state.align_in_progress {
                        "Alignment in Progress..."
                    } else {
                        "Run Electrical Alignment"
                    };

                    let can_run = state.safety_gate_confirmed && !state.align_in_progress;
                    let run_btn = egui::Button::new(
                        RichText::new(btn_text).size(13.0).strong().color(theme.primary_content()),
                    )
                    .fill(if can_run { theme.primary() } else { bg_card })
                    .stroke(Stroke::new(1.0, border_color))
                    .corner_radius(CornerRadius::same(6));

                    if ui.add_enabled(can_run, run_btn).clicked() {
                        state.align_in_progress = true;
                        state.align_message = "Executing init_foc alignment vectors...".to_string();
                        worker.send(WorkerCommand::TriggerElectricalAlignment { node_id: 1 });
                    }
                });

                ui.add_space(10.0);
                ui.separator();
                ui.add_space(8.0);

                ui.label(RichText::new("Discovered Calibration Results:").strong().color(text_main));
                egui::Grid::new("align_results_grid")
                    .num_columns(4)
                    .spacing(Vec2::new(18.0, 6.0))
                    .show(ui, |ui| {
                        ui.label(RichText::new("Electrical Zero:").color(text_muted));
                        ui.label(RichText::new(format!("{:.4} rad ({:.1} deg)", state.discovered_zero_angle, state.discovered_zero_angle.to_degrees())).strong().color(accent_cyan));

                        ui.label(RichText::new("Sensor Direction:").color(text_muted));
                        let dir_str = if state.discovered_direction >= 0 { "CW (+1)" } else { "CCW (-1)" };
                        ui.label(RichText::new(dir_str).strong().color(text_main));
                        ui.end_row();

                        ui.label(RichText::new("Measured Pole Pairs:").color(text_muted));
                        ui.label(RichText::new(format!("{} (Expected: {})", state.validated_pole_pairs, state.expected_pole_pairs)).strong().color(text_main));

                        ui.label(RichText::new("Status:").color(text_muted));
                        let status_col = if state.align_complete { success_color } else { text_muted };
                        ui.label(RichText::new(&state.align_message).strong().color(status_col));
                        ui.end_row();
                    });
            });

        ui.add_space(10.0);

        // =====================================================================
        // 3. SAFE JOG SPIN TEST
        // =====================================================================
        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(14))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "play", 18.0, accent_cyan);
                    ui.add_space(4.0);
                    ui.label(RichText::new("3. Safe Closed-Loop Jog Spin Test").size(14.0).strong().color(text_main));
                });
                ui.add_space(6.0);

                ui.horizontal(|ui| {
                    ui.label(RichText::new("Jog Velocity:").color(text_muted));
                    ui.add(egui::Slider::new(&mut state.jog_velocity, 1.0..=60.0).suffix(" rad/s"));
                });

                ui.add_space(8.0);
                ui.horizontal(|ui| {
                    let ccw_btn = egui::Button::new(RichText::new("Jog CCW (-)").strong().color(text_main))
                        .fill(theme.bg_base())
                        .stroke(Stroke::new(1.0, border_color))
                        .corner_radius(CornerRadius::same(6));

                    if ui.add(ccw_btn).clicked() {
                        state.jog_active = -1;
                        worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: true });
                        worker.send(WorkerCommand::SetGoalVelocity { node_id: 1, velocity: -state.jog_velocity });
                    }

                    let stop_btn = egui::Button::new(RichText::new("STOP / Coast").strong().color(theme.error_content()))
                        .fill(theme.error())
                        .stroke(Stroke::new(1.0, border_color))
                        .corner_radius(CornerRadius::same(6));

                    if ui.add(stop_btn).clicked() {
                        state.jog_active = 0;
                        worker.send(WorkerCommand::SetGoalVelocity { node_id: 1, velocity: 0.0 });
                        worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: false });
                    }

                    let cw_btn = egui::Button::new(RichText::new("Jog CW (+)").strong().color(text_main))
                        .fill(theme.bg_base())
                        .stroke(Stroke::new(1.0, border_color))
                        .corner_radius(CornerRadius::same(6));

                    if ui.add(cw_btn).clicked() {
                        state.jog_active = 1;
                        worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: true });
                        worker.send(WorkerCommand::SetGoalVelocity { node_id: 1, velocity: state.jog_velocity });
                    }

                    ui.add_space(10.0);
                    let jog_label = match state.jog_active {
                        1 => "Jogging CW (+)",
                        -1 => "Jogging CCW (-)",
                        _ => "Stopped / Disarmed",
                    };
                    let jog_col = if state.jog_active != 0 { accent_cyan } else { text_muted };
                    ui.label(RichText::new(jog_label).strong().color(jog_col));
                });
            });

        ui.add_space(10.0);

        // =====================================================================
        // 4. COMMIT CALIBRATION TO NVM FLASH (SECTOR 15)
        // =====================================================================
        Frame::new()
            .fill(bg_card)
            .stroke(Stroke::new(1.0, border_color))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::same(14))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "shield-check", 18.0, success_color);
                    ui.add_space(4.0);
                    ui.label(RichText::new("4. Commit Calibration to NVM Flash (Sector 15)").size(14.0).strong().color(text_main));
                });
                ui.add_space(6.0);
                ui.label(
                    RichText::new("Saves discovered zero offset, direction, pole pairs, and PID gains permanently to Sector 15 flash memory.")
                        .size(11.0)
                        .color(text_muted),
                );
                ui.add_space(8.0);

                let save_btn = egui::Button::new(
                    RichText::new("Save Calibration to Sector 15 Flash").size(13.0).strong().color(theme.primary_content()),
                )
                .fill(theme.primary())
                .stroke(Stroke::new(1.0, border_color))
                .corner_radius(CornerRadius::same(6));

                if ui.add(save_btn).clicked() {
                    worker.send(WorkerCommand::CommitSector15Nvm { node_id: 1 });
                    state.nvm_committed = true;
                    state.nvm_message = "Sector 15 flash committed. Calibration preserved across reboots.".to_string();
                }

                if state.nvm_committed {
                    ui.add_space(6.0);
                    ui.label(RichText::new(&state.nvm_message).strong().color(success_color));
                }
            });
    });
}
