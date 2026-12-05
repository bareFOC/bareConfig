//! Stage 3: Linear 3-Step Motor Calibration & Alignment Flow.
//!
//! Guides users cleanly through:
//! 1. Checking the position sensor (live rotor dial + collapsible manual bus scan)
//! 2. Running safety-gated automated electrical alignment
//! 3. Safe speed-preset test spin & saving calibration permanently to board flash

use egui::{CornerRadius, Frame, Margin, Pos2, RichText, Stroke, Ui, Vec2};
use crate::engine::worker::{DiscoveredSensorInfo, WorkerCommand, WorkerHandles};
use crate::icons;
use crate::theme::ThemeMode;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalibrationAction {
    None,
    ContinueToDrive,
}

#[derive(Debug, Clone)]
pub struct CalibrationState {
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
    pub jog_active: i8, // -1 = CCW, 0 = stopped, 1 = CW
    pub nvm_committed: bool,
    pub nvm_message: String,
}

impl Default for CalibrationState {
    fn default() -> Self {
        Self {
            discovered_sensors: Vec::new(),
            scan_in_progress: false,
            scan_status: "Scan I2C/SPI sensor buses to detect connected encoders.".to_string(),
            show_manual_sensor_scan: false,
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
            align_message: "Ready to run auto-alignment.".to_string(),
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
) -> CalibrationAction {
    let mut action = CalibrationAction::None;
    let bg_card = theme.bg_surface();
    let border_color = theme.border();
    let text_main = theme.text_primary();
    let text_muted = theme.text_muted();
    let accent_cyan = theme.accent_barefoc();
    let success_color = theme.success();
    let warning_color = theme.warning();

    egui::ScrollArea::vertical()
        .auto_shrink([false, false])
        .show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                icons::render_icon(ui, "check-circle", 20.0, theme.primary());
                ui.add_space(4.0);
                ui.label(
                    RichText::new("Calibrate Your Motor")
                        .size(19.0)
                        .strong()
                        .color(text_main),
                );
            });
            ui.add_space(2.0);
            ui.label(
                RichText::new("Follow these three quick steps to verify your encoder, align electrical zero, and save calibration to the board.")
                    .size(12.5)
                    .color(text_muted),
            );
            ui.add_space(12.0);

            // =================================================================
            // STEP 1: CHECK POSITION SENSOR
            // =================================================================
            Frame::new()
                .fill(bg_card)
                .stroke(Stroke::new(
                    1.0,
                    if state.sensor_mag_ok { border_color } else { warning_color },
                ))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::same(16))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        icons::render_icon(ui, "compass", 18.0, accent_cyan);
                        ui.add_space(4.0);
                        ui.label(
                            RichText::new("Step 1. Check Position Sensor")
                                .size(15.0)
                                .strong()
                                .color(text_main),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            let (badge, col) = if state.sensor_mag_ok {
                                ("Sensor OK", success_color)
                            } else {
                                ("Check Magnet", warning_color)
                            };
                            ui.label(RichText::new(badge).size(12.0).strong().color(col));
                        });
                    });
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new("Gently turn the motor shaft by hand and confirm the dial rotates smoothly.")
                            .size(12.5)
                            .color(text_muted),
                    );
                    ui.add_space(10.0);

                    ui.horizontal_wrapped(|ui| {
                        // Live 68x68 Sensor Rotor Dial
                        let (dial_rect, _) = ui.allocate_exact_size(Vec2::splat(68.0), egui::Sense::hover());
                        let painter = ui.painter();
                        let center = dial_rect.center();
                        let radius = 30.0;
                        painter.circle_filled(center, radius, theme.base_100());
                        painter.circle_stroke(center, radius, Stroke::new(1.5, border_color));
                        for tick in 0..8 {
                            let a = (tick as f32) * std::f32::consts::FRAC_PI_4;
                            let p0 = Pos2::new(center.x + (radius - 4.0) * a.cos(), center.y + (radius - 4.0) * a.sin());
                            let p1 = Pos2::new(center.x + radius * a.cos(), center.y + radius * a.sin());
                            painter.line_segment([p0, p1], Stroke::new(1.0, border_color));
                        }
                        let tip = Pos2::new(
                            center.x + (radius - 5.0) * state.sensor_angle_rad.cos(),
                            center.y + (radius - 5.0) * state.sensor_angle_rad.sin(),
                        );
                        painter.line_segment([center, tip], Stroke::new(2.5, accent_cyan));
                        painter.circle_filled(center, 3.0, text_main);

                        ui.add_space(12.0);
                        let deg = state.sensor_angle_rad.to_degrees().rem_euclid(360.0);
                        let mag_pct = (state.sensor_mag_field * 100.0).clamp(0.0, 100.0);
                        egui::Grid::new("sensor_check_grid")
                            .num_columns(4)
                            .spacing(Vec2::new(18.0, 8.0))
                            .show(ui, |ui| {
                                ui.label(RichText::new("Angle:").color(text_muted));
                                ui.label(
                                    RichText::new(format!("{deg:5.1} deg"))
                                        .monospace()
                                        .strong()
                                        .color(accent_cyan),
                                );
                                ui.label(RichText::new("Radians:").color(text_muted));
                                ui.label(
                                    RichText::new(format!("{:.3} rad", state.sensor_angle_rad))
                                        .monospace()
                                        .color(text_main),
                                );
                                ui.end_row();

                                ui.label(RichText::new("Magnet Field:").color(text_muted));
                                ui.label(
                                    RichText::new(format!("{mag_pct:.0}%"))
                                        .monospace()
                                        .strong()
                                        .color(text_main),
                                );
                                ui.label(RichText::new("Airgap:").color(text_muted));
                                let status_text = if state.sensor_mag_ok { "Optimal" } else { "Too Weak / Far" };
                                let status_col = if state.sensor_mag_ok { success_color } else { warning_color };
                                ui.label(RichText::new(status_text).strong().color(status_col));
                                ui.end_row();
                            });
                    });

                    ui.add_space(10.0);
                    let scan_toggle_text = if state.show_manual_sensor_scan {
                        "Hide Manual Sensor Discovery"
                    } else {
                        "Sensor not responding? Scan & assign manually"
                    };
                    if ui
                        .add(
                            egui::Button::new(RichText::new(scan_toggle_text).size(12.0).color(theme.info()))
                                .fill(theme.base_100())
                                .stroke(Stroke::new(1.0, border_color))
                                .corner_radius(CornerRadius::same(6)),
                        )
                        .clicked()
                    {
                        state.show_manual_sensor_scan = !state.show_manual_sensor_scan;
                    }

                    if state.show_manual_sensor_scan {
                        ui.add_space(8.0);
                        ui.separator();
                        ui.add_space(8.0);
                        ui.label(RichText::new(&state.scan_status).size(12.0).color(text_muted));
                        ui.add_space(6.0);

                        ui.horizontal_wrapped(|ui| {
                            let scan_btn = egui::Button::new(
                                RichText::new(if state.scan_in_progress {
                                    "Scanning..."
                                } else {
                                    "Scan Sensor Bus"
                                })
                                .size(12.5)
                                .strong()
                                .color(text_main),
                            )
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, border_color))
                            .corner_radius(CornerRadius::same(6));

                            if ui.add_enabled(!state.scan_in_progress, scan_btn).clicked() {
                                state.scan_in_progress = true;
                                state.scan_status = "Probing I2C/SPI sensor buses...".to_string();
                                worker.send(WorkerCommand::ScanSensors { node_id: 1 });
                            }

                            ui.label(RichText::new("Motor Slot:").color(text_muted));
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
                                    ui.label(RichText::new("Sensor").strong().color(text_muted));
                                    ui.label(RichText::new("Addr / CS").strong().color(text_muted));
                                    ui.label(RichText::new("Max Speed").strong().color(text_muted));
                                    ui.label(RichText::new("Action").strong().color(text_muted));
                                    ui.end_row();

                                    for sensor in &state.discovered_sensors {
                                        ui.label(RichText::new(&sensor.sensor_type).strong().color(text_main));
                                        ui.label(
                                            RichText::new(format!("0x{:02X}", sensor.bus_addr_or_cs))
                                                .monospace()
                                                .color(accent_cyan),
                                        );
                                        ui.label(
                                            RichText::new(format!("{} kHz", sensor.max_freq_hz / 1000))
                                                .monospace()
                                                .color(text_main),
                                        );
                                        let bit = crate::engine::registers::SensorType::try_from(sensor.sensor_type_id)
                                            .map(|t| t.bit())
                                            .unwrap_or(0);
                                        let compatible = selected_unlocked && (selected_mask & bit) != 0;
                                        let btn_label = if !selected_unlocked {
                                            format!("Motor {} Locked", state.assign_motor_slot)
                                        } else if !compatible {
                                            format!("Incompatible (M{})", state.assign_motor_slot)
                                        } else {
                                            format!("Assign to Motor {}", state.assign_motor_slot)
                                        };
                                        let assign_btn = egui::Button::new(RichText::new(btn_label).size(11.5).strong())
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
                    }
                });

            ui.add_space(10.0);

            // =================================================================
            // STEP 2: AUTO-ALIGN MOTOR
            // =================================================================
            Frame::new()
                .fill(bg_card)
                .stroke(Stroke::new(
                    if state.align_complete { 1.2 } else { 1.0 },
                    if state.align_complete { success_color } else { border_color },
                ))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::same(16))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        icons::render_icon(ui, "cpu", 18.0, theme.primary());
                        ui.add_space(4.0);
                        ui.label(
                            RichText::new("Step 2. Auto-Align Motor")
                                .size(15.0)
                                .strong()
                                .color(text_main),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if state.align_complete {
                                ui.label(RichText::new("Aligned").size(12.0).strong().color(success_color));
                            } else if state.align_in_progress {
                                ui.label(RichText::new("Aligning...").size(12.0).strong().color(theme.info()));
                            } else {
                                ui.label(RichText::new("Required").size(12.0).color(text_muted));
                            }
                        });
                    });
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new("Automatically measures electrical zero angle, sensor spin direction, and pole pairs. The shaft will twitch gently.")
                            .size(12.5)
                            .color(text_muted),
                    );
                    ui.add_space(10.0);

                    ui.checkbox(
                        &mut state.safety_gate_confirmed,
                        RichText::new("Safety check: the motor shaft is clear and free to rotate with no load attached.")
                            .size(13.0)
                            .color(text_main),
                    );

                    ui.add_space(10.0);
                    ui.horizontal_wrapped(|ui| {
                        let btn_text = if state.align_in_progress {
                            "Running Auto-Alignment..."
                        } else if state.align_complete {
                            "Re-Run Auto-Alignment"
                        } else {
                            "Run Auto-Alignment"
                        };

                        let can_run = state.safety_gate_confirmed && !state.align_in_progress;
                        let run_btn = egui::Button::new(
                            RichText::new(btn_text)
                                .size(13.0)
                                .strong()
                                .color(if can_run { theme.primary_content() } else { text_muted }),
                        )
                        .fill(if can_run { theme.primary() } else { theme.base_100() })
                        .stroke(Stroke::new(1.0, if can_run { theme.primary() } else { border_color }))
                        .corner_radius(CornerRadius::same(6));

                        if ui.add_enabled(can_run, run_btn).clicked() {
                            state.align_in_progress = true;
                            state.align_message = "Measuring electrical zero angle and direction...".to_string();
                            worker.send(WorkerCommand::TriggerElectricalAlignment { node_id: 1 });
                        }

                        if !state.safety_gate_confirmed {
                            ui.label(
                                RichText::new("Confirm the safety check above to enable alignment.")
                                    .size(11.5)
                                    .color(text_muted),
                            );
                        }
                    });

                    if state.align_complete || state.align_in_progress {
                        ui.add_space(10.0);
                        ui.separator();
                        ui.add_space(8.0);
                        egui::Grid::new("align_results_grid")
                            .num_columns(6)
                            .spacing(Vec2::new(16.0, 6.0))
                            .show(ui, |ui| {
                                ui.label(RichText::new("Zero Offset:").color(text_muted));
                                ui.label(
                                    RichText::new(format!(
                                        "{:.1} deg ({:.3} rad)",
                                        state.discovered_zero_angle.to_degrees(),
                                        state.discovered_zero_angle
                                    ))
                                    .monospace()
                                    .strong()
                                    .color(accent_cyan),
                                );

                                ui.label(RichText::new("Direction:").color(text_muted));
                                let dir_str = if state.discovered_direction >= 0 { "CW (+1)" } else { "CCW (-1)" };
                                ui.label(RichText::new(dir_str).monospace().strong().color(text_main));

                                ui.label(RichText::new("Pole Pairs:").color(text_muted));
                                ui.label(
                                    RichText::new(format!("{}", state.validated_pole_pairs))
                                        .monospace()
                                        .strong()
                                        .color(text_main),
                                );
                                ui.end_row();
                            });
                        ui.add_space(4.0);
                        ui.label(
                            RichText::new(&state.align_message)
                                .size(12.0)
                                .color(if state.align_complete { success_color } else { text_muted }),
                        );
                    }
                });

            ui.add_space(10.0);

            // =================================================================
            // STEP 3: TEST SPIN & SAVE CALIBRATION
            // =================================================================
            Frame::new()
                .fill(bg_card)
                .stroke(Stroke::new(
                    if state.nvm_committed { 1.2 } else { 1.0 },
                    if state.nvm_committed { success_color } else { border_color },
                ))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::same(16))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        icons::render_icon(ui, "play", 18.0, theme.primary());
                        ui.add_space(4.0);
                        ui.label(
                            RichText::new("Step 3. Test Spin & Save to Board")
                                .size(15.0)
                                .strong()
                                .color(text_main),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if state.nvm_committed {
                                ui.label(RichText::new("Saved").size(12.0).strong().color(success_color));
                            }
                        });
                    });
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new("Verify smooth rotation in both directions, then save your calibration permanently to board memory.")
                            .size(12.5)
                            .color(text_muted),
                    );
                    ui.add_space(10.0);

                    // Speed presets + fine slider
                    ui.horizontal_wrapped(|ui| {
                        ui.label(RichText::new("Test Speed:").color(text_muted));
                        for (label, speed) in [("Slow (5)", 5.0f32), ("Medium (15)", 15.0f32), ("Fast (30)", 30.0f32)] {
                            let active = (state.jog_velocity - speed).abs() < 0.5;
                            let preset_btn = egui::Button::new(
                                RichText::new(label)
                                    .size(12.0)
                                    .color(if active { theme.primary_content() } else { text_main }),
                            )
                            .fill(if active { theme.primary() } else { theme.base_100() })
                            .stroke(Stroke::new(1.0, if active { theme.primary() } else { border_color }))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add(preset_btn).clicked() {
                                state.jog_velocity = speed;
                                if state.jog_active != 0 {
                                    let signed = speed * (state.jog_active as f32);
                                    worker.send(WorkerCommand::SetGoalVelocity {
                                        node_id: 1,
                                        velocity: signed,
                                    });
                                }
                            }
                        }
                        ui.add(egui::Slider::new(&mut state.jog_velocity, 1.0..=60.0).suffix(" rad/s"));
                    });

                    ui.add_space(10.0);
                    ui.horizontal_wrapped(|ui| {
                        let ccw_active = state.jog_active == -1;
                        let ccw_btn = egui::Button::new(
                            RichText::new("Spin CCW (-)")
                                .size(13.0)
                                .strong()
                                .color(if ccw_active { theme.primary_content() } else { text_main }),
                        )
                        .fill(if ccw_active { theme.primary() } else { theme.base_100() })
                        .stroke(Stroke::new(1.0, if ccw_active { theme.primary() } else { border_color }))
                        .corner_radius(CornerRadius::same(6));

                        if ui.add_sized([124.0, 36.0], ccw_btn).clicked() {
                            state.jog_active = -1;
                            worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: true });
                            worker.send(WorkerCommand::SetGoalVelocity {
                                node_id: 1,
                                velocity: -state.jog_velocity,
                            });
                        }

                        let stop_btn = egui::Button::new(
                            RichText::new("STOP")
                                .size(13.0)
                                .strong()
                                .color(theme.error_content()),
                        )
                        .fill(theme.error())
                        .stroke(Stroke::new(1.0, theme.error()))
                        .corner_radius(CornerRadius::same(6));

                        if ui.add_sized([92.0, 36.0], stop_btn).clicked() {
                            state.jog_active = 0;
                            worker.send(WorkerCommand::SetGoalVelocity { node_id: 1, velocity: 0.0 });
                            worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: false });
                        }

                        let cw_active = state.jog_active == 1;
                        let cw_btn = egui::Button::new(
                            RichText::new("Spin CW (+)")
                                .size(13.0)
                                .strong()
                                .color(if cw_active { theme.primary_content() } else { text_main }),
                        )
                        .fill(if cw_active { theme.primary() } else { theme.base_100() })
                        .stroke(Stroke::new(1.0, if cw_active { theme.primary() } else { border_color }))
                        .corner_radius(CornerRadius::same(6));

                        if ui.add_sized([124.0, 36.0], cw_btn).clicked() {
                            state.jog_active = 1;
                            worker.send(WorkerCommand::SetTorqueEnable { node_id: 1, enable: true });
                            worker.send(WorkerCommand::SetGoalVelocity {
                                node_id: 1,
                                velocity: state.jog_velocity,
                            });
                        }

                        ui.add_space(8.0);
                        let (jog_label, jog_col) = match state.jog_active {
                            1 => ("Spinning CW (+)", accent_cyan),
                            -1 => ("Spinning CCW (-)", accent_cyan),
                            _ => ("Stopped", text_muted),
                        };
                        ui.label(RichText::new(jog_label).size(12.5).strong().color(jog_col));
                    });

                    ui.add_space(12.0);
                    ui.separator();
                    ui.add_space(10.0);

                    ui.horizontal_wrapped(|ui| {
                        let save_btn = egui::Button::new(
                            RichText::new(if state.nvm_committed {
                                "Calibration Saved (Save Again)"
                            } else {
                                "Save Calibration to Board"
                            })
                            .size(13.0)
                            .strong()
                            .color(if state.nvm_committed { text_main } else { theme.primary_content() }),
                        )
                        .fill(if state.nvm_committed { theme.base_100() } else { theme.primary() })
                        .stroke(Stroke::new(
                            1.0,
                            if state.nvm_committed { border_color } else { theme.primary() },
                        ))
                        .corner_radius(CornerRadius::same(6));

                        if ui.add_sized([210.0, 36.0], save_btn).clicked() {
                            worker.send(WorkerCommand::CommitSector15Nvm { node_id: 1 });
                            state.nvm_committed = true;
                            state.nvm_message = "Saved permanently to board flash memory.".to_string();
                        }

                        let drive_btn = egui::Button::new(
                            RichText::new("Continue to 4. Drive & Tune")
                                .size(13.0)
                                .strong()
                                .color(if state.nvm_committed { theme.primary_content() } else { text_main }),
                        )
                        .fill(if state.nvm_committed { theme.primary() } else { theme.base_100() })
                        .stroke(Stroke::new(
                            1.0,
                            if state.nvm_committed { theme.primary() } else { border_color },
                        ))
                        .corner_radius(CornerRadius::same(6));

                        if ui.add_sized([196.0, 36.0], drive_btn).clicked() {
                            action = CalibrationAction::ContinueToDrive;
                        }
                    });

                    if state.nvm_committed {
                        ui.add_space(6.0);
                        ui.label(RichText::new(&state.nvm_message).size(12.0).strong().color(success_color));
                    } else {
                        ui.add_space(4.0);
                        ui.label(
                            RichText::new("Saves zero offset, spin direction, pole pairs, and gains across power cycles.")
                                .size(11.5)
                                .color(text_muted),
                        );
                    }
                });
        });

    action
}
