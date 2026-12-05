//! Stage 4 (Actuators -> Joint Setup): 1-DOF & 2-DOF Joint Builder,
//! Visual Transmission Presets, Kinematics Schematic, and Inline Open-Loop Sensor Mapping.

use egui::{CornerRadius, Frame, Margin, Pos2, Rect, RichText, Stroke, Ui, Vec2};
use crate::engine::worker::{WorkerCommand, WorkerHandles};
use crate::icons;
use crate::studio::calibration::CalibrationState;
use crate::theme::ThemeMode;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JointSetupAction {
    None,
    OpenDrive,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JointDof {
    OneDof,
    TwoDof,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransmissionPreset {
    DirectDrive,
    LinearGear,
    FourBarLinkage,
    EccentricCam,
    DifferentialWrist,
    DualMotorLinkage,
}

impl TransmissionPreset {
    pub fn label(self) -> &'static str {
        match self {
            Self::DirectDrive => "Direct Drive (1:1)",
            Self::LinearGear => "Geared Reducer",
            Self::FourBarLinkage => "Four-Bar Linkage",
            Self::EccentricCam => "Eccentric Cam",
            Self::DifferentialWrist => "Differential Wrist",
            Self::DualMotorLinkage => "Dual-Motor 4-Bar",
        }
    }

    pub fn subtitle(self) -> &'static str {
        match self {
            Self::DirectDrive => "1 motor directly coupled to output shaft",
            Self::LinearGear => "Planetary, belt, or spur gear ratio",
            Self::FourBarLinkage => "Crank-rocker bar linkage geometry",
            Self::EccentricCam => "Compact cam-follower rotary stage",
            Self::DifferentialWrist => "2 motors drive coupled Pitch & Roll",
            Self::DualMotorLinkage => "2-DOF parallel four-bar wrist",
        }
    }

    pub fn schema_name(self) -> &'static str {
        match self {
            Self::DirectDrive | Self::LinearGear => "linear_gear",
            Self::FourBarLinkage | Self::DualMotorLinkage => "four_bar",
            Self::EccentricCam => "eccentric_cam",
            Self::DifferentialWrist => "differential",
        }
    }
}

#[derive(Debug, Clone)]
pub struct JointConfig {
    pub name: String,
    pub dof: JointDof,
    pub motor_a: usize,
    pub motor_b: usize,
    pub sensor_a: usize,
    pub sensor_b: usize,
    pub preset: TransmissionPreset,
    pub gear_ratio: f32,
    pub diff_matrix: [f32; 4],     // [T11, T12, T21, T22]
    pub linkage_lengths: [f32; 4], // [L1, L2, L3, L4] in mm
    pub soft_limit_min_deg: f32,
    pub soft_limit_max_deg: f32,
    pub homing_offset_rad: f32,
}

impl JointConfig {
    pub fn default_1dof(idx: usize) -> Self {
        let m = idx.min(3);
        Self {
            name: format!("Joint {idx}"),
            dof: JointDof::OneDof,
            motor_a: m,
            motor_b: (m + 1) % 4,
            sensor_a: m,
            sensor_b: (m + 1) % 4,
            preset: TransmissionPreset::DirectDrive,
            gear_ratio: 1.0,
            diff_matrix: [0.5, 0.5, 0.5, -0.5],
            linkage_lengths: [45.0, 22.0, 48.0, 26.0],
            soft_limit_min_deg: -180.0,
            soft_limit_max_deg: 180.0,
            homing_offset_rad: 0.0,
        }
    }

    pub fn default_2dof_wrist(motor_a: usize, motor_b: usize) -> Self {
        Self {
            name: "Wrist (2-DOF)".to_string(),
            dof: JointDof::TwoDof,
            motor_a: motor_a.min(3),
            motor_b: motor_b.min(3),
            sensor_a: motor_a.min(3),
            sensor_b: motor_b.min(3),
            preset: TransmissionPreset::DifferentialWrist,
            gear_ratio: 2.0,
            diff_matrix: [0.5, 0.5, 0.5, -0.5],
            linkage_lengths: [50.0, 25.0, 52.0, 28.0],
            soft_limit_min_deg: -90.0,
            soft_limit_max_deg: 90.0,
            homing_offset_rad: 0.0,
        }
    }

    pub fn claimed_motors(&self) -> Vec<usize> {
        match self.dof {
            JointDof::OneDof => vec![self.motor_a.min(3)],
            JointDof::TwoDof => vec![self.motor_a.min(3), self.motor_b.min(3)],
        }
    }

    /// Computes canonical `REG_COUPLING_MASK` (`0xE3`) bit for a 2-DOF motor pair.
    pub fn coupling_bit(&self) -> u8 {
        if self.dof != JointDof::TwoDof {
            return 0;
        }
        let (lo, hi) = if self.motor_a <= self.motor_b {
            (self.motor_a, self.motor_b)
        } else {
            (self.motor_b, self.motor_a)
        };
        match (lo, hi) {
            (0, 1) => 0x01,
            (2, 3) => 0x02,
            (1, 2) => 0x04,
            (0, 2) => 0x08,
            (0, 3) => 0x10,
            (1, 3) => 0x20,
            _ => 0x00,
        }
    }

    /// Forward kinematics from live motor shaft positions (rad) to joint output(s) (rad).
    /// Returns `(axis_1_rad, axis_2_rad)` where 1-DOF uses `axis_1_rad` and 2-DOF uses `(pitch, roll)`.
    pub fn forward_kinematics(&self, motor_positions: &[f32; 4]) -> (f32, f32) {
        let ratio = self.gear_ratio.max(0.05);
        match self.dof {
            JointDof::OneDof => {
                let raw = motor_positions[self.motor_a.min(3)] - self.homing_offset_rad;
                (raw / ratio, 0.0)
            }
            JointDof::TwoDof => {
                let ma = motor_positions[self.motor_a.min(3)] - self.homing_offset_rad;
                let mb = motor_positions[self.motor_b.min(3)] - self.homing_offset_rad;
                let [t11, t12, t21, t22] = self.diff_matrix;
                let pitch = (t11 * ma + t12 * mb) / ratio;
                let roll = (t21 * ma + t22 * mb) / ratio;
                (pitch, roll)
            }
        }
    }

    /// Inverse kinematics from desired joint output(s) (rad) to `(motor_slot, motor_target_rad)`.
    pub fn inverse_kinematics(&self, axis_1_rad: f32, axis_2_rad: f32) -> Vec<(usize, f32)> {
        let ratio = self.gear_ratio.max(0.05);
        match self.dof {
            JointDof::OneDof => {
                vec![(self.motor_a.min(3), axis_1_rad * ratio + self.homing_offset_rad)]
            }
            JointDof::TwoDof => {
                let [t11, t12, t21, t22] = self.diff_matrix;
                let det = t11 * t22 - t12 * t21;
                let (ma, mb) = if det.abs() > 1e-4 {
                    let inv = 1.0 / det;
                    let a = inv * (t22 * axis_1_rad - t12 * axis_2_rad) * ratio;
                    let b = inv * (-t21 * axis_1_rad + t11 * axis_2_rad) * ratio;
                    (a, b)
                } else {
                    ((axis_1_rad + axis_2_rad) * ratio, (axis_1_rad - axis_2_rad) * ratio)
                };
                vec![
                    (self.motor_a.min(3), ma + self.homing_offset_rad),
                    (self.motor_b.min(3), mb + self.homing_offset_rad),
                ]
            }
        }
    }
}

#[derive(Debug, Clone)]
pub struct JointSetupState {
    pub joints: Vec<JointConfig>,
    pub selected_joint: usize,
    pub show_advanced_kinematics: bool,
    pub dirty: bool,
    pub save_status: String,
    pub active_nudge_motor: Option<usize>,
    pub active_nudge_dir: i8,
}

impl Default for JointSetupState {
    fn default() -> Self {
        Self {
            joints: vec![
                JointConfig::default_1dof(0),
                JointConfig::default_2dof_wrist(1, 2),
            ],
            selected_joint: 0,
            show_advanced_kinematics: false,
            dirty: false,
            save_status: String::new(),
            active_nudge_motor: None,
            active_nudge_dir: 0,
        }
    }
}

impl JointSetupState {
    pub fn active_joint(&self) -> &JointConfig {
        let idx = self.selected_joint.min(self.joints.len().saturating_sub(1));
        &self.joints[idx]
    }

    pub fn total_coupling_mask(&self) -> u8 {
        self.joints.iter().fold(0u8, |acc, j| acc | j.coupling_bit())
    }

    pub fn sensor_map(&self) -> [u8; 4] {
        let mut map = [0u8, 1, 2, 3];
        for j in &self.joints {
            map[j.motor_a.min(3)] = j.sensor_a.min(3) as u8;
            if j.dof == JointDof::TwoDof {
                map[j.motor_b.min(3)] = j.sensor_b.min(3) as u8;
            }
        }
        map
    }

    pub fn motor_conflict_message(&self) -> Option<String> {
        let mut owners: [Option<&str>; 4] = [None; 4];
        for j in &self.joints {
            if j.dof == JointDof::TwoDof && j.motor_a == j.motor_b {
                return Some(format!(
                    "'{}' uses Motor {} for both channels. Choose two distinct motors.",
                    j.name, j.motor_a
                ));
            }
            for m in j.claimed_motors() {
                if let Some(prev) = owners[m] {
                    return Some(format!(
                        "Motor {m} is assigned to both '{prev}' and '{}'. Pick a unique motor for each joint.",
                        j.name
                    ));
                }
                owners[m] = Some(&j.name);
            }
        }
        None
    }

    pub fn stop_inline_nudge(&mut self, worker: &WorkerHandles) {
        if let Some(slot) = self.active_nudge_motor.take() {
            worker.send(WorkerCommand::DriveOpenLoop {
                node_id: 1,
                motor_slot: slot,
                voltage: 0.0,
                velocity_rad_s: 0.0,
            });
        }
        self.active_nudge_dir = 0;
    }

    pub fn save_joints_and_profile(&mut self, cal: &CalibrationState, worker: &WorkerHandles) {
        let mask = self.total_coupling_mask();
        let sensor_map = self.sensor_map();
        let active = self.active_joint().clone();

        worker.send(WorkerCommand::ApplyJointKinematics {
            node_id: 1,
            coupling_mask: mask,
            sensor_map,
            gear_ratio: active.gear_ratio,
            diff_matrix: active.diff_matrix,
            linkage_lengths: active.linkage_lengths,
            soft_min_rad: active.soft_limit_min_deg.to_radians(),
            soft_max_rad: active.soft_limit_max_deg.to_radians(),
            homing_offset: active.homing_offset_rad,
        });

        // Persist mapped sensors to each motor slot
        for j in &self.joints {
            let sa = &cal.sensors[j.sensor_a.min(3)];
            worker.send(WorkerCommand::AssignSensorToMotor {
                node_id: 1,
                motor_slot: j.motor_a.min(3),
                sensor_type: sa.sensor_type_id,
                bus_addr_or_cs: sa.bus_addr_or_cs,
                board_name: cal.assign_board_name.clone(),
                profile_name: cal.assign_profile_name.clone(),
                ini_path: None,
                save_to_flash: false,
            });
            if j.dof == JointDof::TwoDof {
                let sb = &cal.sensors[j.sensor_b.min(3)];
                worker.send(WorkerCommand::AssignSensorToMotor {
                    node_id: 1,
                    motor_slot: j.motor_b.min(3),
                    sensor_type: sb.sensor_type_id,
                    bus_addr_or_cs: sb.bus_addr_or_cs,
                    board_name: cal.assign_board_name.clone(),
                    profile_name: cal.assign_profile_name.clone(),
                    ini_path: None,
                    save_to_flash: false,
                });
            }
        }

        worker.send(WorkerCommand::CommitSector15Nvm { node_id: 1 });
        worker.send(WorkerCommand::BackupRuntimeProfileIni {
            node_id: 1,
            board_name: cal.assign_board_name.clone(),
            profile_name: cal.assign_profile_name.clone(),
            ini_path: None,
        });

        self.dirty = false;
        self.save_status = format!(
            "Saved {} joint(s) (mask 0x{:02X}) to board flash & {}.{}.ini",
            self.joints.len(),
            mask,
            cal.assign_board_name,
            cal.assign_profile_name
        );
    }
}

pub fn render_joint_setup(
    state: &mut JointSetupState,
    cal: &mut CalibrationState,
    motor_positions: &[f32; 4],
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
) -> JointSetupAction {
    let mut action = JointSetupAction::None;
    let bg_card = theme.base_200();
    let border_color = theme.base_300();
    let text_main = theme.base_content();
    let text_muted = theme.text_muted();
    let accent_cyan = theme.accent_barefoc();
    let success_color = theme.success();
    let warning_color = theme.warning();

    if state.joints.is_empty() {
        state.joints.push(JointConfig::default_1dof(0));
    }
    if state.selected_joint >= state.joints.len() {
        state.selected_joint = 0;
    }

    egui::ScrollArea::vertical()
        .auto_shrink([false, false])
        .show(ui, |ui| {
            // Header
            ui.horizontal_wrapped(|ui| {
                icons::render_icon(ui, "tuning-square", 20.0, theme.primary());
                ui.add_space(4.0);
                ui.label(
                    RichText::new("Joint Setup & Kinematics")
                        .size(19.0)
                        .strong()
                        .color(text_main),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let mask = state.total_coupling_mask();
                    ui.label(
                        RichText::new(format!(
                            "{} Joint(s) · Coupling Mask 0x{:02X}",
                            state.joints.len(),
                            mask
                        ))
                        .monospace()
                        .size(11.5)
                        .color(text_muted),
                    );
                });
            });
            ui.add_space(2.0);
            ui.label(
                RichText::new("Combine calibrated motors into 1-DOF or 2-DOF joints, choose a transmission preset, and nudge motors live to confirm sensor mapping.")
                    .size(12.5)
                    .color(text_muted),
            );
            ui.add_space(10.0);

            // Active Joints Strip
            Frame::new()
                .fill(bg_card)
                .stroke(Stroke::new(1.0, border_color))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::symmetric(12, 8))
                .show(ui, |ui| {
                    ui.set_min_width(ui.available_width());
                    ui.horizontal_wrapped(|ui| {
                        let mut remove_idx: Option<usize> = None;
                        for idx in 0..state.joints.len() {
                            let j = &state.joints[idx];
                            let active = state.selected_joint == idx;
                            let dof_str = if j.dof == JointDof::TwoDof { "2-DOF" } else { "1-DOF" };
                            let label = format!("J{idx}: {} ({dof_str})", j.name);
                            let btn = egui::Button::new(
                                RichText::new(label)
                                    .size(12.0)
                                    .strong()
                                    .color(if active { theme.primary_content() } else { text_main }),
                            )
                            .fill(if active { theme.primary() } else { theme.base_100() })
                            .stroke(Stroke::new(1.0, if active { theme.primary() } else { border_color }))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([155.0, 32.0], btn).clicked() {
                                state.stop_inline_nudge(worker);
                                state.selected_joint = idx;
                            }
                            if active && state.joints.len() > 1 {
                                let del_btn = egui::Button::new(
                                    RichText::new("Remove").size(11.0).color(theme.error()),
                                )
                                .fill(theme.base_100())
                                .stroke(Stroke::new(1.0, border_color))
                                .corner_radius(CornerRadius::same(5));
                                if ui.add_sized([58.0, 32.0], del_btn).clicked() {
                                    remove_idx = Some(idx);
                                }
                            }
                        }

                        if let Some(r_idx) = remove_idx {
                            state.stop_inline_nudge(worker);
                            state.joints.remove(r_idx);
                            if state.selected_joint >= state.joints.len() {
                                state.selected_joint = state.joints.len().saturating_sub(1);
                            }
                            state.dirty = true;
                        }

                        if state.joints.len() < 4 {
                            ui.add_space(6.0);
                            let add1 = egui::Button::new(
                                RichText::new("+ 1-DOF Joint").size(12.0).color(text_main),
                            )
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, border_color))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([104.0, 32.0], add1).clicked() {
                                let next = state.joints.len();
                                state.joints.push(JointConfig::default_1dof(next));
                                state.selected_joint = next;
                                state.dirty = true;
                            }

                            let add2 = egui::Button::new(
                                RichText::new("+ 2-DOF Wrist").size(12.0).color(accent_cyan),
                            )
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, accent_cyan))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([108.0, 32.0], add2).clicked() {
                                let next = state.joints.len();
                                let ma = (next * 2).min(2);
                                let mb = (ma + 1).min(3);
                                state.joints.push(JointConfig::default_2dof_wrist(ma, mb));
                                state.selected_joint = next;
                                state.dirty = true;
                            }
                        }
                    });
                });

            if let Some(conflict) = state.motor_conflict_message() {
                ui.add_space(8.0);
                Frame::new()
                    .fill(bg_card)
                    .stroke(Stroke::new(1.0, warning_color))
                    .corner_radius(CornerRadius::same(6))
                    .inner_margin(Margin::symmetric(12, 8))
                    .show(ui, |ui| {
                        ui.horizontal_wrapped(|ui| {
                            icons::render_icon(ui, "danger-circle", 16.0, warning_color);
                            ui.label(RichText::new(conflict).size(12.0).color(warning_color));
                        });
                    });
            }

            ui.add_space(10.0);

            // 2-Column Split: Left Joint Config (54%) | Right Kinematics Preview & Inline Nudge (46%)
            let avail_w = ui.available_width().max(300.0);
            let two_col = avail_w >= 820.0;

            if two_col {
                let left_w = (avail_w * 0.54).max(400.0);
                let right_w = (avail_w - left_w - 12.0).max(320.0);
                ui.horizontal_top(|ui| {
                    ui.allocate_ui(Vec2::new(left_w, 0.0), |ui| {
                        render_joint_config_card(
                            state,
                            cal,
                            motor_positions,
                            ui,
                            theme,
                            bg_card,
                            border_color,
                            text_main,
                            text_muted,
                            accent_cyan,
                        );
                    });
                    ui.add_space(12.0);
                    ui.allocate_ui(Vec2::new(right_w, 0.0), |ui| {
                        render_kinematics_and_nudge_column(
                            state,
                            cal,
                            motor_positions,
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
                render_joint_config_card(
                    state,
                    cal,
                    motor_positions,
                    ui,
                    theme,
                    bg_card,
                    border_color,
                    text_main,
                    text_muted,
                    accent_cyan,
                );
                ui.add_space(10.0);
                render_kinematics_and_nudge_column(
                    state,
                    cal,
                    motor_positions,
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

            ui.add_space(12.0);

            // Unified Footer Bar
            Frame::new()
                .fill(bg_card)
                .stroke(Stroke::new(1.0, border_color))
                .corner_radius(CornerRadius::same(8))
                .inner_margin(Margin::symmetric(16, 12))
                .show(ui, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        let has_conflict = state.motor_conflict_message().is_some();
                        let save_label = if state.dirty {
                            "Save Joints to Board & Profile *"
                        } else {
                            "Save Joints to Board & Profile"
                        };
                        let save_btn = egui::Button::new(
                            RichText::new(save_label)
                                .size(13.0)
                                .strong()
                                .color(if state.dirty && !has_conflict {
                                    theme.primary_content()
                                } else {
                                    text_main
                                }),
                        )
                        .fill(if state.dirty && !has_conflict {
                            theme.primary()
                        } else {
                            theme.base_100()
                        })
                        .stroke(Stroke::new(
                            1.0,
                            if state.dirty && !has_conflict {
                                theme.primary()
                            } else {
                                border_color
                            },
                        ))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_enabled(!has_conflict, save_btn).clicked() {
                            state.save_joints_and_profile(cal, worker);
                        }

                        if !state.save_status.is_empty() {
                            ui.add_space(8.0);
                            ui.label(
                                RichText::new(&state.save_status)
                                    .size(12.0)
                                    .color(success_color),
                            );
                        }

                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            let drive_btn = egui::Button::new(
                                RichText::new("Open Drive Cockpit")
                                    .size(13.0)
                                    .strong()
                                    .color(theme.primary_content()),
                            )
                            .fill(theme.primary())
                            .stroke(Stroke::new(1.0, theme.primary()))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([165.0, 36.0], drive_btn).clicked() {
                                state.stop_inline_nudge(worker);
                                action = JointSetupAction::OpenDrive;
                            }
                        });
                    });
                });
        });

    action
}

#[allow(clippy::too_many_arguments)]
fn render_joint_config_card(
    state: &mut JointSetupState,
    cal: &CalibrationState,
    motor_positions: &[f32; 4],
    ui: &mut Ui,
    theme: &ThemeMode,
    bg_card: egui::Color32,
    border_color: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    accent_cyan: egui::Color32,
) {
    let idx = state.selected_joint;
    let mut dirty = false;

    Frame::new()
        .fill(bg_card)
        .stroke(Stroke::new(1.0, border_color))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::same(16))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            let j = &mut state.joints[idx];

            ui.label(
                RichText::new("Joint Configuration")
                    .size(15.0)
                    .strong()
                    .color(text_main),
            );
            ui.add_space(10.0);

            // Name + DOF Toggle
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("Name").size(12.5).color(text_muted));
                if ui
                    .add(egui::TextEdit::singleline(&mut j.name).desired_width(140.0))
                    .changed()
                {
                    dirty = true;
                }
                ui.add_space(10.0);
                for (dof, label) in [
                    (JointDof::OneDof, "1-DOF Single"),
                    (JointDof::TwoDof, "2-DOF Coupled"),
                ] {
                    let active = j.dof == dof;
                    let btn = egui::Button::new(
                        RichText::new(label)
                            .size(12.0)
                            .strong()
                            .color(if active { theme.primary_content() } else { text_main }),
                    )
                    .fill(if active { theme.primary() } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if active { theme.primary() } else { border_color }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([108.0, 30.0], btn).clicked() && !active {
                        j.dof = dof;
                        j.preset = match dof {
                            JointDof::OneDof => TransmissionPreset::DirectDrive,
                            JointDof::TwoDof => TransmissionPreset::DifferentialWrist,
                        };
                        if dof == JointDof::TwoDof && j.motor_a == j.motor_b {
                            j.motor_b = (j.motor_a + 1) % 4;
                            j.sensor_b = j.motor_b;
                        }
                        dirty = true;
                    }
                }
            });

            ui.add_space(12.0);
            ui.label(
                RichText::new("Motor & Sensor Mapping")
                    .size(12.5)
                    .strong()
                    .color(text_muted),
            );
            ui.add_space(6.0);

            egui::Grid::new(format!("joint_map_grid_{idx}"))
                .num_columns(4)
                .spacing([10.0, 8.0])
                .show(ui, |ui| {
                    let a_label = if j.dof == JointDof::TwoDof { "Motor A" } else { "Motor" };
                    ui.label(RichText::new(a_label).size(12.0).color(text_muted));
                    egui::ComboBox::from_id_salt(format!("j_ma_{idx}"))
                        .selected_text(format!("Motor {}", j.motor_a))
                        .width(105.0)
                        .show_ui(ui, |ui| {
                            for m in 0..4 {
                                let cal_mark = if cal.motors[m].align_complete { " (Ready)" } else { "" };
                                if ui
                                    .selectable_value(&mut j.motor_a, m, format!("Motor {m}{cal_mark}"))
                                    .changed()
                                {
                                    dirty = true;
                                }
                            }
                        });

                    let sa_label = if j.dof == JointDof::TwoDof { "Sensor A" } else { "Sensor" };
                    ui.label(RichText::new(sa_label).size(12.0).color(text_muted));
                    egui::ComboBox::from_id_salt(format!("j_sa_{idx}"))
                        .selected_text(format!("S{}: {}", j.sensor_a, cal.sensors[j.sensor_a].label))
                        .width(165.0)
                        .show_ui(ui, |ui| {
                            for s in 0..4 {
                                if ui
                                    .selectable_value(
                                        &mut j.sensor_a,
                                        s,
                                        format!("S{s}: {}", cal.sensors[s].label),
                                    )
                                    .changed()
                                {
                                    dirty = true;
                                }
                            }
                        });
                    ui.end_row();

                    if j.dof == JointDof::TwoDof {
                        ui.label(RichText::new("Motor B").size(12.0).color(text_muted));
                        egui::ComboBox::from_id_salt(format!("j_mb_{idx}"))
                            .selected_text(format!("Motor {}", j.motor_b))
                            .width(105.0)
                            .show_ui(ui, |ui| {
                                for m in 0..4 {
                                    let cal_mark = if cal.motors[m].align_complete { " (Ready)" } else { "" };
                                    if ui
                                        .selectable_value(&mut j.motor_b, m, format!("Motor {m}{cal_mark}"))
                                        .changed()
                                    {
                                        dirty = true;
                                    }
                                }
                            });

                        ui.label(RichText::new("Sensor B").size(12.0).color(text_muted));
                        egui::ComboBox::from_id_salt(format!("j_sb_{idx}"))
                            .selected_text(format!("S{}: {}", j.sensor_b, cal.sensors[j.sensor_b].label))
                            .width(165.0)
                            .show_ui(ui, |ui| {
                                for s in 0..4 {
                                    if ui
                                        .selectable_value(
                                            &mut j.sensor_b,
                                            s,
                                            format!("S{s}: {}", cal.sensors[s].label),
                                        )
                                        .changed()
                                    {
                                        dirty = true;
                                    }
                                }
                            });
                        ui.end_row();
                    }
                });

            ui.add_space(12.0);
            ui.label(
                RichText::new("Transmission & Kinematics Preset")
                    .size(12.5)
                    .strong()
                    .color(text_muted),
            );
            ui.add_space(6.0);

            let presets: &[TransmissionPreset] = match j.dof {
                JointDof::OneDof => &[
                    TransmissionPreset::DirectDrive,
                    TransmissionPreset::LinearGear,
                    TransmissionPreset::FourBarLinkage,
                    TransmissionPreset::EccentricCam,
                ],
                JointDof::TwoDof => &[
                    TransmissionPreset::DifferentialWrist,
                    TransmissionPreset::DualMotorLinkage,
                ],
            };

            ui.horizontal_wrapped(|ui| {
                for &p in presets {
                    let selected = j.preset == p;
                    let card_fill = if selected { theme.base_100() } else { bg_card };
                    let card_stroke = if selected { accent_cyan } else { border_color };
                    let btn = egui::Button::new(
                        RichText::new(p.label())
                            .size(12.0)
                            .strong()
                            .color(if selected { accent_cyan } else { text_main }),
                    )
                    .fill(card_fill)
                    .stroke(Stroke::new(1.0, card_stroke))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([142.0, 34.0], btn).on_hover_text(p.subtitle()).clicked() {
                        j.preset = p;
                        if p == TransmissionPreset::DirectDrive {
                            j.gear_ratio = 1.0;
                        } else if p == TransmissionPreset::LinearGear && (j.gear_ratio - 1.0).abs() < 0.01 {
                            j.gear_ratio = 6.0;
                        }
                        dirty = true;
                    }
                }
            });
            ui.add_space(4.0);
            ui.label(
                RichText::new(format!(
                    "{} · firmware model: {}",
                    j.preset.subtitle(),
                    j.preset.schema_name()
                ))
                .size(11.5)
                .color(text_muted),
            );

            ui.add_space(10.0);

            // Gear Ratio & Soft Travel Limits
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("Gear Ratio").size(12.0).color(text_muted));
                if ui
                    .add(
                        egui::DragValue::new(&mut j.gear_ratio)
                            .range(0.2..=200.0)
                            .speed(0.1)
                            .suffix(" : 1"),
                    )
                    .changed()
                {
                    if j.preset == TransmissionPreset::DirectDrive && (j.gear_ratio - 1.0).abs() > 0.05 {
                        j.preset = TransmissionPreset::LinearGear;
                    }
                    dirty = true;
                }

                ui.add_space(10.0);
                ui.label(RichText::new("Limits").size(12.0).color(text_muted));
                if ui
                    .add(
                        egui::DragValue::new(&mut j.soft_limit_min_deg)
                            .range(-360.0..=0.0)
                            .speed(1.0)
                            .suffix(" deg"),
                    )
                    .changed()
                {
                    dirty = true;
                }
                ui.label(RichText::new("to").size(11.5).color(text_muted));
                if ui
                    .add(
                        egui::DragValue::new(&mut j.soft_limit_max_deg)
                            .range(0.0..=360.0)
                            .speed(1.0)
                            .suffix(" deg"),
                    )
                    .changed()
                {
                    dirty = true;
                }

                let zero_btn = egui::Button::new(
                    RichText::new("Set Current as Zero").size(11.5).color(text_main),
                )
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, border_color))
                .corner_radius(CornerRadius::same(5));
                if ui.add_sized([128.0, 26.0], zero_btn).clicked() {
                    j.homing_offset_rad = motor_positions[j.motor_a.min(3)];
                    dirty = true;
                }
            });

            ui.add_space(10.0);

            // Collapsible Fine-Tune Kinematics Matrix & Linkage Drawer
            let adv_label = if state.show_advanced_kinematics {
                "Hide Fine-Tune Matrix & Linkage Lengths"
            } else {
                "Fine-Tune Coupling Matrix & Linkage Lengths"
            };
            if ui
                .button(RichText::new(adv_label).size(11.5).color(text_muted))
                .clicked()
            {
                state.show_advanced_kinematics = !state.show_advanced_kinematics;
            }

            if state.show_advanced_kinematics {
                ui.add_space(8.0);
                if j.dof == JointDof::TwoDof {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(
                            RichText::new("2x2 Differential Matrix [T11, T12 / T21, T22]")
                                .size(12.0)
                                .strong()
                                .color(text_main),
                        );
                        if ui.small_button("Symmetric").clicked() {
                            j.diff_matrix = [0.5, 0.5, 0.5, -0.5];
                            dirty = true;
                        }
                        if ui.small_button("Invert Roll").clicked() {
                            j.diff_matrix = [0.5, 0.5, -0.5, 0.5];
                            dirty = true;
                        }
                    });
                    ui.add_space(4.0);
                    egui::Grid::new(format!("diff_mat_{idx}"))
                        .num_columns(4)
                        .spacing([8.0, 6.0])
                        .show(ui, |ui| {
                            ui.label(RichText::new("T11").monospace().size(11.5).color(text_muted));
                            if ui.add(egui::DragValue::new(&mut j.diff_matrix[0]).speed(0.05)).changed() {
                                dirty = true;
                            }
                            ui.label(RichText::new("T12").monospace().size(11.5).color(text_muted));
                            if ui.add(egui::DragValue::new(&mut j.diff_matrix[1]).speed(0.05)).changed() {
                                dirty = true;
                            }
                            ui.end_row();
                            ui.label(RichText::new("T21").monospace().size(11.5).color(text_muted));
                            if ui.add(egui::DragValue::new(&mut j.diff_matrix[2]).speed(0.05)).changed() {
                                dirty = true;
                            }
                            ui.label(RichText::new("T22").monospace().size(11.5).color(text_muted));
                            if ui.add(egui::DragValue::new(&mut j.diff_matrix[3]).speed(0.05)).changed() {
                                dirty = true;
                            }
                            ui.end_row();
                        });
                    ui.add_space(8.0);
                }

                ui.label(
                    RichText::new("Linkage Lengths [L1 Ground, L2 Crank, L3 Coupler, L4 Rocker]")
                        .size(12.0)
                        .strong()
                        .color(text_main),
                );
                ui.add_space(4.0);
                ui.horizontal_wrapped(|ui| {
                    for (k, lbl) in ["L1", "L2", "L3", "L4"].iter().enumerate() {
                        ui.label(RichText::new(*lbl).monospace().size(11.5).color(text_muted));
                        if ui
                            .add(
                                egui::DragValue::new(&mut j.linkage_lengths[k])
                                    .range(1.0..=500.0)
                                    .speed(0.5)
                                    .suffix(" mm"),
                            )
                            .changed()
                        {
                            dirty = true;
                        }
                    }
                });
            }
        });

    if dirty {
        state.dirty = true;
    }
}

#[allow(clippy::too_many_arguments)]
fn render_kinematics_and_nudge_column(
    state: &mut JointSetupState,
    cal: &mut CalibrationState,
    motor_positions: &[f32; 4],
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
    let joint = state.active_joint().clone();
    let (out_a, out_b) = joint.forward_kinematics(motor_positions);

    // 1. LIVE KINEMATICS SCHEMATIC CARD
    Frame::new()
        .fill(bg_card)
        .stroke(Stroke::new(1.0, border_color))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::same(16))
        .show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.horizontal(|ui| {
                icons::render_icon(ui, "compass", 17.0, accent_cyan);
                ui.add_space(4.0);
                ui.label(
                    RichText::new(format!("Live Kinematics · {}", joint.preset.label()))
                        .size(14.0)
                        .strong()
                        .color(text_main),
                );
            });
            ui.add_space(8.0);

            let canvas_w = ui.available_width().min(360.0).max(220.0);
            let (rect, _) = ui.allocate_exact_size(Vec2::new(canvas_w, 138.0), egui::Sense::hover());
            let painter = ui.painter();
            painter.rect_filled(rect, CornerRadius::same(6), theme.base_100());
            painter.rect_stroke(rect, CornerRadius::same(6), Stroke::new(1.0, border_color), egui::StrokeKind::Inside);

            if joint.dof == JointDof::OneDof {
                let center = Pos2::new(rect.left() + 74.0, rect.center().y);
                let radius = 46.0;
                painter.circle_stroke(center, radius, Stroke::new(1.5, border_color));

                // Draw soft-limit arc tick marks
                let min_rad = joint.soft_limit_min_deg.to_radians();
                let max_rad = joint.soft_limit_max_deg.to_radians();
                for lim in [min_rad, max_rad] {
                    let p0 = Pos2::new(center.x + (radius - 7.0) * lim.cos(), center.y + (radius - 7.0) * lim.sin());
                    let p1 = Pos2::new(center.x + (radius + 3.0) * lim.cos(), center.y + (radius + 3.0) * lim.sin());
                    painter.line_segment([p0, p1], Stroke::new(2.0, warning_color));
                }

                // Live output shaft needle
                let tip = Pos2::new(
                    center.x + (radius - 5.0) * out_a.cos(),
                    center.y + (radius - 5.0) * out_a.sin(),
                );
                painter.line_segment([center, tip], Stroke::new(3.0, accent_cyan));
                painter.circle_filled(center, 4.0, text_main);

                // Right readout block inside canvas
                let info_x = rect.left() + 144.0;
                painter.text(
                    Pos2::new(info_x, rect.top() + 26.0),
                    egui::Align2::LEFT_TOP,
                    "JOINT OUTPUT",
                    egui::FontId::proportional(10.5),
                    text_muted,
                );
                painter.text(
                    Pos2::new(info_x, rect.top() + 44.0),
                    egui::Align2::LEFT_TOP,
                    format!("{:+.1} deg", out_a.to_degrees()),
                    egui::FontId::monospace(18.0),
                    text_main,
                );
                painter.text(
                    Pos2::new(info_x, rect.top() + 76.0),
                    egui::Align2::LEFT_TOP,
                    format!(
                        "M{} shaft: {:+.1} deg",
                        joint.motor_a,
                        motor_positions[joint.motor_a.min(3)].to_degrees()
                    ),
                    egui::FontId::monospace(11.5),
                    text_muted,
                );
                painter.text(
                    Pos2::new(info_x, rect.top() + 98.0),
                    egui::Align2::LEFT_TOP,
                    format!("Ratio: {:.1} : 1", joint.gear_ratio),
                    egui::FontId::monospace(11.5),
                    accent_cyan,
                );
            } else {
                // 2-DOF Coupled Pitch / Roll Gimbal Arena
                let arena = Rect::from_center_size(
                    Pos2::new(rect.left() + 74.0, rect.center().y),
                    Vec2::splat(104.0),
                );
                let c = arena.center();
                let r = 46.0;
                painter.circle_stroke(c, r, Stroke::new(1.5, border_color));
                painter.line_segment(
                    [Pos2::new(c.x - r, c.y), Pos2::new(c.x + r, c.y)],
                    Stroke::new(1.0, border_color),
                );
                painter.line_segment(
                    [Pos2::new(c.x, c.y - r), Pos2::new(c.x, c.y + r)],
                    Stroke::new(1.0, border_color),
                );

                let limit_rad = joint.soft_limit_max_deg.max(30.0).to_radians();
                let nx = (out_b / limit_rad).clamp(-1.0, 1.0);
                let ny = -(out_a / limit_rad).clamp(-1.0, 1.0);
                let dot = Pos2::new(c.x + nx * (r - 6.0), c.y + ny * (r - 6.0));
                painter.line_segment([c, dot], Stroke::new(2.0, accent_cyan));
                painter.circle_filled(dot, 5.5, theme.primary());

                let info_x = rect.left() + 144.0;
                painter.text(
                    Pos2::new(info_x, rect.top() + 20.0),
                    egui::Align2::LEFT_TOP,
                    format!("PITCH  {:+.1} deg", out_a.to_degrees()),
                    egui::FontId::monospace(13.5),
                    text_main,
                );
                painter.text(
                    Pos2::new(info_x, rect.top() + 44.0),
                    egui::Align2::LEFT_TOP,
                    format!("ROLL   {:+.1} deg", out_b.to_degrees()),
                    egui::FontId::monospace(13.5),
                    accent_cyan,
                );
                painter.text(
                    Pos2::new(info_x, rect.top() + 74.0),
                    egui::Align2::LEFT_TOP,
                    format!(
                        "M{}: {:+.0}°   M{}: {:+.0}°",
                        joint.motor_a,
                        motor_positions[joint.motor_a.min(3)].to_degrees(),
                        joint.motor_b,
                        motor_positions[joint.motor_b.min(3)].to_degrees()
                    ),
                    egui::FontId::monospace(11.5),
                    text_muted,
                );
                painter.text(
                    Pos2::new(info_x, rect.top() + 98.0),
                    egui::Align2::LEFT_TOP,
                    format!("Coupling Mask: 0x{:02X}", joint.coupling_bit()),
                    egui::FontId::monospace(11.5),
                    success_color,
                );
            }
        });

    ui.add_space(10.0);

    // 2. INLINE OPEN-LOOP NUDGE & LIVE SENSOR MAPPER
    Frame::new()
        .fill(bg_card)
        .stroke(Stroke::new(
            1.0,
            if state.active_nudge_motor.is_some() {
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
                    RichText::new("Inline Open-Loop Nudge & Sensor Mapper")
                        .size(14.0)
                        .strong()
                        .color(text_main),
                );
            });
            ui.add_space(4.0);
            ui.label(
                RichText::new("Hold a motor nudge button below and watch which encoder lights up, then click Map to wire it to this joint.")
                    .size(11.5)
                    .color(text_muted),
            );
            ui.add_space(8.0);

            // Deadman Nudge Controls for Motor A (and Motor B if 2-DOF)
            let mut held_cmd: Option<(usize, i8)> = None;
            ui.horizontal_wrapped(|ui| {
                let ma = joint.motor_a.min(3);
                let btn_a = egui::Button::new(
                    RichText::new(format!("Hold Nudge M{ma}"))
                        .size(12.0)
                        .strong()
                        .color(if state.active_nudge_motor == Some(ma) {
                            theme.primary_content()
                        } else {
                            text_main
                        }),
                )
                .fill(if state.active_nudge_motor == Some(ma) {
                    accent_cyan
                } else {
                    theme.base_100()
                })
                .stroke(Stroke::new(1.0, border_color))
                .corner_radius(CornerRadius::same(6));
                if ui.add_sized([126.0, 32.0], btn_a).is_pointer_button_down_on() {
                    held_cmd = Some((ma, 1));
                }

                if joint.dof == JointDof::TwoDof {
                    let mb = joint.motor_b.min(3);
                    let btn_b = egui::Button::new(
                        RichText::new(format!("Hold Nudge M{mb}"))
                            .size(12.0)
                            .strong()
                            .color(if state.active_nudge_motor == Some(mb) {
                                theme.primary_content()
                            } else {
                                text_main
                            }),
                    )
                    .fill(if state.active_nudge_motor == Some(mb) {
                        accent_cyan
                    } else {
                        theme.base_100()
                    })
                    .stroke(Stroke::new(1.0, border_color))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([126.0, 32.0], btn_b).is_pointer_button_down_on() {
                        held_cmd = Some((mb, 1));
                    }
                }

                let stop = egui::Button::new(
                    RichText::new("STOP").size(12.0).strong().color(theme.error()),
                )
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, theme.error()))
                .corner_radius(CornerRadius::same(6));
                if ui.add_sized([68.0, 32.0], stop).clicked() {
                    held_cmd = None;
                    state.stop_inline_nudge(worker);
                }
            });

            if let Some((slot, dir)) = held_cmd {
                if state.active_nudge_motor != Some(slot) || state.active_nudge_dir != dir {
                    state.active_nudge_motor = Some(slot);
                    state.active_nudge_dir = dir;
                    worker.send(WorkerCommand::DriveOpenLoop {
                        node_id: 1,
                        motor_slot: slot,
                        voltage: cal.open_loop_voltage,
                        velocity_rad_s: cal.open_loop_speed * (dir as f32),
                    });
                }
            } else if state.active_nudge_motor.is_some() {
                state.stop_inline_nudge(worker);
            }

            ui.add_space(8.0);

            // Compact Live 4-Sensor Watcher Rows
            let sel = state.selected_joint;
            for s_idx in 0..4 {
                let sensor = &cal.sensors[s_idx];
                let moving = sensor.is_moving();
                let deg = sensor.angle_rad.to_degrees().rem_euclid(360.0);
                let is_a = state.joints[sel].sensor_a == s_idx;
                let is_b = state.joints[sel].dof == JointDof::TwoDof && state.joints[sel].sensor_b == s_idx;

                Frame::new()
                    .fill(theme.base_100())
                    .stroke(Stroke::new(
                        1.0,
                        if moving {
                            accent_cyan
                        } else if is_a || is_b {
                            success_color
                        } else {
                            border_color
                        },
                    ))
                    .corner_radius(CornerRadius::same(5))
                    .inner_margin(Margin::symmetric(10, 6))
                    .show(ui, |ui| {
                        ui.set_min_width(ui.available_width());
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(format!("S{s_idx}"))
                                    .monospace()
                                    .strong()
                                    .size(12.0)
                                    .color(if moving { accent_cyan } else { text_main }),
                            );
                            ui.label(
                                RichText::new(format!("{deg:5.1}°"))
                                    .monospace()
                                    .size(12.0)
                                    .color(text_main),
                            );
                            if moving {
                                ui.label(
                                    RichText::new(format!("Moving +{:.0}°", sensor.activity_delta_rad.to_degrees()))
                                        .monospace()
                                        .size(11.0)
                                        .strong()
                                        .color(accent_cyan),
                                );
                            } else {
                                ui.label(
                                    RichText::new(&sensor.label)
                                        .size(11.0)
                                        .color(text_muted),
                                );
                            }

                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                if state.joints[sel].dof == JointDof::TwoDof {
                                    let b_lbl = if is_b { "Sensor B" } else { "Map B" };
                                    let b_btn = egui::Button::new(
                                        RichText::new(b_lbl).size(11.0).color(if is_b {
                                            success_color
                                        } else {
                                            text_main
                                        }),
                                    )
                                    .fill(bg_card)
                                    .stroke(Stroke::new(1.0, if is_b { success_color } else { border_color }))
                                    .corner_radius(CornerRadius::same(4));
                                    if ui.add_sized([58.0, 24.0], b_btn).clicked() {
                                        state.joints[sel].sensor_b = s_idx;
                                        state.dirty = true;
                                    }
                                }

                                let a_lbl = if is_a {
                                    if state.joints[sel].dof == JointDof::TwoDof { "Sensor A" } else { "Mapped" }
                                } else if state.joints[sel].dof == JointDof::TwoDof {
                                    "Map A"
                                } else {
                                    "Map"
                                };
                                let a_btn = egui::Button::new(
                                    RichText::new(a_lbl).size(11.0).color(if moving && !is_a {
                                        theme.primary_content()
                                    } else if is_a {
                                        success_color
                                    } else {
                                        text_main
                                    }),
                                )
                                .fill(if moving && !is_a { theme.primary() } else { bg_card })
                                .stroke(Stroke::new(
                                    1.0,
                                    if moving && !is_a {
                                        theme.primary()
                                    } else if is_a {
                                        success_color
                                    } else {
                                        border_color
                                    },
                                ))
                                .corner_radius(CornerRadius::same(4));
                                if ui.add_sized([58.0, 24.0], a_btn).clicked() {
                                    state.joints[sel].sensor_a = s_idx;
                                    state.dirty = true;
                                }
                            });
                        });
                    });
                ui.add_space(4.0);
            }
        });
}

/// Computes `(pitch_rad, roll_rad)` clamped to a joint's soft limits.
pub fn clamp_joint_deg(deg: f32, joint: &JointConfig) -> f32 {
    deg.clamp(joint.soft_limit_min_deg.min(-10.0), joint.soft_limit_max_deg.max(10.0))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coupling_mask_matches_barefoc_registers() {
        let mut j = JointConfig::default_2dof_wrist(0, 1);
        assert_eq!(j.coupling_bit(), 0x01);
        j.motor_a = 1;
        j.motor_b = 2;
        assert_eq!(j.coupling_bit(), 0x04);
        j.motor_a = 2;
        j.motor_b = 3;
        assert_eq!(j.coupling_bit(), 0x02);
    }

    #[test]
    fn differential_forward_and_inverse_kinematics_roundtrip() {
        let j = JointConfig::default_2dof_wrist(0, 1);
        let targets = j.inverse_kinematics(0.4, -0.25);
        assert_eq!(targets.len(), 2);
        let mut pos = [0.0f32; 4];
        for (slot, val) in targets {
            pos[slot] = val;
        }
        let (pitch, roll) = j.forward_kinematics(&pos);
        assert!((pitch - 0.4).abs() < 1e-4);
        assert!((roll - (-0.25)).abs() < 1e-4);
    }

    #[test]
    fn motor_conflict_detection_flags_duplicate_claims() {
        let mut state = JointSetupState::default();
        state.joints[1].motor_a = 0; // conflicts with J0 motor_a = 0
        assert!(state.motor_conflict_message().is_some());
    }
}
