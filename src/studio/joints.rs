//! Stage 4A: Joint Setup & Kinematics Builder.
//!
//! Overhauled full-width 2-pane studio:
//! - Top joint selector rail (`J0..J3`, `+ 1-DOF`, `+ 2-DOF`)
//! - Left pane (52%): Joint identity, stacked Motor->Sensor wiring, visual vector transmission preset cards,
//!   gear ratio / travel limits, and collapsible 2x2 matrix & linkage lengths
//! - Right pane (48%): Animated live mechanism canvas + inline deadman Open-Loop Nudge & 2x2 sensor mapper
//! - Pinned bottom bar: Save Joints to Board & Profile (flash NVM + runtime INI) & Open Drive Cockpit

use std::f32::consts::TAU;

use egui::{Align, CornerRadius, Frame, Layout, Margin, Pos2, Rect, RichText, Stroke, Ui, UiBuilder, Vec2};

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
            Self::DirectDrive => "Direct Drive",
            Self::LinearGear => "Geared Reducer",
            Self::FourBarLinkage => "Four-Bar Linkage",
            Self::EccentricCam => "Eccentric Cam",
            Self::DifferentialWrist => "Differential Wrist",
            Self::DualMotorLinkage => "Dual-Motor 4-Bar",
        }
    }

    pub fn subtitle(self) -> &'static str {
        match self {
            Self::DirectDrive => "1:1 shaft directly on output",
            Self::LinearGear => "Planetary, belt, or cycloid ratio",
            Self::FourBarLinkage => "Crank-coupler-rocker bar linkage",
            Self::EccentricCam => "Offset lobe cam follower",
            Self::DifferentialWrist => "2 motors drive Pitch & Roll bevel",
            Self::DualMotorLinkage => "2 motors drive coupled 2-DOF bar",
        }
    }

    pub fn schema_name(self) -> &'static str {
        match self {
            Self::DirectDrive => "direct",
            Self::LinearGear => "linear_gear",
            Self::FourBarLinkage => "four_bar",
            Self::EccentricCam => "eccentric_cam",
            Self::DifferentialWrist => "differential",
            Self::DualMotorLinkage => "dual_motor_linkage",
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
    pub diff_matrix: [f32; 4], // [T11, T12, T21, T22]
    pub linkage_lengths: [f32; 4], // [L1, L2, L3, L4] in mm
    pub soft_limit_min_deg: f32,
    pub soft_limit_max_deg: f32,
    pub homing_offset_rad: f32,
}

impl JointConfig {
    pub fn default_1dof(index: usize) -> Self {
        let slot = index.min(3);
        Self {
            name: format!("Joint {index}"),
            dof: JointDof::OneDof,
            motor_a: slot,
            motor_b: (slot + 1) % 4,
            sensor_a: slot,
            sensor_b: (slot + 1) % 4,
            preset: TransmissionPreset::DirectDrive,
            gear_ratio: 1.0,
            diff_matrix: [0.5, 0.5, 0.5, -0.5],
            linkage_lengths: [80.0, 28.0, 75.0, 42.0],
            soft_limit_min_deg: -180.0,
            soft_limit_max_deg: 180.0,
            homing_offset_rad: 0.0,
        }
    }

    pub fn default_2dof_wrist(motor_a: usize, motor_b: usize) -> Self {
        Self {
            name: "Wrist Pitch/Roll".to_string(),
            dof: JointDof::TwoDof,
            motor_a: motor_a.min(3),
            motor_b: motor_b.min(3),
            sensor_a: motor_a.min(3),
            sensor_b: motor_b.min(3),
            preset: TransmissionPreset::DifferentialWrist,
            gear_ratio: 3.0,
            diff_matrix: [0.5, 0.5, 0.5, -0.5],
            linkage_lengths: [70.0, 26.0, 68.0, 38.0],
            soft_limit_min_deg: -60.0,
            soft_limit_max_deg: 60.0,
            homing_offset_rad: 0.0,
        }
    }

    /// Canonical `REG_COUPLING_MASK` bit for a 2-DOF motor pair.
    pub fn coupling_bit(&self) -> u8 {
        if self.dof == JointDof::OneDof || self.motor_a == self.motor_b {
            return 0;
        }
        let lo = self.motor_a.min(self.motor_b);
        let hi = self.motor_a.max(self.motor_b);
        match (lo, hi) {
            (0, 1) => 0x01,
            (2, 3) => 0x02,
            (1, 2) => 0x04,
            (0, 2) => 0x08,
            (0, 3) => 0x10,
            (1, 3) => 0x20,
            _ => 0,
        }
    }

    /// Forward kinematics: converts motor shaft positions (rad) -> `(joint_a_rad, joint_b_rad)`.
    pub fn forward_kinematics(&self, motor_positions: &[f32; 4]) -> (f32, f32) {
        let ratio = self.gear_ratio.max(0.05);
        let ma = motor_positions[self.motor_a.min(3)] - self.homing_offset_rad;
        match self.dof {
            JointDof::OneDof => (ma / ratio, 0.0),
            JointDof::TwoDof => {
                let mb = motor_positions[self.motor_b.min(3)];
                let t = self.diff_matrix;
                let pitch = (t[0] * ma + t[1] * mb) / ratio;
                let roll = (t[2] * ma + t[3] * mb) / ratio;
                (pitch, roll)
            }
        }
    }

    /// Inverse kinematics: converts `(target_a_rad, target_b_rad)` -> `Vec<(motor_slot, motor_rad)>`.
    pub fn inverse_kinematics(&self, target_a: f32, target_b: f32) -> Vec<(usize, f32)> {
        let ratio = self.gear_ratio.max(0.05);
        match self.dof {
            JointDof::OneDof => vec![(self.motor_a.min(3), target_a * ratio + self.homing_offset_rad)],
            JointDof::TwoDof => {
                let [t11, t12, t21, t22] = self.diff_matrix;
                let det = t11 * t22 - t12 * t21;
                let (ma, mb) = if det.abs() > 1e-4 {
                    let pa = target_a * ratio;
                    let pb = target_b * ratio;
                    ((t22 * pa - t12 * pb) / det, (-t21 * pa + t11 * pb) / det)
                } else {
                    ((target_a + target_b) * ratio, (target_a - target_b) * ratio)
                };
                vec![(self.motor_a.min(3), ma + self.homing_offset_rad), (self.motor_b.min(3), mb)]
            }
        }
    }
}

pub struct JointSetupState {
    pub joints: Vec<JointConfig>,
    pub selected_joint: usize,
    pub show_advanced_kinematics: bool,
    pub active_nudge_motor: Option<usize>,
    pub active_nudge_dir: i8,
    pub dirty: bool,
    pub save_status: String,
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
            active_nudge_motor: None,
            active_nudge_dir: 0,
            dirty: false,
            save_status: String::new(),
        }
    }
}

impl JointSetupState {
    pub fn active_joint(&self) -> &JointConfig {
        &self.joints[self.selected_joint.min(self.joints.len().saturating_sub(1))]
    }

    pub fn total_coupling_mask(&self) -> u8 {
        self.joints.iter().fold(0u8, |acc, j| acc | j.coupling_bit())
    }

    pub fn sensor_map_bytes(&self, cal: &CalibrationState) -> [u8; 4] {
        let mut map = [0u8, 1, 2, 3];
        for m in 0..4 {
            if let Some(s) = cal.motors[m].assigned_sensor_slot {
                map[m] = s as u8;
            }
        }
        for j in &self.joints {
            map[j.motor_a.min(3)] = j.sensor_a.min(3) as u8;
            if j.dof == JointDof::TwoDof {
                map[j.motor_b.min(3)] = j.sensor_b.min(3) as u8;
            }
        }
        map
    }

    pub fn motor_conflict_message(&self) -> Option<String> {
        let mut claimed_by: [Option<usize>; 4] = [None; 4];
        for (j_idx, j) in self.joints.iter().enumerate() {
            let slots: Vec<usize> = match j.dof {
                JointDof::OneDof => vec![j.motor_a.min(3)],
                JointDof::TwoDof => {
                    if j.motor_a == j.motor_b {
                        return Some(format!(
                            "Joint J{j_idx} ({}) uses Motor {} for both A and B. Pick two different motors.",
                            j.name, j.motor_a
                        ));
                    }
                    vec![j.motor_a.min(3), j.motor_b.min(3)]
                }
            };
            for m in slots {
                if let Some(other) = claimed_by[m] {
                    return Some(format!(
                        "Motor {m} is claimed by both J{other} and J{j_idx}. Assign distinct motors before saving."
                    ));
                }
                claimed_by[m] = Some(j_idx);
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

    pub fn save_joints_and_profile(&mut self, cal: &mut CalibrationState, worker: &WorkerHandles) {
        let mask = self.total_coupling_mask();
        let sensor_map = self.sensor_map_bytes(cal);
        let active = self.active_joint().clone();

        for (m, &s) in sensor_map.iter().enumerate() {
            let s_idx = (s as usize).min(3);
            cal.motors[m].assigned_sensor_slot = Some(s_idx);
            cal.motors[m].assigned_sensor_label = format!("S{s_idx} · {}", cal.sensors[s_idx].label);
        }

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
        worker.send(WorkerCommand::CommitSector15Nvm { node_id: 1 });
        worker.send(WorkerCommand::BackupRuntimeProfileIni {
            node_id: 1,
            board_name: cal.assign_board_name.clone(),
            profile_name: cal.assign_profile_name.clone(),
            ini_path: None,
        });

        self.dirty = false;
        self.save_status = format!(
            "Saved {} joint(s) (mask 0x{:02X}) to flash NVM & {}.{}.ini",
            self.joints.len(),
            mask,
            cal.assign_board_name,
            cal.assign_profile_name
        );
    }
}

/// Renders Stage 4A: Full-width Joint Setup & Kinematics Builder.
pub fn render_joint_setup(
    state: &mut JointSetupState,
    cal: &mut CalibrationState,
    motor_positions: &[f32; 4],
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
) -> JointSetupAction {
    let mut action = JointSetupAction::None;
    let surface = theme.base_200();
    let border = theme.base_300();
    let text_main = theme.base_content();
    let text_muted = theme.text_muted();
    let accent = theme.accent_barefoc();
    let success = theme.success();
    let warning = theme.warning();

    if state.joints.is_empty() {
        state.joints.push(JointConfig::default_1dof(0));
    }
    if state.selected_joint >= state.joints.len() {
        state.selected_joint = 0;
    }

    let conflict_msg = state.motor_conflict_message();
    let total_rect = ui.available_rect_before_wrap();
    let rail_h = 40.0;
    let conflict_h = if conflict_msg.is_some() { 38.0 } else { 0.0 };
    let footer_h = 54.0;
    let gap = 10.0;

    let rail_rect = Rect::from_min_size(total_rect.min, Vec2::new(total_rect.width(), rail_h));
    let mut next_top = rail_rect.bottom() + gap;

    let conflict_rect = if conflict_msg.is_some() {
        let r = Rect::from_min_size(Pos2::new(total_rect.left(), next_top), Vec2::new(total_rect.width(), conflict_h));
        next_top = r.bottom() + gap;
        Some(r)
    } else {
        None
    };

    let footer_rect = Rect::from_min_size(
        Pos2::new(total_rect.left(), (total_rect.bottom() - footer_h).max(next_top + 140.0)),
        Vec2::new(total_rect.width(), footer_h),
    );
    let body_h = (footer_rect.top() - gap - next_top).max(160.0);
    let body_rect = Rect::from_min_size(Pos2::new(total_rect.left(), next_top), Vec2::new(total_rect.width(), body_h));

    ui.allocate_rect(total_rect, egui::Sense::hover());

    // -------------------------------------------------------------------------
    // 1. TOP JOINT RAIL
    // -------------------------------------------------------------------------
    ui.scope_builder(UiBuilder::new().max_rect(rail_rect), |ui| {
        render_joint_rail(state, ui, worker, theme, surface, border, text_main, text_muted, accent);
    });

    // Optional Conflict Banner
    if let (Some(c_rect), Some(conflict)) = (conflict_rect, &conflict_msg) {
        ui.scope_builder(UiBuilder::new().max_rect(c_rect), |ui| {
            Frame::new()
                .fill(surface)
                .stroke(Stroke::new(1.0, warning))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::symmetric(12, 8))
                .show(ui, |ui| {
                    ui.set_min_width((c_rect.width() - 24.0).max(120.0));
                    ui.horizontal(|ui| {
                        icons::render_icon(ui, "danger-circle", 16.0, warning);
                        ui.add_space(4.0);
                        ui.label(RichText::new(conflict).size(12.0).color(warning));
                    });
                });
        });
    }

    // -------------------------------------------------------------------------
    // 2. MAIN 2-PANE SPLIT (Left 52% Config | Right 48% Live Schematic + Nudge)
    // -------------------------------------------------------------------------
    let two_pane = body_rect.width() >= 820.0;
    if two_pane {
        let col_gap = 14.0;
        let left_w = ((body_rect.width() - col_gap) * 0.52).floor();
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
                    ui.set_min_size(Vec2::new((left_w - 36.0).max(120.0), (body_rect.height() - 36.0).max(120.0)));
                    egui::ScrollArea::vertical()
                        .id_salt("joints_left_scroll")
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            render_joint_builder_pane(
                                state, cal, motor_positions, ui, theme, surface, border, text_main, text_muted, accent,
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
                    ui.set_min_size(Vec2::new((right_w - 36.0).max(120.0), (body_rect.height() - 36.0).max(120.0)));
                    egui::ScrollArea::vertical()
                        .id_salt("joints_right_scroll")
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            render_kinematics_and_nudge_pane(
                                state, cal, motor_positions, ui, worker, theme, surface, border, text_main, text_muted, accent, success, warning,
                            );
                        });
                });
        });
    } else {
        ui.scope_builder(UiBuilder::new().max_rect(body_rect), |ui| {
            egui::ScrollArea::vertical()
                .id_salt("joints_compact_scroll")
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    Frame::new()
                        .fill(surface)
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::same(16))
                        .show(ui, |ui| {
                            render_joint_builder_pane(
                                state, cal, motor_positions, ui, theme, surface, border, text_main, text_muted, accent,
                            );
                        });
                    ui.add_space(12.0);
                    Frame::new()
                        .fill(surface)
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(8))
                        .inner_margin(Margin::same(16))
                        .show(ui, |ui| {
                            render_kinematics_and_nudge_pane(
                                state, cal, motor_positions, ui, worker, theme, surface, border, text_main, text_muted, accent, success, warning,
                            );
                        });
                });
        });
    }

    // -------------------------------------------------------------------------
    // 3. PINNED BOTTOM ACTION BAR
    // -------------------------------------------------------------------------
    let has_conflict = conflict_msg.is_some();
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
                        "Save Joints to Board & Profile *"
                    } else {
                        "Save Joints to Board & Profile"
                    };
                    let highlight = state.dirty && !has_conflict;
                    let save_btn = egui::Button::new(
                        RichText::new(save_label)
                            .size(13.0)
                            .strong()
                            .color(if highlight { theme.primary_content() } else { text_main }),
                    )
                    .fill(if highlight { theme.primary() } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if highlight { theme.primary() } else { border }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_enabled(!has_conflict, save_btn).clicked() {
                        state.save_joints_and_profile(cal, worker);
                    }

                    ui.add_space(10.0);
                    if !state.save_status.is_empty() {
                        ui.label(RichText::new(&state.save_status).size(12.0).color(success));
                    } else {
                        ui.label(
                            RichText::new(format!(
                                "Coupling Mask 0x{:02X} · saves to flash NVM and runtime INI",
                                state.total_coupling_mask()
                            ))
                            .monospace()
                            .size(11.5)
                            .color(text_muted),
                        );
                    }

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let drive_btn = egui::Button::new(
                            RichText::new("Open Drive Cockpit")
                                .size(13.0)
                                .strong()
                                .color(theme.primary_content()),
                        )
                        .fill(theme.primary())
                        .stroke(Stroke::new(1.0, theme.primary()))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([172.0, 34.0], drive_btn).clicked() {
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
fn render_joint_rail(
    state: &mut JointSetupState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
    surface: egui::Color32,
    border: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    accent: egui::Color32,
) {
    ui.horizontal(|ui| {
        for idx in 0..state.joints.len() {
            let j = &state.joints[idx];
            let active = state.selected_joint == idx;
            let dof_tag = if j.dof == JointDof::TwoDof { "2-DOF" } else { "1-DOF" };
            let label = format!("J{idx} · {} ({dof_tag})", j.name);
            let btn = egui::Button::new(
                RichText::new(label)
                    .size(12.5)
                    .strong()
                    .color(if active { theme.primary_content() } else { text_main }),
            )
            .fill(if active { theme.primary() } else { surface })
            .stroke(Stroke::new(1.0, if active { theme.primary() } else { border }))
            .corner_radius(CornerRadius::same(6))
            .min_size(Vec2::new(112.0, 34.0));
            if ui.add(btn).clicked() {
                state.stop_inline_nudge(worker);
                state.selected_joint = idx;
            }
        }

        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            if state.joints.len() < 4 {
                let add2 = egui::Button::new(RichText::new("+ 2-DOF Wrist").size(12.0).color(accent))
                    .fill(surface)
                    .stroke(Stroke::new(1.0, accent))
                    .corner_radius(CornerRadius::same(6));
                if ui.add_sized([114.0, 34.0], add2).clicked() {
                    let next = state.joints.len();
                    let ma = (next * 2).min(2);
                    let mb = (ma + 1).min(3);
                    state.joints.push(JointConfig::default_2dof_wrist(ma, mb));
                    state.selected_joint = next;
                    state.dirty = true;
                }

                let add1 = egui::Button::new(RichText::new("+ 1-DOF Joint").size(12.0).color(text_main))
                    .fill(surface)
                    .stroke(Stroke::new(1.0, border))
                    .corner_radius(CornerRadius::same(6));
                if ui.add_sized([110.0, 34.0], add1).clicked() {
                    let next = state.joints.len();
                    state.joints.push(JointConfig::default_1dof(next));
                    state.selected_joint = next;
                    state.dirty = true;
                }
            } else {
                ui.label(RichText::new("Max 4 joints").size(11.5).color(text_muted));
            }
        });
    });
}

#[allow(clippy::too_many_arguments)]
fn render_joint_builder_pane(
    state: &mut JointSetupState,
    cal: &CalibrationState,
    motor_positions: &[f32; 4],
    ui: &mut Ui,
    theme: &ThemeMode,
    surface: egui::Color32,
    border: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    accent: egui::Color32,
) {
    let idx = state.selected_joint;
    let total_joints = state.joints.len();
    let pane_w = ui.available_width().max(260.0);
    let mut dirty = false;
    let mut remove_current = false;

    {
        let j = &mut state.joints[idx];

        // Header + DOF Segmented Control + Optional Remove
        ui.horizontal(|ui| {
            ui.label(RichText::new("Joint Identity").size(15.5).strong().color(text_main));
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if total_joints > 1 {
                    let del = egui::Button::new(RichText::new("Remove").size(11.5).color(theme.error()))
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(5));
                    if ui.add_sized([66.0, 26.0], del).clicked() {
                        remove_current = true;
                    }
                }
            });
        });
        ui.add_space(10.0);

        ui.horizontal(|ui| {
            ui.label(RichText::new("Name").size(12.5).color(text_muted));
            if ui
                .add(egui::TextEdit::singleline(&mut j.name).desired_width((pane_w - 275.0).clamp(110.0, 200.0)))
                .changed()
            {
                dirty = true;
            }

            ui.add_space(8.0);
            for (dof, label) in [(JointDof::OneDof, "1-DOF"), (JointDof::TwoDof, "2-DOF")] {
                let active = j.dof == dof;
                let btn = egui::Button::new(
                    RichText::new(label)
                        .size(12.0)
                        .strong()
                        .color(if active { theme.primary_content() } else { text_main }),
                )
                .fill(if active { theme.primary() } else { theme.base_100() })
                .stroke(Stroke::new(1.0, if active { theme.primary() } else { border }))
                .corner_radius(CornerRadius::same(6));
                if ui.add_sized([74.0, 28.0], btn).clicked() && !active {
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

        ui.add_space(14.0);
        ui.separator();
        ui.add_space(12.0);

        // Clean Stacked Motor -> Sensor Wiring (never clips!)
        ui.label(RichText::new("Motor & Sensor Wiring").size(14.0).strong().color(text_main));
        ui.add_space(8.0);

        let combo_motor_w = 112.0;
        let combo_sensor_w = (pane_w - combo_motor_w - 110.0).clamp(130.0, 220.0);

        // Axis A Row
        ui.horizontal(|ui| {
            let lbl = if j.dof == JointDof::TwoDof { "Axis A" } else { "Drive" };
            ui.add_sized([48.0, 24.0], egui::Label::new(RichText::new(lbl).size(12.0).color(text_muted)));
            egui::ComboBox::from_id_salt(format!("j_ma_{idx}"))
                .selected_text(format!("Motor {}", j.motor_a))
                .width(combo_motor_w)
                .show_ui(ui, |ui| {
                    for m in 0..4 {
                        let tag = if cal.motors[m].align_complete { " · Ready" } else { "" };
                        if ui.selectable_value(&mut j.motor_a, m, format!("Motor {m}{tag}")).changed() {
                            dirty = true;
                        }
                    }
                });
            ui.label(RichText::new("→").size(12.5).color(text_muted));
            egui::ComboBox::from_id_salt(format!("j_sa_{idx}"))
                .selected_text(format!("S{} · {}", j.sensor_a, cal.sensors[j.sensor_a].short_chip))
                .width(combo_sensor_w)
                .show_ui(ui, |ui| {
                    for s in 0..4 {
                        if ui
                            .selectable_value(&mut j.sensor_a, s, format!("S{s} · {}", cal.sensors[s].label))
                            .changed()
                        {
                            dirty = true;
                        }
                    }
                });
        });

        // Axis B Row (2-DOF)
        if j.dof == JointDof::TwoDof {
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                ui.add_sized([48.0, 24.0], egui::Label::new(RichText::new("Axis B").size(12.0).color(text_muted)));
                egui::ComboBox::from_id_salt(format!("j_mb_{idx}"))
                    .selected_text(format!("Motor {}", j.motor_b))
                    .width(combo_motor_w)
                    .show_ui(ui, |ui| {
                        for m in 0..4 {
                            let tag = if cal.motors[m].align_complete { " · Ready" } else { "" };
                            if ui.selectable_value(&mut j.motor_b, m, format!("Motor {m}{tag}")).changed() {
                                dirty = true;
                            }
                        }
                    });
                ui.label(RichText::new("→").size(12.5).color(text_muted));
                egui::ComboBox::from_id_salt(format!("j_sb_{idx}"))
                    .selected_text(format!("S{} · {}", j.sensor_b, cal.sensors[j.sensor_b].short_chip))
                    .width(combo_sensor_w)
                    .show_ui(ui, |ui| {
                        for s in 0..4 {
                            if ui
                                .selectable_value(&mut j.sensor_b, s, format!("S{s} · {}", cal.sensors[s].label))
                                .changed()
                            {
                                dirty = true;
                            }
                        }
                    });
            });
        }

        ui.add_space(14.0);
        ui.separator();
        ui.add_space(12.0);

        // Visual Transmission Preset Grid (2x2 with mini drawn schematics)
        ui.horizontal(|ui| {
            ui.label(RichText::new("Transmission & Kinematics").size(14.0).strong().color(text_main));
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                ui.label(
                    RichText::new(j.preset.schema_name())
                        .monospace()
                        .size(11.0)
                        .color(text_muted),
                );
            });
        });
        ui.add_space(8.0);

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

        let card_gap = 8.0;
        let card_w = ((pane_w - card_gap) / 2.0).max(140.0);
        let card_h = 62.0;

        for chunk in presets.chunks(2) {
            ui.horizontal(|ui| {
                for (ci, &preset) in chunk.iter().enumerate() {
                    let selected = j.preset == preset;
                    let (rect, resp) = ui.allocate_exact_size(Vec2::new(card_w, card_h), egui::Sense::click());
                    let fill = if selected {
                        theme.base_100()
                    } else if resp.hovered() {
                        theme.base_300()
                    } else {
                        surface
                    };
                    let stroke_col = if selected { accent } else { border };
                    let painter = ui.painter();
                    painter.rect_filled(rect, CornerRadius::same(7), fill);
                    painter.rect_stroke(
                        rect,
                        CornerRadius::same(7),
                        Stroke::new(if selected { 1.5 } else { 1.0 }, stroke_col),
                        egui::StrokeKind::Inside,
                    );

                    // Left mini procedural schematic icon (36x36)
                    let icon_rect = Rect::from_min_size(
                        Pos2::new(rect.left() + 10.0, rect.center().y - 18.0),
                        Vec2::splat(36.0),
                    );
                    draw_preset_glyph(painter, icon_rect, preset, if selected { accent } else { text_muted }, border);

                    // Right title + 1-line subtitle
                    let text_x = icon_rect.right() + 10.0;
                    painter.text(
                        Pos2::new(text_x, rect.top() + 14.0),
                        egui::Align2::LEFT_TOP,
                        preset.label(),
                        egui::FontId::proportional(12.5),
                        if selected { accent } else { text_main },
                    );
                    painter.text(
                        Pos2::new(text_x, rect.top() + 33.0),
                        egui::Align2::LEFT_TOP,
                        preset.subtitle(),
                        egui::FontId::proportional(10.5),
                        text_muted,
                    );

                    if resp.clicked() {
                        j.preset = preset;
                        if preset == TransmissionPreset::DirectDrive {
                            j.gear_ratio = 1.0;
                        } else if preset == TransmissionPreset::LinearGear && (j.gear_ratio - 1.0).abs() < 0.01 {
                            j.gear_ratio = 6.0;
                        }
                        dirty = true;
                    }
                    if ci == 0 && chunk.len() == 2 {
                        ui.add_space(card_gap - 4.0);
                    }
                }
            });
            ui.add_space(card_gap - 2.0);
        }

        ui.add_space(10.0);

        // Gear Ratio & Travel Limits
        egui::Grid::new(format!("j_ratio_lim_{idx}"))
            .num_columns(2)
            .spacing([14.0, 8.0])
            .show(ui, |ui| {
                ui.label(RichText::new("Gear Ratio").size(12.5).color(text_muted));
                ui.horizontal(|ui| {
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
                    ui.add_space(6.0);
                    for ratio_preset in [1.0f32, 3.0, 6.0, 9.0] {
                        let active = (j.gear_ratio - ratio_preset).abs() < 0.05;
                        let b = egui::Button::new(
                            RichText::new(format!("{ratio_preset:.0}:1"))
                                .monospace()
                                .size(11.0)
                                .color(if active { theme.primary_content() } else { text_main }),
                        )
                        .fill(if active { theme.primary() } else { theme.base_100() })
                        .stroke(Stroke::new(1.0, if active { theme.primary() } else { border }))
                        .corner_radius(CornerRadius::same(4));
                        if ui.add_sized([38.0, 22.0], b).clicked() {
                            j.gear_ratio = ratio_preset;
                            if ratio_preset > 1.05 && j.preset == TransmissionPreset::DirectDrive {
                                j.preset = TransmissionPreset::LinearGear;
                            } else if ratio_preset <= 1.05 && j.preset == TransmissionPreset::LinearGear {
                                j.preset = TransmissionPreset::DirectDrive;
                            }
                            dirty = true;
                        }
                    }
                });
                ui.end_row();

                ui.label(RichText::new("Soft Travel").size(12.5).color(text_muted));
                ui.horizontal(|ui| {
                    if ui
                        .add(
                            egui::DragValue::new(&mut j.soft_limit_min_deg)
                                .range(-360.0..=0.0)
                                .speed(1.0)
                                .suffix("°"),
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
                                .suffix("°"),
                        )
                        .changed()
                    {
                        dirty = true;
                    }
                    ui.add_space(6.0);
                    let zero_btn = egui::Button::new(RichText::new("Zero Here").size(11.5).color(text_main))
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(5));
                    if ui.add_sized([76.0, 24.0], zero_btn).clicked() {
                        j.homing_offset_rad = motor_positions[j.motor_a.min(3)];
                        dirty = true;
                    }
                });
                ui.end_row();
            });

        ui.add_space(10.0);

        // Collapsible Fine-Tune Matrix & Linkage Lengths
        let adv_lbl = if state.show_advanced_kinematics {
            "Hide coupling matrix & linkage lengths"
        } else {
            "Show coupling matrix & linkage lengths"
        };
        if ui
            .add(
                egui::Button::new(RichText::new(adv_lbl).size(11.5).color(text_muted))
                    .fill(egui::Color32::TRANSPARENT)
                    .stroke(Stroke::NONE),
            )
            .clicked()
        {
            state.show_advanced_kinematics = !state.show_advanced_kinematics;
        }

        if state.show_advanced_kinematics {
            ui.add_space(6.0);
            if j.dof == JointDof::TwoDof {
                ui.horizontal(|ui| {
                    ui.label(RichText::new("2x2 Coupling Matrix").size(12.0).strong().color(text_main));
                    ui.add_space(8.0);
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
                    .spacing([10.0, 6.0])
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
                    .size(11.5)
                    .color(text_muted),
            );
            ui.add_space(4.0);
            egui::Grid::new(format!("link_len_{idx}"))
                .num_columns(4)
                .spacing([10.0, 6.0])
                .show(ui, |ui| {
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
                        if k == 1 {
                            ui.end_row();
                        }
                    }
                    ui.end_row();
                });
        }
    }

    if remove_current && state.joints.len() > 1 {
        state.joints.remove(idx);
        if state.selected_joint >= state.joints.len() {
            state.selected_joint = state.joints.len().saturating_sub(1);
        }
        state.dirty = true;
    } else if dirty {
        state.dirty = true;
    }
}

#[allow(clippy::too_many_arguments)]
fn render_kinematics_and_nudge_pane(
    state: &mut JointSetupState,
    cal: &mut CalibrationState,
    motor_positions: &[f32; 4],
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
    let joint = state.active_joint().clone();
    let (out_a, out_b) = joint.forward_kinematics(motor_positions);
    let pane_w = ui.available_width().max(260.0);

    // -------------------------------------------------------------------------
    // 1. LIVE ANIMATED KINEMATICS SCHEMATIC
    // -------------------------------------------------------------------------
    ui.horizontal(|ui| {
        icons::render_icon(ui, "compass", 16.0, accent);
        ui.add_space(4.0);
        ui.label(
            RichText::new(format!("Live Kinematics · {}", joint.preset.label()))
                .size(15.0)
                .strong()
                .color(text_main),
        );
    });
    ui.add_space(8.0);

    let (canvas_rect, _) = ui.allocate_exact_size(Vec2::new(pane_w, 172.0), egui::Sense::hover());
    draw_live_kinematics_canvas(
        ui.painter(),
        canvas_rect,
        &joint,
        motor_positions,
        out_a,
        out_b,
        theme,
        border,
        text_main,
        text_muted,
        accent,
        success,
        warning,
    );

    ui.add_space(14.0);
    ui.separator();
    ui.add_space(12.0);

    // -------------------------------------------------------------------------
    // 2. INLINE OPEN-LOOP NUDGE & 2x2 LIVE SENSOR MAPPER
    // -------------------------------------------------------------------------
    ui.horizontal(|ui| {
        icons::render_icon(ui, "bolt", 16.0, warning);
        ui.add_space(4.0);
        ui.label(
            RichText::new("Open-Loop Nudge & Sensor Check")
                .size(14.5)
                .strong()
                .color(text_main),
        );
    });
    ui.add_space(4.0);
    ui.label(
        RichText::new("Hold a motor button to spin gently and verify which encoder responds, then click Map.")
            .size(11.5)
            .color(text_muted),
    );
    ui.add_space(10.0);

    // Deadman Nudge Buttons
    let mut held_cmd: Option<(usize, i8)> = None;
    ui.horizontal(|ui| {
        let ma = joint.motor_a.min(3);
        let a_active = state.active_nudge_motor == Some(ma);
        let btn_a = egui::Button::new(
            RichText::new(format!("Hold Nudge M{ma}"))
                .size(12.5)
                .strong()
                .color(if a_active { theme.primary_content() } else { text_main }),
        )
        .fill(if a_active { accent } else { theme.base_100() })
        .stroke(Stroke::new(1.0, if a_active { accent } else { border }))
        .corner_radius(CornerRadius::same(6));
        if ui.add_sized([128.0, 34.0], btn_a).is_pointer_button_down_on() {
            held_cmd = Some((ma, 1));
        }

        if joint.dof == JointDof::TwoDof {
            let mb = joint.motor_b.min(3);
            let b_active = state.active_nudge_motor == Some(mb);
            let btn_b = egui::Button::new(
                RichText::new(format!("Hold Nudge M{mb}"))
                    .size(12.5)
                    .strong()
                    .color(if b_active { theme.primary_content() } else { text_main }),
            )
            .fill(if b_active { accent } else { theme.base_100() })
            .stroke(Stroke::new(1.0, if b_active { accent } else { border }))
            .corner_radius(CornerRadius::same(6));
            if ui.add_sized([128.0, 34.0], btn_b).is_pointer_button_down_on() {
                held_cmd = Some((mb, 1));
            }
        }

        let stop = egui::Button::new(RichText::new("STOP").size(12.5).strong().color(theme.error()))
            .fill(theme.base_100())
            .stroke(Stroke::new(1.0, theme.error()))
            .corner_radius(CornerRadius::same(6));
        if ui.add_sized([70.0, 34.0], stop).clicked() {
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

    ui.add_space(10.0);

    // 2x2 Compact Live Sensor Strip — zero clipping, instant mapping
    let tile_gap = 8.0;
    let tile_w = ((pane_w - tile_gap) / 2.0).max(130.0);
    let sel = state.selected_joint;
    let is_2dof = state.joints[sel].dof == JointDof::TwoDof;

    for row in [[0usize, 1], [2, 3]] {
        ui.horizontal_top(|ui| {
            for (ci, s_idx) in row.iter().copied().enumerate() {
                let sensor = cal.sensors[s_idx].clone();
                let moving = sensor.is_moving();
                let deg = sensor.angle_rad.to_degrees().rem_euclid(360.0);
                let is_a = state.joints[sel].sensor_a == s_idx;
                let is_b = is_2dof && state.joints[sel].sensor_b == s_idx;
                let stroke_col = if moving {
                    accent
                } else if is_a || is_b {
                    success
                } else {
                    border
                };

                let tile_h = 74.0;
                let (t_rect, _) = ui.allocate_exact_size(Vec2::new(tile_w, tile_h), egui::Sense::hover());
                ui.scope_builder(UiBuilder::new().max_rect(t_rect), |ui| {
                    Frame::new()
                        .fill(theme.base_100())
                        .stroke(Stroke::new(if moving { 1.5 } else { 1.0 }, stroke_col))
                        .corner_radius(CornerRadius::same(6))
                        .inner_margin(Margin::symmetric(10, 8))
                        .show(ui, |ui| {
                            let inner_w = (tile_w - 20.0).max(90.0);
                            ui.set_min_size(Vec2::new(inner_w, tile_h - 16.0));
                            ui.horizontal(|ui| {
                                ui.label(
                                    RichText::new(format!("S{s_idx}"))
                                        .monospace()
                                        .strong()
                                        .size(12.5)
                                        .color(if moving { accent } else { text_main }),
                                );
                                ui.label(
                                    RichText::new(format!("{deg:5.1}°"))
                                        .monospace()
                                        .size(12.5)
                                        .color(text_main),
                                );
                                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                    if moving {
                                        ui.label(
                                            RichText::new("MOVING")
                                                .monospace()
                                                .size(10.0)
                                                .strong()
                                                .color(accent),
                                        );
                                    } else {
                                        ui.label(
                                            RichText::new(&sensor.short_chip)
                                                .size(10.5)
                                                .color(text_muted),
                                        );
                                    }
                                });
                            });
                            ui.add_space(6.0);
                            ui.horizontal(|ui| {
                                let btn_w = if is_2dof { (inner_w - 6.0) / 2.0 } else { inner_w };
                                let a_lbl = if is_a {
                                    if is_2dof { "Sensor A" } else { "Mapped" }
                                } else if is_2dof {
                                    "Map A"
                                } else {
                                    "Map to Joint"
                                };
                                let a_hl = moving && !is_a;
                                let a_btn = egui::Button::new(
                                    RichText::new(a_lbl).size(11.0).strong().color(if a_hl {
                                        theme.primary_content()
                                    } else if is_a {
                                        success
                                    } else {
                                        text_main
                                    }),
                                )
                                .fill(if a_hl { theme.primary() } else { surface })
                                .stroke(Stroke::new(
                                    1.0,
                                    if a_hl {
                                        theme.primary()
                                    } else if is_a {
                                        success
                                    } else {
                                        border
                                    },
                                ))
                                .corner_radius(CornerRadius::same(4));
                                if ui.add_sized([btn_w, 24.0], a_btn).clicked() {
                                    state.joints[sel].sensor_a = s_idx;
                                    state.dirty = true;
                                }

                                if is_2dof {
                                    let b_lbl = if is_b { "Sensor B" } else { "Map B" };
                                    let b_btn = egui::Button::new(
                                        RichText::new(b_lbl).size(11.0).strong().color(if is_b {
                                            success
                                        } else {
                                            text_main
                                        }),
                                    )
                                    .fill(surface)
                                    .stroke(Stroke::new(1.0, if is_b { success } else { border }))
                                    .corner_radius(CornerRadius::same(4));
                                    if ui.add_sized([btn_w, 24.0], b_btn).clicked() {
                                        state.joints[sel].sensor_b = s_idx;
                                        state.dirty = true;
                                    }
                                }
                            });
                        });
                });

                if ci == 0 {
                    ui.add_space(tile_gap - 4.0);
                }
            }
        });
        ui.add_space(tile_gap - 2.0);
    }
}

/// Draws a crisp mini vector glyph for each transmission preset card.
fn draw_preset_glyph(
    painter: &egui::Painter,
    rect: Rect,
    preset: TransmissionPreset,
    fg: egui::Color32,
    muted: egui::Color32,
) {
    let c = rect.center();
    match preset {
        TransmissionPreset::DirectDrive => {
            painter.circle_stroke(c, 13.0, Stroke::new(1.6, fg));
            painter.line_segment([c, Pos2::new(c.x + 10.0, c.y - 6.0)], Stroke::new(2.0, fg));
            painter.circle_filled(c, 3.0, fg);
        }
        TransmissionPreset::LinearGear => {
            let c1 = Pos2::new(c.x - 7.0, c.y + 3.0);
            let c2 = Pos2::new(c.x + 7.0, c.y - 4.0);
            painter.circle_stroke(c1, 7.5, Stroke::new(1.5, fg));
            painter.circle_stroke(c2, 10.0, Stroke::new(1.5, fg));
            painter.circle_filled(c1, 2.0, fg);
            painter.circle_filled(c2, 2.0, fg);
        }
        TransmissionPreset::FourBarLinkage => {
            let p0 = Pos2::new(c.x - 12.0, c.y + 10.0);
            let p1 = Pos2::new(c.x - 7.0, c.y - 8.0);
            let p2 = Pos2::new(c.x + 9.0, c.y - 10.0);
            let p3 = Pos2::new(c.x + 12.0, c.y + 10.0);
            painter.line_segment([p0, p3], Stroke::new(1.2, muted));
            painter.line_segment([p0, p1], Stroke::new(1.8, fg));
            painter.line_segment([p1, p2], Stroke::new(1.8, fg));
            painter.line_segment([p2, p3], Stroke::new(1.8, fg));
            for p in [p0, p1, p2, p3] {
                painter.circle_filled(p, 2.2, fg);
            }
        }
        TransmissionPreset::EccentricCam => {
            painter.circle_stroke(Pos2::new(c.x - 2.0, c.y + 2.0), 11.0, Stroke::new(1.6, fg));
            painter.circle_filled(Pos2::new(c.x - 5.0, c.y + 5.0), 2.5, fg);
            painter.line_segment(
                [Pos2::new(c.x + 9.0, c.y + 2.0), Pos2::new(c.x + 15.0, c.y + 2.0)],
                Stroke::new(2.0, fg),
            );
        }
        TransmissionPreset::DifferentialWrist => {
            painter.circle_stroke(c, 13.0, Stroke::new(1.4, muted));
            painter.line_segment([Pos2::new(c.x - 12.0, c.y), Pos2::new(c.x + 12.0, c.y)], Stroke::new(1.2, muted));
            painter.line_segment([Pos2::new(c.x, c.y - 12.0), Pos2::new(c.x, c.y + 12.0)], Stroke::new(1.2, muted));
            let pt = Pos2::new(c.x + 6.0, c.y - 5.0);
            painter.line_segment([c, pt], Stroke::new(2.0, fg));
            painter.circle_filled(pt, 3.0, fg);
        }
        TransmissionPreset::DualMotorLinkage => {
            let a = Pos2::new(c.x - 11.0, c.y + 10.0);
            let b = Pos2::new(c.x + 11.0, c.y + 10.0);
            let top = Pos2::new(c.x + 2.0, c.y - 9.0);
            painter.line_segment([a, top], Stroke::new(1.8, fg));
            painter.line_segment([b, top], Stroke::new(1.8, fg));
            painter.circle_filled(a, 2.8, fg);
            painter.circle_filled(b, 2.8, fg);
            painter.circle_filled(top, 3.2, fg);
        }
    }
}

/// Renders the live animated 2D kinematics schematic for the active joint.
#[allow(clippy::too_many_arguments)]
fn draw_live_kinematics_canvas(
    painter: &egui::Painter,
    rect: Rect,
    joint: &JointConfig,
    motor_positions: &[f32; 4],
    out_a: f32,
    out_b: f32,
    theme: &ThemeMode,
    border: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    accent: egui::Color32,
    success: egui::Color32,
    warning: egui::Color32,
) {
    painter.rect_filled(rect, CornerRadius::same(7), theme.base_100());
    painter.rect_stroke(rect, CornerRadius::same(7), Stroke::new(1.0, border), egui::StrokeKind::Inside);

    let vis_center = Pos2::new(rect.left() + (rect.width() * 0.34).clamp(76.0, 118.0), rect.center().y);
    let info_x = vis_center.x + 76.0;
    let ma_pos = motor_positions[joint.motor_a.min(3)];

    if joint.dof == JointDof::TwoDof {
        let r = 56.0;
        painter.circle_stroke(vis_center, r, Stroke::new(1.5, border));
        painter.circle_stroke(vis_center, r * 0.5, Stroke::new(1.0, border));
        painter.line_segment(
            [Pos2::new(vis_center.x - r, vis_center.y), Pos2::new(vis_center.x + r, vis_center.y)],
            Stroke::new(1.0, border),
        );
        painter.line_segment(
            [Pos2::new(vis_center.x, vis_center.y - r), Pos2::new(vis_center.x, vis_center.y + r)],
            Stroke::new(1.0, border),
        );

        let lim = joint.soft_limit_max_deg.max(30.0).to_radians();
        let nx = (out_b / lim).clamp(-1.0, 1.0);
        let ny = -(out_a / lim).clamp(-1.0, 1.0);
        let dot = Pos2::new(vis_center.x + nx * (r - 6.0), vis_center.y + ny * (r - 6.0));
        painter.line_segment([vis_center, dot], Stroke::new(2.4, accent));
        painter.circle_filled(dot, 6.0, theme.primary());

        painter.text(
            Pos2::new(info_x, rect.top() + 24.0),
            egui::Align2::LEFT_TOP,
            format!("PITCH  {:+.1}°", out_a.to_degrees()),
            egui::FontId::monospace(15.0),
            text_main,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 50.0),
            egui::Align2::LEFT_TOP,
            format!("ROLL   {:+.1}°", out_b.to_degrees()),
            egui::FontId::monospace(15.0),
            accent,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 86.0),
            egui::Align2::LEFT_TOP,
            format!(
                "M{} {:+.0}°  ·  M{} {:+.0}°",
                joint.motor_a,
                ma_pos.to_degrees(),
                joint.motor_b,
                motor_positions[joint.motor_b.min(3)].to_degrees()
            ),
            egui::FontId::monospace(11.5),
            text_muted,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 112.0),
            egui::Align2::LEFT_TOP,
            format!("Ratio {:.1}:1 · Mask 0x{:02X}", joint.gear_ratio, joint.coupling_bit()),
            egui::FontId::monospace(11.5),
            success,
        );
    } else {
        match joint.preset {
            TransmissionPreset::FourBarLinkage => {
                // Animated 4-bar linkage bars
                let p0 = Pos2::new(vis_center.x - 42.0, vis_center.y + 30.0);
                let p3 = Pos2::new(vis_center.x + 42.0, vis_center.y + 30.0);
                let crank_r = 28.0;
                let p1 = Pos2::new(p0.x + crank_r * ma_pos.cos(), p0.y - crank_r * ma_pos.sin());
                let rocker_r = 38.0;
                let rocker_a = 1.65 + 0.35 * out_a.sin();
                let p2 = Pos2::new(p3.x + rocker_r * rocker_a.cos(), p3.y - rocker_r * rocker_a.sin());

                painter.line_segment([p0, p3], Stroke::new(1.5, border));
                painter.line_segment([p0, p1], Stroke::new(3.0, theme.primary()));
                painter.line_segment([p1, p2], Stroke::new(2.4, text_main));
                painter.line_segment([p2, p3], Stroke::new(3.0, accent));
                for p in [p0, p1, p2, p3] {
                    painter.circle_filled(p, 4.0, text_main);
                }
            }
            TransmissionPreset::EccentricCam => {
                let offset = 10.0;
                let lobe_c = Pos2::new(vis_center.x + offset * ma_pos.cos(), vis_center.y + offset * ma_pos.sin());
                painter.circle_stroke(lobe_c, 34.0, Stroke::new(2.2, accent));
                painter.circle_filled(vis_center, 4.5, theme.primary());
                let follower_x = lobe_c.x + 34.0;
                painter.line_segment(
                    [Pos2::new(follower_x, vis_center.y - 16.0), Pos2::new(follower_x, vis_center.y + 16.0)],
                    Stroke::new(3.0, warning),
                );
            }
            TransmissionPreset::LinearGear => {
                // Meshing driver pinion + larger driven output gear
                let c_in = Pos2::new(vis_center.x - 32.0, vis_center.y + 12.0);
                let c_out = Pos2::new(vis_center.x + 18.0, vis_center.y - 4.0);
                let r_in = 20.0;
                let r_out = 36.0;
                painter.circle_stroke(c_in, r_in, Stroke::new(1.6, border));
                painter.circle_stroke(c_out, r_out, Stroke::new(1.8, border));
                let in_tip = Pos2::new(c_in.x + (r_in - 3.0) * ma_pos.cos(), c_in.y + (r_in - 3.0) * ma_pos.sin());
                let out_tip = Pos2::new(c_out.x + (r_out - 5.0) * out_a.cos(), c_out.y + (r_out - 5.0) * out_a.sin());
                painter.line_segment([c_in, in_tip], Stroke::new(2.4, theme.primary()));
                painter.line_segment([c_out, out_tip], Stroke::new(3.0, accent));
                painter.circle_filled(c_in, 3.0, text_main);
                painter.circle_filled(c_out, 4.0, text_main);
            }
            _ => {
                // Direct Drive Rotary Dial with Soft Limit Ticks
                let r = 52.0;
                painter.circle_stroke(vis_center, r, Stroke::new(1.5, border));
                for lim in [joint.soft_limit_min_deg.to_radians(), joint.soft_limit_max_deg.to_radians()] {
                    let p0 = Pos2::new(vis_center.x + (r - 8.0) * lim.cos(), vis_center.y + (r - 8.0) * lim.sin());
                    let p1 = Pos2::new(vis_center.x + (r + 3.0) * lim.cos(), vis_center.y + (r + 3.0) * lim.sin());
                    painter.line_segment([p0, p1], Stroke::new(2.2, warning));
                }
                let tip = Pos2::new(vis_center.x + (r - 5.0) * out_a.cos(), vis_center.y + (r - 5.0) * out_a.sin());
                painter.line_segment([vis_center, tip], Stroke::new(3.0, accent));
                painter.circle_filled(vis_center, 4.5, text_main);
            }
        }

        // Right numeric readout column
        let wrapped_deg = (out_a.rem_euclid(TAU)).to_degrees();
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
            format!("{:+.1}°", out_a.to_degrees()),
            egui::FontId::monospace(20.0),
            text_main,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 78.0),
            egui::Align2::LEFT_TOP,
            format!("Wrapped {:5.1}°", wrapped_deg),
            egui::FontId::monospace(11.5),
            text_muted,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 100.0),
            egui::Align2::LEFT_TOP,
            format!("M{} shaft {:+.1}°", joint.motor_a, ma_pos.to_degrees()),
            egui::FontId::monospace(11.5),
            text_muted,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 122.0),
            egui::Align2::LEFT_TOP,
            format!("Ratio {:.1}:1", joint.gear_ratio),
            egui::FontId::monospace(12.0),
            accent,
        );
    }
}

/// Clamps a target degree value to the joint's soft limits.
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
        state.joints[1].motor_a = 0;
        assert!(state.motor_conflict_message().is_some());
    }
}
