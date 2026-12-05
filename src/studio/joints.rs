//! Stage 4A: Dynamic Joint Setup & Kinematics Builder.
//!
//! 100% dynamically adapts to the active board's enabled motors (1..N) and sensor ports (1..M):
//! - Dynamic joint rail (`J0..J{K-1}`, `+ 1-DOF`, and `+ 2-DOF` whenever >=2 enabled motors exist)
//! - Left pane (52%): Joint identity, enabled Motor->Sensor wiring, optional External Output Sensor
//!   (Dual-Encoder), visual vector transmission preset cards, gear ratio / travel limits, and
//!   collapsible 2x2 matrix & linkage lengths
//! - Right pane (48%): Animated live mechanism canvas (with dual-encoder deflection readout) +
//!   inline deadman Open-Loop Nudge & dynamic live sensor mapper
//! - Pinned bottom bar: Save Joints to Board & Profile (flash NVM + runtime INI) & Open Drive & Live Scope

use std::f32::consts::TAU;

use egui::{Align, CornerRadius, Frame, Layout, Margin, Pos2, Rect, RichText, Stroke, Ui, UiBuilder, Vec2};

use crate::bsp::schema::BarefocBoardConfig;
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

    pub fn from_cfg_str(raw: &str, dof: JointDof) -> Self {
        match raw.trim().to_ascii_lowercase().as_str() {
            "direct" => Self::DirectDrive,
            "linear_gear" | "gear" => Self::LinearGear,
            "four_bar" | "four_bar_linkage" => Self::FourBarLinkage,
            "eccentric_cam" | "cam" => Self::EccentricCam,
            "differential" | "differential_wrist" => Self::DifferentialWrist,
            "dual_motor_linkage" | "dual_four_bar" => Self::DualMotorLinkage,
            _ => match dof {
                JointDof::OneDof => Self::DirectDrive,
                JointDof::TwoDof => Self::DifferentialWrist,
            },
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
    /// Optional secondary External Output Sensor (Dual-Encoder) for output angle & gear deflection.
    pub output_sensor: Option<usize>,
    pub preset: TransmissionPreset,
    pub gear_ratio: f32,
    pub diff_matrix: [f32; 4],    // [T11, T12, T21, T22]
    pub linkage_lengths: [f32; 4], // [L1, L2, L3, L4] in mm
    pub soft_limit_min_deg: f32,
    pub soft_limit_max_deg: f32,
    pub homing_offset_rad: f32,
}

impl JointConfig {
    pub fn default_1dof(index: usize) -> Self {
        Self {
            name: format!("Joint {index}"),
            dof: JointDof::OneDof,
            motor_a: index,
            motor_b: index + 1,
            sensor_a: index,
            sensor_b: index + 1,
            output_sensor: None,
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
            motor_a,
            motor_b,
            sensor_a: motor_a,
            sensor_b: motor_b,
            output_sensor: None,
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

    /// Forward kinematics: converts dynamic motor shaft positions (rad) -> `(joint_a_rad, joint_b_rad)`.
    pub fn forward_kinematics(&self, motor_positions: &[f32]) -> (f32, f32) {
        let ratio = self.gear_ratio.max(0.05);
        let ma = motor_positions.get(self.motor_a).copied().unwrap_or(0.0) - self.homing_offset_rad;
        match self.dof {
            JointDof::OneDof => (ma / ratio, 0.0),
            JointDof::TwoDof => {
                let mb = motor_positions.get(self.motor_b).copied().unwrap_or(0.0);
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
            JointDof::OneDof => vec![(self.motor_a, target_a * ratio + self.homing_offset_rad)],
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
                vec![(self.motor_a, ma + self.homing_offset_rad), (self.motor_b, mb)]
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
            joints: vec![JointConfig::default_1dof(0)],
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
    /// Dynamically hydrates initial joints from a board's `[kinematics <name>]` sections or
    /// creates sensible defaults matching the board's actual motor count (1..N).
    pub fn sync_from_board_config(&mut self, cfg: &BarefocBoardConfig, cal: &CalibrationState) {
        self.selected_joint = 0;
        self.active_nudge_motor = None;
        self.active_nudge_dir = 0;
        let max_motor = cal.motors.len().saturating_sub(1);
        let max_sensor = cal.sensors.len().saturating_sub(1);

        let mut hydrated: Vec<JointConfig> = Vec::new();
        for (name, kj) in &cfg.kinematics {
            let dof = if kj.dof() == Some(2) && cal.motors.len() >= 2 {
                JointDof::TwoDof
            } else {
                JointDof::OneDof
            };
            let preset = TransmissionPreset::from_cfg_str(kj.effective_transmission(), dof);
            let ma = match dof {
                JointDof::OneDof => (kj.motor.unwrap_or(0) as usize).min(max_motor),
                JointDof::TwoDof => (kj.motors.first().copied().unwrap_or(0) as usize).min(max_motor),
            };
            let mb = match dof {
                JointDof::OneDof => (ma + 1).min(max_motor),
                JointDof::TwoDof => {
                    let raw_b = kj.motors.get(1).copied().unwrap_or(1) as usize;
                    let clamped = raw_b.min(max_motor);
                    if clamped == ma && max_motor > 0 {
                        (ma + 1) % (max_motor + 1)
                    } else {
                        clamped
                    }
                }
            };
            let sa = match dof {
                JointDof::OneDof => (kj.sensor.map(|v| v as usize).unwrap_or(ma)).min(max_sensor),
                JointDof::TwoDof => (kj.sensors.first().map(|v| *v as usize).unwrap_or(ma)).min(max_sensor),
            };
            let sb = match dof {
                JointDof::OneDof => mb.min(max_sensor),
                JointDof::TwoDof => (kj.sensors.get(1).map(|v| *v as usize).unwrap_or(mb)).min(max_sensor),
            };

            hydrated.push(JointConfig {
                name: name.clone(),
                dof,
                motor_a: ma,
                motor_b: mb,
                sensor_a: sa,
                sensor_b: sb,
                output_sensor: None,
                preset,
                gear_ratio: kj.gear_ratio.max(0.05),
                diff_matrix: kj.diff_matrix,
                linkage_lengths: kj.linkage_lengths,
                soft_limit_min_deg: kj
                    .soft_limit_min_rad
                    .map(|r| r.to_degrees())
                    .unwrap_or(if dof == JointDof::TwoDof { -60.0 } else { -180.0 }),
                soft_limit_max_deg: kj
                    .soft_limit_max_rad
                    .map(|r| r.to_degrees())
                    .unwrap_or(if dof == JointDof::TwoDof { 60.0 } else { 180.0 }),
                homing_offset_rad: 0.0,
            });
        }

        if hydrated.is_empty() {
            let m_count = cal.motors.len().max(1);
            for slot in 0..m_count {
                let mut j = JointConfig::default_1dof(slot);
                j.name = cal
                    .motors
                    .get(slot)
                    .map(|m| format!("Joint {}", m.name))
                    .unwrap_or_else(|| format!("Joint {slot}"));
                j.motor_a = slot;
                j.motor_b = if m_count > 1 { (slot + 1) % m_count } else { slot };
                j.sensor_a = cal
                    .motors
                    .get(slot)
                    .and_then(|m| m.assigned_sensor_slot)
                    .unwrap_or(slot.min(max_sensor));
                j.sensor_b = j.motor_b.min(max_sensor);
                // If an extra sensor exists beyond motor count on a 1-motor board, expose it easily
                if m_count == 1 && cal.sensors.len() > 1 {
                    j.output_sensor = Some(1);
                }
                hydrated.push(j);
            }
        }

        self.joints = hydrated;
        self.dirty = false;
        self.save_status.clear();
    }

    pub fn active_joint(&self) -> &JointConfig {
        &self.joints[self.selected_joint.min(self.joints.len().saturating_sub(1))]
    }

    pub fn total_coupling_mask(&self) -> u8 {
        self.joints.iter().fold(0u8, |acc, j| acc | j.coupling_bit())
    }

    pub fn sensor_map_bytes(&self, cal: &CalibrationState) -> [u8; 4] {
        let mut map = [0u8, 1, 2, 3];
        for (m, motor) in cal.motors.iter().take(4).enumerate() {
            if let Some(s) = motor.assigned_sensor_slot {
                map[m] = s as u8;
            }
        }
        for j in &self.joints {
            if j.motor_a < 4 {
                map[j.motor_a] = j.sensor_a as u8;
            }
            if j.dof == JointDof::TwoDof && j.motor_b < 4 {
                map[j.motor_b] = j.sensor_b as u8;
            }
        }
        map
    }

    pub fn motor_conflict_message(&self, cal: &CalibrationState) -> Option<String> {
        let motor_count = cal.motors.len().max(1);
        let mut claimed_by: Vec<Option<usize>> = vec![None; motor_count];

        for (j_idx, j) in self.joints.iter().enumerate() {
            let slots: Vec<usize> = match j.dof {
                JointDof::OneDof => vec![j.motor_a],
                JointDof::TwoDof => {
                    if j.motor_a == j.motor_b {
                        return Some(format!(
                            "Joint J{j_idx} ({}) uses Motor {} for both A and B. Pick two different motors.",
                            j.name, j.motor_a
                        ));
                    }
                    vec![j.motor_a, j.motor_b]
                }
            };
            for m in slots {
                if let Some(motor) = cal.motors.get(m) {
                    if !motor.enabled {
                        return Some(format!(
                            "Joint J{j_idx} ({}) uses M{m} ({}), which is disabled in Board Setup.",
                            j.name, motor.name
                        ));
                    }
                } else {
                    return Some(format!(
                        "Joint J{j_idx} ({}) references M{m}, which does not exist on this board.",
                        j.name
                    ));
                }
                if let Some(other) = claimed_by[m] {
                    return Some(format!(
                        "Motor M{m} is claimed by both J{other} and J{j_idx}. Assign distinct motors before saving."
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

        for j in &self.joints {
            if let Some(m) = cal.motors.get_mut(j.motor_a) {
                if j.sensor_a < cal.sensors.len() {
                    m.assigned_sensor_slot = Some(j.sensor_a);
                }
            }
            if j.dof == JointDof::TwoDof {
                if let Some(m) = cal.motors.get_mut(j.motor_b) {
                    if j.sensor_b < cal.sensors.len() {
                        m.assigned_sensor_slot = Some(j.sensor_b);
                    }
                }
            }
        }
        cal.refresh_motor_sensor_labels();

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

/// Renders Stage 4A: Dynamic Joint Setup & Kinematics Builder.
pub fn render_joint_setup(
    state: &mut JointSetupState,
    cal: &mut CalibrationState,
    motor_positions: &[f32],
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
        let first_m = cal.enabled_motor_indices().first().copied().unwrap_or(0);
        let mut j = JointConfig::default_1dof(0);
        j.motor_a = first_m;
        j.sensor_a = cal
            .motors
            .get(first_m)
            .and_then(|m| m.assigned_sensor_slot)
            .unwrap_or(0);
        state.joints.push(j);
    }
    if state.selected_joint >= state.joints.len() {
        state.selected_joint = 0;
    }

    let conflict_msg = state.motor_conflict_message(cal);
    let total_rect = ui.available_rect_before_wrap();
    let rail_h = 40.0;
    let conflict_h = if conflict_msg.is_some() { 38.0 } else { 0.0 };
    let footer_h = 52.0;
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
    // 1. DYNAMIC TOP JOINT RAIL
    // -------------------------------------------------------------------------
    ui.scope_builder(UiBuilder::new().max_rect(rail_rect), |ui| {
        render_joint_rail(state, cal, ui, worker, theme, surface, border, text_main, text_muted, accent);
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
    let two_pane = body_rect.width() >= 760.0;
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
                                state, cal, motor_positions, ui, worker, theme, surface, border, text_main, text_muted, accent,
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
                                state, cal, motor_positions, ui, worker, theme, surface, border, text_main, text_muted, accent,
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
            .inner_margin(Margin::symmetric(14, 8))
            .show(ui, |ui| {
                ui.set_min_width((footer_rect.width() - 28.0).max(200.0));
                ui.horizontal(|ui| {
                    let save_label = if state.dirty {
                        "Save Joints to Board & Profile *"
                    } else {
                        "Save Joints to Board & Profile"
                    };
                    let highlight = state.dirty && !has_conflict;
                    let save_btn = egui::Button::new(
                        RichText::new(save_label)
                            .size(12.5)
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
                            RichText::new("Open Drive & Live Scope")
                                .size(12.5)
                                .strong()
                                .color(theme.primary_content()),
                        )
                        .fill(theme.primary())
                        .stroke(Stroke::new(1.0, theme.primary()))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([186.0, 34.0], drive_btn).clicked() {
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
    cal: &CalibrationState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
    surface: egui::Color32,
    border: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    accent: egui::Color32,
) {
    let enabled_motors = cal.enabled_motor_indices();
    let can_2dof = enabled_motors.len() >= 2;
    let max_joints = enabled_motors.len().max(1).max(8);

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
            if state.joints.len() < max_joints {
                if can_2dof {
                    let add2 = egui::Button::new(RichText::new("+ 2-DOF Joint").size(12.0).color(accent))
                        .fill(surface)
                        .stroke(Stroke::new(1.0, accent))
                        .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([110.0, 34.0], add2).clicked() {
                        // Pick first two unclaimed enabled motors if available
                        let mut claimed = std::collections::HashSet::new();
                        for j in &state.joints {
                            claimed.insert(j.motor_a);
                            if j.dof == JointDof::TwoDof {
                                claimed.insert(j.motor_b);
                            }
                        }
                        let free: Vec<usize> = enabled_motors
                            .iter()
                            .copied()
                            .filter(|m| !claimed.contains(m))
                            .collect();
                        let (ma, mb) = if free.len() >= 2 {
                            (free[0], free[1])
                        } else {
                            (enabled_motors[0], enabled_motors[1])
                        };
                        let mut j = JointConfig::default_2dof_wrist(ma, mb);
                        j.sensor_a = cal
                            .motors
                            .get(ma)
                            .and_then(|m| m.assigned_sensor_slot)
                            .unwrap_or(0);
                        j.sensor_b = cal
                            .motors
                            .get(mb)
                            .and_then(|m| m.assigned_sensor_slot)
                            .unwrap_or(0);
                        state.joints.push(j);
                        state.selected_joint = state.joints.len() - 1;
                        state.dirty = true;
                    }
                }

                let add1 = egui::Button::new(RichText::new("+ 1-DOF Joint").size(12.0).color(text_main))
                    .fill(surface)
                    .stroke(Stroke::new(1.0, border))
                    .corner_radius(CornerRadius::same(6));
                if ui.add_sized([108.0, 34.0], add1).clicked() {
                    let mut claimed = std::collections::HashSet::new();
                    for j in &state.joints {
                        claimed.insert(j.motor_a);
                        if j.dof == JointDof::TwoDof {
                            claimed.insert(j.motor_b);
                        }
                    }
                    let next_m = enabled_motors
                        .iter()
                        .copied()
                        .find(|m| !claimed.contains(m))
                        .or_else(|| enabled_motors.first().copied())
                        .unwrap_or(0);
                    let mut j = JointConfig::default_1dof(state.joints.len());
                    j.motor_a = next_m;
                    j.sensor_a = cal
                        .motors
                        .get(next_m)
                        .and_then(|m| m.assigned_sensor_slot)
                        .unwrap_or(0);
                    state.joints.push(j);
                    state.selected_joint = state.joints.len() - 1;
                    state.dirty = true;
                }
            } else {
                ui.label(RichText::new("Joint limit reached").size(11.5).color(text_muted));
            }
        });
    });
}

#[allow(clippy::too_many_arguments)]
fn render_joint_builder_pane(
    state: &mut JointSetupState,
    cal: &mut CalibrationState,
    motor_positions: &[f32],
    ui: &mut Ui,
    worker: &WorkerHandles,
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
    let enabled_motors = cal.enabled_motor_indices();
    let can_2dof = enabled_motors.len() >= 2;
    let mut dirty = false;
    let mut remove_current = false;
    let mut add_ext_sensor_now = false;

    {
        let j = &mut state.joints[idx];

        // Header + Optional Remove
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
                let allowed = dof == JointDof::OneDof || can_2dof;
                let btn = egui::Button::new(
                    RichText::new(label)
                        .size(12.0)
                        .strong()
                        .color(if active {
                            theme.primary_content()
                        } else if allowed {
                            text_main
                        } else {
                            text_muted
                        }),
                )
                .fill(if active { theme.primary() } else { theme.base_100() })
                .stroke(Stroke::new(1.0, if active { theme.primary() } else { border }))
                .corner_radius(CornerRadius::same(6));
                let resp = ui.add_enabled(allowed, btn);
                if !allowed {
                    resp.clone().on_disabled_hover_text(
                        "Requires at least 2 enabled motor drivers in Board Setup",
                    );
                }
                if resp.clicked() && !active {
                    j.dof = dof;
                    j.preset = match dof {
                        JointDof::OneDof => TransmissionPreset::DirectDrive,
                        JointDof::TwoDof => TransmissionPreset::DifferentialWrist,
                    };
                    if dof == JointDof::TwoDof && j.motor_a == j.motor_b && enabled_motors.len() >= 2 {
                        j.motor_b = enabled_motors
                            .iter()
                            .copied()
                            .find(|&m| m != j.motor_a)
                            .unwrap_or(enabled_motors[1]);
                        j.sensor_b = cal
                            .motors
                            .get(j.motor_b)
                            .and_then(|m| m.assigned_sensor_slot)
                            .unwrap_or(0);
                    }
                    dirty = true;
                }
            }
        });

        ui.add_space(14.0);
        ui.separator();
        ui.add_space(12.0);

        // Dynamic Motor -> Sensor Wiring + Optional External Output Sensor
        ui.label(RichText::new("Motors & Sensors").size(14.0).strong().color(text_main));
        ui.add_space(8.0);

        let combo_motor_w = 132.0;
        let combo_sensor_w = (pane_w - combo_motor_w - 116.0).clamp(124.0, 220.0);

        let motor_label = |m_idx: usize| -> String {
            if let Some(m) = cal.motors.get(m_idx) {
                let st = if !m.enabled {
                    " (Off)"
                } else if m.align_complete {
                    " · Ready"
                } else {
                    ""
                };
                format!("M{m_idx} · {}{st}", m.name)
            } else {
                format!("M{m_idx}")
            }
        };
        let sensor_short_label = |s_idx: usize| -> String {
            if let Some(s) = cal.sensors.get(s_idx) {
                format!("S{s_idx} · {} ({})", s.name, s.short_chip)
            } else {
                format!("S{s_idx}")
            }
        };

        // Axis A Row
        ui.horizontal(|ui| {
            let lbl = if j.dof == JointDof::TwoDof { "Axis A" } else { "Drive" };
            ui.add_sized([52.0, 24.0], egui::Label::new(RichText::new(lbl).size(12.0).color(text_muted)));
            egui::ComboBox::from_id_salt(format!("j_ma_{idx}"))
                .selected_text(motor_label(j.motor_a))
                .width(combo_motor_w)
                .show_ui(ui, |ui| {
                    for &m in &enabled_motors {
                        if ui.selectable_value(&mut j.motor_a, m, motor_label(m)).changed() {
                            if let Some(ms) = cal.motors.get(m).and_then(|mc| mc.assigned_sensor_slot) {
                                j.sensor_a = ms;
                            }
                            dirty = true;
                        }
                    }
                });
            ui.label(RichText::new("→").size(12.5).color(text_muted));
            egui::ComboBox::from_id_salt(format!("j_sa_{idx}"))
                .selected_text(sensor_short_label(j.sensor_a))
                .width(combo_sensor_w)
                .show_ui(ui, |ui| {
                    for s in 0..cal.sensors.len() {
                        if ui.selectable_value(&mut j.sensor_a, s, sensor_short_label(s)).changed() {
                            dirty = true;
                        }
                    }
                });
        });

        // Axis B Row (2-DOF)
        if j.dof == JointDof::TwoDof {
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                ui.add_sized([52.0, 24.0], egui::Label::new(RichText::new("Axis B").size(12.0).color(text_muted)));
                egui::ComboBox::from_id_salt(format!("j_mb_{idx}"))
                    .selected_text(motor_label(j.motor_b))
                    .width(combo_motor_w)
                    .show_ui(ui, |ui| {
                        for &m in &enabled_motors {
                            if ui.selectable_value(&mut j.motor_b, m, motor_label(m)).changed() {
                                if let Some(ms) = cal.motors.get(m).and_then(|mc| mc.assigned_sensor_slot) {
                                    j.sensor_b = ms;
                                }
                                dirty = true;
                            }
                        }
                    });
                ui.label(RichText::new("→").size(12.5).color(text_muted));
                egui::ComboBox::from_id_salt(format!("j_sb_{idx}"))
                    .selected_text(sensor_short_label(j.sensor_b))
                    .width(combo_sensor_w)
                    .show_ui(ui, |ui| {
                        for s in 0..cal.sensors.len() {
                            if ui.selectable_value(&mut j.sensor_b, s, sensor_short_label(s)).changed() {
                                dirty = true;
                            }
                        }
                    });
            });
        }

        // Optional External Output Sensor (Dual-Encoder)
        ui.add_space(8.0);
        ui.horizontal(|ui| {
            ui.add_sized(
                [52.0, 24.0],
                egui::Label::new(RichText::new("Output").size(12.0).color(text_muted)),
            );
            let out_sel_txt = match j.output_sensor {
                Some(s) => format!("Dual-Enc: {}", sensor_short_label(s)),
                None => "None (Motor sensor only)".to_string(),
            };
            egui::ComboBox::from_id_salt(format!("j_out_sens_{idx}"))
                .selected_text(out_sel_txt)
                .width((pane_w - 196.0).clamp(150.0, 260.0))
                .show_ui(ui, |ui| {
                    if ui
                        .selectable_value(&mut j.output_sensor, None, "None (Motor sensor only)")
                        .changed()
                    {
                        dirty = true;
                    }
                    for s in 0..cal.sensors.len() {
                        if ui
                            .selectable_value(
                                &mut j.output_sensor,
                                Some(s),
                                format!("External Output · {}", sensor_short_label(s)),
                            )
                            .changed()
                        {
                            dirty = true;
                        }
                    }
                });

            let add_ext_btn = egui::Button::new(RichText::new("+ Ext Sensor").size(11.0).color(accent))
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(5));
            if ui.add_sized([92.0, 24.0], add_ext_btn).clicked() {
                add_ext_sensor_now = true;
            }
        });

        ui.add_space(14.0);
        ui.separator();
        ui.add_space(12.0);

        // Visual Transmission Preset Grid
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

                    let icon_rect = Rect::from_min_size(
                        Pos2::new(rect.left() + 10.0, rect.center().y - 18.0),
                        Vec2::splat(36.0),
                    );
                    draw_preset_glyph(painter, icon_rect, preset, if selected { accent } else { text_muted }, border);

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
                        j.homing_offset_rad = motor_positions.get(j.motor_a).copied().unwrap_or(0.0);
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

    if add_ext_sensor_now {
        let new_s = cal.add_external_sensor(worker);
        state.joints[idx].output_sensor = Some(new_s);
        state.dirty = true;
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
    motor_positions: &[f32],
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
    let ext_output_angle = joint
        .output_sensor
        .and_then(|s_idx| cal.sensors.get(s_idx))
        .map(|s| (s.slot, s.angle_rad));
    let pane_w = ui.available_width().max(260.0);

    // -------------------------------------------------------------------------
    // 1. LIVE ANIMATED KINEMATICS SCHEMATIC (with optional Dual-Encoder overlay)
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

    let (canvas_rect, _) = ui.allocate_exact_size(Vec2::new(pane_w, 176.0), egui::Sense::hover());
    draw_live_kinematics_canvas(
        ui.painter(),
        canvas_rect,
        &joint,
        motor_positions,
        out_a,
        out_b,
        ext_output_angle,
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
    // 2. INLINE OPEN-LOOP NUDGE & DYNAMIC LIVE SENSOR MAPPER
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
        let ma = joint.motor_a;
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
            let mb = joint.motor_b;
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

    // Dynamic Sensor Strip (scales automatically to 1..M sensor ports)
    let sensor_count = cal.sensors.len();
    let tile_gap = 8.0;
    let two_col = sensor_count >= 2 && pane_w >= 310.0;
    let tile_w = if two_col {
        ((pane_w - tile_gap) / 2.0).max(130.0)
    } else {
        pane_w
    };
    let sel = state.selected_joint;
    let is_2dof = state.joints[sel].dof == JointDof::TwoDof;

    let mut render_sensor_card = |ui: &mut Ui, s_idx: usize| {
        let sensor = cal.sensors[s_idx].clone();
        let moving = sensor.is_moving();
        let deg = sensor.angle_rad.to_degrees().rem_euclid(360.0);
        let is_a = state.joints[sel].sensor_a == s_idx;
        let is_b = is_2dof && state.joints[sel].sensor_b == s_idx;
        let is_out = state.joints[sel].output_sensor == Some(s_idx);
        let stroke_col = if moving {
            accent
        } else if is_a || is_b || is_out {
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
                        let btn_count = if is_2dof { 3.0 } else { 2.0 };
                        let btn_w = ((inner_w - 4.0 * (btn_count - 1.0)) / btn_count).max(46.0);

                        let a_lbl = if is_a {
                            if is_2dof { "Sens A" } else { "Motor S" }
                        } else if is_2dof {
                            "Map A"
                        } else {
                            "Motor"
                        };
                        let a_hl = moving && !is_a;
                        let a_btn = egui::Button::new(
                            RichText::new(a_lbl).size(10.5).strong().color(if a_hl {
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
                            let b_lbl = if is_b { "Sens B" } else { "Map B" };
                            let b_btn = egui::Button::new(
                                RichText::new(b_lbl)
                                    .size(10.5)
                                    .strong()
                                    .color(if is_b { success } else { text_main }),
                            )
                            .fill(surface)
                            .stroke(Stroke::new(1.0, if is_b { success } else { border }))
                            .corner_radius(CornerRadius::same(4));
                            if ui.add_sized([btn_w, 24.0], b_btn).clicked() {
                                state.joints[sel].sensor_b = s_idx;
                                state.dirty = true;
                            }
                        }

                        let out_lbl = if is_out { "Output ✓" } else { "Output" };
                        let out_btn = egui::Button::new(
                            RichText::new(out_lbl)
                                .size(10.5)
                                .strong()
                                .color(if is_out { accent } else { text_muted }),
                        )
                        .fill(surface)
                        .stroke(Stroke::new(1.0, if is_out { accent } else { border }))
                        .corner_radius(CornerRadius::same(4));
                        if ui.add_sized([btn_w, 24.0], out_btn).clicked() {
                            state.joints[sel].output_sensor = if is_out { None } else { Some(s_idx) };
                            state.dirty = true;
                        }
                    });
                });
        });
    };

    if two_col {
        let mut s_idx = 0;
        while s_idx < sensor_count {
            let first = s_idx;
            let second_opt = if s_idx + 1 < sensor_count { Some(s_idx + 1) } else { None };
            ui.horizontal_top(|ui| {
                render_sensor_card(ui, first);
                if let Some(second) = second_opt {
                    ui.add_space(tile_gap - 4.0);
                    render_sensor_card(ui, second);
                }
            });
            ui.add_space(tile_gap - 2.0);
            s_idx += 2;
        }
    } else {
        for s_idx in 0..sensor_count {
            render_sensor_card(ui, s_idx);
            ui.add_space(tile_gap - 2.0);
        }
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

/// Renders the live animated 2D kinematics schematic for the active joint, including
/// optional dual-encoder external output angle & gear deflection overlay.
#[allow(clippy::too_many_arguments)]
fn draw_live_kinematics_canvas(
    painter: &egui::Painter,
    rect: Rect,
    joint: &JointConfig,
    motor_positions: &[f32],
    out_a: f32,
    out_b: f32,
    ext_output_angle: Option<(usize, f32)>,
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
    let ma_pos = motor_positions.get(joint.motor_a).copied().unwrap_or(0.0);
    let mb_pos = motor_positions.get(joint.motor_b).copied().unwrap_or(0.0);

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
            Pos2::new(info_x, rect.top() + 20.0),
            egui::Align2::LEFT_TOP,
            format!("PITCH  {:+.1}°", out_a.to_degrees()),
            egui::FontId::monospace(15.0),
            text_main,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 44.0),
            egui::Align2::LEFT_TOP,
            format!("ROLL   {:+.1}°", out_b.to_degrees()),
            egui::FontId::monospace(15.0),
            accent,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 76.0),
            egui::Align2::LEFT_TOP,
            format!(
                "M{} {:+.0}°  ·  M{} {:+.0}°",
                joint.motor_a,
                ma_pos.to_degrees(),
                joint.motor_b,
                mb_pos.to_degrees()
            ),
            egui::FontId::monospace(11.5),
            text_muted,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 100.0),
            egui::Align2::LEFT_TOP,
            format!("Ratio {:.1}:1 · Mask 0x{:02X}", joint.gear_ratio, joint.coupling_bit()),
            egui::FontId::monospace(11.5),
            success,
        );
        if let Some((ext_s, ext_rad)) = ext_output_angle {
            let defl_deg = (ext_rad - out_a).to_degrees();
            painter.text(
                Pos2::new(info_x, rect.top() + 124.0),
                egui::Align2::LEFT_TOP,
                format!("Ext S{ext_s}: {:+.1}° (Δ {:+.2}°)", ext_rad.to_degrees(), defl_deg),
                egui::FontId::monospace(11.0),
                warning,
            );
        }
    } else {
        match joint.preset {
            TransmissionPreset::FourBarLinkage => {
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
                if let Some((_, ext_rad)) = ext_output_angle {
                    let ext_tip = Pos2::new(c_out.x + (r_out - 2.0) * ext_rad.cos(), c_out.y + (r_out - 2.0) * ext_rad.sin());
                    painter.line_segment([c_out, ext_tip], Stroke::new(1.8, success));
                }
                painter.circle_filled(c_in, 3.0, text_main);
                painter.circle_filled(c_out, 4.0, text_main);
            }
            _ => {
                let r = 52.0;
                painter.circle_stroke(vis_center, r, Stroke::new(1.5, border));
                for lim in [joint.soft_limit_min_deg.to_radians(), joint.soft_limit_max_deg.to_radians()] {
                    let p0 = Pos2::new(vis_center.x + (r - 8.0) * lim.cos(), vis_center.y + (r - 8.0) * lim.sin());
                    let p1 = Pos2::new(vis_center.x + (r + 3.0) * lim.cos(), vis_center.y + (r + 3.0) * lim.sin());
                    painter.line_segment([p0, p1], Stroke::new(2.2, warning));
                }
                if let Some((_, ext_rad)) = ext_output_angle {
                    let ext_tip = Pos2::new(vis_center.x + (r - 3.0) * ext_rad.cos(), vis_center.y + (r - 3.0) * ext_rad.sin());
                    painter.line_segment([vis_center, ext_tip], Stroke::new(2.0, success));
                }
                let tip = Pos2::new(vis_center.x + (r - 6.0) * out_a.cos(), vis_center.y + (r - 6.0) * out_a.sin());
                painter.line_segment([vis_center, tip], Stroke::new(3.0, accent));
                painter.circle_filled(vis_center, 4.5, text_main);
            }
        }

        let wrapped_deg = (out_a.rem_euclid(TAU)).to_degrees();
        painter.text(
            Pos2::new(info_x, rect.top() + 18.0),
            egui::Align2::LEFT_TOP,
            "JOINT OUTPUT",
            egui::FontId::proportional(10.5),
            text_muted,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 34.0),
            egui::Align2::LEFT_TOP,
            format!("{:+.1}°", out_a.to_degrees()),
            egui::FontId::monospace(20.0),
            text_main,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 66.0),
            egui::Align2::LEFT_TOP,
            format!("Wrapped {:5.1}° · Ratio {:.1}:1", wrapped_deg, joint.gear_ratio),
            egui::FontId::monospace(11.0),
            text_muted,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 88.0),
            egui::Align2::LEFT_TOP,
            format!("M{} shaft {:+.1}°", joint.motor_a, ma_pos.to_degrees()),
            egui::FontId::monospace(11.5),
            accent,
        );
        if let Some((ext_s, ext_rad)) = ext_output_angle {
            let defl_deg = (ext_rad - out_a).to_degrees();
            painter.text(
                Pos2::new(info_x, rect.top() + 112.0),
                egui::Align2::LEFT_TOP,
                format!("Ext Output S{ext_s}: {:+.1}°", ext_rad.to_degrees()),
                egui::FontId::monospace(11.5),
                success,
            );
            painter.text(
                Pos2::new(info_x, rect.top() + 132.0),
                egui::Align2::LEFT_TOP,
                format!("Gear Deflection: {:+.2}°", defl_deg),
                egui::FontId::monospace(11.0),
                warning,
            );
        }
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
        let mut pos = vec![0.0f32; 4];
        for (slot, val) in targets {
            pos[slot] = val;
        }
        let (pitch, roll) = j.forward_kinematics(&pos);
        assert!((pitch - 0.4).abs() < 1e-4);
        assert!((roll - (-0.25)).abs() < 1e-4);
    }

    #[test]
    fn motor_conflict_detection_flags_duplicate_claims() {
        let mut cal = CalibrationState::default();
        cal.motors.push(crate::studio::calibration::MotorSlotConfig::default_for(1));
        let mut state = JointSetupState {
            joints: vec![JointConfig::default_1dof(0), JointConfig::default_1dof(1)],
            ..Default::default()
        };
        state.joints[1].motor_a = 0;
        assert!(state.motor_conflict_message(&cal).is_some());
    }
}
