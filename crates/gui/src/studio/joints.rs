//! Stage 4A: Dynamic Joint Setup, Kinematics & Homing Builder.
//!
//! 100% dynamically adapts to the active board's enabled motors (1..N) and external sensors:
//! - Strictly enforces the board's enabled motor budget (`sum(dof) <= enabled_motor_count`)
//!   with automatic free-motor assignment (`+ 1-DOF` needs 1 free motor, `+ 2-DOF` needs 2).
//! - Motor rotor sensors are configured exclusively in Board Setup and displayed read-only here;
//!   only External & Joint Sensors from Board Setup can be attached as an optional Joint Output Sensor.
//! - Sensorless / Open-Loop 1-DOF joints (no physical rotor or output encoder) automatically surface
//!   Acceleration Ramp, Velocity Limit, Voltage/Current Limits, and Open-Loop / Sensorless drive
//!   without virtual gear ratios or position homing.
//! - Encoder-backed joints include integrated `Homing & Travel Limits` supporting both
//!   Auto-Home (hard-stop current stall detection) and Manual Teach (Coast / Jog + Set Home/Min/Max).

use std::collections::HashSet;
use std::f32::consts::TAU;

use egui::{Align, CornerRadius, Frame, Layout, Margin, Pos2, Rect, RichText, Stroke, Ui, UiBuilder, Vec2};

use bareconfig_core::bsp::schema::BarefocBoardConfig;
use bareconfig_core::engine::registers;
use bareconfig_core::engine::worker::{HomingStrategy, WorkerCommand, WorkerHandles};
use crate::icons;
use crate::studio::calibration::{CalibrationState, SensorRole};
use crate::theme::ThemeMode;
use crate::ui_kit;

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

impl JointDof {
    pub fn motor_cost(self) -> usize {
        match self {
            Self::OneDof => 1,
            Self::TwoDof => 2,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum HomingUiTab {
    #[default]
    AutoHome,
    ManualTeach,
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
    /// Mirrored read-only from Board Setup's bound rotor sensor for `motor_a` / `motor_b`.
    pub sensor_a: usize,
    pub sensor_b: usize,
    /// Optional External / Joint Output Sensor (strictly from Board Setup's External & Joint Sensors).
    pub output_sensor: Option<usize>,
    pub preset: TransmissionPreset,
    pub gear_ratio: f32,
    pub diff_matrix: [f32; 4],    // [T11, T12, T21, T22]
    pub linkage_lengths: [f32; 4], // [L1, L2, L3, L4] in mm
    pub soft_limit_min_deg: f32,
    pub soft_limit_max_deg: f32,
    pub homing_offset_rad: f32,
    // Motion ramps & limits (also active for sensorless / open-loop 1-DOF joints)
    pub accel_ramp_rad_s2: f32,
    pub velocity_limit_rad_s: f32,
    pub voltage_limit_v: f32,
    pub current_limit_a: f32,
    // Homing configuration
    pub homing_strategy: HomingStrategy,
    pub homing_current_a: f32,
    pub homing_speed_rad_s: f32,
    pub homing_margin_deg: f32,
    pub is_homed: bool,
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
            accel_ramp_rad_s2: 100.0,
            velocity_limit_rad_s: 120.0,
            voltage_limit_v: 12.0,
            current_limit_a: 2.5,
            homing_strategy: HomingStrategy::BothStopsCenter,
            homing_current_a: 0.8,
            homing_speed_rad_s: 1.5,
            homing_margin_deg: 5.0,
            is_homed: false,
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
            accel_ramp_rad_s2: 100.0,
            velocity_limit_rad_s: 120.0,
            voltage_limit_v: 12.0,
            current_limit_a: 2.5,
            homing_strategy: HomingStrategy::BothStopsCenter,
            homing_current_a: 0.8,
            homing_speed_rad_s: 1.5,
            homing_margin_deg: 5.0,
            is_homed: false,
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

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum JointBuilderTab {
    #[default]
    SetupMotors,
    KinematicsLimits,
    HomingTravel,
}

pub struct JointSetupState {
    pub active_node_id: u8,
    pub joints: Vec<JointConfig>,
    pub selected_joint: usize,
    pub builder_tab: JointBuilderTab,
    pub show_advanced_kinematics: bool,
    pub active_nudge_motor: Option<usize>,
    pub active_nudge_dir: i8,
    // Homing UI state
    pub homing_ui_tab: HomingUiTab,
    pub homing_in_progress_joint: Option<usize>,
    pub homing_status: String,
    pub manual_coast_active: bool,
    pub dirty: bool,
    pub save_status: String,
}

impl Default for JointSetupState {
    fn default() -> Self {
        Self {
            active_node_id: 1,
            joints: vec![JointConfig::default_1dof(0)],
            selected_joint: 0,
            builder_tab: JointBuilderTab::SetupMotors,
            show_advanced_kinematics: false,
            active_nudge_motor: None,
            active_nudge_dir: 0,
            homing_ui_tab: HomingUiTab::AutoHome,
            homing_in_progress_joint: None,
            homing_status: String::new(),
            manual_coast_active: false,
            dirty: false,
            save_status: String::new(),
        }
    }
}

impl JointSetupState {
    /// Returns `true` when a 1-DOF joint has neither a physical rotor encoder (from Board Setup)
    /// nor an attached external joint output encoder.
    pub fn joint_is_sensorless(joint: &JointConfig, cal: &CalibrationState) -> bool {
        joint.dof == JointDof::OneDof
            && !cal.motor_has_physical_encoder(joint.motor_a)
            && joint.output_sensor.is_none()
    }

    /// Total number of motor slots currently consumed across all joints (`1` per 1-DOF, `2` per 2-DOF).
    pub fn used_motor_count(&self) -> usize {
        self.joints.iter().map(|j| j.dof.motor_cost()).sum()
    }

    /// Set of motor slots claimed by all joints (optionally skipping one joint index).
    pub fn claimed_motors_except(&self, skip_joint: Option<usize>) -> HashSet<usize> {
        let mut used = HashSet::new();
        for (i, j) in self.joints.iter().enumerate() {
            if skip_joint == Some(i) {
                continue;
            }
            used.insert(j.motor_a);
            if j.dof == JointDof::TwoDof {
                used.insert(j.motor_b);
            }
        }
        used
    }

    /// Enabled motor slots from Board Setup that are not yet assigned to any joint.
    pub fn free_enabled_motors(&self, cal: &CalibrationState) -> Vec<usize> {
        let claimed = self.claimed_motors_except(None);
        cal.enabled_motor_indices()
            .into_iter()
            .filter(|m| !claimed.contains(m))
            .collect()
    }

    pub fn can_add_1dof(&self, cal: &CalibrationState) -> bool {
        !self.free_enabled_motors(cal).is_empty()
    }

    pub fn can_add_2dof(&self, cal: &CalibrationState) -> bool {
        self.free_enabled_motors(cal).len() >= 2
    }

    pub fn can_promote_to_2dof(&self, joint_idx: usize, cal: &CalibrationState) -> bool {
        self.joints
            .get(joint_idx)
            .map(|j| j.dof == JointDof::OneDof && !self.free_enabled_motors(cal).is_empty())
            .unwrap_or(false)
    }

    /// Adds a 1-DOF joint and auto-assigns the first free enabled motor.
    pub fn add_1dof_joint(&mut self, cal: &CalibrationState) -> bool {
        let free = self.free_enabled_motors(cal);
        let Some(&ma) = free.first() else {
            return false;
        };
        let mut j = JointConfig::default_1dof(self.joints.len());
        j.name = cal
            .motors
            .get(ma)
            .map(|m| format!("Joint {}", m.name))
            .unwrap_or_else(|| format!("Joint {}", self.joints.len()));
        j.motor_a = ma;
        j.motor_b = ma;
        j.sensor_a = cal.motor_sensor_index(ma).unwrap_or(0);
        j.sensor_b = j.sensor_a;
        self.joints.push(j);
        self.selected_joint = self.joints.len() - 1;
        self.dirty = true;
        true
    }

    /// Adds a 2-DOF joint and auto-assigns the first two free enabled motors.
    pub fn add_2dof_joint(&mut self, cal: &CalibrationState) -> bool {
        let free = self.free_enabled_motors(cal);
        if free.len() < 2 {
            return false;
        }
        let (ma, mb) = (free[0], free[1]);
        let mut j = JointConfig::default_2dof_wrist(ma, mb);
        j.sensor_a = cal.motor_sensor_index(ma).unwrap_or(0);
        j.sensor_b = cal.motor_sensor_index(mb).unwrap_or(0);
        self.joints.push(j);
        self.selected_joint = self.joints.len() - 1;
        self.dirty = true;
        true
    }

    /// Reconciles joints whenever Board Setup's enabled motors or external sensors change:
    /// - Keeps every joint's `sensor_a` / `sensor_b` read-only mirrored from Board Setup.
    /// - Ensures `output_sensor` strictly references an `ExternalJoint` sensor.
    /// - Enforces the enabled motor budget (`sum(dof) <= enabled_motors.len()`) cleanly.
    pub fn reconcile_with_calibration(&mut self, cal: &CalibrationState) {
        let enabled = cal.enabled_motor_indices();
        let enabled_set: HashSet<usize> = enabled.iter().copied().collect();

        // 1. Validate output_sensor pointers (ExternalJoint only)
        for j in &mut self.joints {
            if let Some(s_idx) = j.output_sensor {
                let valid_ext = cal
                    .sensors
                    .get(s_idx)
                    .map(|s| s.role == SensorRole::ExternalJoint)
                    .unwrap_or(false);
                if !valid_ext {
                    j.output_sensor = None;
                }
            }
        }

        if enabled.is_empty() {
            // Keep at least one placeholder joint so UI doesn't panic, flagged by conflict notice
            if self.joints.len() > 1 {
                self.joints.truncate(1);
            }
            if let Some(j) = self.joints.first_mut() {
                j.dof = JointDof::OneDof;
            }
            self.selected_joint = 0;
            return;
        }

        // 2. Enforce budget & unique assignment across enabled motors
        let mut used: HashSet<usize> = HashSet::new();
        let mut reconciled: Vec<JointConfig> = Vec::with_capacity(self.joints.len());

        for mut j in self.joints.drain(..) {
            // Assign motor_a from enabled & unused pool
            if !enabled_set.contains(&j.motor_a) || used.contains(&j.motor_a) {
                if let Some(&free_a) = enabled.iter().find(|m| !used.contains(m)) {
                    j.motor_a = free_a;
                } else {
                    // Motor budget exhausted — drop overflow joint
                    continue;
                }
            }
            used.insert(j.motor_a);

            if j.dof == JointDof::TwoDof {
                if !enabled_set.contains(&j.motor_b) || used.contains(&j.motor_b) || j.motor_b == j.motor_a {
                    if let Some(&free_b) = enabled.iter().find(|m| !used.contains(m)) {
                        j.motor_b = free_b;
                        used.insert(j.motor_b);
                    } else {
                        // Only 1 enabled motor left for this joint -> downgrade cleanly to 1-DOF
                        j.dof = JointDof::OneDof;
                        j.preset = TransmissionPreset::DirectDrive;
                        j.motor_b = j.motor_a;
                    }
                } else {
                    used.insert(j.motor_b);
                }
            } else {
                j.motor_b = j.motor_a;
            }

            // Mirror rotor sensors strictly from Board Setup
            j.sensor_a = cal.motor_sensor_index(j.motor_a).unwrap_or(0);
            j.sensor_b = cal.motor_sensor_index(j.motor_b).unwrap_or(j.sensor_a);
            reconciled.push(j);
        }

        if reconciled.is_empty() {
            let ma = enabled[0];
            let mut j = JointConfig::default_1dof(0);
            j.motor_a = ma;
            j.motor_b = ma;
            j.sensor_a = cal.motor_sensor_index(ma).unwrap_or(0);
            j.sensor_b = j.sensor_a;
            reconciled.push(j);
        }

        self.joints = reconciled;
        if self.selected_joint >= self.joints.len() {
            self.selected_joint = self.joints.len().saturating_sub(1);
        }
    }

    /// Dynamically hydrates initial joints from a board's `[kinematics <name>]` sections or
    /// creates defaults strictly within the board's enabled motor budget (1..N).
    pub fn sync_from_board_config(&mut self, cfg: &BarefocBoardConfig, cal: &CalibrationState) {
        self.selected_joint = 0;
        self.active_nudge_motor = None;
        self.active_nudge_dir = 0;
        self.homing_in_progress_joint = None;
        self.homing_status.clear();
        self.manual_coast_active = false;

        let enabled = cal.enabled_motor_indices();
        let max_motor = cal.motors.len().saturating_sub(1);
        let ext_sensors = cal.external_sensor_indices();

        let mut hydrated: Vec<JointConfig> = Vec::new();
        for (name, kj) in &cfg.kinematics {
            let dof = if kj.dof() == Some(2) && enabled.len() >= 2 {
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
                JointDof::OneDof => ma,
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
            let sa = cal.motor_sensor_index(ma).unwrap_or(0);
            let sb = cal.motor_sensor_index(mb).unwrap_or(sa);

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
                accel_ramp_rad_s2: cfg.defaults.pid_velocity_output_ramp.max(10.0),
                velocity_limit_rad_s: cfg.defaults.velocity_limit.max(5.0),
                voltage_limit_v: cfg.defaults.voltage_limit.max(1.0),
                current_limit_a: cfg.defaults.current_limit.max(0.2),
                homing_strategy: HomingStrategy::BothStopsCenter,
                homing_current_a: 0.8,
                homing_speed_rad_s: 1.5,
                homing_margin_deg: 5.0,
                is_homed: false,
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
                j.motor_b = slot;
                j.sensor_a = cal.motor_sensor_index(slot).unwrap_or(0);
                j.sensor_b = j.sensor_a;
                j.accel_ramp_rad_s2 = cfg.defaults.pid_velocity_output_ramp.max(10.0);
                j.velocity_limit_rad_s = cfg.defaults.velocity_limit.max(5.0);
                j.voltage_limit_v = cfg.defaults.voltage_limit.max(1.0);
                j.current_limit_a = cfg.defaults.current_limit.max(0.2);
                if m_count == 1 {
                    j.output_sensor = ext_sensors.first().copied();
                }
                hydrated.push(j);
            }
        }

        self.joints = hydrated;
        self.reconcile_with_calibration(cal);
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
        for (m, _) in cal.motors.iter().take(4).enumerate() {
            if let Some(s) = cal.motor_sensor_index(m) {
                map[m] = s as u8;
            }
        }
        map
    }

    pub fn motor_conflict_message(&self, cal: &CalibrationState) -> Option<String> {
        if cal.motors.is_empty() {
            return Some(
                "No motors are configured yet. Add at least one motor in Motors & Hardware."
                    .to_string(),
            );
        }
        let enabled_count = cal.enabled_motor_indices().len();
        if enabled_count == 0 {
            return Some(
                "No motors are enabled in Motors & Hardware. Enable at least one motor."
                    .to_string(),
            );
        }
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

    pub fn handle_homing_progress(
        &mut self,
        joint_index: usize,
        phase: String,
        found_min_deg: Option<f32>,
        found_max_deg: Option<f32>,
    ) {
        self.homing_in_progress_joint = Some(joint_index);
        let extra = match (found_min_deg, found_max_deg) {
            (Some(lo), Some(hi)) => format!(" · stops [{lo:+.1}°, {hi:+.1}°]"),
            (Some(lo), None) => format!(" · min stop {lo:+.1}°"),
            (None, Some(hi)) => format!(" · max stop {hi:+.1}°"),
            (None, None) => String::new(),
        };
        self.homing_status = format!("{phase}{extra}");
    }

    pub fn handle_homing_complete(
        &mut self,
        joint_index: usize,
        success: bool,
        homing_offset_rad: f32,
        min_limit_deg: Option<f32>,
        max_limit_deg: Option<f32>,
        message: String,
    ) {
        self.homing_in_progress_joint = None;
        self.homing_status = message;
        if success {
            if let Some(j) = self.joints.get_mut(joint_index) {
                j.homing_offset_rad = homing_offset_rad;
                if let Some(lo) = min_limit_deg {
                    j.soft_limit_min_deg = lo;
                }
                if let Some(hi) = max_limit_deg {
                    j.soft_limit_max_deg = hi;
                }
                j.is_homed = true;
                self.dirty = true;
            }
        }
    }

    pub fn stop_inline_nudge(&mut self, worker: &WorkerHandles) {
        if let Some(slot) = self.active_nudge_motor.take() {
            worker.send(WorkerCommand::DriveOpenLoop {
                node_id: self.active_node_id,
                motor_slot: slot,
                voltage: 0.0,
                velocity_rad_s: 0.0,
            });
        }
        self.active_nudge_dir = 0;
    }

    pub fn save_joints_and_profile(&mut self, cal: &CalibrationState, worker: &WorkerHandles) {
        let mask = self.total_coupling_mask();
        let sensor_map = self.sensor_map_bytes(cal);
        let active = self.active_joint().clone();
        let is_sensorless = Self::joint_is_sensorless(&active, cal);

        // Persist ramps & safety limits (critical for sensorless 1-DOF and geared joints alike)
        worker.send(WorkerCommand::WriteRegister {
            node_id: self.active_node_id,
            address: registers::REG_PROFILE_ACCELERATION,
            data: active.accel_ramp_rad_s2.to_le_bytes().to_vec(),
        });
        worker.send(WorkerCommand::WriteRegister {
            node_id: self.active_node_id,
            address: registers::REG_VELOCITY_LIMIT,
            data: active.velocity_limit_rad_s.to_le_bytes().to_vec(),
        });
        worker.send(WorkerCommand::WriteRegister {
            node_id: self.active_node_id,
            address: registers::REG_VOLTAGE_LIMIT,
            data: active.voltage_limit_v.to_le_bytes().to_vec(),
        });
        worker.send(WorkerCommand::WriteRegister {
            node_id: self.active_node_id,
            address: registers::REG_CURRENT_LIMIT,
            data: active.current_limit_a.to_le_bytes().to_vec(),
        });

        worker.send(WorkerCommand::ApplyJointKinematics {
            node_id: self.active_node_id,
            coupling_mask: mask,
            sensor_map,
            gear_ratio: if is_sensorless { 1.0 } else { active.gear_ratio },
            diff_matrix: active.diff_matrix,
            linkage_lengths: active.linkage_lengths,
            soft_min_rad: active.soft_limit_min_deg.to_radians(),
            soft_max_rad: active.soft_limit_max_deg.to_radians(),
            homing_offset: if is_sensorless { 0.0 } else { active.homing_offset_rad },
        });
        worker.send(WorkerCommand::CommitSector15Nvm { node_id: self.active_node_id });
        worker.send(WorkerCommand::BackupRuntimeProfileIni {
            node_id: self.active_node_id,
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

/// Renders Stage 4A: Dynamic Joint Setup, Kinematics & Homing Builder.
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

    // Always stay reconciled with Board Setup's enabled motors & sensor roles
    state.reconcile_with_calibration(cal);

    let conflict_msg = state.motor_conflict_message(cal);
    let has_conflict = conflict_msg.is_some();
    let outer_w = (ui.available_width() - 4.0).max(260.0);
    let save_label = if state.dirty {
        "Save Joints *"
    } else {
        "Save Joints"
    };
    let subtitle = format!(
        "Coupling Mask 0x{:02X} · Configure joint DOF, transmissions, soft limits & homing.",
        state.total_coupling_mask()
    );
    let status_owned = if let Some(conflict) = &conflict_msg {
        Some((conflict.clone(), warning))
    } else if !state.save_status.is_empty() {
        Some((state.save_status.clone(), success))
    } else {
        None
    };

    let mut do_save = false;
    let mut do_open_drive = false;

    // =========================================================================
    // UNIFIED WORKSPACE PAGE HEADER (Primary Save Action TOP-RIGHT)
    // =========================================================================
    ui_kit::workspace_header(
        ui,
        theme,
        outer_w,
        "compass",
        "Joints & Kinematics",
        &subtitle,
        status_owned.as_ref().map(|(m, c)| (m.as_str(), *c)),
        |ui| {
            if ui_kit::primary_button(ui, theme, save_label, !has_conflict).clicked() {
                do_save = true;
            }
            if ui_kit::accent_button(ui, theme, "Drive & Scope ->", true).clicked() {
                do_open_drive = true;
            }
        },
    );
    if do_save {
        state.save_joints_and_profile(cal, worker);
    }
    if do_open_drive {
        state.stop_inline_nudge(worker);
        action = JointSetupAction::OpenDrive;
    }

    ui.add_space(10.0);

    let total_rect = ui.available_rect_before_wrap();
    let rail_h = 40.0;
    let gap = 10.0;

    let rail_rect = Rect::from_min_size(total_rect.min, Vec2::new(total_rect.width(), rail_h));
    let body_top = rail_rect.bottom() + gap;
    let body_h = (total_rect.bottom() - body_top).max(180.0);
    let body_rect = Rect::from_min_size(Pos2::new(total_rect.left(), body_top), Vec2::new(total_rect.width(), body_h));

    ui.allocate_rect(total_rect, egui::Sense::hover());

    // -------------------------------------------------------------------------
    // 1. MOTOR-BUDGETED TOP JOINT RAIL
    // -------------------------------------------------------------------------
    ui.scope_builder(UiBuilder::new().max_rect(rail_rect), |ui| {
        render_joint_rail(state, cal, ui, worker, theme, surface, border, text_main, text_muted, accent);
    });

    // -------------------------------------------------------------------------
    // 2. MAIN 2-PANE SPLIT (Left 52% Config + Homing | Right 48% Schematic + Nudge)
    // -------------------------------------------------------------------------
    let two_pane = body_rect.width() >= ui_kit::TWO_COL_BREAKPOINT;
    if two_pane {
        let col_gap = ui_kit::COL_GAP;
        let left_w = ((body_rect.width() - col_gap) * 0.52).floor();
        let right_w = (body_rect.width() - col_gap - left_w).floor().max(260.0);
        let left_rect = Rect::from_min_size(body_rect.min, Vec2::new(left_w, body_rect.height()));
        let right_rect = Rect::from_min_size(
            Pos2::new(left_rect.right() + col_gap, body_rect.top()),
            Vec2::new(right_w, body_rect.height()),
        );

        ui.scope_builder(UiBuilder::new().max_rect(left_rect), |ui| {
            Frame::new()
                .fill(surface)
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(ui_kit::CARD_RADIUS))
                .inner_margin(Margin::same(ui_kit::CARD_PAD))
                .show(ui, |ui| {
                    let inner_w = (left_w - 34.0).max(160.0);
                    ui.set_min_size(Vec2::new(inner_w, (body_rect.height() - 34.0).max(120.0)));
                    ui.set_max_width(inner_w);
                    egui::ScrollArea::vertical()
                        .id_salt("joints_left_scroll")
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            render_joint_builder_pane(
                                state, cal, motor_positions, ui, worker, theme, surface, border, text_main, text_muted,
                                accent, success, warning,
                            );
                        });
                });
        });

        ui.scope_builder(UiBuilder::new().max_rect(right_rect), |ui| {
            Frame::new()
                .fill(surface)
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(ui_kit::CARD_RADIUS))
                .inner_margin(Margin::same(ui_kit::CARD_PAD))
                .show(ui, |ui| {
                    let inner_w = (right_w - 34.0).max(160.0);
                    ui.set_min_size(Vec2::new(inner_w, (body_rect.height() - 34.0).max(120.0)));
                    ui.set_max_width(inner_w);
                    egui::ScrollArea::vertical()
                        .id_salt("joints_right_scroll")
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            render_kinematics_and_nudge_pane(
                                state, cal, motor_positions, ui, worker, theme, surface, border, text_main, text_muted,
                                accent, success, warning,
                            );
                            ui.add_space(14.0);
                            super::calibration::render_kinematics_fit_section(
                                cal, ui, worker, surface, border, text_main, text_muted, accent,
                                success, warning,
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
                    let content_w = (ui.available_width() - 4.0).max(240.0);
                    ui.set_max_width(content_w);
                    ui_kit::section_card(ui, theme, content_w, |ui, _inner_w| {
                        render_joint_builder_pane(
                            state, cal, motor_positions, ui, worker, theme, surface, border, text_main, text_muted,
                            accent, success, warning,
                        );
                    });
                    ui.add_space(ui_kit::COL_GAP);
                    ui_kit::section_card(ui, theme, content_w, |ui, _inner_w| {
                        render_kinematics_and_nudge_pane(
                            state, cal, motor_positions, ui, worker, theme, surface, border, text_main, text_muted,
                            accent, success, warning,
                        );
                    });
                });
        });
    }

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
    let enabled_total = cal.enabled_motor_indices().len();
    let used_total = state.used_motor_count();
    let free_count = state.free_enabled_motors(cal).len();
    let can_add_1 = state.can_add_1dof(cal);
    let can_add_2 = state.can_add_2dof(cal);

    let full_rect = ui.available_rect_before_wrap();
    let show_budget_text = full_rect.width() >= 640.0;
    let right_w = if enabled_total >= 2 {
        if show_budget_text { 326.0 } else { 176.0 }
    } else if show_budget_text {
        236.0
    } else {
        92.0
    };
    let left_w = (full_rect.width() - right_w - 8.0).max(120.0);
    let left_rect = Rect::from_min_size(full_rect.min, Vec2::new(left_w, full_rect.height()));
    let right_rect = Rect::from_min_size(
        Pos2::new(left_rect.right() + 8.0, full_rect.top()),
        Vec2::new((full_rect.width() - left_w - 8.0).max(88.0), full_rect.height()),
    );
    ui.allocate_rect(full_rect, egui::Sense::hover());

    // Left: horizontally scrollable joint selector tabs (never pushes right controls off-screen)
    ui.scope_builder(UiBuilder::new().max_rect(left_rect), |ui| {
        egui::ScrollArea::horizontal()
            .id_salt("joints_rail_tabs_hscroll")
            .auto_shrink([false, true])
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    for idx in 0..state.joints.len() {
                        let j = &state.joints[idx];
                        let active = state.selected_joint == idx;
                        let dof_tag = if j.dof == JointDof::TwoDof {
                            "2-DOF"
                        } else if JointSetupState::joint_is_sensorless(j, cal) {
                            "1-DOF · OL"
                        } else {
                            "1-DOF"
                        };
                        let label = format!("J{idx} · {} ({dof_tag})", j.name);
                        let btn = egui::Button::new(
                            RichText::new(label)
                                .size(12.0)
                                .strong()
                                .color(if active { theme.primary_content() } else { text_main }),
                        )
                        .fill(if active { theme.primary() } else { surface })
                        .stroke(Stroke::new(1.0, if active { theme.primary() } else { border }))
                        .corner_radius(CornerRadius::same(6))
                        .min_size(Vec2::new(104.0, 34.0));
                        if ui.add(btn).clicked() {
                            state.stop_inline_nudge(worker);
                            state.selected_joint = idx;
                        }
                    }
                });
            });
    });

    // Right: pinned Motor Budget + Add Joint controls
    ui.scope_builder(UiBuilder::new().max_rect(right_rect), |ui| {
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            ui.spacing_mut().item_spacing.x = 6.0;
            if enabled_total >= 2 {
                let add2 = egui::Button::new(
                    RichText::new("+ 2-DOF")
                        .size(12.0)
                        .strong()
                        .color(if can_add_2 { accent } else { text_muted }),
                )
                .fill(surface)
                .stroke(Stroke::new(1.0, if can_add_2 { accent } else { border }))
                .corner_radius(CornerRadius::same(6));
                let r2 = ui.add_enabled_ui(can_add_2, |ui| ui.add_sized([76.0, 34.0], add2)).inner;
                if r2.clicked() {
                    state.add_2dof_joint(cal);
                } else if !can_add_2 {
                    r2.on_disabled_hover_text(
                        "Requires 2 free enabled motors (free motors by removing or downgrading a joint)",
                    );
                }
            }

            let add1 = egui::Button::new(
                RichText::new("+ 1-DOF")
                    .size(12.0)
                    .strong()
                    .color(if can_add_1 { text_main } else { text_muted }),
            )
            .fill(surface)
            .stroke(Stroke::new(1.0, border))
            .corner_radius(CornerRadius::same(6));
            let r1 = ui.add_enabled_ui(can_add_1, |ui| ui.add_sized([76.0, 34.0], add1)).inner;
            if r1.clicked() {
                state.add_1dof_joint(cal);
            } else if !can_add_1 {
                r1.on_disabled_hover_text("All enabled motors on this board are assigned to existing joints");
            }

            if show_budget_text {
                let budget_txt = if free_count == 0 {
                    format!("Motors: {used_total}/{enabled_total} (full)")
                } else {
                    format!("Motors: {used_total}/{enabled_total} · {free_count} free")
                };
                ui.label(
                    RichText::new(budget_txt)
                        .monospace()
                        .size(11.0)
                        .color(if free_count == 0 { text_muted } else { accent }),
                );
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
    success: egui::Color32,
    warning: egui::Color32,
) {
    let idx = state.selected_joint;
    let active_node = state.active_node_id;
    let total_joints = state.joints.len();
    let pane_w = (ui.available_width() - 4.0).max(240.0);
    ui.set_max_width(pane_w);
    let enabled_motors = cal.enabled_motor_indices();
    let ext_sensors = cal.external_sensor_indices();
    let claimed_by_others = state.claimed_motors_except(Some(idx));
    let can_promote = state.can_promote_to_2dof(idx, cal);
    let free_motors = state.free_enabled_motors(cal);
    let mut dirty = false;
    let mut remove_current = false;
    let mut add_ext_sensor_now = false;
    let mut start_homing_req: Option<(Vec<usize>, f32, HomingStrategy, f32, f32, f32)> = None;
    let mut abort_homing_req = false;
    let mut homing_write_req = false;
    let mut go_home_req = false;
    let mut toggle_coast_req: Option<bool> = None;

    let homing_running_here = state.homing_in_progress_joint == Some(idx);
    let any_homing_running = state.homing_in_progress_joint.is_some();

    let is_sensorless = JointSetupState::joint_is_sensorless(&state.joints[idx], cal);
    let joint_is_homed = state.joints[idx].is_homed;

    // Segmented 3-tab bar keeps the Joint Builder focused and scannable
    {
        let tab_sp = 6.0;
        let tab_w = ((pane_w - tab_sp * 2.0 - 2.0) / 3.0).floor().max(84.0);
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = tab_sp;
            for (tab, full_lbl, short_lbl) in [
                (JointBuilderTab::SetupMotors, "Setup & Motors", "Setup"),
                (JointBuilderTab::KinematicsLimits, "Kinematics & Limits", "Kinematics"),
                (JointBuilderTab::HomingTravel, "Homing & Travel", "Homing"),
            ] {
                let active = state.builder_tab == tab;
                let base_lbl = if pane_w < 380.0 { short_lbl } else { full_lbl };
                let lbl = if tab == JointBuilderTab::HomingTravel && homing_running_here {
                    format!("{base_lbl} *")
                } else {
                    base_lbl.to_string()
                };
                let stroke_col = if active {
                    accent
                } else if tab == JointBuilderTab::HomingTravel && homing_running_here {
                    warning
                } else if tab == JointBuilderTab::HomingTravel && joint_is_homed && !is_sensorless {
                    success
                } else {
                    border
                };
                let txt_col = if active {
                    accent
                } else if tab == JointBuilderTab::HomingTravel && homing_running_here {
                    warning
                } else {
                    text_muted
                };
                let btn = egui::Button::new(RichText::new(lbl).size(11.5).strong().color(txt_col))
                    .fill(if active { theme.base_100() } else { egui::Color32::TRANSPARENT })
                    .stroke(Stroke::new(1.0, stroke_col))
                    .corner_radius(CornerRadius::same(6));
                if ui.add_sized([tab_w, 30.0], btn).clicked() {
                    state.builder_tab = tab;
                }
            }
        });
        ui.add_space(12.0);
    }

    let active_tab = state.builder_tab;

    {
        let j = &mut state.joints[idx];

        match active_tab {
            JointBuilderTab::SetupMotors => {
                // Header + Optional Remove
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Joint Identity").size(15.0).strong().color(text_main));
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

                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new("Name").size(12.5).color(text_muted));
                    if ui
                        .add(egui::TextEdit::singleline(&mut j.name).desired_width((pane_w - 220.0).clamp(110.0, 190.0)))
                        .changed()
                    {
                        dirty = true;
                    }

                    ui.add_space(8.0);
                    for (dof, label) in [(JointDof::OneDof, "1-DOF"), (JointDof::TwoDof, "2-DOF")] {
                        let active = j.dof == dof;
                        let allowed = match dof {
                            JointDof::OneDof => true,
                            JointDof::TwoDof => active || can_promote,
                        };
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
                                "Needs 1 free enabled motor to upgrade to 2-DOF (remove another joint or enable more motors in Board Setup)",
                            );
                        }
                        if resp.clicked() && !active {
                            j.dof = dof;
                            j.preset = match dof {
                                JointDof::OneDof => TransmissionPreset::DirectDrive,
                                JointDof::TwoDof => TransmissionPreset::DifferentialWrist,
                            };
                            if dof == JointDof::TwoDof {
                                if let Some(&mb) = free_motors.first() {
                                    j.motor_b = mb;
                                    j.sensor_b = cal.motor_sensor_index(mb).unwrap_or(0);
                                }
                            } else {
                                j.motor_b = j.motor_a;
                                j.sensor_b = j.sensor_a;
                            }
                            dirty = true;
                        }
                    }
                });

                ui.add_space(14.0);
                ui.separator();
                ui.add_space(12.0);

                // =============================================================
                // MOTORS & OPTIONAL EXTERNAL OUTPUT SENSOR (Motor Rotor Sensor is Read-Only!)
                // =============================================================
                ui.label(
                    RichText::new("Assigned Motors & Joint Output Sensor")
                        .size(14.0)
                        .strong()
                        .color(text_main),
                );
                ui.add_space(8.0);

                let combo_motor_w: f32 = 176.0;
                let motor_label = |m_idx: usize| -> String {
                    if let Some(m) = cal.motors.get(m_idx) {
                        format!("M{m_idx} · {} ({})", m.name, m.port_label())
                    } else {
                        format!("M{m_idx}")
                    }
                };
                let motor_rotor_readonly = |m_idx: usize| -> (String, bool) {
                    if let Some(s) = cal.motor_sensor(m_idx) {
                        if s.has_physical_encoder() {
                            (format!("Rotor: {} (Board Setup)", s.short_chip), true)
                        } else {
                            (format!("Rotor: {} (Board Setup)", s.short_chip), false)
                        }
                    } else {
                        ("Rotor: None / Open-Loop (Board Setup)".to_string(), false)
                    }
                };
                let ext_sensor_label = |s_idx: usize| -> String {
                    if let Some(s) = cal.sensors.get(s_idx) {
                        format!("S{s_idx} · {} ({})", s.name, s.short_chip)
                    } else {
                        format!("S{s_idx}")
                    }
                };

                // Axis A / Drive Motor Row
                ui.horizontal_wrapped(|ui| {
                    let lbl = if j.dof == JointDof::TwoDof { "Axis A" } else { "Motor" };
                    ui.add_sized([50.0, 24.0], egui::Label::new(RichText::new(lbl).size(12.0).color(text_muted)));
                    egui::ComboBox::from_id_salt(format!("j_ma_{idx}"))
                        .selected_text(motor_label(j.motor_a))
                        .width(combo_motor_w.min(pane_w - 80.0))
                        .show_ui(ui, |ui| {
                            for &m in &enabled_motors {
                                let available_for_a = m == j.motor_a
                                    || (!claimed_by_others.contains(&m) && (j.dof == JointDof::OneDof || m != j.motor_b));
                                if available_for_a && ui.selectable_value(&mut j.motor_a, m, motor_label(m)).changed() {
                                    j.sensor_a = cal.motor_sensor_index(m).unwrap_or(0);
                                    if j.dof == JointDof::OneDof {
                                        j.motor_b = m;
                                        j.sensor_b = j.sensor_a;
                                    }
                                    dirty = true;
                                }
                            }
                        });
                    let (rotor_txt, has_enc) = motor_rotor_readonly(j.motor_a);
                    ui.label(
                        RichText::new(rotor_txt)
                            .monospace()
                            .size(11.0)
                            .color(if has_enc { accent } else { text_muted }),
                    );
                });

                // Axis B Row (2-DOF)
                if j.dof == JointDof::TwoDof {
                    ui.add_space(6.0);
                    ui.horizontal_wrapped(|ui| {
                        ui.add_sized([50.0, 24.0], egui::Label::new(RichText::new("Axis B").size(12.0).color(text_muted)));
                        egui::ComboBox::from_id_salt(format!("j_mb_{idx}"))
                            .selected_text(motor_label(j.motor_b))
                            .width(combo_motor_w.min(pane_w - 80.0))
                            .show_ui(ui, |ui| {
                                for &m in &enabled_motors {
                                    let available_for_b = m == j.motor_b || (!claimed_by_others.contains(&m) && m != j.motor_a);
                                    if available_for_b && ui.selectable_value(&mut j.motor_b, m, motor_label(m)).changed() {
                                        j.sensor_b = cal.motor_sensor_index(m).unwrap_or(0);
                                        dirty = true;
                                    }
                                }
                            });
                        let (rotor_txt, has_enc) = motor_rotor_readonly(j.motor_b);
                        ui.label(
                            RichText::new(rotor_txt)
                                .monospace()
                                .size(11.0)
                                .color(if has_enc { accent } else { text_muted }),
                        );
                    });
                }

                // Optional External Joint Output Sensor (STRICTLY External & Joint Sensors from Board Setup)
                ui.add_space(8.0);
                ui.horizontal_wrapped(|ui| {
                    ui.add_sized(
                        [50.0, 24.0],
                        egui::Label::new(RichText::new("Output").size(12.0).color(text_muted)),
                    );
                    let out_sel_txt = match j.output_sensor {
                        Some(s) => format!("Joint Output: {}", ext_sensor_label(s)),
                        None => {
                            if ext_sensors.is_empty() {
                                "None (No external sensors in Board Setup)".to_string()
                            } else {
                                "None (Motor rotor sensor only)".to_string()
                            }
                        }
                    };
                    egui::ComboBox::from_id_salt(format!("j_out_sens_{idx}"))
                        .selected_text(out_sel_txt)
                        .width((pane_w - 178.0).clamp(130.0, 250.0))
                        .show_ui(ui, |ui| {
                            if ui
                                .selectable_value(&mut j.output_sensor, None, "None (Motor rotor sensor only)")
                                .changed()
                            {
                                dirty = true;
                            }
                            for &s in &ext_sensors {
                                if ui
                                    .selectable_value(
                                        &mut j.output_sensor,
                                        Some(s),
                                        format!("External · {}", ext_sensor_label(s)),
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
                    if ui
                        .add_sized([90.0, 24.0], add_ext_btn)
                        .on_hover_text("Adds an external sensor in Board Setup and attaches it as this joint's output sensor")
                        .clicked()
                    {
                        add_ext_sensor_now = true;
                    }
                });

                ui.add_space(14.0);
                ui.separator();
                ui.add_space(10.0);

                // Compact at-a-glance configuration summary for the other two tabs
                let summary_line = if is_sensorless {
                    format!(
                        "Sensorless · Ramp {:.0} rad/s² · Vel {:.0} rad/s · {:.1} V / {:.1} A",
                        j.accel_ramp_rad_s2, j.velocity_limit_rad_s, j.voltage_limit_v, j.current_limit_a
                    )
                } else {
                    let home_tag = if j.is_homed { "Homed" } else { "Not homed" };
                    format!(
                        "{} ({:.1}:1) · Limits [{:+.0}°, {:+.0}°] · {home_tag}",
                        j.preset.label(),
                        j.gear_ratio,
                        j.soft_limit_min_deg,
                        j.soft_limit_max_deg
                    )
                };
                ui.label(RichText::new(summary_line).monospace().size(11.0).color(text_muted));
            }
            JointBuilderTab::KinematicsLimits => {
                if is_sensorless {
                    // =========================================================
                    // SENSORLESS / OPEN-LOOP 1-DOF JOINT MODE (Ramps + Limits, NO Virtual Gear Ratio)
                    // =========================================================
                    Frame::new()
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(7))
                        .inner_margin(Margin::symmetric(12, 10))
                        .show(ui, |ui| {
                            ui.set_min_width((pane_w - 24.0).max(160.0));
                            ui.label(
                                RichText::new("Sensorless / Open-Loop 1-DOF Joint")
                                    .size(13.5)
                                    .strong()
                                    .color(accent),
                            );
                            ui.add_space(3.0);
                            ui.label(
                                RichText::new(
                                    "No physical rotor or external joint encoder is active. Configure motion ramps and safety limits below for Open-Loop or Sensorless Velocity drive.",
                                )
                                .size(11.5)
                                .color(text_muted),
                            );
                        });

                    ui.add_space(12.0);
                    ui.label(RichText::new("Motion Ramps & Safety Limits").size(14.0).strong().color(text_main));
                    ui.add_space(8.0);

                    egui::Grid::new(format!("j_sensorless_limits_{idx}"))
                        .num_columns(2)
                        .spacing([14.0, 10.0])
                        .show(ui, |ui| {
                            ui.label(RichText::new("Acceleration Ramp").size(12.5).color(text_muted));
                            ui.horizontal(|ui| {
                                ui.spacing_mut().slider_width = (pane_w - 195.0).clamp(120.0, 230.0);
                                if ui
                                    .add(egui::Slider::new(&mut j.accel_ramp_rad_s2, 5.0..=1000.0).suffix(" rad/s²"))
                                    .changed()
                                {
                                    worker.send(WorkerCommand::WriteRegister {
                                        node_id: active_node,
                                        address: registers::REG_PROFILE_ACCELERATION,
                                        data: j.accel_ramp_rad_s2.to_le_bytes().to_vec(),
                                    });
                                    dirty = true;
                                }
                            });
                            ui.end_row();

                            ui.label(RichText::new("Velocity Limit").size(12.5).color(text_muted));
                            ui.horizontal(|ui| {
                                ui.spacing_mut().slider_width = (pane_w - 195.0).clamp(120.0, 230.0);
                                if ui
                                    .add(egui::Slider::new(&mut j.velocity_limit_rad_s, 5.0..=300.0).suffix(" rad/s"))
                                    .changed()
                                {
                                    worker.send(WorkerCommand::WriteRegister {
                                        node_id: active_node,
                                        address: registers::REG_VELOCITY_LIMIT,
                                        data: j.velocity_limit_rad_s.to_le_bytes().to_vec(),
                                    });
                                    dirty = true;
                                }
                            });
                            ui.end_row();

                            ui.label(RichText::new("Voltage Limit").size(12.5).color(text_muted));
                            ui.horizontal(|ui| {
                                ui.spacing_mut().slider_width = (pane_w - 195.0).clamp(120.0, 230.0);
                                if ui
                                    .add(egui::Slider::new(&mut j.voltage_limit_v, 1.0..=24.0).suffix(" V"))
                                    .changed()
                                {
                                    worker.send(WorkerCommand::WriteRegister {
                                        node_id: active_node,
                                        address: registers::REG_VOLTAGE_LIMIT,
                                        data: j.voltage_limit_v.to_le_bytes().to_vec(),
                                    });
                                    dirty = true;
                                }
                            });
                            ui.end_row();

                            ui.label(RichText::new("Current Limit").size(12.5).color(text_muted));
                            ui.horizontal(|ui| {
                                ui.spacing_mut().slider_width = (pane_w - 195.0).clamp(120.0, 230.0);
                                if ui
                                    .add(egui::Slider::new(&mut j.current_limit_a, 0.2..=15.0).suffix(" A"))
                                    .changed()
                                {
                                    worker.send(WorkerCommand::WriteRegister {
                                        node_id: active_node,
                                        address: registers::REG_CURRENT_LIMIT,
                                        data: j.current_limit_a.to_le_bytes().to_vec(),
                                    });
                                    dirty = true;
                                }
                            });
                            ui.end_row();
                        });
                } else {
                    // =========================================================
                    // ENCODER-BACKED JOINT: TRANSMISSION & RAMPS
                    // =========================================================
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("Transmission & Kinematics").size(14.5).strong().color(text_main));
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
                    let two_col_cards = pane_w >= 310.0;
                    let card_w = if two_col_cards {
                        ((pane_w - card_gap - 2.0) / 2.0).floor().max(130.0)
                    } else {
                        (pane_w - 2.0).max(160.0)
                    };
                    let card_h = 60.0;
                    let cols = if two_col_cards { 2 } else { 1 };

                    for chunk in presets.chunks(cols) {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = card_gap;
                            for &preset in chunk {
                                let selected = j.preset == preset;
                                let (rect, resp) =
                                    ui.allocate_exact_size(Vec2::new(card_w, card_h), egui::Sense::click());
                                let fill = if selected {
                                    theme.base_100()
                                } else if resp.hovered() {
                                    theme.base_300()
                                } else {
                                    surface
                                };
                                let stroke_col = if selected { accent } else { border };
                                let painter = ui.painter().with_clip_rect(rect);
                                painter.rect_filled(rect, CornerRadius::same(7), fill);
                                painter.rect_stroke(
                                    rect,
                                    CornerRadius::same(7),
                                    Stroke::new(if selected { 1.5 } else { 1.0 }, stroke_col),
                                    egui::StrokeKind::Inside,
                                );

                                let icon_rect = Rect::from_min_size(
                                    Pos2::new(rect.left() + 10.0, rect.center().y - 17.0),
                                    Vec2::splat(34.0),
                                );
                                draw_preset_glyph(
                                    &painter,
                                    icon_rect,
                                    preset,
                                    if selected { accent } else { text_muted },
                                    border,
                                );

                                let text_x = icon_rect.right() + 10.0;
                                painter.text(
                                    Pos2::new(text_x, rect.top() + 13.0),
                                    egui::Align2::LEFT_TOP,
                                    preset.label(),
                                    egui::FontId::proportional(12.0),
                                    if selected { accent } else { text_main },
                                );
                                painter.text(
                                    Pos2::new(text_x, rect.top() + 31.0),
                                    egui::Align2::LEFT_TOP,
                                    preset.subtitle(),
                                    egui::FontId::proportional(10.0),
                                    text_muted,
                                );

                                if resp.clicked() {
                                    j.preset = preset;
                                    if preset == TransmissionPreset::DirectDrive {
                                        j.gear_ratio = 1.0;
                                    } else if preset == TransmissionPreset::LinearGear
                                        && (j.gear_ratio - 1.0).abs() < 0.01
                                    {
                                        j.gear_ratio = 6.0;
                                    }
                                    dirty = true;
                                }
                            }
                        });
                        ui.add_space(card_gap - 2.0);
                    }

                    ui.add_space(8.0);

                    // Gear Ratio & Profile Ramp
                    egui::Grid::new(format!("j_ratio_ramp_{idx}"))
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
                                    if j.preset == TransmissionPreset::DirectDrive && (j.gear_ratio - 1.0).abs() > 0.05
                                    {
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

                            ui.label(RichText::new("Accel Ramp").size(12.5).color(text_muted));
                            ui.horizontal(|ui| {
                                if ui
                                    .add(
                                        egui::DragValue::new(&mut j.accel_ramp_rad_s2)
                                            .range(5.0..=1000.0)
                                            .speed(2.0)
                                            .suffix(" rad/s²"),
                                    )
                                    .changed()
                                {
                                    worker.send(WorkerCommand::WriteRegister {
                                        node_id: active_node,
                                        address: registers::REG_PROFILE_ACCELERATION,
                                        data: j.accel_ramp_rad_s2.to_le_bytes().to_vec(),
                                    });
                                    dirty = true;
                                }
                                ui.add_space(10.0);
                                ui.label(RichText::new("Vel Limit").size(12.0).color(text_muted));
                                if ui
                                    .add(
                                        egui::DragValue::new(&mut j.velocity_limit_rad_s)
                                            .range(5.0..=300.0)
                                            .speed(1.0)
                                            .suffix(" rad/s"),
                                    )
                                    .changed()
                                {
                                    worker.send(WorkerCommand::WriteRegister {
                                        node_id: active_node,
                                        address: registers::REG_VELOCITY_LIMIT,
                                        data: j.velocity_limit_rad_s.to_le_bytes().to_vec(),
                                    });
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
            }
            JointBuilderTab::HomingTravel => {
                if is_sensorless {
                    Frame::new()
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(7))
                        .inner_margin(Margin::same(14))
                        .show(ui, |ui| {
                            ui.set_min_width((pane_w - 28.0).max(160.0));
                            ui.horizontal(|ui| {
                                icons::render_icon(ui, "compass", 15.0, text_muted);
                                ui.add_space(3.0);
                                ui.label(
                                    RichText::new("Homing Unavailable in Sensorless Mode")
                                        .size(13.5)
                                        .strong()
                                        .color(text_main),
                                );
                            });
                            ui.add_space(6.0);
                            ui.label(
                                RichText::new(
                                    "Position homing and soft travel limits require a physical rotor encoder (configured in Board Setup) or an External Joint Output Sensor (attached in Setup & Motors).",
                                )
                                .size(12.0)
                                .color(text_muted),
                            );
                        });
                } else {
                    // =========================================================
                    // INTEGRATED HOMING & TRAVEL LIMITS (Auto-Home Hard-Stop + Manual Teach)
                    // =========================================================
                    ui.horizontal(|ui| {
                        icons::render_icon(ui, "compass", 15.0, accent);
                        ui.add_space(3.0);
                        ui.label(
                            RichText::new("Homing & Travel Limits")
                                .size(14.5)
                                .strong()
                                .color(text_main),
                        );
                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                            let (badge, col) = if homing_running_here {
                                ("Homing Active...", warning)
                            } else if j.is_homed {
                                ("Homed", success)
                            } else {
                                ("Not homed", text_muted)
                            };
                            ui.label(RichText::new(badge).monospace().size(11.5).strong().color(col));
                        });
                    });
                    ui.add_space(8.0);

                    // Mode switcher: Auto-Home vs Manual Teach
                    let sp = ui.spacing().item_spacing.x;
                    let tab_w = ((pane_w - sp - 2.0) / 2.0).floor().max(105.0);
                    ui.horizontal(|ui| {
                        for (tab, label) in [
                            (HomingUiTab::AutoHome, "Auto-Home (Hard-Stop)"),
                            (HomingUiTab::ManualTeach, "Manual Teach (Coast / Jog)"),
                        ] {
                            let active = state.homing_ui_tab == tab;
                            let btn = egui::Button::new(
                                RichText::new(label)
                                    .size(11.5)
                                    .strong()
                                    .color(if active { accent } else { text_muted }),
                            )
                            .fill(if active { theme.base_100() } else { egui::Color32::TRANSPARENT })
                            .stroke(Stroke::new(1.0, if active { accent } else { border }))
                            .corner_radius(CornerRadius::same(6));
                            if ui.add_sized([tab_w, 28.0], btn).clicked() {
                                state.homing_ui_tab = tab;
                            }
                        }
                    });
                    ui.add_space(10.0);

                    Frame::new()
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, if homing_running_here { warning } else { border }))
                        .corner_radius(CornerRadius::same(7))
                        .inner_margin(Margin::same(12))
                        .show(ui, |ui| {
                            let h_inner_w = (pane_w - 26.0).max(160.0);
                            ui.set_width(h_inner_w);
                            ui.set_max_width(h_inner_w);
                            match state.homing_ui_tab {
                                HomingUiTab::AutoHome => {
                                    egui::Grid::new(format!("j_auto_home_grid_{idx}"))
                                        .num_columns(2)
                                        .spacing([12.0, 8.0])
                                        .show(ui, |ui| {
                                            ui.label(RichText::new("Strategy").size(12.0).color(text_muted));
                                            egui::ComboBox::from_id_salt(format!("j_homing_strat_{idx}"))
                                                .selected_text(j.homing_strategy.label())
                                                .width((pane_w - 165.0).clamp(140.0, 260.0))
                                                .show_ui(ui, |ui| {
                                                    for strat in [
                                                        HomingStrategy::BothStopsCenter,
                                                        HomingStrategy::MinStopZero,
                                                        HomingStrategy::MaxStop,
                                                    ] {
                                                        if ui
                                                            .selectable_value(&mut j.homing_strategy, strat, strat.label())
                                                            .changed()
                                                        {
                                                            dirty = true;
                                                        }
                                                    }
                                                });
                                            ui.end_row();

                                            ui.label(RichText::new("Homing Current").size(12.0).color(text_muted));
                                            ui.horizontal(|ui| {
                                                ui.spacing_mut().slider_width = (pane_w - 210.0).clamp(100.0, 200.0);
                                                if ui
                                                    .add(
                                                        egui::Slider::new(&mut j.homing_current_a, 0.3..=3.0)
                                                            .step_by(0.1)
                                                            .suffix(" A"),
                                                    )
                                                    .changed()
                                                {
                                                    dirty = true;
                                                }
                                            });
                                            ui.end_row();

                                            ui.label(RichText::new("Homing Speed").size(12.0).color(text_muted));
                                            ui.horizontal(|ui| {
                                                ui.spacing_mut().slider_width = (pane_w - 210.0).clamp(100.0, 200.0);
                                                if ui
                                                    .add(
                                                        egui::Slider::new(&mut j.homing_speed_rad_s, 0.5..=6.0)
                                                            .step_by(0.1)
                                                            .suffix(" rad/s"),
                                                    )
                                                    .changed()
                                                {
                                                    dirty = true;
                                                }
                                            });
                                            ui.end_row();

                                            ui.label(RichText::new("Endstop Margin").size(12.0).color(text_muted));
                                            ui.horizontal(|ui| {
                                                if ui
                                                    .add(
                                                        egui::DragValue::new(&mut j.homing_margin_deg)
                                                            .range(0.0..=15.0)
                                                            .speed(0.5)
                                                            .suffix("° backoff"),
                                                    )
                                                    .changed()
                                                {
                                                    dirty = true;
                                                }
                                            });
                                            ui.end_row();
                                        });

                                    ui.add_space(10.0);
                                    ui.horizontal(|ui| {
                                        let start_btn = egui::Button::new(
                                            RichText::new(if homing_running_here {
                                                "Auto-Homing Running..."
                                            } else {
                                                "Start Auto-Homing"
                                            })
                                            .size(12.5)
                                            .strong()
                                            .color(if !any_homing_running {
                                                theme.primary_content()
                                            } else {
                                                text_muted
                                            }),
                                        )
                                        .fill(if !any_homing_running { theme.primary() } else { surface })
                                        .stroke(Stroke::new(
                                            1.0,
                                            if !any_homing_running { theme.primary() } else { border },
                                        ))
                                        .corner_radius(CornerRadius::same(6));

                                        if ui
                                            .add_enabled_ui(!any_homing_running, |ui| {
                                                ui.add_sized([156.0, 32.0], start_btn)
                                            })
                                            .inner
                                            .clicked()
                                        {
                                            let slots = if j.dof == JointDof::TwoDof {
                                                vec![j.motor_a, j.motor_b]
                                            } else {
                                                vec![j.motor_a]
                                            };
                                            start_homing_req = Some((
                                                slots,
                                                j.gear_ratio,
                                                j.homing_strategy,
                                                j.homing_current_a,
                                                j.homing_speed_rad_s,
                                                j.homing_margin_deg,
                                            ));
                                        }

                                        if any_homing_running {
                                            let abort_btn = egui::Button::new(
                                                RichText::new("Abort Homing")
                                                    .size(12.5)
                                                    .strong()
                                                    .color(theme.error_content()),
                                            )
                                            .fill(theme.error())
                                            .stroke(Stroke::new(1.0, theme.error()))
                                            .corner_radius(CornerRadius::same(6));
                                            if ui.add_sized([116.0, 32.0], abort_btn).clicked() {
                                                abort_homing_req = true;
                                            }
                                        }
                                    });
                                }
                                HomingUiTab::ManualTeach => {
                                    let (cur_joint_rad, _) = j.forward_kinematics(motor_positions);
                                    let cur_joint_deg = cur_joint_rad.to_degrees();

                                    ui.horizontal(|ui| {
                                        let coast_lbl = if state.manual_coast_active {
                                            "Hold Torque (Re-Engage)"
                                        } else {
                                            "Relax Motor (Coast)"
                                        };
                                        let coast_col = if state.manual_coast_active { warning } else { text_main };
                                        let coast_btn = egui::Button::new(
                                            RichText::new(coast_lbl).size(12.0).strong().color(coast_col),
                                        )
                                        .fill(surface)
                                        .stroke(Stroke::new(
                                            1.0,
                                            if state.manual_coast_active { warning } else { border },
                                        ))
                                        .corner_radius(CornerRadius::same(5));
                                        if ui.add_sized([168.0, 28.0], coast_btn).clicked() {
                                            toggle_coast_req = Some(!state.manual_coast_active);
                                        }

                                        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                            ui.label(
                                                RichText::new(format!("Live: {cur_joint_deg:+.1}°"))
                                                    .monospace()
                                                    .size(12.5)
                                                    .strong()
                                                    .color(accent),
                                            );
                                        });
                                    });

                                    ui.add_space(4.0);
                                    ui.label(
                                        RichText::new(
                                            "Move the joint by hand while coasting (or use Hold Nudge on the right), then capture Home & Limits.",
                                        )
                                        .size(11.0)
                                        .color(text_muted),
                                    );
                                    ui.add_space(8.0);

                                    // Capture buttons row (exact spacing math so 3 buttons never clip)
                                    let cap_sp = ui.spacing().item_spacing.x;
                                    let cap_w = ((h_inner_w - cap_sp * 2.0 - 2.0) / 3.0).floor().max(76.0);
                                    ui.horizontal(|ui| {
                                        let home_btn = egui::Button::new(
                                            RichText::new("Set Home (0°)")
                                                .size(11.5)
                                                .strong()
                                                .color(theme.primary_content()),
                                        )
                                        .fill(theme.primary())
                                        .stroke(Stroke::new(1.0, theme.primary()))
                                        .corner_radius(CornerRadius::same(5));
                                        if ui.add_sized([cap_w, 30.0], home_btn).clicked() {
                                            j.homing_offset_rad = motor_positions.get(j.motor_a).copied().unwrap_or(0.0);
                                            j.is_homed = true;
                                            dirty = true;
                                            homing_write_req = true;
                                        }

                                        let min_btn = egui::Button::new(
                                            RichText::new("Set Min Here").size(12.0).strong().color(text_main),
                                        )
                                        .fill(surface)
                                        .stroke(Stroke::new(1.0, border))
                                        .corner_radius(CornerRadius::same(5));
                                        if ui.add_sized([cap_w, 30.0], min_btn).clicked() {
                                            let clamped = cur_joint_deg.clamp(-360.0, j.soft_limit_max_deg - 2.0);
                                            j.soft_limit_min_deg = (clamped * 10.0).round() / 10.0;
                                            dirty = true;
                                            homing_write_req = true;
                                        }

                                        let max_btn = egui::Button::new(
                                            RichText::new("Set Max Here").size(12.0).strong().color(text_main),
                                        )
                                        .fill(surface)
                                        .stroke(Stroke::new(1.0, border))
                                        .corner_radius(CornerRadius::same(5));
                                        if ui.add_sized([cap_w, 30.0], max_btn).clicked() {
                                            let clamped = cur_joint_deg.clamp(j.soft_limit_min_deg + 2.0, 360.0);
                                            j.soft_limit_max_deg = (clamped * 10.0).round() / 10.0;
                                            dirty = true;
                                            homing_write_req = true;
                                        }
                                    });

                                    ui.add_space(6.0);
                                    ui.horizontal(|ui| {
                                        let goto_btn = egui::Button::new(
                                            RichText::new("Go to Home (0°)").size(11.5).strong().color(accent),
                                        )
                                        .fill(surface)
                                        .stroke(Stroke::new(1.0, accent))
                                        .corner_radius(CornerRadius::same(5));
                                        if ui.add_sized([124.0, 26.0], goto_btn).clicked() {
                                            go_home_req = true;
                                        }

                                        let reset_btn = egui::Button::new(
                                            RichText::new("Reset Home & Limits").size(11.5).color(text_muted),
                                        )
                                        .fill(surface)
                                        .stroke(Stroke::new(1.0, border))
                                        .corner_radius(CornerRadius::same(5));
                                        if ui.add_sized([136.0, 26.0], reset_btn).clicked() {
                                            j.homing_offset_rad = 0.0;
                                            j.soft_limit_min_deg = if j.dof == JointDof::TwoDof { -60.0 } else { -180.0 };
                                            j.soft_limit_max_deg = if j.dof == JointDof::TwoDof { 60.0 } else { 180.0 };
                                            j.is_homed = false;
                                            dirty = true;
                                            homing_write_req = true;
                                        }
                                    });
                                }
                            }

                            if !state.homing_status.is_empty() {
                                ui.add_space(8.0);
                                ui.label(
                                    RichText::new(&state.homing_status)
                                        .monospace()
                                        .size(11.0)
                                        .color(if homing_running_here { warning } else { success }),
                                );
                            }

                            ui.add_space(8.0);
                            ui.separator();
                            ui.add_space(6.0);

                            // Direct numeric Soft Travel Limits + Homing Offset summary
                            ui.horizontal_wrapped(|ui| {
                                ui.label(RichText::new("Travel Limits").size(12.0).color(text_muted));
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
                                    homing_write_req = true;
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
                                    homing_write_req = true;
                                }
                                ui.label(
                                    RichText::new(format!("· Offset {:+.1}°", j.homing_offset_rad.to_degrees()))
                                        .monospace()
                                        .size(11.0)
                                        .color(text_muted),
                                );
                            });
                        });
                }
            }
        }
    }

    // Apply deferred side-effects cleanly outside the mutable borrow of `state.joints[idx]`
    if let Some((motor_slots, gear_ratio, strategy, current_limit_a, speed_rad_s, margin_deg)) = start_homing_req {
        state.stop_inline_nudge(worker);
        state.manual_coast_active = false;
        state.homing_in_progress_joint = Some(idx);
        state.homing_status = "Starting auto-homing sequence...".to_string();
        worker.send(WorkerCommand::StartJointHoming {
            node_id: active_node,
            joint_index: idx,
            motor_slots,
            gear_ratio,
            strategy,
            current_limit_a,
            speed_rad_s,
            margin_deg,
        });
    }
    if abort_homing_req {
        let abort_j = state.homing_in_progress_joint.unwrap_or(idx);
        let abort_slots = state
            .joints
            .get(abort_j)
            .map(|j| {
                if j.dof == JointDof::TwoDof {
                    vec![j.motor_a, j.motor_b]
                } else {
                    vec![j.motor_a]
                }
            })
            .unwrap_or_else(|| vec![0]);
        state.homing_in_progress_joint = None;
        state.homing_status = "Homing aborted by user".to_string();
        worker.send(WorkerCommand::AbortJointHoming {
            node_id: active_node,
            joint_index: abort_j,
            motor_slots: abort_slots,
        });
    }
    if let Some(coast) = toggle_coast_req {
        state.manual_coast_active = coast;
        if coast {
            state.stop_inline_nudge(worker);
        }
        worker.send(WorkerCommand::SetTorqueEnable {
            node_id: active_node,
            enable: !coast,
        });
    }
    if homing_write_req {
        let j = &state.joints[idx];
        worker.send(WorkerCommand::SetJointHoming {
            node_id: active_node,
            motor_slot: j.motor_a,
            homing_offset_rad: j.homing_offset_rad,
            min_limit_rad: j.soft_limit_min_deg.to_radians(),
            max_limit_rad: j.soft_limit_max_deg.to_radians(),
        });
        state.homing_status = format!(
            "Updated home offset {:+.1}° · limits [{:+.1}°, {:+.1}°]",
            j.homing_offset_rad.to_degrees(),
            j.soft_limit_min_deg,
            j.soft_limit_max_deg
        );
    }
    if go_home_req {
        state.manual_coast_active = false;
        worker.send(WorkerCommand::SetTorqueEnable { node_id: active_node, enable: true });
        let j = &state.joints[idx];
        let targets = j.inverse_kinematics(0.0, 0.0);
        let motor_slots: Vec<usize> = targets.iter().map(|(s, _)| *s).collect();
        let targets_rad: Vec<f32> = targets.iter().map(|(_, v)| *v).collect();
        worker.send(WorkerCommand::DriveJointTarget {
            node_id: active_node,
            joint_index: idx,
            motor_slots,
            targets_rad,
            velocity_mode: false,
        });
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
    let active_node = state.active_node_id;
    let is_sensorless = JointSetupState::joint_is_sensorless(&joint, cal);
    let homing_here = state.homing_in_progress_joint == Some(state.selected_joint);
    let (out_a, out_b) = joint.forward_kinematics(motor_positions);
    let ext_output_angle = joint
        .output_sensor
        .and_then(|s_idx| cal.sensors.get(s_idx))
        .map(|s| (s.slot, s.angle_rad));
    let pane_w = (ui.available_width() - 4.0).max(240.0);
    ui.set_max_width(pane_w);

    // -------------------------------------------------------------------------
    // 1. LIVE ANIMATED KINEMATICS & HOMING SCHEMATIC
    // -------------------------------------------------------------------------
    ui.horizontal(|ui| {
        icons::render_icon(ui, "compass", 16.0, accent);
        ui.add_space(4.0);
        let title = if is_sensorless {
            format!("Live Actuator · {} (Open-Loop / Sensorless)", joint.name)
        } else {
            format!("Live Kinematics · {}", joint.preset.label())
        };
        ui.label(RichText::new(title).size(15.0).strong().color(text_main));
    });
    ui.add_space(8.0);

    let (canvas_rect, _) = ui.allocate_exact_size(Vec2::new(pane_w, 186.0), egui::Sense::hover());
    draw_live_kinematics_canvas(
        &ui.painter().with_clip_rect(canvas_rect),
        canvas_rect,
        &joint,
        is_sensorless,
        homing_here,
        &state.homing_status,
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
    // 2. INLINE OPEN-LOOP JOG / NUDGE (Helpful for Manual Teach Homing & Direction Check)
    // -------------------------------------------------------------------------
    ui.horizontal(|ui| {
        icons::render_icon(ui, "bolt", 16.0, warning);
        ui.add_space(4.0);
        ui.label(
            RichText::new("Jog / Open-Loop Nudge")
                .size(14.5)
                .strong()
                .color(text_main),
        );
    });
    ui.add_space(4.0);
    ui.label(
        RichText::new(
            "Hold CCW / CW to jog the motor gently when verifying direction or teaching manual home & travel limits.",
        )
        .size(11.5)
        .color(text_muted),
    );
    ui.add_space(10.0);

    // Deadman Nudge Buttons (exact responsive width math — never clips right edge)
    let mut held_cmd: Option<(usize, i8)> = None;
    let sp = ui.spacing().item_spacing.x;
    let stop_w = 66.0;
    let nudge_w = ((pane_w - stop_w - sp * 2.0 - 2.0) / 2.0).floor().max(84.0);
    ui.horizontal(|ui| {
        let ma = joint.motor_a;
        if joint.dof == JointDof::OneDof {
            let ccw_active = state.active_nudge_motor == Some(ma) && state.active_nudge_dir < 0;
            let btn_ccw = egui::Button::new(
                RichText::new(format!("Hold CCW M{ma}"))
                    .size(12.0)
                    .strong()
                    .color(if ccw_active { theme.primary_content() } else { text_main }),
            )
            .fill(if ccw_active { accent } else { theme.base_100() })
            .stroke(Stroke::new(1.0, if ccw_active { accent } else { border }))
            .corner_radius(CornerRadius::same(6));
            if ui.add_sized([nudge_w, 34.0], btn_ccw).is_pointer_button_down_on() {
                held_cmd = Some((ma, -1));
            }

            let cw_active = state.active_nudge_motor == Some(ma) && state.active_nudge_dir > 0;
            let btn_cw = egui::Button::new(
                RichText::new(format!("Hold CW M{ma}"))
                    .size(12.0)
                    .strong()
                    .color(if cw_active { theme.primary_content() } else { text_main }),
            )
            .fill(if cw_active { accent } else { theme.base_100() })
            .stroke(Stroke::new(1.0, if cw_active { accent } else { border }))
            .corner_radius(CornerRadius::same(6));
            if ui.add_sized([nudge_w, 34.0], btn_cw).is_pointer_button_down_on() {
                held_cmd = Some((ma, 1));
            }
        } else {
            let a_active = state.active_nudge_motor == Some(ma);
            let btn_a = egui::Button::new(
                RichText::new(format!("Hold Nudge M{ma}"))
                    .size(12.0)
                    .strong()
                    .color(if a_active { theme.primary_content() } else { text_main }),
            )
            .fill(if a_active { accent } else { theme.base_100() })
            .stroke(Stroke::new(1.0, if a_active { accent } else { border }))
            .corner_radius(CornerRadius::same(6));
            if ui.add_sized([nudge_w, 34.0], btn_a).is_pointer_button_down_on() {
                held_cmd = Some((ma, 1));
            }

            let mb = joint.motor_b;
            let b_active = state.active_nudge_motor == Some(mb);
            let btn_b = egui::Button::new(
                RichText::new(format!("Hold Nudge M{mb}"))
                    .size(12.0)
                    .strong()
                    .color(if b_active { theme.primary_content() } else { text_main }),
            )
            .fill(if b_active { accent } else { theme.base_100() })
            .stroke(Stroke::new(1.0, if b_active { accent } else { border }))
            .corner_radius(CornerRadius::same(6));
            if ui.add_sized([nudge_w, 34.0], btn_b).is_pointer_button_down_on() {
                held_cmd = Some((mb, 1));
            }
        }

        let stop = egui::Button::new(RichText::new("STOP").size(12.0).strong().color(theme.error()))
            .fill(theme.base_100())
            .stroke(Stroke::new(1.0, theme.error()))
            .corner_radius(CornerRadius::same(6));
        if ui.add_sized([stop_w, 34.0], stop).clicked() {
            held_cmd = None;
            state.stop_inline_nudge(worker);
        }
    });

    if let Some((slot, dir)) = held_cmd {
        if state.active_nudge_motor != Some(slot) || state.active_nudge_dir != dir {
            state.active_nudge_motor = Some(slot);
            state.active_nudge_dir = dir;
            state.manual_coast_active = false;
            worker.send(WorkerCommand::DriveOpenLoop {
                node_id: active_node,
                motor_slot: slot,
                voltage: cal.open_loop_voltage,
                velocity_rad_s: cal.open_loop_speed * (dir as f32),
            });
        }
    } else if state.active_nudge_motor.is_some() {
        state.stop_inline_nudge(worker);
    }

    ui.add_space(12.0);
    ui.separator();
    ui.add_space(10.0);

    // -------------------------------------------------------------------------
    // 3. EXTERNAL & JOINT SENSORS QUICK-ATTACH STRIP (NO Motor Rotor Sensors Here!)
    // -------------------------------------------------------------------------
    let ext_indices = cal.external_sensor_indices();
    ui.horizontal(|ui| {
        ui.label(
            RichText::new(format!("External Joint Sensors ({})", ext_indices.len()))
                .size(13.5)
                .strong()
                .color(text_main),
        );
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            ui.label(
                RichText::new("Configured in Board Setup")
                    .size(10.5)
                    .color(text_muted),
            );
        });
    });
    ui.add_space(6.0);

    if ext_indices.is_empty() {
        Frame::new()
            .fill(theme.base_100())
            .stroke(Stroke::new(1.0, border))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(10, 8))
            .show(ui, |ui| {
                ui.set_min_width((pane_w - 20.0).max(140.0));
                ui.label(
                    RichText::new(
                        "No external joint sensors configured. Add one in Board Setup -> External & Joint Sensors (or click + Ext Sensor on the left) to attach dual-encoder output feedback.",
                    )
                    .size(11.0)
                    .color(text_muted),
                );
            });
        return;
    }

    let tile_gap = 8.0;
    let two_col = ext_indices.len() >= 2 && pane_w >= 340.0;
    let tile_w = if two_col {
        ((pane_w - tile_gap - 2.0) / 2.0).floor().max(130.0)
    } else {
        (pane_w - 2.0).max(160.0)
    };
    let sel = state.selected_joint;

    let mut render_ext_card = |ui: &mut Ui, s_idx: usize| {
        let sensor = cal.sensors[s_idx].clone();
        let moving = sensor.is_moving();
        let deg = sensor.angle_rad.to_degrees().rem_euclid(360.0);
        let is_out = state.joints[sel].output_sensor == Some(s_idx);
        let stroke_col = if moving {
            accent
        } else if is_out {
            success
        } else {
            border
        };

        let tile_h = 72.0;
        let (t_rect, _) = ui.allocate_exact_size(Vec2::new(tile_w, tile_h), egui::Sense::hover());
        ui.scope_builder(UiBuilder::new().max_rect(t_rect), |ui| {
            Frame::new()
                .fill(theme.base_100())
                .stroke(Stroke::new(if moving { 1.5 } else { 1.0 }, stroke_col))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::symmetric(10, 8))
                .show(ui, |ui| {
                    let inner_w = (tile_w - 22.0).max(90.0);
                    ui.set_min_size(Vec2::new(inner_w, tile_h - 16.0));
                    ui.set_max_width(inner_w);
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(format!("S{s_idx} · {}", sensor.name))
                                .monospace()
                                .strong()
                                .size(12.0)
                                .color(if moving { accent } else { text_main }),
                        );
                        ui.label(
                            RichText::new(format!("{deg:5.1}°"))
                                .monospace()
                                .size(12.0)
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
                    let out_lbl = if is_out {
                        "Attached as Joint Output ✓"
                    } else {
                        "Attach as Joint Output"
                    };
                    let out_btn = egui::Button::new(
                        RichText::new(out_lbl)
                            .size(11.0)
                            .strong()
                            .color(if is_out { success } else { text_main }),
                    )
                    .fill(surface)
                    .stroke(Stroke::new(1.0, if is_out { success } else { border }))
                    .corner_radius(CornerRadius::same(4));
                    if ui.add_sized([inner_w, 24.0], out_btn).clicked() {
                        state.joints[sel].output_sensor = if is_out { None } else { Some(s_idx) };
                        state.dirty = true;
                    }
                });
        });
    };

    if two_col {
        for chunk in ext_indices.chunks(2) {
            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = tile_gap;
                render_ext_card(ui, chunk[0]);
                if chunk.len() == 2 {
                    render_ext_card(ui, chunk[1]);
                }
            });
            ui.add_space(tile_gap - 2.0);
        }
    } else {
        for &s_idx in &ext_indices {
            render_ext_card(ui, s_idx);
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
            painter.circle_stroke(c, 12.0, Stroke::new(1.6, fg));
            painter.line_segment([c, Pos2::new(c.x + 9.0, c.y - 5.0)], Stroke::new(2.0, fg));
            painter.circle_filled(c, 2.8, fg);
        }
        TransmissionPreset::LinearGear => {
            let c1 = Pos2::new(c.x - 6.0, c.y + 3.0);
            let c2 = Pos2::new(c.x + 6.0, c.y - 4.0);
            painter.circle_stroke(c1, 7.0, Stroke::new(1.5, fg));
            painter.circle_stroke(c2, 9.5, Stroke::new(1.5, fg));
            painter.circle_filled(c1, 2.0, fg);
            painter.circle_filled(c2, 2.0, fg);
        }
        TransmissionPreset::FourBarLinkage => {
            let p0 = Pos2::new(c.x - 11.0, c.y + 9.0);
            let p1 = Pos2::new(c.x - 6.0, c.y - 8.0);
            let p2 = Pos2::new(c.x + 8.0, c.y - 9.0);
            let p3 = Pos2::new(c.x + 11.0, c.y + 9.0);
            painter.line_segment([p0, p3], Stroke::new(1.2, muted));
            painter.line_segment([p0, p1], Stroke::new(1.8, fg));
            painter.line_segment([p1, p2], Stroke::new(1.8, fg));
            painter.line_segment([p2, p3], Stroke::new(1.8, fg));
            for p in [p0, p1, p2, p3] {
                painter.circle_filled(p, 2.0, fg);
            }
        }
        TransmissionPreset::EccentricCam => {
            painter.circle_stroke(Pos2::new(c.x - 2.0, c.y + 2.0), 10.5, Stroke::new(1.6, fg));
            painter.circle_filled(Pos2::new(c.x - 5.0, c.y + 5.0), 2.5, fg);
            painter.line_segment(
                [Pos2::new(c.x + 8.5, c.y + 2.0), Pos2::new(c.x + 14.0, c.y + 2.0)],
                Stroke::new(2.0, fg),
            );
        }
        TransmissionPreset::DifferentialWrist => {
            painter.circle_stroke(c, 12.0, Stroke::new(1.4, muted));
            painter.line_segment([Pos2::new(c.x - 11.0, c.y), Pos2::new(c.x + 11.0, c.y)], Stroke::new(1.2, muted));
            painter.line_segment([Pos2::new(c.x, c.y - 11.0), Pos2::new(c.x, c.y + 11.0)], Stroke::new(1.2, muted));
            let pt = Pos2::new(c.x + 6.0, c.y - 5.0);
            painter.line_segment([c, pt], Stroke::new(2.0, fg));
            painter.circle_filled(pt, 2.8, fg);
        }
        TransmissionPreset::DualMotorLinkage => {
            let a = Pos2::new(c.x - 10.0, c.y + 9.0);
            let b = Pos2::new(c.x + 10.0, c.y + 9.0);
            let top = Pos2::new(c.x + 2.0, c.y - 8.0);
            painter.line_segment([a, top], Stroke::new(1.8, fg));
            painter.line_segment([b, top], Stroke::new(1.8, fg));
            painter.circle_filled(a, 2.6, fg);
            painter.circle_filled(b, 2.6, fg);
            painter.circle_filled(top, 3.0, fg);
        }
    }
}

/// Renders the live animated 2D kinematics schematic with `HOME 0°` tick,
/// shaded `[Min, Max]` travel wedge, dual-encoder overlay, and live homing status strip.
#[allow(clippy::too_many_arguments)]
fn draw_live_kinematics_canvas(
    painter: &egui::Painter,
    rect: Rect,
    joint: &JointConfig,
    is_sensorless: bool,
    homing_active: bool,
    homing_status: &str,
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
    painter.rect_stroke(
        rect,
        CornerRadius::same(7),
        Stroke::new(if homing_active { 1.6 } else { 1.0 }, if homing_active { warning } else { border }),
        egui::StrokeKind::Inside,
    );

    let vis_center = Pos2::new(rect.left() + (rect.width() * 0.28).clamp(64.0, 108.0), rect.center().y);
    let info_x = (vis_center.x + 68.0).min(rect.right() - 132.0);
    let ma_pos = motor_positions.get(joint.motor_a).copied().unwrap_or(0.0);
    let mb_pos = motor_positions.get(joint.motor_b).copied().unwrap_or(0.0);

    if is_sensorless {
        // Sensorless / Open-Loop 1-DOF schematic (no position dial / gear ratio)
        let r = 48.0;
        painter.circle_stroke(vis_center, r, Stroke::new(1.6, border));
        painter.circle_stroke(vis_center, r * 0.65, Stroke::new(1.0, border));
        // Animated open-loop phase arrow driven by motor shaft phase
        let tip = Pos2::new(vis_center.x + (r - 8.0) * ma_pos.cos(), vis_center.y + (r - 8.0) * ma_pos.sin());
        painter.line_segment([vis_center, tip], Stroke::new(2.8, accent));
        painter.circle_filled(vis_center, 4.5, text_main);

        painter.text(
            Pos2::new(info_x, rect.top() + 20.0),
            egui::Align2::LEFT_TOP,
            "OPEN-LOOP / SENSORLESS",
            egui::FontId::proportional(10.5),
            accent,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 40.0),
            egui::Align2::LEFT_TOP,
            format!("Motor M{}", joint.motor_a),
            egui::FontId::monospace(18.0),
            text_main,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 72.0),
            egui::Align2::LEFT_TOP,
            format!("Ramp: {:.0} rad/s²", joint.accel_ramp_rad_s2),
            egui::FontId::monospace(12.0),
            text_muted,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 94.0),
            egui::Align2::LEFT_TOP,
            format!("Vel Limit: {:.0} rad/s", joint.velocity_limit_rad_s),
            egui::FontId::monospace(12.0),
            text_muted,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 116.0),
            egui::Align2::LEFT_TOP,
            format!("Limits: {:.1} V · {:.1} A", joint.voltage_limit_v, joint.current_limit_a),
            egui::FontId::monospace(11.5),
            success,
        );
        return;
    }

    if joint.dof == JointDof::TwoDof {
        let r = 54.0;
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
        // Home 0° center crosshair
        painter.circle_stroke(vis_center, 5.0, Stroke::new(1.2, success));

        let lim = joint.soft_limit_max_deg.max(30.0).to_radians();
        let nx = (out_b / lim).clamp(-1.0, 1.0);
        let ny = -(out_a / lim).clamp(-1.0, 1.0);
        let dot = Pos2::new(vis_center.x + nx * (r - 6.0), vis_center.y + ny * (r - 6.0));
        painter.line_segment([vis_center, dot], Stroke::new(2.4, accent));
        painter.circle_filled(dot, 6.0, theme.primary());

        painter.text(
            Pos2::new(info_x, rect.top() + 18.0),
            egui::Align2::LEFT_TOP,
            format!("PITCH  {:+.1}°", out_a.to_degrees()),
            egui::FontId::monospace(15.0),
            text_main,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 42.0),
            egui::Align2::LEFT_TOP,
            format!("ROLL   {:+.1}°", out_b.to_degrees()),
            egui::FontId::monospace(15.0),
            accent,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 72.0),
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
            Pos2::new(info_x, rect.top() + 94.0),
            egui::Align2::LEFT_TOP,
            format!(
                "Limits [{:+.0}°, {:+.0}°] · {:.1}:1",
                joint.soft_limit_min_deg, joint.soft_limit_max_deg, joint.gear_ratio
            ),
            egui::FontId::monospace(11.0),
            success,
        );
        if let Some((ext_s, ext_rad)) = ext_output_angle {
            let defl_deg = (ext_rad - out_a).to_degrees();
            painter.text(
                Pos2::new(info_x, rect.top() + 116.0),
                egui::Align2::LEFT_TOP,
                format!("Ext S{ext_s}: {:+.1}° (Δ {:+.2}°)", ext_rad.to_degrees(), defl_deg),
                egui::FontId::monospace(11.0),
                warning,
            );
        }
    } else {
        // Draw safe travel wedge & HOME 0° tick on 1-DOF circular dial
        let draw_travel_wedge = |c: Pos2, r: f32| {
            let min_a = joint.soft_limit_min_deg.to_radians();
            let max_a = joint.soft_limit_max_deg.to_radians();
            let span = (max_a - min_a).clamp(0.05, TAU);
            let steps = 28usize;
            let mut pts = Vec::with_capacity(steps + 2);
            pts.push(c);
            for i in 0..=steps {
                let a = min_a + span * (i as f32 / steps as f32);
                pts.push(Pos2::new(c.x + (r - 2.0) * a.cos(), c.y + (r - 2.0) * a.sin()));
            }
            painter.add(egui::Shape::convex_polygon(
                pts,
                success.gamma_multiply(0.11),
                Stroke::NONE,
            ));

            // Limit ticks
            for lim in [min_a, max_a] {
                let p0 = Pos2::new(c.x + (r - 9.0) * lim.cos(), c.y + (r - 9.0) * lim.sin());
                let p1 = Pos2::new(c.x + (r + 3.0) * lim.cos(), c.y + (r + 3.0) * lim.sin());
                painter.line_segment([p0, p1], Stroke::new(2.2, warning));
            }
            // Prominent HOME 0° tick
            let h0 = Pos2::new(c.x + (r - 11.0), c.y);
            let h1 = Pos2::new(c.x + (r + 5.0), c.y);
            painter.line_segment([h0, h1], Stroke::new(2.5, success));
            painter.text(
                Pos2::new(c.x + r + 8.0, c.y),
                egui::Align2::LEFT_CENTER,
                "0°",
                egui::FontId::monospace(9.5),
                success,
            );
        };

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
                draw_travel_wedge(c_out, r_out);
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
                let r = 50.0;
                draw_travel_wedge(vis_center, r);
                painter.circle_stroke(vis_center, r, Stroke::new(1.5, border));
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
            Pos2::new(info_x, rect.top() + 16.0),
            egui::Align2::LEFT_TOP,
            if joint.is_homed { "JOINT OUTPUT · HOMED" } else { "JOINT OUTPUT" },
            egui::FontId::proportional(10.5),
            if joint.is_homed { success } else { text_muted },
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 32.0),
            egui::Align2::LEFT_TOP,
            format!("{:+.1}°", out_a.to_degrees()),
            egui::FontId::monospace(20.0),
            text_main,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 62.0),
            egui::Align2::LEFT_TOP,
            format!("Wrapped {:5.1}° · Ratio {:.1}:1", wrapped_deg, joint.gear_ratio),
            egui::FontId::monospace(11.0),
            text_muted,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 82.0),
            egui::Align2::LEFT_TOP,
            format!("Limits [{:+.1}°, {:+.1}°]", joint.soft_limit_min_deg, joint.soft_limit_max_deg),
            egui::FontId::monospace(11.0),
            warning,
        );
        painter.text(
            Pos2::new(info_x, rect.top() + 102.0),
            egui::Align2::LEFT_TOP,
            format!("M{} shaft {:+.1}°", joint.motor_a, ma_pos.to_degrees()),
            egui::FontId::monospace(11.0),
            accent,
        );
        if let Some((ext_s, ext_rad)) = ext_output_angle {
            let defl_deg = (ext_rad - out_a).to_degrees();
            painter.text(
                Pos2::new(info_x, rect.top() + 122.0),
                egui::Align2::LEFT_TOP,
                format!("Ext S{ext_s}: {:+.1}° (Δ {:+.2}°)", ext_rad.to_degrees(), defl_deg),
                egui::FontId::monospace(11.0),
                success,
            );
        }
    }

    // Live Homing Progress Footer Strip inside Canvas
    if homing_active && !homing_status.is_empty() {
        let strip = Rect::from_min_max(
            Pos2::new(rect.left() + 8.0, rect.bottom() - 26.0),
            Pos2::new(rect.right() - 8.0, rect.bottom() - 6.0),
        );
        painter.rect_filled(strip, CornerRadius::same(4), warning.gamma_multiply(0.16));
        painter.text(
            Pos2::new(strip.left() + 8.0, strip.center().y),
            egui::Align2::LEFT_CENTER,
            format!("HOMING: {homing_status}"),
            egui::FontId::monospace(10.5),
            warning,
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
    use bareconfig_core::engine::registers::SensorType;
    use crate::studio::calibration::{LiveSensorChannel, MotorSlotConfig};

    fn make_4_motor_cal() -> CalibrationState {
        let mut cal = CalibrationState::default();
        cal.motors = (0..4).map(MotorSlotConfig::default_for).collect();
        cal.sensors = (0..4)
            .map(|i| {
                let mut s = LiveSensorChannel::default_for(0);
                s.slot = i;
                s.name = format!("m{i}");
                s.role = SensorRole::MotorBound { motor_slot: i };
                s
            })
            .collect();
        for i in 0..4 {
            cal.motors[i].assigned_sensor_slot = Some(i);
        }
        cal
    }

    #[test]
    fn motor_budget_enforces_enabled_motor_capacity_on_4_motor_board() {
        let cal = make_4_motor_cal();
        let mut state = JointSetupState {
            joints: vec![],
            ..Default::default()
        };

        // 2x 2-DOF consumes all 4 motors
        assert!(state.add_2dof_joint(&cal));
        assert!(state.add_2dof_joint(&cal));
        assert_eq!(state.used_motor_count(), 4);
        assert!(!state.can_add_1dof(&cal));
        assert!(!state.can_add_2dof(&cal));
        assert!(!state.add_1dof_joint(&cal));

        // Remove 1x 2-DOF -> 2 free motors -> can add 2x 1-DOF
        state.joints.pop();
        assert_eq!(state.free_enabled_motors(&cal).len(), 2);
        assert!(state.add_1dof_joint(&cal));
        assert!(state.add_1dof_joint(&cal));
        assert_eq!(state.used_motor_count(), 4);
        assert!(!state.can_add_1dof(&cal));
    }

    #[test]
    fn sensorless_1dof_detection_tracks_rotor_and_external_sensors() {
        let mut cal = make_4_motor_cal();
        cal.sensors[0].sensor_type_id = SensorType::None as u8;
        cal.sensors[0].refresh_labels();

        let mut j = JointConfig::default_1dof(0);
        j.motor_a = 0;
        j.output_sensor = None;
        assert!(JointSetupState::joint_is_sensorless(&j, &cal));

        // Attaching an external sensor makes it encoder-backed
        let ext_slot = cal.sensors.len();
        cal.sensors.push(LiveSensorChannel::new_external(ext_slot));
        j.output_sensor = Some(ext_slot);
        assert!(!JointSetupState::joint_is_sensorless(&j, &cal));
    }

    #[test]
    fn homing_complete_updates_offset_and_limits() {
        let mut state = JointSetupState::default();
        state.handle_homing_complete(
            0,
            true,
            0.25,
            Some(-82.0),
            Some(84.0),
            "Homed successfully".to_string(),
        );
        assert!(state.joints[0].is_homed);
        assert!((state.joints[0].homing_offset_rad - 0.25).abs() < 1e-5);
        assert_eq!(state.joints[0].soft_limit_min_deg, -82.0);
        assert_eq!(state.joints[0].soft_limit_max_deg, 84.0);
    }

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
}
