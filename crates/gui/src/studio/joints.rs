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

use egui::{Align, CornerRadius, Frame, Layout, Margin, Pos2, Rect, RichText, Stroke, Ui, UiBuilder, Vec2};

use bareconfig_core::bsp::schema::BarefocBoardConfig;
use bareconfig_core::engine::registers;
use bareconfig_core::engine::worker::{HomingStrategy, WorkerCommand, WorkerHandles};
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

pub struct JointSetupState {
    pub active_node_id: u8,
    pub joints: Vec<JointConfig>,
    pub selected_joint: usize,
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

    /// Rebuilds `self.joints` from live MultiBus firmware truth instead of local `.cfg` defaults.
    ///
    /// Bit mapping matches `barefoc_core::control_table::table::COUPLING_PAIRS`:
    /// - `0x01`: `(0, 1)`
    /// - `0x02`: `(2, 3)`
    /// - `0x04`: `(1, 2)`
    /// - `0x08`: `(0, 2)`
    /// - `0x10`: `(0, 3)`
    /// - `0x20`: `(1, 3)`
    pub fn apply_live_joint_config(
        &mut self,
        node_id: u8,
        coupling_mask: u8,
        sensor_map: [u8; 4],
        joint_names: [String; 4],
        num_motors: u8,
    ) {
        const COUPLING_PAIRS: [(u8, usize, usize); 6] = [
            (0x01, 0, 1),
            (0x02, 2, 3),
            (0x04, 1, 2),
            (0x08, 0, 2),
            (0x10, 0, 3),
            (0x20, 1, 3),
        ];

        self.active_node_id = node_id;
        let mask = if (coupling_mask & !0x3F) != 0 {
            0
        } else {
            coupling_mask
        };
        let n_motors = (num_motors as usize).clamp(1, 4);

        let mut used = [false; 4];
        let mut used_name_slot = [false; 4];
        let mut rebuilt: Vec<JointConfig> = Vec::new();

        for &(bit, ma, mb) in &COUPLING_PAIRS {
            if (mask & bit) != 0 && ma < n_motors && mb < n_motors && !used[ma] && !used[mb] {
                used[ma] = true;
                used[mb] = true;
                let mut j = JointConfig::default_2dof_wrist(ma, mb);
                j.sensor_a = sensor_map[ma] as usize;
                j.sensor_b = sensor_map[mb] as usize;
                let pair_idx = rebuilt.len();
                let picked = [pair_idx, ma, mb].into_iter().find_map(|idx| {
                    if used_name_slot[idx] {
                        return None;
                    }
                    let s = joint_names.get(idx).map(|s| s.trim()).unwrap_or("");
                    if s.is_empty() {
                        None
                    } else {
                        Some((idx, s))
                    }
                });
                j.name = if let Some((idx, s)) = picked {
                    used_name_slot[idx] = true;
                    s.to_string()
                } else {
                    "2-DOF Joint".to_string()
                };
                rebuilt.push(j);
            }
        }

        let has_coupled = !rebuilt.is_empty();
        for m in 0..n_motors {
            if used[m] {
                continue;
            }
            let live_name = if used_name_slot[m] {
                ""
            } else {
                joint_names.get(m).map(|s| s.trim()).unwrap_or("")
            };
            // When a coupled 2-DOF pair is active, only add uncoupled 1-DOF joints that
            // have an explicit firmware joint name configured (avoiding phantom defaults).
            if has_coupled && live_name.is_empty() {
                continue;
            }
            let mut j = JointConfig::default_1dof(m);
            j.motor_a = m;
            j.motor_b = m;
            j.sensor_a = sensor_map[m] as usize;
            j.sensor_b = j.sensor_a;
            j.name = if !live_name.is_empty() {
                live_name.to_string()
            } else {
                format!("Joint {m}")
            };
            rebuilt.push(j);
        }

        if !rebuilt.is_empty() {
            self.joints = rebuilt;
        }
        self.selected_joint = self.selected_joint.min(self.joints.len().saturating_sub(1));
        self.dirty = false;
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
    let _ = (save_label, has_conflict, &mut do_save, &mut do_open_drive, &mut action);
    ui_kit::workspace_header(
        ui,
        theme,
        outer_w,
        "compass",
        "Joints & Kinematics",
        &subtitle,
        status_owned.as_ref().map(|(m, c)| (m.as_str(), *c)),
        |_| {},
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
    // 2. SINGLE UNIFIED SCROLLABLE PAGE
    // -------------------------------------------------------------------------
    ui.scope_builder(UiBuilder::new().max_rect(body_rect), |ui| {
        egui::ScrollArea::vertical()
            .id_salt("joints_unified_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                let content_w = (ui.available_width() - 4.0).max(240.0);
                ui.set_max_width(content_w);

                // Card 1 — Setup (compact)
                ui_kit::section_card(ui, theme, content_w, |ui, inner_w| {
                    render_joint_setup_card(
                        state, cal, inner_w, ui, worker, theme, border, text_main, text_muted,
                        accent,
                    );
                });

                ui.add_space(ui_kit::COL_GAP);

                // Card 2 — Kinematics, Limits & Calibration (unified)
                if !state.joints.is_empty() {
                    ui_kit::section_card(ui, theme, content_w, |ui, inner_w| {
                        render_joint_kinematics_card(
                            state,
                            cal,
                            motor_positions,
                            inner_w,
                            ui,
                            worker,
                            theme,
                            surface,
                            border,
                            text_main,
                            text_muted,
                            accent,
                            success,
                            warning,
                        );
                    });
                }

                ui.add_space(ui_kit::COL_GAP);

                // Collapsed Detect Kinematics disclosure tucked below Card 2
                Frame::new()
                    .fill(surface)
                    .stroke(Stroke::new(1.0, border))
                    .corner_radius(CornerRadius::same(ui_kit::CARD_RADIUS))
                    .inner_margin(Margin::symmetric(ui_kit::CARD_PAD, 10))
                    .show(ui, |ui| {
                        ui.set_max_width((content_w - 28.0).max(200.0));
                        egui::CollapsingHeader::new(
                            RichText::new("Detect Kinematics")
                                .size(13.0)
                                .strong()
                                .color(text_main),
                        )
                        .id_salt("joints_detect_kinematics_disclosure")
                        .default_open(false)
                        .show(ui, |ui| {
                            ui.add_space(6.0);
                            super::calibration::render_kinematics_fit_section(
                                cal, ui, worker, surface, border, text_main, text_muted, accent,
                                success, warning,
                            );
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

/// Card 1 — Setup (compact): Name, DOF, assigned Motor(s), read-only Rotor Sensor(s), optional Output Sensor.
#[allow(clippy::too_many_arguments)]
fn render_joint_setup_card(
    state: &mut JointSetupState,
    cal: &mut CalibrationState,
    pane_w: f32,
    ui: &mut Ui,
    _worker: &WorkerHandles,
    theme: &ThemeMode,
    border: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    accent: egui::Color32,
) {
    let idx = state.selected_joint;
    let total_joints = state.joints.len();
    let enabled_motors = cal.enabled_motor_indices();
    let ext_sensors = cal.external_sensor_indices();
    let claimed_by_others = state.claimed_motors_except(Some(idx));
    let can_promote = state.can_promote_to_2dof(idx, cal);
    let free_motors = state.free_enabled_motors(cal);
    let mut dirty = false;
    let mut remove_current = false;
    let mut add_ext_sensor_now = false;

    ui.set_max_width(pane_w);

    {
        let j = &mut state.joints[idx];

        ui.horizontal(|ui| {
            ui.label(RichText::new("Setup").size(14.0).strong().color(text_main));
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if total_joints > 1 {
                    let del = egui::Button::new(RichText::new("Remove").size(11.5).color(theme.error()))
                        .fill(theme.base_100())
                        .stroke(Stroke::new(1.0, border))
                        .corner_radius(CornerRadius::same(5));
                    if ui.add_sized([66.0, 24.0], del).clicked() {
                        remove_current = true;
                    }
                }
            });
        });
        ui.add_space(8.0);

        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Name").size(12.0).color(text_muted));
            if ui
                .add(egui::TextEdit::singleline(&mut j.name).desired_width((pane_w - 220.0).clamp(110.0, 200.0)))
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
                        .size(11.5)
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
                (format!("Rotor: {}", s.short_chip), s.has_physical_encoder())
            } else {
                ("Rotor: None (Open-Loop)".to_string(), false)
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
            ui.add_sized([48.0, 24.0], egui::Label::new(RichText::new(lbl).size(12.0).color(text_muted)));
            egui::ComboBox::from_id_salt(format!("j_ma_{idx}"))
                .selected_text(motor_label(j.motor_a))
                .width(combo_motor_w.min((pane_w - 76.0).max(120.0)))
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
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                ui.add_sized([48.0, 24.0], egui::Label::new(RichText::new("Axis B").size(12.0).color(text_muted)));
                egui::ComboBox::from_id_salt(format!("j_mb_{idx}"))
                    .selected_text(motor_label(j.motor_b))
                    .width(combo_motor_w.min((pane_w - 76.0).max(120.0)))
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

        // Optional External Joint Output Sensor
        ui.add_space(4.0);
        ui.horizontal_wrapped(|ui| {
            ui.add_sized([48.0, 24.0], egui::Label::new(RichText::new("Output").size(12.0).color(text_muted)));
            let out_sel_txt = match j.output_sensor {
                Some(s) => ext_sensor_label(s),
                None => {
                    if ext_sensors.is_empty() {
                        "None (No external sensors)".to_string()
                    } else {
                        "None (Motor rotor only)".to_string()
                    }
                }
            };
            egui::ComboBox::from_id_salt(format!("j_out_sens_{idx}"))
                .selected_text(out_sel_txt)
                .width((pane_w - 178.0).clamp(120.0, 240.0))
                .show_ui(ui, |ui| {
                    if ui
                        .selectable_value(&mut j.output_sensor, None, "None (Motor rotor only)")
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
    }

    if add_ext_sensor_now {
        let new_s = cal.add_external_sensor(_worker);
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

/// Card 2 — Kinematics, Limits & Calibration (unified):
/// - Transmission / Coupling + Gear Ratio + collapsed `Advanced` matrix/link lengths
/// - Limits: Soft Min/Max (°), Max Vel, Max Cur
/// - Contextual Calibration:
///   - 1-DOF: Auto-Home / Abort / Set Zero (plus Manual Teach coast/limits)
///   - 2-DOF: inline live 16-ray polar workspace plot + Auto Sweep / Freedrive Trace + Review & Save
#[allow(clippy::too_many_arguments)]
fn render_joint_kinematics_card(
    state: &mut JointSetupState,
    cal: &mut CalibrationState,
    motor_positions: &[f32],
    pane_w: f32,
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
    let mut dirty = false;
    let mut start_homing_req: Option<(Vec<usize>, f32, HomingStrategy, f32, f32, f32)> = None;
    let mut abort_homing_req = false;
    let mut homing_write_req = false;
    let mut go_home_req = false;
    let mut toggle_coast_req: Option<bool> = None;

    let homing_running_here = state.homing_in_progress_joint == Some(idx);
    let any_homing_running = state.homing_in_progress_joint.is_some();
    let is_sensorless = JointSetupState::joint_is_sensorless(&state.joints[idx], cal);
    let is_2dof = state.joints[idx].dof == JointDof::TwoDof;

    ui.set_max_width(pane_w);

    {
        let j = &mut state.joints[idx];

        ui.horizontal(|ui| {
            ui.label(
                RichText::new("Kinematics, Limits & Calibration")
                    .size(14.0)
                    .strong()
                    .color(text_main),
            );
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if !is_sensorless {
                    ui.label(
                        RichText::new(j.preset.schema_name())
                            .monospace()
                            .size(11.0)
                            .color(text_muted),
                    );
                }
            });
        });
        ui.add_space(8.0);

        if is_sensorless {
            Frame::new()
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(7))
                .inner_margin(Margin::symmetric(12, 10))
                .show(ui, |ui| {
                    ui.set_min_width((pane_w - 24.0).max(160.0));
                    ui.label(
                        RichText::new("Sensorless / Open-Loop 1-DOF Joint")
                            .size(13.0)
                            .strong()
                            .color(accent),
                    );
                    ui.add_space(2.0);
                    ui.label(
                        RichText::new(
                            "No physical rotor or external joint encoder is active. Configure motion ramps and limits below; position homing is unavailable.",
                        )
                        .size(11.5)
                        .color(text_muted),
                    );
                });

            ui.add_space(10.0);
            egui::Grid::new(format!("j_sensorless_limits_{idx}"))
                .num_columns(2)
                .spacing([14.0, 8.0])
                .show(ui, |ui| {
                    ui.label(RichText::new("Acceleration Ramp").size(12.0).color(text_muted));
                    ui.spacing_mut().slider_width = (pane_w - 195.0).clamp(110.0, 230.0);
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
                    ui.end_row();

                    ui.label(RichText::new("Max Vel").size(12.0).color(text_muted));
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
                    ui.end_row();

                    ui.label(RichText::new("Voltage Limit").size(12.0).color(text_muted));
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
                    ui.end_row();

                    ui.label(RichText::new("Max Cur").size(12.0).color(text_muted));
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
                    ui.end_row();
                });
        } else {
            // 1. Transmission / Coupling Presets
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
            let two_col_cards = pane_w >= 320.0;
            let card_w = if two_col_cards {
                ((pane_w - card_gap - 2.0) / 2.0).floor().max(130.0)
            } else {
                (pane_w - 2.0).max(160.0)
            };
            let card_h = 56.0;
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
                            Pos2::new(rect.left() + 10.0, rect.center().y - 16.0),
                            Vec2::splat(32.0),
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
                            Pos2::new(text_x, rect.top() + 11.0),
                            egui::Align2::LEFT_TOP,
                            preset.label(),
                            egui::FontId::proportional(12.0),
                            if selected { accent } else { text_main },
                        );
                        painter.text(
                            Pos2::new(text_x, rect.top() + 29.0),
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

            ui.add_space(6.0);

            // 2. Gear Ratio (visible for geared/coupled transmissions; collapsed for Direct Drive 1:1)
            let is_direct_drive = j.preset == TransmissionPreset::DirectDrive;
            let current_ratio = j.gear_ratio;
            let collapse_salt = ("joint_gear_ratio_collapsed", j.motor_a, j.name.clone());
            let mut render_gear_ratio = |ui: &mut Ui| {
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
            };
            if !is_direct_drive {
                render_gear_ratio(ui);
            } else {
                egui::CollapsingHeader::new(
                    RichText::new(format!("Gear Ratio ({current_ratio:.1}:1 — not needed for Direct Drive)"))
                        .size(11.5)
                        .color(text_muted),
                )
                .id_salt(collapse_salt)
                .default_open(false)
                .show(ui, |ui| {
                    render_gear_ratio(ui);
                });
            }

            // 3. Collapsed Advanced Matrix & Linkage Lengths
            ui.add_space(4.0);
            let adv_resp = egui::CollapsingHeader::new(
                RichText::new("Advanced (matrix & linkage lengths)")
                    .size(11.5)
                    .color(text_muted),
            )
            .id_salt(format!("j_adv_kin_{idx}"))
            .default_open(state.show_advanced_kinematics)
            .show(ui, |ui| {
                if j.dof == JointDof::TwoDof {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("2x2 Coupling Matrix").size(11.5).strong().color(text_main));
                        ui.add_space(6.0);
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
                            ui.label(RichText::new("T11").monospace().size(11.0).color(text_muted));
                            if ui.add(egui::DragValue::new(&mut j.diff_matrix[0]).speed(0.05)).changed() {
                                dirty = true;
                            }
                            ui.label(RichText::new("T12").monospace().size(11.0).color(text_muted));
                            if ui.add(egui::DragValue::new(&mut j.diff_matrix[1]).speed(0.05)).changed() {
                                dirty = true;
                            }
                            ui.end_row();
                            ui.label(RichText::new("T21").monospace().size(11.0).color(text_muted));
                            if ui.add(egui::DragValue::new(&mut j.diff_matrix[2]).speed(0.05)).changed() {
                                dirty = true;
                            }
                            ui.label(RichText::new("T22").monospace().size(11.0).color(text_muted));
                            if ui.add(egui::DragValue::new(&mut j.diff_matrix[3]).speed(0.05)).changed() {
                                dirty = true;
                            }
                            ui.end_row();
                        });
                    ui.add_space(6.0);
                }

                ui.label(
                    RichText::new("Linkage Lengths [L1 Ground, L2 Crank, L3 Coupler, L4 Rocker]")
                        .size(11.0)
                        .color(text_muted),
                );
                ui.add_space(4.0);
                egui::Grid::new(format!("link_len_{idx}"))
                    .num_columns(4)
                    .spacing([10.0, 6.0])
                    .show(ui, |ui| {
                        for (k, lbl) in ["L1", "L2", "L3", "L4"].iter().enumerate() {
                            ui.label(RichText::new(*lbl).monospace().size(11.0).color(text_muted));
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
            });
            state.show_advanced_kinematics = adv_resp.fully_open();

            ui.add_space(10.0);
            ui.separator();
            ui.add_space(8.0);

            // 4. Limits: Soft Min/Max (°), Max Vel, Max Cur
            ui.label(RichText::new("Limits").size(12.5).strong().color(text_main));
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("Soft Min/Max").size(12.0).color(text_muted));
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
                ui.label(RichText::new("/").size(11.5).color(text_muted));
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

                ui.add_space(10.0);
                ui.label(RichText::new("Max Vel").size(12.0).color(text_muted));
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

                ui.add_space(10.0);
                ui.label(RichText::new("Max Cur").size(12.0).color(text_muted));
                if ui
                    .add(
                        egui::DragValue::new(&mut j.current_limit_a)
                            .range(0.2..=15.0)
                            .speed(0.1)
                            .suffix(" A"),
                    )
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

            ui.add_space(10.0);
            ui.separator();
            ui.add_space(8.0);

            // 5. Contextual Homing / Calibration
            if !is_2dof {
                // 1-DOF: Auto-Home / Abort / Set Zero (+ optional Manual Teach)
                let (cur_joint_rad, _) = j.forward_kinematics(motor_positions);
                let cur_joint_deg = cur_joint_rad.to_degrees();

                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new("Homing").size(12.5).strong().color(text_main));
                    let (badge, col) = if homing_running_here {
                        ("Homing Active...", warning)
                    } else if j.is_homed {
                        ("Homed", success)
                    } else {
                        ("Not homed", text_muted)
                    };
                    ui.label(RichText::new(badge).monospace().size(11.0).strong().color(col));
                    ui.label(
                        RichText::new(format!("· Live {cur_joint_deg:+.1}° · Offset {:+.1}°", j.homing_offset_rad.to_degrees()))
                            .monospace()
                            .size(11.0)
                            .color(text_muted),
                    );
                });
                ui.add_space(6.0);

                ui.horizontal_wrapped(|ui| {
                    let start_btn = egui::Button::new(
                        RichText::new(if homing_running_here { "Auto-Homing..." } else { "Auto-Home" })
                            .size(12.0)
                            .strong()
                            .color(if !any_homing_running { theme.primary_content() } else { text_muted }),
                    )
                    .fill(if !any_homing_running { theme.primary() } else { surface })
                    .stroke(Stroke::new(1.0, if !any_homing_running { theme.primary() } else { border }))
                    .corner_radius(CornerRadius::same(6));
                    if ui
                        .add_enabled_ui(!any_homing_running, |ui| ui.add_sized([112.0, 30.0], start_btn))
                        .inner
                        .clicked()
                    {
                        start_homing_req = Some((
                            vec![j.motor_a],
                            j.gear_ratio,
                            j.homing_strategy,
                            j.homing_current_a,
                            j.homing_speed_rad_s,
                            j.homing_margin_deg,
                        ));
                    }

                    if any_homing_running {
                        let abort_btn = egui::Button::new(
                            RichText::new("Abort").size(12.0).strong().color(theme.error_content()),
                        )
                        .fill(theme.error())
                        .stroke(Stroke::new(1.0, theme.error()))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([76.0, 30.0], abort_btn).clicked() {
                            abort_homing_req = true;
                        }
                    }

                    let zero_btn = egui::Button::new(
                        RichText::new("Set Zero").size(12.0).strong().color(text_main),
                    )
                    .fill(theme.base_100())
                    .stroke(Stroke::new(1.0, border))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([88.0, 30.0], zero_btn).clicked() {
                        j.homing_offset_rad = motor_positions.get(j.motor_a).copied().unwrap_or(0.0);
                        j.is_homed = true;
                        dirty = true;
                        homing_write_req = true;
                    }

                    let coast_lbl = if state.manual_coast_active { "Hold Torque" } else { "Coast" };
                    let coast_btn = egui::Button::new(
                        RichText::new(coast_lbl)
                            .size(11.5)
                            .color(if state.manual_coast_active { warning } else { text_muted }),
                    )
                    .fill(theme.base_100())
                    .stroke(Stroke::new(1.0, if state.manual_coast_active { warning } else { border }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([88.0, 30.0], coast_btn).clicked() {
                        toggle_coast_req = Some(!state.manual_coast_active);
                    }

                    let goto_btn = egui::Button::new(
                        RichText::new("Go 0°").size(11.5).color(accent),
                    )
                    .fill(theme.base_100())
                    .stroke(Stroke::new(1.0, accent))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([62.0, 30.0], goto_btn).clicked() {
                        go_home_req = true;
                    }
                });

                if !state.homing_status.is_empty() {
                    ui.add_space(6.0);
                    ui.label(
                        RichText::new(&state.homing_status)
                            .monospace()
                            .size(11.0)
                            .color(if homing_running_here { warning } else { success }),
                    );
                }
            }
        }
    }

    // Inline 2-DOF Calibration (live 16-ray polar plot + Auto Sweep / Freedrive + Review & Save)
    if !is_sensorless && is_2dof {
        super::calibration::render_auto_calibrate_section(
            cal,
            ui,
            worker,
            surface,
            border,
            text_main,
            text_muted,
            accent,
            success,
            warning,
            theme.error(),
        );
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

    if dirty {
        state.dirty = true;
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

    #[test]
    fn apply_live_joint_config_builds_coupled_2dof_and_uncoupled_1dof() {
        let mut state = JointSetupState::default();
        // Seed 4 phantom defaults and dirty flag before live sync
        state.joints = (0..4).map(JointConfig::default_1dof).collect();
        state.selected_joint = 3;
        state.dirty = true;

        // Torso (0x26): coupling_mask = 0x04 -> pair (1, 2), live name in slot 0
        state.apply_live_joint_config(
            0x26,
            0x04,
            [0, 1, 2, 3],
            [
                "Torso".to_string(),
                String::new(),
                String::new(),
                String::new(),
            ],
            4,
        );
        assert_eq!(state.active_node_id, 0x26);
        assert_eq!(state.joints.len(), 1);
        assert_eq!(state.joints[0].dof, JointDof::TwoDof);
        assert_eq!(state.joints[0].motor_a, 1);
        assert_eq!(state.joints[0].motor_b, 2);
        assert_eq!(state.joints[0].sensor_a, 1);
        assert_eq!(state.joints[0].sensor_b, 2);
        assert_eq!(state.joints[0].name, "Torso");
        assert_eq!(state.selected_joint, 0);
        assert!(!state.dirty);

        // Uncoupled: coupling_mask = 0x00 -> 2 uncoupled 1-DOF joints
        state.dirty = true;
        state.apply_live_joint_config(
            0x20,
            0x00,
            [2, 0, 1, 3],
            [
                "Pan".to_string(),
                String::new(),
                String::new(),
                String::new(),
            ],
            2,
        );
        assert_eq!(state.joints.len(), 2);
        assert_eq!(state.joints[0].dof, JointDof::OneDof);
        assert_eq!(state.joints[0].name, "Pan");
        assert_eq!(state.joints[0].sensor_a, 2);
        assert_eq!(state.joints[1].dof, JointDof::OneDof);
        assert_eq!(state.joints[1].name, "Joint 1");
        assert_eq!(state.joints[1].sensor_a, 0);
        assert!(!state.dirty);

        // Corrupt high bits outside 0x3F are sanitized to 0
        state.apply_live_joint_config(
            0x21,
            0xC4,
            [0, 1, 2, 3],
            [String::new(), String::new(), String::new(), String::new()],
            2,
        );
        assert_eq!(state.joints.len(), 2);
        assert!(state.joints.iter().all(|j| j.dof == JointDof::OneDof));
    }
}
