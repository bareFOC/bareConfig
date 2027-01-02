//! Stage 3: Board Setup — Motors & Hardware (with Motor-Bound Rotor Sensors & FOC Diagnostics)
//! plus a dedicated stacked External & Joint Sensors section directly below.
//!
//! 100% dynamically hydrated from any `BarefocBoardConfig` (1, 2, 3, or 4+ motors & sensors):
//! - Section 1: `Motors & Hardware`
//!   - Dynamic 1..N motor rail
//!   - Left pane: Per-motor Driver Enable/Disable toggle, specs, Open-Loop Test Spin & Auto-Alignment
//!   - Right pane: Switchable `M{slot} Rotor Sensor` (exclusively this motor's commutation sensor,
//!     configured ONLY here in Board Setup) and `M{slot} FOC Diagnostics` (Vector Scope + SVPWM)
//! - Section 2 (stacked directly below): `External & Joint Sensors`
//!   - All non-motor sensors (joint output encoders, auxiliary bus sensors, user-added external sensors)
//!   - Live dials, `MOVING` highlight, `Scan Buses`, `+ Add External Sensor`, CFG Locked vs runtime IC/addr
//! - Pinned bottom bar: Save to Board & Profile (flash NVM + runtime INI) & Continue to Joints & Drive

use std::f32::consts::{PI, TAU};

use egui::{Align, CornerRadius, Frame, Layout, Margin, Pos2, Rect, RichText, Stroke, Ui, UiBuilder, Vec2};

use bareconfig_core::bsp::schema::BarefocBoardConfig;
use bareconfig_core::bsp::{
    motor_type_short_name, DriverResourcePool, MotorHardwareAllocation, MAX_LOGICAL_MOTORS,
};
use bareconfig_core::engine::registers::{self, MotorType, SensorType};
use bareconfig_core::engine::worker::{DiscoveredSensorInfo, TelemetryData, WorkerCommand, WorkerHandles};
use crate::icons;
use crate::studio::col3_vector_scope::{self, VectorScopeState};
use crate::theme::ThemeMode;
use crate::ui_kit;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalibrationAction {
    None,
    ContinueToDrive,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BoardSetupRightTab {
    #[default]
    RotorSensor,
    MotorDiagnostics,
}

/// Strict architectural separation between motor-bound rotor commutation sensors
/// (owned under their respective motor in `Motors & Hardware`) and external / joint sensors
/// (owned in the stacked `External & Joint Sensors` section below).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorRole {
    MotorBound { motor_slot: usize },
    ExternalJoint,
}

/// Canonical runtime-selectable firmware sensor ICs.
pub const RUNTIME_SENSOR_CHOICES: &[(SensorType, &str, &str)] = &[
    (SensorType::Mt6701, "MT6701", "SPI/SSI"),
    (SensorType::As5600, "AS5600", "I2C"),
    (SensorType::Tmag5273, "TMAG5273", "I2C"),
    (SensorType::As5048b, "AS5048B", "I2C"),
    (SensorType::As5047p, "AS5047P", "SPI"),
    (SensorType::As5048a, "AS5048A", "SPI"),
    (SensorType::Ma730, "MA730", "SPI"),
    (SensorType::GenericSsi, "Generic SSI", "SSI"),
    (SensorType::Qei, "QEI Quadrature", "ABZ"),
    (SensorType::Hall, "Hall Sensors", "UVW"),
    (SensorType::SensorlessBemf, "Sensorless BEMF", "ADC"),
    (SensorType::SensorlessOrtega, "Sensorless Ortega", "FOC"),
    (SensorType::SensorlessHfi, "Sensorless HFI", "FOC"),
    (SensorType::None, "None / Open-Loop", "—"),
];

/// External / joint output sensor choices (physical encoders only).
pub const EXTERNAL_SENSOR_CHOICES: &[(SensorType, &str, &str)] = &[
    (SensorType::As5600, "AS5600", "I2C"),
    (SensorType::Mt6701, "MT6701", "SPI/SSI"),
    (SensorType::Tmag5273, "TMAG5273", "I2C"),
    (SensorType::As5048b, "AS5048B", "I2C"),
    (SensorType::As5047p, "AS5047P", "SPI"),
    (SensorType::As5048a, "AS5048A", "SPI"),
    (SensorType::Ma730, "MA730", "SPI"),
    (SensorType::GenericSsi, "Generic SSI", "SSI"),
    (SensorType::Qei, "QEI Quadrature", "ABZ"),
    (SensorType::Hall, "Hall Sensors", "UVW"),
    (SensorType::None, "None / Disabled", "—"),
];

/// Returns `true` if the sensor type provides physical shaft/joint angle feedback
/// (as opposed to `None` or sensorless observers).
pub fn is_physical_encoder_type(sensor_type_id: u8) -> bool {
    match SensorType::try_from(sensor_type_id).unwrap_or(SensorType::None) {
        SensorType::None
        | SensorType::SensorlessBemf
        | SensorType::SensorlessOrtega
        | SensorType::SensorlessHfi => false,
        _ => true,
    }
}

pub fn sensor_type_from_cfg_str(raw: &str) -> SensorType {
    let norm = raw.trim().to_ascii_lowercase();
    if let Some(exact) = SensorType::from_str_name(&norm) {
        return exact;
    }
    if norm.contains("mt6701") {
        SensorType::Mt6701
    } else if norm.contains("as5600") {
        SensorType::As5600
    } else if norm.contains("tmag5273") || norm.contains("tmag") {
        SensorType::Tmag5273
    } else if norm.contains("as5048b") {
        SensorType::As5048b
    } else if norm.contains("as5047") {
        SensorType::As5047p
    } else if norm.contains("as5048a") {
        SensorType::As5048a
    } else if norm.contains("ma730") {
        SensorType::Ma730
    } else if norm.contains("ssi") {
        SensorType::GenericSsi
    } else if norm.contains("qei") || norm.contains("quad") {
        SensorType::Qei
    } else if norm.contains("hall") {
        SensorType::Hall
    } else if norm.contains("bemf") {
        SensorType::SensorlessBemf
    } else if norm.contains("ortega") {
        SensorType::SensorlessOrtega
    } else if norm.contains("hfi") {
        SensorType::SensorlessHfi
    } else {
        SensorType::None
    }
}

pub fn sensor_display_name(ty: SensorType) -> &'static str {
    RUNTIME_SENSOR_CHOICES
        .iter()
        .find(|(t, _, _)| *t == ty)
        .map(|(_, name, _)| *name)
        .unwrap_or("Unknown")
}

/// Infers a motor slot binding from a `.cfg` sensor key name if `sc.motor` is omitted.
fn infer_motor_slot_from_sensor_key(key: &str, motor_count: usize) -> Option<usize> {
    if motor_count == 0 {
        return None;
    }
    let low = key.trim().to_ascii_lowercase();
    if low == "motor" || low == "rotor" || low == "m0" || low == "motor0" || low == "motor_0" {
        return Some(0);
    }
    for prefix in ["motor_", "motor", "rotor_", "rotor", "m"] {
        if let Some(rest) = low.strip_prefix(prefix) {
            if !rest.is_empty() && rest.chars().all(|c| c.is_ascii_digit()) {
                if let Ok(idx) = rest.parse::<usize>() {
                    if idx < motor_count {
                        return Some(idx);
                    }
                }
            }
        }
    }
    None
}

#[derive(Debug, Clone)]
pub struct MotorSlotConfig {
    pub slot: usize,
    pub name: String,
    pub driver_ic: String,
    pub motor_type: MotorType,
    pub capable_motor_mask: u16,
    pub runtime_configurable: bool,
    pub half_bridge_count: u8,
    pub has_per_phase_shunts: bool,
    pub allocation: Option<MotorHardwareAllocation>,
    pub enabled: bool,
    pub cfg_defined: bool,
    pub pole_pairs: u16,
    pub phase_resistance: f32,
    pub phase_inductance_mh: f32,
    pub kv_rating: f32,
    pub voltage_align: f32,
    pub pwm_frequency_hz: u32,
    // DC / Stepper type-specific parameters
    pub polarity_inverted: bool,
    /// Per-motor disable mode (`0` = Coast / Hi-Z, `1` = Brake / slow-decay short-brake).
    pub disable_mode: u8,
    pub dc_test_voltage: f32,
    pub full_steps_per_rev: u16,
    pub stepper_run_current_a: f32,
    pub stepper_jog_steps: i32,
    pub assigned_sensor_slot: Option<usize>,
    pub assigned_sensor_label: String,
    pub align_in_progress: bool,
    pub align_complete: bool,
    pub zero_angle_rad: f32,
    pub direction: i8,
    pub validated_pole_pairs: u8,
    pub align_message: String,
    // Live telemetry snapshot for per-motor diagnostics
    pub live_pos_rad: f32,
    pub live_vel_rad_s: f32,
    pub live_iq: f32,
    pub live_id: f32,
}

impl MotorSlotConfig {
    pub fn default_for(slot: usize) -> Self {
        Self {
            slot,
            name: format!("Motor {}", slot + 1),
            driver_ic: "drv8311".to_string(),
            motor_type: MotorType::Bldc,
            capable_motor_mask: MotorType::Bldc.bit(),
            runtime_configurable: false,
            half_bridge_count: 3,
            has_per_phase_shunts: true,
            allocation: Some(MotorHardwareAllocation {
                stage_idx: 0,
                hb_start: 0,
                hb_count: 3,
                port_label: format!("Port {}", slot + 1),
                motor_type: MotorType::Bldc,
            }),
            enabled: true,
            cfg_defined: true,
            pole_pairs: 7,
            phase_resistance: 0.42,
            phase_inductance_mh: 0.18,
            kv_rating: 320.0,
            voltage_align: 1.5,
            pwm_frequency_hz: 24_000,
            polarity_inverted: false,
            disable_mode: 0,
            dc_test_voltage: 2.5,
            full_steps_per_rev: 200,
            stepper_run_current_a: 1.2,
            stepper_jog_steps: 50,
            assigned_sensor_slot: Some(slot),
            assigned_sensor_label: format!("S{slot}"),
            align_in_progress: false,
            align_complete: false,
            zero_angle_rad: 0.0,
            direction: 1,
            validated_pole_pairs: 7,
            align_message: "Not yet aligned".to_string(),
            live_pos_rad: 0.0,
            live_vel_rad_s: 0.0,
            live_iq: 0.0,
            live_id: 0.0,
        }
    }

    /// Clean user-facing wiring port label (e.g. `"Port A"`, `"Port B"`, `"Port 1"`).
    pub fn port_label(&self) -> String {
        self.allocation
            .as_ref()
            .map(|a| a.port_label.clone())
            .unwrap_or_else(|| format!("Port {}", self.slot + 1))
    }

    /// Applies an automatic `MotorHardwareAllocation` from the board's `DriverResourcePool`.
    pub fn apply_allocation(&mut self, alloc: MotorHardwareAllocation, pool: &DriverResourcePool) {
        self.motor_type = alloc.motor_type;
        if let Some(stage) = pool.stage_for(&alloc) {
            self.driver_ic = stage.driver_ic.clone();
            self.capable_motor_mask = stage.capable_motor_mask;
            self.runtime_configurable = stage.runtime_configurable;
            self.half_bridge_count = stage.total_half_bridges;
            self.has_per_phase_shunts = stage.has_per_phase_shunts;
            self.pwm_frequency_hz = stage.pwm_frequency_hz;
        }
        self.allocation = Some(alloc);
    }

    pub fn short_spec_summary(&self) -> String {
        match self.motor_type {
            MotorType::Bldc => format!("BLDC · {} PP", self.pole_pairs),
            MotorType::Dc => "DC".to_string(),
            MotorType::Stepper => format!("Stepper · {} stp/rev", self.full_steps_per_rev),
            MotorType::None => "Unassigned".to_string(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct LiveSensorChannel {
    pub slot: usize,
    pub name: String,
    pub label: String,
    pub short_chip: String,
    pub bus_tag: String,
    pub role: SensorRole,
    pub sensor_type_id: u8,
    pub bus_addr_or_cs: u8,
    pub cfg_locked: bool,
    pub user_added: bool,
    pub angle_rad: f32,
    pub prev_angle_rad: f32,
    pub activity_delta_rad: f32,
    pub mag_field_mt: f32,
    /// Optional 3-axis magnetic flux vector (`[Bx, By, Bz]` in mT) for 3D Hall sensors.
    pub mag_xyz_mt: Option<[f32; 3]>,
    pub mag_miss_count: u8,
    /// TMAG5273 CORDIC angle plane (`0=XY`, `1=YZ`, `2=XZ`).
    pub angle_plane: u8,
    /// TMAG5273 packed magnetic range (`bit 0` = `Z_RANGE`, `bit 1` = `X_Y_RANGE`; `0`=Low, `1`=High; default `0x03`).
    pub mag_range: u8,
    pub bus_detected: bool,
    /// 2-bit scan health flag (`SCAN_FLAG_LIVE`, `SCAN_FLAG_ZERO_FIELD`, `SCAN_FLAG_UNRESPONSIVE`).
    pub scan_health_flags: u8,
    pub crc_errors: u16,
    pub present: bool,
}

/// High-level sensor health classification displayed on Studio sensor cards.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorHealthStatus {
    /// Responding normally with non-zero field/angle readings.
    Live,
    /// Detected and responding, but reporting `0.0 mT` / zero-field or a CRC/fault flag.
    ZeroFieldFault,
    /// Failed consecutive reads (NACK / bus error) or missing on the latest scan.
    Unresponsive,
}

impl LiveSensorChannel {
    /// Returns the classified [`SensorHealthStatus`] for UI badges and tooltips.
    pub fn health_status(&self) -> SensorHealthStatus {
        if !self.bus_detected || self.scan_health_flags == registers::SCAN_FLAG_UNRESPONSIVE {
            SensorHealthStatus::Unresponsive
        } else if self.scan_health_flags == registers::SCAN_FLAG_ZERO_FIELD
            || self.crc_errors > 0
            || (self.is_3d_hall() && self.mag_xyz_mt.is_some() && self.mag_field_mt <= 0.05)
        {
            SensorHealthStatus::ZeroFieldFault
        } else {
            SensorHealthStatus::Live
        }
    }

    /// Returns `true` when this channel is a 3-axis Hall sensor (e.g. TMAG5273 / TLV493D).
    pub fn is_3d_hall(&self) -> bool {
        let lower = self.short_chip.to_ascii_lowercase();
        lower.contains("tmag") || lower.contains("tlv493") || lower.contains("3d")
    }
    /// Return chip name including TI TMAG5273 A/B/C/D variant inferred from its 7-bit I2C address.
    pub fn display_chip(&self) -> String {
        if self.short_chip.to_ascii_lowercase().contains("tmag") {
            match self.bus_addr_or_cs {
                0x35 => "TMAG5273A".to_string(),
                0x22 => "TMAG5273B".to_string(),
                0x78 => "TMAG5273C".to_string(),
                0x44 => "TMAG5273D".to_string(),
                _ => self.short_chip.clone(),
            }
        } else {
            self.short_chip.clone()
        }
    }
    pub fn default_for(slot: usize) -> Self {
        let (name, ty, bus, addr, mag, locked, role) = match slot {
            0 => (
                "motor",
                SensorType::Mt6701,
                "SPI CS0",
                0x00u8,
                44.2f32,
                true,
                SensorRole::MotorBound { motor_slot: 0 },
            ),
            1 => (
                "ext0",
                SensorType::As5600,
                "I2C 0x36",
                0x36u8,
                41.8f32,
                false,
                SensorRole::ExternalJoint,
            ),
            2 => (
                "ext1",
                SensorType::Tmag5273,
                "I2C 0x35",
                0x35u8,
                39.5f32,
                false,
                SensorRole::ExternalJoint,
            ),
            _ => (
                "ext_out",
                SensorType::Mt6701,
                "SPI CS1",
                slot as u8,
                43.0f32,
                false,
                SensorRole::ExternalJoint,
            ),
        };
        let chip = sensor_display_name(ty);
        Self {
            slot,
            name: name.to_string(),
            label: format!("{chip} ({bus})"),
            short_chip: chip.to_string(),
            bus_tag: bus.to_string(),
            role,
            sensor_type_id: ty as u8,
            bus_addr_or_cs: addr,
            cfg_locked: locked,
            user_added: false,
            angle_rad: 0.0,
            prev_angle_rad: 0.0,
            activity_delta_rad: 0.0,
            mag_field_mt: mag,
            mag_xyz_mt: None,
            mag_miss_count: 0,
            angle_plane: 0,
            mag_range: 0x03,
            bus_detected: true,
            scan_health_flags: registers::SCAN_FLAG_LIVE,
            crc_errors: 0,
            present: true,
        }
    }

    /// Creates an editable, non-locked rotor sensor port for a motor slot that did not declare
    /// a fixed motor sensor in `.cfg`. Defaults to `None / Open-Loop` so sensorless workflows
    /// work out of the box and users can select an IC (AS5600, MT6701, etc.) at runtime.
    pub fn new_motor_slot(slot: usize, motor_slot: usize) -> Self {
        let ty = SensorType::None;
        let chip = sensor_display_name(ty);
        Self {
            slot,
            name: format!("m{motor_slot}_sensor"),
            label: format!("{chip} (Unconfigured)"),
            short_chip: chip.to_string(),
            bus_tag: "Runtime".to_string(),
            role: SensorRole::MotorBound { motor_slot },
            sensor_type_id: ty as u8,
            bus_addr_or_cs: 0x36,
            cfg_locked: false,
            user_added: false,
            angle_rad: 0.0,
            prev_angle_rad: 0.0,
            activity_delta_rad: 0.0,
            mag_field_mt: 0.0,
            mag_xyz_mt: None,
            mag_miss_count: 0,
            angle_plane: 0,
            mag_range: 0x03,
            bus_detected: true,
            scan_health_flags: registers::SCAN_FLAG_LIVE,
            crc_errors: 0,
            present: false,
        }
    }

    pub fn new_external(slot: usize) -> Self {
        let ty = SensorType::As5600;
        let addr = 0x36u8;
        let chip = sensor_display_name(ty);
        Self {
            slot,
            name: format!("ext{slot}"),
            label: format!("{chip} (0x{addr:02X})"),
            short_chip: chip.to_string(),
            bus_tag: format!("Ext 0x{addr:02X}"),
            role: SensorRole::ExternalJoint,
            sensor_type_id: ty as u8,
            bus_addr_or_cs: addr,
            cfg_locked: false,
            user_added: true,
            angle_rad: 0.0,
            prev_angle_rad: 0.0,
            activity_delta_rad: 0.0,
            mag_field_mt: 40.0,
            mag_xyz_mt: None,
            mag_miss_count: 0,
            angle_plane: 0,
            mag_range: 0x03,
            bus_detected: true,
            scan_health_flags: registers::SCAN_FLAG_LIVE,
            crc_errors: 0,
            present: true,
        }
    }

    pub fn refresh_labels(&mut self) {
        let ty = SensorType::try_from(self.sensor_type_id).unwrap_or(SensorType::None);
        self.short_chip = sensor_display_name(ty).to_string();
        let phys = is_physical_encoder_type(self.sensor_type_id);
        self.present = phys;
        if !self.cfg_locked {
            if !phys {
                self.bus_tag = match ty {
                    SensorType::None => "Open-Loop".to_string(),
                    _ => "Sensorless".to_string(),
                };
            } else {
                self.bus_tag = format!("0x{:02X}", self.bus_addr_or_cs);
            }
        }
        self.label = format!("{} ({})", self.short_chip, self.bus_tag);
    }

    pub fn is_moving(&self) -> bool {
        self.present && self.activity_delta_rad > 0.035
    }

    pub fn has_physical_encoder(&self) -> bool {
        is_physical_encoder_type(self.sensor_type_id)
    }
}

pub struct CalibrationState {
    pub active_node_id: u8,
    pub selected_motor_slot: usize,
    pub right_tab: BoardSetupRightTab,
    pub driver_pool: DriverResourcePool,
    pub default_pole_pairs: u16,
    pub motors: Vec<MotorSlotConfig>,
    pub sensors: Vec<LiveSensorChannel>,
    /// Live I2C sensor addresses reported by the board's last `CMD_SCAN_SENSORS`.
    pub scanned_bus_addrs: Vec<u8>,
    pub show_advanced_driver: bool,
    pub show_hardware_mapping: bool,
    pub show_sensor_bus_tuning: bool,

    // Sensor bus tuning registers (0x54..0x5A)
    pub sensor_bus_freq_hz: u32,
    pub sensor_range: u8,
    pub sensor_averaging: u8,
    pub sensor_crc_enable: bool,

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

    // Live bus & phase telemetry for integrated diagnostics
    pub last_bus_voltage: f32,
    pub last_bus_current: f32,
    pub last_temp_mosfet: f32,
    pub last_phase_u: f32,
    pub last_phase_v: f32,
    pub last_phase_w: f32,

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

    // 1-Click Auto-Calibrate wizard state
    pub auto_calib_running: bool,
    pub auto_calib_scan_sensors: bool,
    pub auto_calib_tmag_ellipse: bool,
    pub auto_calib_is_2dof: bool,
    pub auto_calib_use_adrc: bool,
    pub auto_calib_commit_flash: bool,
    pub auto_calib_progress: f32,
    pub auto_calib_stage_label: String,
    pub auto_calib_status: String,
    pub auto_calib_last_report: Option<bareconfig_core::engine::auto_calib::AutoCalibReport>,

    // 2-DOF Autonomous Workspace Calibration state (MultiBus BoundaryLut2D<16>)
    pub calib_2d_probe_limit_a: f32,
    pub calib_2d_sweep_vel_rad_s: f32,
    pub calib_2d_stall_thresh: f32,
    pub calib_2d_margin_deg: f32,
    pub calib_2d_freedrive_mode: bool,
    pub calib_2d_running: bool,
    pub calib_2d_state: u8,
    pub calib_2d_progress: f32,
    pub calib_2d_rays_done: u8,
    pub calib_2d_live_alpha_rad: f32,
    pub calib_2d_live_beta_rad: f32,
    pub calib_2d_trail_deg: Vec<[f64; 2]>,
    pub calib_2d_center_rad: [f32; 2],
    pub calib_2d_radii_rad: [f32; 16],
    pub calib_2d_boundary_enabled: bool,
    pub calib_2d_has_result: bool,
    pub calib_2d_status: String,

    // Host-side f64 kinematic model fitting state
    pub kin_temp_sensor_enabled: bool,
    pub kin_samples: Vec<(f64, f64)>,
    pub kin_fit_report: Option<bareconfig_core::engine::kinematics_fit::KinematicFitReport>,
    pub kin_selected_candidate: usize,
    pub kin_fit_status: String,

    // 1D Sensor Linearization LUT state (MultiBus 0x03C0..=0x03CF)
    pub lut_enabled: bool,
    pub lut_wrap_2pi: bool,
    pub lut_len: u8,
    pub lut_index: u8,
    pub lut_raw_deg: f32,
    pub lut_mech_deg: f32,
    pub lut_live_raw_rad: f32,
    pub lut_live_lin_rad: f32,
    pub lut_knots_deg: [(f32, f32); 16],
    pub lut_knot_valid: [bool; 16],
    pub lut_pending_read_idx: Option<u8>,
    pub lut_reading_all: bool,
    pub lut_status: String,
    pub host_calib_probe_v: f32,
    pub host_calib_motor_b: u8,
    pub host_calib_sensor_slot: u8,
    pub host_calib_lut_min_deg: f32,
    pub host_calib_lut_max_deg: f32,
    pub host_calib_lut_knots: u8,
    pub host_calib_busy: bool,
    pub host_calib_pending_1dof: bool,
    pub host_calib_pending_1dof_lut: bool,
    pub host_calib_pending_2dof: bool,
    pub host_calib_status: String,
    pub host_calib_result_rx: Option<std::sync::mpsc::Receiver<String>>,
}

impl Default for CalibrationState {
    fn default() -> Self {
        let mut s = Self {
            active_node_id: 1,
            selected_motor_slot: 0,
            right_tab: BoardSetupRightTab::RotorSensor,
            driver_pool: DriverResourcePool::default_single_bldc(),
            default_pole_pairs: 7,
            motors: vec![MotorSlotConfig::default_for(0)],
            sensors: vec![LiveSensorChannel::default_for(0)],
            scanned_bus_addrs: Vec::new(),
            show_advanced_driver: false,
            show_hardware_mapping: false,
            show_sensor_bus_tuning: false,
            sensor_bus_freq_hz: 1_000_000,
            sensor_range: 0,
            sensor_averaging: 1,
            sensor_crc_enable: true,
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
            scan_status: "Live telemetry streaming · hold CCW/CW to verify rotor & external sensors".to_string(),
            last_bus_voltage: 12.0,
            last_bus_current: 0.0,
            last_temp_mosfet: 34.0,
            last_phase_u: 0.0,
            last_phase_v: 0.0,
            last_phase_w: 0.0,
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
            auto_calib_running: false,
            auto_calib_scan_sensors: true,
            auto_calib_tmag_ellipse: false,
            auto_calib_is_2dof: false,
            auto_calib_use_adrc: false,
            auto_calib_commit_flash: true,
            auto_calib_progress: 0.0,
            auto_calib_stage_label: "Idle".to_string(),
            auto_calib_status: "Ready to run 6-stage auto-calibration".to_string(),
            auto_calib_last_report: None,
            calib_2d_probe_limit_a: 0.4,
            calib_2d_sweep_vel_rad_s: 1.5,
            calib_2d_stall_thresh: 0.05,
            calib_2d_margin_deg: 5.0,
            calib_2d_freedrive_mode: false,
            calib_2d_running: false,
            calib_2d_state: 0,
            calib_2d_progress: 0.0,
            calib_2d_rays_done: 0,
            calib_2d_live_alpha_rad: 0.0,
            calib_2d_live_beta_rad: 0.0,
            calib_2d_trail_deg: Vec::new(),
            calib_2d_center_rad: [0.0, 0.0],
            calib_2d_radii_rad: [0.0; 16],
            calib_2d_boundary_enabled: false,
            calib_2d_has_result: false,
            calib_2d_status: "Configure safety limits and start sweep, or read existing boundary.".to_string(),
            kin_temp_sensor_enabled: false,
            kin_samples: Vec::new(),
            kin_fit_report: None,
            kin_selected_candidate: 0,
            kin_fit_status: "Collect samples or run preview sweep to fit kinematic model".to_string(),
            lut_enabled: false,
            lut_wrap_2pi: true,
            lut_len: 0,
            lut_index: 0,
            lut_raw_deg: 0.0,
            lut_mech_deg: 0.0,
            lut_live_raw_rad: 0.0,
            lut_live_lin_rad: 0.0,
            lut_knots_deg: [(0.0, 0.0); 16],
            lut_knot_valid: [false; 16],
            lut_pending_read_idx: None,
            lut_reading_all: false,
            lut_status: "Click Read LUT to load knots from the active motor slot.".to_string(),
            host_calib_probe_v: 7.0,
            host_calib_motor_b: 2,
            host_calib_sensor_slot: 0,
            host_calib_lut_min_deg: -60.0,
            host_calib_lut_max_deg: 60.0,
            host_calib_lut_knots: 9,
            host_calib_busy: false,
            host_calib_pending_1dof: false,
            host_calib_pending_1dof_lut: false,
            host_calib_pending_2dof: false,
            host_calib_status: "Ready — pure voltage + angle sensor sweep (no current limit)."
                .to_string(),
            host_calib_result_rx: None,
        };
        s.refresh_motor_sensor_labels();
        s
    }
}

impl CalibrationState {
    /// Dynamically hydrates motor drivers & classifies sensor ports from any `BarefocBoardConfig`:
    /// - Sensors defined for a specific motor (`sc.motor == Some(slot)` or canonical motor key)
    ///   become `SensorRole::MotorBound { motor_slot }` under that motor in `Motors & Hardware`.
    /// - All other sensors (joint output encoders, auxiliary external ports) become
    ///   `SensorRole::ExternalJoint` in the stacked `External & Joint Sensors` section below.
    /// - Any motor slot without a `.cfg` motor sensor gets an editable `None / Open-Loop` rotor slot.
    pub fn sync_from_board_config(&mut self, cfg: &BarefocBoardConfig) {
        self.assign_board_name = cfg.board.name.clone();
        self.selected_motor_slot = 0;
        self.assign_motor_slot = 0;
        self.active_open_loop_motor = None;
        self.active_open_loop_dir = 0;

        // 1. Hydrate the board's underlying DriverResourcePool and pre-populate
        // logical motors automatically from its stages (fully editable by the user).
        let pool = DriverResourcePool::from_board_config(cfg);
        let default_pp = (cfg.defaults.pole_pairs.max(1)) as u16;
        self.default_pole_pairs = default_pp;
        self.show_hardware_mapping = false;

        let mut motors: Vec<MotorSlotConfig> = Vec::new();
        let mut allocs: Vec<MotorHardwareAllocation> = Vec::new();
        for stage in &pool.stages {
            if motors.len() >= MAX_LOGICAL_MOTORS {
                break;
            }
            let preferred = stage.preferred_motor_type;
            if let Some(alloc) = pool.allocate_best_fit(preferred, &allocs) {
                let slot = motors.len();
                let mut m = MotorSlotConfig::default_for(slot);
                m.name = stage.cfg_name.clone();
                m.apply_allocation(alloc.clone(), &pool);
                m.enabled = true;
                m.cfg_defined = true;
                m.pole_pairs = default_pp;
                m.assigned_sensor_slot = None;
                allocs.push(alloc);
                motors.push(m);
            }
        }
        self.driver_pool = pool;

        // 2. Hydrate `.cfg` Sensors and classify into `MotorBound` vs `ExternalJoint`
        let mut sensors: Vec<LiveSensorChannel> = Vec::new();
        let mut ordered_keys: Vec<&String> = cfg.sensor.keys().collect();
        ordered_keys.sort_by_key(|k| {
            let low = k.to_ascii_lowercase();
            let explicit_motor = cfg.sensor.get(*k).and_then(|sc| sc.motor);
            if let Some(m) = explicit_motor {
                (0u8, m as usize, low)
            } else if let Some(m) = infer_motor_slot_from_sensor_key(&low, motors.len()) {
                (1u8, m, low)
            } else {
                (2u8, 999, low)
            }
        });

        let mut motor_bound_taken = vec![false; motors.len()];

        for key in ordered_keys {
            if let Some(sc) = cfg.sensor.get(key) {
                let slot = sensors.len();
                let raw_ty = sc
                    .sensor_type
                    .as_deref()
                    .or(sc.default.as_deref())
                    .unwrap_or("none");
                let ty = sensor_type_from_cfg_str(raw_ty);
                let cfg_locked = sc.sensor_type.is_some() && sc.supported.is_empty();
                let addr = sc.address.unwrap_or(slot as u8);
                let bus_tag = match (&sc.bus, sc.address, &sc.cs_pin) {
                    (Some(b), Some(a), _) => format!("{b} 0x{a:02X}"),
                    (Some(b), None, Some(cs)) => format!("{b} {}", cs.as_pin_name()),
                    (Some(b), None, None) => b.clone(),
                    (None, Some(a), _) => format!("0x{a:02X}"),
                    (None, None, Some(cs)) => format!("CS {}", cs.as_pin_name()),
                    _ => "Onboard".to_string(),
                };

                // Determine MotorBound vs ExternalJoint role
                let role = if let Some(m) = sc.motor {
                    let m_idx = m as usize;
                    if m_idx < motors.len() && !motor_bound_taken[m_idx] {
                        motor_bound_taken[m_idx] = true;
                        SensorRole::MotorBound { motor_slot: m_idx }
                    } else {
                        SensorRole::ExternalJoint
                    }
                } else if let Some(m_idx) = infer_motor_slot_from_sensor_key(key, motors.len()) {
                    if !motor_bound_taken[m_idx] {
                        motor_bound_taken[m_idx] = true;
                        SensorRole::MotorBound { motor_slot: m_idx }
                    } else {
                        SensorRole::ExternalJoint
                    }
                } else {
                    SensorRole::ExternalJoint
                };

                let chip = sensor_display_name(ty).to_string();
                let phys = is_physical_encoder_type(ty as u8);
                if slot < 4 {
                    if !sc.supported.is_empty() {
                        let mut bits = 0u16;
                        for name in &sc.supported {
                            bits |= sensor_type_from_cfg_str(name).bit();
                        }
                        bits |= ty.bit();
                        self.slot_supported_masks[slot] =
                            registers::encode_slot_supported_mask(bits, !cfg_locked);
                    } else if cfg_locked {
                        self.slot_supported_masks[slot] =
                            registers::encode_slot_supported_mask(ty.bit(), false);
                    } else {
                        self.slot_supported_masks[slot] = 0x7FFF;
                    }
                }
                sensors.push(LiveSensorChannel {
                    slot,
                    name: key.clone(),
                    label: format!("{chip} ({bus_tag})"),
                    short_chip: chip,
                    bus_tag,
                    role,
                    sensor_type_id: ty as u8,
                    bus_addr_or_cs: addr,
                    cfg_locked,
                    user_added: false,
                    angle_rad: 0.0,
                    prev_angle_rad: 0.0,
                    activity_delta_rad: 0.0,
                    mag_field_mt: if phys {
                        43.0 - (slot as f32 * 1.2).rem_euclid(6.0)
                    } else {
                        0.0
                    },
                    mag_xyz_mt: None,
                    mag_miss_count: 0,
                    angle_plane: 0,
                    mag_range: 0x03,
                    bus_detected: true,
                    scan_health_flags: registers::SCAN_FLAG_LIVE,
                    crc_errors: 0,
                    present: phys,
                });

                if let SensorRole::MotorBound { motor_slot } = role {
                    motors[motor_slot].assigned_sensor_slot = Some(slot);
                }
            }
        }

        // 3. Ensure every motor slot has an editable MotorBound rotor sensor entry
        // (defaults to None / Open-Loop when not defined in `.cfg`).
        for m_idx in 0..motors.len() {
            if motors[m_idx].assigned_sensor_slot.is_none() {
                let s_slot = sensors.len();
                if s_slot < 4 {
                    self.slot_supported_masks[s_slot] = 0x7FFF;
                }
                sensors.push(LiveSensorChannel::new_motor_slot(s_slot, m_idx));
                motors[m_idx].assigned_sensor_slot = Some(s_slot);
            }
        }

        self.sensors = sensors;
        self.motors = motors;
        self.refresh_motor_sensor_labels();
        let ext_count = self.external_sensor_indices().len();
        self.scan_status = format!(
            "{} motor(s) · {} external/joint sensor(s) loaded from {}",
            self.motors.len(),
            ext_count,
            cfg.board.name
        );
        self.dirty = false;
    }

    pub fn motor_sensor_index(&self, motor_slot: usize) -> Option<usize> {
        if let Some(idx) = self.motors.get(motor_slot).and_then(|m| m.assigned_sensor_slot) {
            if idx < self.sensors.len() {
                return Some(idx);
            }
        }
        self.sensors
            .iter()
            .position(|s| s.role == SensorRole::MotorBound { motor_slot })
    }

    pub fn motor_sensor(&self, motor_slot: usize) -> Option<&LiveSensorChannel> {
        self.motor_sensor_index(motor_slot)
            .and_then(|idx| self.sensors.get(idx))
    }

    pub fn motor_has_physical_encoder(&self, motor_slot: usize) -> bool {
        self.motor_sensor(motor_slot)
            .map(|s| s.has_physical_encoder())
            .unwrap_or(false)
    }

    /// Returns indices of all sensors belonging to the stacked `External & Joint Sensors` section.
    pub fn external_sensor_indices(&self) -> Vec<usize> {
        self.sensors
            .iter()
            .enumerate()
            .filter(|(_, s)| s.role == SensorRole::ExternalJoint)
            .map(|(i, _)| i)
            .collect()
    }

    pub fn refresh_motor_sensor_labels(&mut self) {
        for (m_slot, m) in self.motors.iter_mut().enumerate() {
            let bound_idx = m.assigned_sensor_slot.filter(|&i| i < self.sensors.len()).or_else(|| {
                self.sensors
                    .iter()
                    .position(|s| s.role == SensorRole::MotorBound { motor_slot: m_slot })
            });
            m.assigned_sensor_slot = bound_idx;
            if let Some(s_idx) = bound_idx {
                let s = &self.sensors[s_idx];
                m.assigned_sensor_label = if s.has_physical_encoder() {
                    format!("S{s_idx} · {}", s.label)
                } else {
                    s.short_chip.clone()
                };
            } else {
                m.assigned_sensor_label = "None / Open-Loop".to_string();
            }
        }
    }

    pub fn enabled_motor_indices(&self) -> Vec<usize> {
        self.motors
            .iter()
            .enumerate()
            .filter(|(_, m)| m.enabled)
            .map(|(i, _)| i)
            .collect()
    }

    pub fn add_external_sensor(&mut self, worker: &WorkerHandles) -> usize {
        let slot = self.sensors.len();
        let ch = LiveSensorChannel::new_external(slot);
        let ty = ch.sensor_type_id;
        let addr = ch.bus_addr_or_cs;
        self.sensors.push(ch);
        self.dirty = true;
        self.scan_status = format!("Added external sensor S{slot}. Select IC type & bus address below.");
        worker.send(WorkerCommand::ConfigureSimBoard {
            motor_count: self.motors.len(),
            sensor_count: self.sensors.len(),
        });
        worker.send(WorkerCommand::ConfigureSensorPort {
            node_id: self.active_node_id,
            sensor_slot: slot,
            sensor_type: ty,
            bus_addr_or_cs: addr,
        });
        slot
    }

    pub fn remove_external_sensor(&mut self, idx: usize, worker: &WorkerHandles) {
        let Some(target) = self.sensors.get(idx) else {
            return;
        };
        if target.role != SensorRole::ExternalJoint || target.cfg_locked {
            return;
        }
        self.sensors.remove(idx);
        for (i, s) in self.sensors.iter_mut().enumerate() {
            s.slot = i;
        }
        for m in &mut self.motors {
            if let Some(assigned) = m.assigned_sensor_slot {
                if assigned == idx {
                    m.assigned_sensor_slot = None;
                } else if assigned > idx {
                    m.assigned_sensor_slot = Some(assigned - 1);
                }
            }
        }
        self.refresh_motor_sensor_labels();
        self.dirty = true;
        worker.send(WorkerCommand::ConfigureSimBoard {
            motor_count: self.motors.len(),
            sensor_count: self.sensors.len(),
        });
    }

    pub fn update_from_telemetry(&mut self, data: &TelemetryData) {
        self.sensor_angle_rad = data.present_position;
        self.last_bus_voltage = data.bus_voltage;
        self.last_bus_current = data.bus_current;
        self.last_temp_mosfet = data.temp_mosfet;
        self.last_phase_u = data.phase_u;
        self.last_phase_v = data.phase_v;
        self.last_phase_w = data.phase_w;
        if data.mag_field_magnitude > 0.0 {
            self.sensor_mag_field = data.mag_field_magnitude;
            self.sensor_mag_ok = data.mag_field_magnitude >= 15.0;
        }

        // Update dynamic motor telemetry snapshots first
        for (i, m) in self.motors.iter_mut().enumerate() {
            m.live_pos_rad = data
                .dyn_motor_positions
                .get(i)
                .copied()
                .or_else(|| data.motor_positions.get(i).copied())
                .unwrap_or(0.0);
            m.live_vel_rad_s = data
                .dyn_motor_velocities
                .get(i)
                .copied()
                .or_else(|| data.motor_velocities.get(i).copied())
                .unwrap_or(0.0);
            m.live_iq = data.dyn_motor_iq.get(i).copied().unwrap_or(data.foc_iq);
            m.live_id = data.dyn_motor_id.get(i).copied().unwrap_or(data.foc_id);
        }

        // Update dynamic sensor channels (MotorBound mirrors its bound motor's live rotor angle)
        if let Some(ref scanned) = data.scanned_sensor_addrs {
            self.scanned_bus_addrs = scanned.clone();
        }
        for (i, s) in self.sensors.iter_mut().enumerate() {
            let new_angle = match s.role {
                SensorRole::MotorBound { motor_slot } => {
                    if !s.has_physical_encoder() {
                        s.angle_rad
                    } else {
                        data.dyn_motor_positions
                            .get(motor_slot)
                            .copied()
                            .or_else(|| data.dyn_sensor_angles.get(i).copied())
                            .or_else(|| data.sensor_angles.get(motor_slot).copied())
                            .unwrap_or(s.angle_rad)
                    }
                }
                SensorRole::ExternalJoint => data
                    .dyn_sensor_angles
                    .get(i)
                    .copied()
                    .or_else(|| data.sensor_angles.get(i).copied())
                    .unwrap_or(s.angle_rad),
            };
            let mut diff = (new_angle - s.prev_angle_rad).abs();
            if diff > PI {
                diff = (TAU - diff).abs();
            }
            s.prev_angle_rad = new_angle;
            s.angle_rad = new_angle;
            s.activity_delta_rad = if s.has_physical_encoder() {
                (s.activity_delta_rad * 0.92 + diff).min(TAU)
            } else {
                0.0
            };
            // Sync live firmware-configured sensor type/address for blank-config boards
            // (e.g. fishyservo-stm32h5) so assigned sensors aren't stuck as Unassigned.
            if let Some(&live_type) = data.dyn_sensor_types.get(i) {
                if !s.user_added && !s.cfg_locked && live_type != 0 && live_type != s.sensor_type_id {
                    s.sensor_type_id = live_type;
                    if let Some(&addr) = data.dyn_sensor_bus_addrs.get(i) {
                        if addr != 0 {
                            s.bus_addr_or_cs = addr;
                        }
                    }
                    s.refresh_labels();
                }
            }
            if s.has_physical_encoder() {
                if let Some(&addr) = data.dyn_sensor_bus_addrs.get(i) {
                    if addr != 0 {
                        let addr_changed = s.bus_addr_or_cs != addr;
                        s.bus_addr_or_cs = addr;
                        s.present = true;
                        if addr_changed {
                            s.refresh_labels();
                        }
                        if let Some(ref scanned) = data.scanned_sensor_addrs {
                            if !scanned.is_empty() {
                                s.bus_detected = scanned.contains(&addr);
                            } else {
                                s.bus_detected = true;
                            }
                        } else {
                            s.bus_detected = true;
                        }
                        if let Some(ref scanned_health) = data.scanned_sensor_health {
                            if let Some((_, flags)) =
                                scanned_health.iter().copied().find(|(a, _)| *a == addr)
                            {
                                s.scan_health_flags = flags;
                            } else {
                                s.scan_health_flags = registers::SCAN_FLAG_LIVE;
                            }
                        }
                    } else if !s.user_added && !data.dyn_sensor_bus_addrs.is_empty() {
                        s.bus_addr_or_cs = 0;
                        s.present = false;
                        s.bus_detected = false;
                    }
                }
                if s.is_3d_hall() {
                    if let Some(Some(xyz)) = data.dyn_sensor_mag_xyz.get(i) {
                        s.mag_xyz_mt = Some(*xyz);
                        s.mag_miss_count = 0;
                        let bn = (xyz[0] * xyz[0] + xyz[1] * xyz[1] + xyz[2] * xyz[2]).sqrt();
                        if bn > 0.1 {
                            s.angle_rad = xyz[1].atan2(xyz[0]);
                        }
                    } else if !data.dyn_sensor_mag_xyz.is_empty() {
                        s.mag_miss_count = s.mag_miss_count.saturating_add(1);
                        if s.mag_miss_count >= 5 {
                            s.mag_xyz_mt = None;
                            s.mag_field_mt = 0.0;
                            if s.bus_addr_or_cs == 0 && !s.user_added {
                                s.present = false;
                            }
                        }
                    }
                }
                if let Some(&mag) = data
                    .dyn_sensor_mag_fields
                    .get(i)
                    .or_else(|| data.sensor_mag_fields.get(i))
                {
                    if mag >= 0.0 {
                        s.mag_field_mt = mag;
                    }
                }
                if let Some(&crc) = data.dyn_sensor_crc_errors.get(i) {
                    s.crc_errors = crc;
                }
            }
        }
    }

    pub fn apply_discovered_sensors(&mut self, discovered: Vec<DiscoveredSensorInfo>) {
        self.scan_in_progress = false;
        self.scan_status = format!(
            "Found {} sensor(s) on I2C/SPI bus · hold CCW/CW to verify encoder response",
            discovered.len()
        );
        for (idx, info) in discovered.iter().enumerate() {
            if let Some(s) = self.sensors.get_mut(idx) {
                s.present = true;
                if !s.cfg_locked {
                    s.sensor_type_id = info.sensor_type_id;
                    s.bus_addr_or_cs = info.bus_addr_or_cs;
                    s.bus_detected = true;
                    s.scan_health_flags = info.health_flags;
                    s.refresh_labels();
                }
            } else {
                let new_slot = self.sensors.len();
                let mut ch = LiveSensorChannel::new_external(new_slot);
                ch.present = true;
                ch.sensor_type_id = info.sensor_type_id;
                ch.bus_addr_or_cs = info.bus_addr_or_cs;
                ch.bus_detected = true;
                ch.scan_health_flags = info.health_flags;
                ch.refresh_labels();
                self.sensors.push(ch);
            }
        }
        // Dynamically hide unlocked sensors that were not detected in the scan.
        for (idx, s) in self.sensors.iter_mut().enumerate() {
            if idx >= discovered.len() && !s.cfg_locked {
                s.present = false;
                s.mag_xyz_mt = None;
            }
        }
        self.discovered_sensors = discovered;
        self.refresh_motor_sensor_labels();
    }

    pub fn handle_lut_register_value(
        &mut self,
        address: u16,
        data: &[u8],
        worker: &WorkerHandles,
    ) {
        let node_id = self.active_node_id;
        match address {
            registers::MB_SENSOR_LUT_FLAGS if !data.is_empty() => {
                let flags = data[0];
                self.lut_enabled = (flags & 0x01) != 0;
                self.lut_wrap_2pi = (flags & 0x02) != 0;
            }
            registers::MB_SENSOR_LUT_LEN if !data.is_empty() => {
                let len = data[0].min(16);
                self.lut_len = len;
                if self.lut_reading_all {
                    self.lut_knot_valid = [false; 16];
                    if len == 0 {
                        self.lut_reading_all = false;
                        self.lut_pending_read_idx = None;
                        self.lut_status = "LUT is empty (0/16 knots).".to_string();
                    } else {
                        self.lut_pending_read_idx = Some(0);
                        worker.send(WorkerCommand::WriteRegister {
                            node_id,
                            address: registers::MB_SENSOR_LUT_INDEX,
                            data: vec![0],
                        });
                        worker.send(WorkerCommand::ReadRegister {
                            node_id,
                            address: registers::MB_SENSOR_LUT_RAW,
                            len: 4,
                        });
                        worker.send(WorkerCommand::ReadRegister {
                            node_id,
                            address: registers::MB_SENSOR_LUT_MECH,
                            len: 4,
                        });
                    }
                }
            }
            registers::MB_SENSOR_LUT_RAW if data.len() >= 4 => {
                let raw_rad = f32::from_le_bytes([data[0], data[1], data[2], data[3]]);
                let raw_deg = raw_rad.to_degrees();
                if let Some(idx) = self.lut_pending_read_idx {
                    if (idx as usize) < 16 {
                        self.lut_knots_deg[idx as usize].0 = raw_deg;
                    }
                } else {
                    self.lut_raw_deg = raw_deg;
                }
            }
            registers::MB_SENSOR_LUT_MECH if data.len() >= 4 => {
                let mech_rad = f32::from_le_bytes([data[0], data[1], data[2], data[3]]);
                let mech_deg = mech_rad.to_degrees();
                if let Some(idx) = self.lut_pending_read_idx {
                    if (idx as usize) < 16 {
                        self.lut_knots_deg[idx as usize].1 = mech_deg;
                        self.lut_knot_valid[idx as usize] = true;
                    }
                    let next = idx + 1;
                    if self.lut_reading_all && next < self.lut_len.min(16) {
                        self.lut_pending_read_idx = Some(next);
                        worker.send(WorkerCommand::WriteRegister {
                            node_id,
                            address: registers::MB_SENSOR_LUT_INDEX,
                            data: vec![next],
                        });
                        worker.send(WorkerCommand::ReadRegister {
                            node_id,
                            address: registers::MB_SENSOR_LUT_RAW,
                            len: 4,
                        });
                        worker.send(WorkerCommand::ReadRegister {
                            node_id,
                            address: registers::MB_SENSOR_LUT_MECH,
                            len: 4,
                        });
                    } else {
                        self.lut_reading_all = false;
                        self.lut_pending_read_idx = None;
                        self.lut_status = format!(
                            "Loaded {}/16 knots · {}",
                            self.lut_len,
                            if self.lut_enabled { "Enabled" } else { "Disabled" }
                        );
                    }
                } else {
                    self.lut_mech_deg = mech_deg;
                }
            }
            registers::MB_RAW_ANGLE if data.len() >= 4 => {
                self.lut_live_raw_rad = f32::from_le_bytes([data[0], data[1], data[2], data[3]]);
            }
            registers::MB_SENSOR_ANGLE if data.len() >= 4 => {
                self.lut_live_lin_rad = f32::from_le_bytes([data[0], data[1], data[2], data[3]]);
            }
            _ => {}
        }
    }

    pub fn request_lut_refresh(&mut self, worker: &WorkerHandles) {
        let node_id = self.active_node_id;
        let motor_slot = self.selected_motor_slot.min(3) as u8;
        self.lut_reading_all = true;
        self.lut_pending_read_idx = None;
        self.lut_status = format!("Reading LUT for M{motor_slot}...");
        worker.send(WorkerCommand::WriteRegister {
            node_id,
            address: registers::MB_MOTOR_SELECT,
            data: vec![motor_slot],
        });
        worker.send(WorkerCommand::ReadRegister {
            node_id,
            address: registers::MB_SENSOR_LUT_FLAGS,
            len: 1,
        });
        worker.send(WorkerCommand::ReadRegister {
            node_id,
            address: registers::MB_RAW_ANGLE,
            len: 4,
        });
        worker.send(WorkerCommand::ReadRegister {
            node_id,
            address: registers::MB_SENSOR_ANGLE,
            len: 4,
        });
        worker.send(WorkerCommand::ReadRegister {
            node_id,
            address: registers::MB_SENSOR_LUT_LEN,
            len: 1,
        });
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
        if let Some(m) = self.motors.get_mut(slot) {
            m.align_in_progress = false;
            m.align_complete = success;
            m.zero_angle_rad = zero_angle;
            m.direction = direction;
            m.validated_pole_pairs = measured_pp;
            m.align_message = message.clone();
        }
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
        self.align_complete || self.motors.iter().any(|m| m.enabled && m.align_complete)
    }

    pub fn aligned_enabled_counts(&self) -> (usize, usize) {
        let enabled = self.motors.iter().filter(|m| m.enabled).count();
        let ready = self
            .motors
            .iter()
            .filter(|m| {
                m.enabled
                    && (m.align_complete
                        || (m.motor_type != MotorType::Bldc && m.motor_type != MotorType::None))
            })
            .count();
        (ready, enabled)
    }

    /// Snapshot of all current physical port allocations across configured logical motors.
    pub fn active_allocations(&self) -> Vec<MotorHardwareAllocation> {
        self.motors
            .iter()
            .filter_map(|m| m.allocation.clone())
            .collect()
    }

    /// Returns the `Vec` index of the motor occupying physical slot `phys_slot`.
    fn motor_pos_by_slot(&self, phys_slot: usize) -> Option<usize> {
        self.motors.iter().position(|m| m.slot == phys_slot)
    }

    /// Returns the lowest unused physical motor slot in `0..MAX_LOGICAL_MOTORS`.
    fn next_free_motor_slot(&self) -> Option<usize> {
        (0..MAX_LOGICAL_MOTORS).find(|cand| !self.motors.iter().any(|m| m.slot == *cand))
    }

    /// Synchronizes MotorBound sensor slot labels and selection bounds without
    /// changing any remaining motor's physical slot index.
    fn reindex_motor_slots(&mut self) {
        for m in &self.motors {
            if let Some(s_idx) = m.assigned_sensor_slot {
                if let Some(s) = self.sensors.get_mut(s_idx) {
                    s.role = SensorRole::MotorBound { motor_slot: m.slot };
                }
            }
        }
        if self.motors.is_empty() {
            self.selected_motor_slot = 0;
            self.assign_motor_slot = 0;
        } else {
            self.selected_motor_slot = self.selected_motor_slot.min(self.motors.len() - 1);
            self.assign_motor_slot = self.motors[self.selected_motor_slot].slot;
        }
        self.refresh_motor_sensor_labels();
    }

    /// Syncs hardware capability pool and active logical motors from a live firmware control table.
    pub fn sync_from_control_table(&mut self, table: &[u8]) {
        if let Some(live_pool) = DriverResourcePool::from_control_table(table) {
            if self.driver_pool.stages.is_empty() {
                self.driver_pool = live_pool;
            } else {
                for (i, live_stage) in live_pool.stages.iter().enumerate() {
                    if let Some(local) = self.driver_pool.stages.get_mut(i) {
                        if live_stage.capable_motor_mask != 0 {
                            local.capable_motor_mask = live_stage.capable_motor_mask;
                        }
                        if live_stage.total_half_bridges > 0 {
                            local.total_half_bridges = live_stage.total_half_bridges;
                        }
                        local.runtime_configurable = live_stage.runtime_configurable;
                    }
                }
            }
        }

        if self.dirty {
            return;
        }
        let mut live_types: Vec<MotorType> = Vec::new();
        let mut any_nonzero = false;
        for slot in 0..MAX_LOGICAL_MOTORS {
            let ty = registers::reg_motor_type(slot)
                .and_then(|off| table.get(off).copied())
                .and_then(|raw| MotorType::try_from(raw).ok())
                .unwrap_or(MotorType::None);
            if ty != MotorType::None {
                any_nonzero = true;
                live_types.push(ty);
            }
        }
        if !any_nonzero {
            return;
        }

        if live_types.len() == self.motors.len()
            && live_types
                .iter()
                .zip(self.motors.iter())
                .all(|(&ty, m)| m.motor_type == ty)
        {
            return;
        }

        let mut rebuilt: Vec<MotorSlotConfig> = Vec::new();
        let mut allocs: Vec<MotorHardwareAllocation> = Vec::new();
        for (idx, ty) in live_types.into_iter().enumerate() {
            if let Some(alloc) = self.driver_pool.allocate_best_fit(ty, &allocs) {
                let mut m = self
                    .motors
                    .get(idx)
                    .cloned()
                    .unwrap_or_else(|| MotorSlotConfig::default_for(idx));
                m.slot = idx;
                m.apply_allocation(alloc.clone(), &self.driver_pool);
                m.pole_pairs = self.default_pole_pairs;
                allocs.push(alloc);
                rebuilt.push(m);
            }
        }
        if !rebuilt.is_empty() {
            self.motors = rebuilt;
            for idx in 0..self.motors.len() {
                if self.motors[idx].assigned_sensor_slot.is_none() {
                    let s_slot = self.sensors.len();
                    if s_slot < 4 {
                        self.slot_supported_masks[s_slot] = 0x7FFF;
                    }
                    self.sensors.push(LiveSensorChannel::new_motor_slot(s_slot, idx));
                    self.motors[idx].assigned_sensor_slot = Some(s_slot);
                }
            }
            self.reindex_motor_slots();
        }
    }

    /// Adds a new logical motor of `motor_type` by automatically claiming a compatible
    /// physical port from `self.driver_pool` and the lowest free physical slot index.
    pub fn add_motor(&mut self, motor_type: MotorType, worker: &WorkerHandles) -> bool {
        let Some(phys_slot) = self.next_free_motor_slot() else {
            return false;
        };
        let existing = self.active_allocations();
        let Some(alloc) = self.driver_pool.allocate_best_fit(motor_type, &existing) else {
            return false;
        };

        let mut m = MotorSlotConfig::default_for(phys_slot);
        m.name = format!("Motor {}", phys_slot + 1);
        m.apply_allocation(alloc.clone(), &self.driver_pool);
        m.pole_pairs = self.default_pole_pairs;
        m.enabled = true;
        m.cfg_defined = false;

        let s_slot = self.sensors.len();
        if s_slot < 4 {
            self.slot_supported_masks[s_slot] = 0x7FFF;
        }
        self.sensors.push(LiveSensorChannel::new_motor_slot(s_slot, phys_slot));
        m.assigned_sensor_slot = Some(s_slot);

        let port_label = alloc.port_label.clone();
        let insert_pos = self.motors.partition_point(|existing| existing.slot < phys_slot);
        self.motors.insert(insert_pos, m);
        self.selected_motor_slot = insert_pos;
        self.assign_motor_slot = phys_slot;
        self.dirty = true;
        self.save_status = format!(
            "Added M{phys_slot} ({} · {port_label})",
            motor_type_short_name(motor_type)
        );
        self.refresh_motor_sensor_labels();

        let node_id = self.active_node_id;
        if let Some(reg_off) = registers::reg_motor_type(phys_slot) {
            worker.send(WorkerCommand::WriteRegister {
                node_id,
                address: reg_off as u16,
                data: vec![motor_type as u8],
            });
        }
        let max_slot_count = self.motors.iter().map(|m| m.slot + 1).max().unwrap_or(1);
        worker.send(WorkerCommand::ConfigureSimBoard {
            motor_count: max_slot_count,
            sensor_count: self.sensors.len().max(1),
        });
        true
    }

    /// Removes the logical motor occupying physical slot `phys_slot`, frees its
    /// physical port allocation without shifting remaining motors' slot indices,
    /// and notifies the controller / simulator.
    pub fn remove_motor(&mut self, phys_slot: usize, worker: &WorkerHandles) -> bool {
        let Some(pos) = self.motor_pos_by_slot(phys_slot) else {
            return false;
        };
        self.stop_open_loop(worker);

        let removed = self.motors.remove(pos);
        let removed_port = removed.port_label();
        let removed_name = removed.name.clone();

        if let Some(s_idx) = removed.assigned_sensor_slot {
            if s_idx < self.sensors.len()
                && matches!(self.sensors[s_idx].role, SensorRole::MotorBound { .. })
            {
                self.sensors.remove(s_idx);
                for (i, s) in self.sensors.iter_mut().enumerate() {
                    s.slot = i;
                }
                for m in &mut self.motors {
                    if let Some(ref mut idx) = m.assigned_sensor_slot {
                        if *idx > s_idx {
                            *idx -= 1;
                        } else if *idx == s_idx {
                            m.assigned_sensor_slot = None;
                        }
                    }
                }
            }
        }

        self.reindex_motor_slots();
        self.dirty = true;
        self.save_status = format!(
            "Removed M{} ({removed_name}) · freed {removed_port}",
            removed.slot
        );

        let node_id = self.active_node_id;
        if let Some(reg_off) = registers::reg_motor_type(removed.slot) {
            worker.send(WorkerCommand::WriteRegister {
                node_id,
                address: reg_off as u16,
                data: vec![MotorType::None as u8],
            });
        }
        let max_slot_count = self.motors.iter().map(|m| m.slot + 1).max().unwrap_or(1);
        worker.send(WorkerCommand::ConfigureSimBoard {
            motor_count: max_slot_count,
            sensor_count: self.sensors.len().max(1),
        });
        true
    }

    /// Re-allocates an existing motor at `slot` to `new_type` if the board has capacity.
    pub fn change_motor_type(
        &mut self,
        slot: usize,
        new_type: MotorType,
        worker: &WorkerHandles,
    ) -> bool {
        if slot >= self.motors.len() || self.motors[slot].motor_type == new_type {
            return false;
        }
        let existing = self.active_allocations();
        let Some(new_alloc) = self.driver_pool.reallocate_motor(slot, new_type, &existing) else {
            return false;
        };

        if self.active_open_loop_motor == Some(slot) {
            self.stop_open_loop(worker);
        }
        let port_label = new_alloc.port_label.clone();
        self.motors[slot].apply_allocation(new_alloc, &self.driver_pool);
        self.motors[slot].align_complete = false;
        self.dirty = true;
        let phys_slot = self.motors[slot].slot;
        self.save_status = format!(
            "Switched M{phys_slot} to {} ({port_label})",
            motor_type_short_name(new_type)
        );

        if let Some(reg_off) = registers::reg_motor_type(phys_slot) {
            worker.send(WorkerCommand::WriteRegister {
                node_id: self.active_node_id,
                address: reg_off as u16,
                data: vec![new_type as u8],
            });
        }
        true
    }

    pub fn stop_open_loop(&mut self, worker: &WorkerHandles) {
        if let Some(slot) = self.active_open_loop_motor.take() {
            worker.send(WorkerCommand::DriveOpenLoop {
                node_id: self.active_node_id,
                motor_slot: slot,
                voltage: 0.0,
                velocity_rad_s: 0.0,
            });
        }
        self.active_open_loop_dir = 0;
        self.jog_active = 0;
    }

    pub fn save_board_and_profile(&mut self, worker: &WorkerHandles) {
        let node_id = self.active_node_id;
        for (vec_idx, m) in self.motors.iter().enumerate() {
            let phys_slot = m.slot;
            if let Some(reg_off) = registers::reg_motor_type(phys_slot) {
                worker.send(WorkerCommand::WriteRegister {
                    node_id,
                    address: reg_off as u16,
                    data: vec![m.motor_type as u8],
                });
            }
            worker.send(WorkerCommand::WriteMotorSlotConfig {
                node_id,
                motor_slot: phys_slot,
                pole_pairs: m.pole_pairs,
                phase_resistance: m.phase_resistance,
                phase_inductance: m.phase_inductance_mh * 1e-3,
                kv_rating: m.kv_rating,
                voltage_align: m.voltage_align,
                pwm_frequency_hz: m.pwm_frequency_hz,
            });
            if let Some(s) = self.motor_sensor(vec_idx) {
                worker.send(WorkerCommand::AssignSensorToMotor {
                    node_id,
                    motor_slot: phys_slot,
                    sensor_type: s.sensor_type_id,
                    bus_addr_or_cs: s.bus_addr_or_cs,
                    board_name: self.assign_board_name.clone(),
                    profile_name: self.assign_profile_name.clone(),
                    ini_path: None,
                    save_to_flash: false,
                });
            }
        }
        for empty_slot in 0..MAX_LOGICAL_MOTORS {
            if self.motors.iter().any(|m| m.slot == empty_slot) {
                continue;
            }
            if let Some(reg_off) = registers::reg_motor_type(empty_slot) {
                worker.send(WorkerCommand::WriteRegister {
                    node_id,
                    address: reg_off as u16,
                    data: vec![MotorType::None as u8],
                });
            }
        }
        for (slot, s) in self.sensors.iter().enumerate() {
            if !s.cfg_locked {
                worker.send(WorkerCommand::ConfigureSensorPort {
                    node_id,
                    sensor_slot: slot,
                    sensor_type: s.sensor_type_id,
                    bus_addr_or_cs: s.bus_addr_or_cs,
                });
            }
        }
        worker.send(WorkerCommand::WriteRegister {
            node_id,
            address: registers::MB_SENSOR_BUS_FREQ_HZ,
            data: self.sensor_bus_freq_hz.to_le_bytes().to_vec(),
        });
        worker.send(WorkerCommand::WriteRegister {
            node_id,
            address: registers::MB_SENSOR_RANGE,
            data: vec![self.sensor_range],
        });
        worker.send(WorkerCommand::WriteRegister {
            node_id,
            address: registers::MB_SENSOR_AVERAGING,
            data: vec![self.sensor_averaging],
        });
        worker.send(WorkerCommand::WriteRegister {
            node_id,
            address: registers::MB_SENSOR_CRC_ENABLE,
            data: vec![u8::from(self.sensor_crc_enable)],
        });
        worker.send(WorkerCommand::CommitSector15Nvm { node_id });
        worker.send(WorkerCommand::BackupRuntimeProfileIni {
            node_id,
            board_name: self.assign_board_name.clone(),
            profile_name: self.assign_profile_name.clone(),
            ini_path: None,
        });
        self.nvm_committed = true;
        self.dirty = false;
        self.save_status = format!(
            "Saved {} motor(s) & {} external sensor(s) to flash NVM & {}.{}.ini",
            self.motors.len(),
            self.external_sensor_indices().len(),
            self.assign_board_name,
            self.assign_profile_name
        );
        self.nvm_message = self.save_status.clone();
    }
}

/// Renders `HARDWARE SETUP -> Drivers` (driver slots, enables, motor-type/bridge budget).
pub fn render_drivers_setup(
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
    let success = theme.success();
    let warning = theme.warning();

    if state.motors.is_empty() {
        state.motors.push(MotorSlotConfig::default_for(0));
    }
    if state.selected_motor_slot >= state.motors.len() {
        state.selected_motor_slot = 0;
    }

    let outer_w = (ui.available_width() - 4.0).max(260.0);
    let enabled_count = state.motors.iter().filter(|m| m.enabled).count();
    let subtitle = format!(
        "{enabled_count}/{} driver slots enabled · Configure onboard power stages, half-bridge budget & driver type.",
        state.motors.len()
    );
    let save_label = if state.dirty {
        "Save to Board & Profile *"
    } else {
        "Save to Board & Profile"
    };
    let status_text = state.save_status.clone();
    let mut do_save = false;
    let mut do_continue = false;

    ui_kit::workspace_header(
        ui,
        theme,
        outer_w,
        "cpu",
        "Drivers",
        &subtitle,
        if status_text.is_empty() {
            None
        } else {
            Some((status_text.as_str(), success))
        },
        |_ui| {},
    );
    let _ = (save_label, &mut do_save, &mut do_continue, &mut action);
    if do_save {
        state.save_board_and_profile(worker);
    }
    if do_continue {
        state.stop_open_loop(worker);
        action = CalibrationAction::ContinueToDrive;
    }

    ui.add_space(10.0);

    egui::ScrollArea::vertical()
        .id_salt("drivers_setup_scroll")
        .auto_shrink([false, false])
        .show(ui, |ui| {
            let content_w = (ui.available_width() - 12.0).max(260.0);
            ui.set_max_width(content_w);

            let motor_types: Vec<MotorType> = state.motors.iter().map(|m| m.motor_type).collect();
            let hb_counts: Vec<u8> = state.motors.iter().map(|m| m.half_bridge_count).collect();
            let budget_lbl = bareconfig_core::engine::registers::half_bridge_budget_label(
                &motor_types,
                &hb_counts,
            );

            ui_kit::section_card(ui, theme, content_w, |ui, _inner_w| {
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new("POWER STAGE BUDGET")
                            .size(10.5)
                            .strong()
                            .color(text_muted),
                    );
                    ui.add_space(6.0);
                    ui.label(
                        RichText::new(budget_lbl)
                            .monospace()
                            .size(11.5)
                            .strong()
                            .color(theme.primary()),
                    );
                });
                ui.add_space(4.0);
                ui.label(
                    RichText::new(
                        "Driver IC and pinout are configured in barefoc.cfg.",
                    )
                    .size(11.0)
                    .color(text_muted),
                );
            });

            ui.add_space(ui_kit::COL_GAP);

            let cols = if content_w >= 860.0 {
                2usize
            } else {
                1usize
            };
            let card_w = ((content_w - ui_kit::COL_GAP * (cols.saturating_sub(1) as f32))
                / cols as f32)
                .max(240.0);

            for chunk_start in (0..state.motors.len()).step_by(cols) {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = ui_kit::COL_GAP;
                    for idx in chunk_start..(chunk_start + cols).min(state.motors.len()) {
                        let m = &mut state.motors[idx];
                        let border_col = if m.enabled {
                            theme.primary().linear_multiply(0.55)
                        } else {
                            border
                        };
                        Frame::new()
                            .fill(surface)
                            .stroke(Stroke::new(1.0, border_col))
                            .corner_radius(CornerRadius::same(ui_kit::CARD_RADIUS))
                            .inner_margin(Margin::same(12))
                            .show(ui, |ui| {
                                let inner_card_w = (card_w - 26.0).max(160.0);
                                ui.set_min_width(inner_card_w);
                                ui.set_max_width(inner_card_w);
                                ui.vertical(|ui| {
                                    ui.set_max_width(inner_card_w);
                                    ui.allocate_ui_with_layout(
                                        Vec2::new(inner_card_w, 0.0),
                                        egui::Layout::left_to_right(egui::Align::Center),
                                        |ui| {
                                            ui.label(
                                                RichText::new(format!("D{}", m.slot))
                                                    .monospace()
                                                    .size(13.0)
                                                    .strong()
                                                    .color(if m.enabled {
                                                        theme.primary()
                                                    } else {
                                                        text_muted
                                                    }),
                                            );
                                            ui.label(
                                                RichText::new(&m.driver_ic)
                                                    .size(13.0)
                                                    .strong()
                                                    .color(text_main),
                                            );
                                            ui.with_layout(
                                                egui::Layout::right_to_left(egui::Align::Center),
                                                |ui| {
                                                    if ui
                                                        .checkbox(&mut m.enabled, "Enabled")
                                                        .changed()
                                                    {
                                                        state.dirty = true;
                                                    }
                                                },
                                            );
                                        },
                                    );
                                    ui.add_space(6.0);
                                    let opts =
                                        bareconfig_core::engine::registers::motor_type_options(
                                            m.capable_motor_mask,
                                            m.runtime_configurable,
                                        );
                                    let fmt_mt = |t: MotorType| match t {
                                        MotorType::None => "None",
                                        MotorType::Bldc => "BLDC",
                                        MotorType::Dc => "DC",
                                        MotorType::Stepper => "Stepper",
                                    };
                                    let capable_str = opts
                                        .iter()
                                        .filter(|t| **t != MotorType::None)
                                        .map(|t| fmt_mt(*t))
                                        .collect::<Vec<_>>()
                                        .join(" / ");
                                    let mode_badge = if m.runtime_configurable {
                                        "Runtime-switchable"
                                    } else {
                                        "Compiled fixed"
                                    };
                                    let mode_col = if m.runtime_configurable {
                                        success
                                    } else {
                                        warning
                                    };
                                    ui.horizontal_wrapped(|ui| {
                                        ui.spacing_mut().item_spacing.x = 5.0;
                                        ui.label(
                                            RichText::new(format!(
                                                "{} half-bridges",
                                                m.half_bridge_count
                                            ))
                                            .monospace()
                                            .size(11.0)
                                            .color(text_muted),
                                        );
                                        ui.label(RichText::new("·").color(text_muted));
                                        ui.label(
                                            RichText::new(if capable_str.is_empty() {
                                                fmt_mt(m.motor_type).to_string()
                                            } else {
                                                capable_str
                                            })
                                            .size(11.0)
                                            .strong()
                                            .color(text_main),
                                        );
                                        ui.label(RichText::new("·").color(text_muted));
                                        ui.label(
                                            RichText::new(mode_badge)
                                                .size(10.5)
                                                .strong()
                                                .color(mode_col),
                                        );
                                    });
                                    if !m.has_per_phase_shunts {
                                        ui.add_space(3.0);
                                        ui.label(
                                            RichText::new("No phase current sensors")
                                                .size(10.5)
                                                .color(text_muted),
                                        );
                                    }
                                    ui.add_space(8.0);
                                    ui.separator();
                                    ui.add_space(6.0);
                                    let mut pwm_changed = false;
                                    ui.horizontal_wrapped(|ui| {
                                        ui.spacing_mut().item_spacing.x = 6.0;
                                        ui.label(
                                            RichText::new("PWM Frequency")
                                                .size(11.5)
                                                .color(text_muted),
                                        );
                                        if ui
                                            .add(
                                                egui::DragValue::new(&mut m.pwm_frequency_hz)
                                                    .range(1_000..=100_000)
                                                    .speed(500.0)
                                                    .suffix(" Hz"),
                                            )
                                            .changed()
                                        {
                                            pwm_changed = true;
                                        }
                                        for (lbl, hz) in [
                                            ("16k", 16_000u32),
                                            ("24k", 24_000),
                                            ("40k", 40_000),
                                        ] {
                                            let act = m.pwm_frequency_hz == hz;
                                            if ui_kit::compact_button(ui, theme, lbl, act).clicked()
                                            {
                                                m.pwm_frequency_hz = hz;
                                                pwm_changed = true;
                                            }
                                        }
                                    });
                                    if pwm_changed {
                                        state.dirty = true;
                                        worker.send(WorkerCommand::WriteMotorSlotConfig {
                                            node_id: state.active_node_id,
                                            motor_slot: m.slot,
                                            pole_pairs: m.pole_pairs,
                                            phase_resistance: m.phase_resistance,
                                            phase_inductance: m.phase_inductance_mh * 1e-3,
                                            kv_rating: m.kv_rating,
                                            voltage_align: m.voltage_align,
                                            pwm_frequency_hz: m.pwm_frequency_hz,
                                        });
                                    }
                                });
                            });
                    }
                });
                ui.add_space(ui_kit::COL_GAP);
            }

            ui.add_space(8.0);
        });

    action
}

/// Renders `HARDWARE SETUP -> Sensors` (rotor sensors, external sensors & bus discovery).
fn render_sensor_health_badge(ui: &mut egui::Ui, theme: &ThemeMode, s: &LiveSensorChannel) {
    let status = s.health_status();
    let (label, fg, tooltip) = match status {
        SensorHealthStatus::Live => ("Live", theme.success(), None),
        SensorHealthStatus::ZeroFieldFault => (
            "Zero Field / Fault",
            theme.warning(),
            Some(
                "Sensor responded on I2C, but reads 0.0 mT or has a fault/CRC error.\n\
                 Possible causes: Standby/brownout reset, missing magnet, or bus corruption.\n\
                 Next checks: cold power cycle, inspect wiring/magnet placement, or test raw registers via I2C proxy (0x03D4..=0x03E3).",
            ),
        ),
        SensorHealthStatus::Unresponsive => (
            "NACK / Unresponsive",
            theme.error(),
            Some(
                "Sensor passed the initial probe or was configured, but failed consecutive reads (NACK / bus error).\n\
                 Next checks: cold power cycle, verify SDA/SCL wiring and pull-ups, or probe raw registers via I2C proxy (0x03D4..=0x03E3).",
            ),
        ),
    };
    let resp = Frame::new()
        .fill(fg.linear_multiply(0.14))
        .stroke(Stroke::new(1.0, fg.linear_multiply(0.6)))
        .corner_radius(CornerRadius::same(10))
        .inner_margin(Margin::symmetric(6, 1))
        .show(ui, |ui| {
            ui.label(RichText::new(label).size(9.5).strong().color(fg));
        })
        .response;
    if let Some(tip) = tooltip {
        resp.on_hover_text(tip);
    }
}

pub fn render_sensors_setup(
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

    if state.motors.is_empty() {
        state.motors.push(MotorSlotConfig::default_for(0));
    }
    if state.sensors.is_empty() {
        state.sensors.push(LiveSensorChannel::default_for(0));
    }
    if state.selected_motor_slot >= state.motors.len() {
        state.selected_motor_slot = 0;
    }

    let outer_w = (ui.available_width() - 4.0).max(260.0);
    let connected_count = state
        .sensors
        .iter()
        .filter(|s| {
            s.present
                && (!s.is_3d_hall()
                    || s.mag_xyz_mt.is_some()
                    || s.scan_health_flags != registers::SCAN_FLAG_LIVE)
        })
        .count();
    let subtitle = format!(
        "{connected_count} connected sensor{} · Rotor encoders, external joint sensors & bus discovery.",
        if connected_count == 1 { "" } else { "s" }
    );
    let save_label = if state.dirty {
        "Save to Board & Profile *"
    } else {
        "Save to Board & Profile"
    };
    let status_text = state.save_status.clone();
    let mut do_save = false;
    let mut do_continue = false;

    ui_kit::workspace_header(
        ui,
        theme,
        outer_w,
        "compass",
        "Sensors",
        &subtitle,
        if status_text.is_empty() {
            None
        } else {
            Some((status_text.as_str(), success))
        },
        |_ui| {},
    );
    let _ = (save_label, &mut do_save, &mut do_continue, &mut action);
    if do_save {
        state.save_board_and_profile(worker);
    }
    if do_continue {
        state.stop_open_loop(worker);
        action = CalibrationAction::ContinueToDrive;
    }

    ui.add_space(10.0);

    egui::ScrollArea::vertical()
        .id_salt("sensors_setup_scroll")
        .auto_shrink([false, false])
        .show(ui, |ui| {
            let content_w = (ui.available_width() - 12.0).max(260.0);
            ui.set_max_width(content_w);

            ui_kit::section_card(ui, theme, content_w, |ui, inner_w| {
                ui.allocate_ui_with_layout(
                    Vec2::new(inner_w, 0.0),
                    egui::Layout::left_to_right(egui::Align::Center),
                    |ui| {
                        ui.label(
                            RichText::new("CONNECTED SENSORS")
                                .size(10.5)
                                .strong()
                                .color(text_muted),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui_kit::secondary_button(ui, theme, "Scan Bus", true).clicked() {
                                worker.send(WorkerCommand::ScanSensors {
                                    node_id: state.active_node_id,
                                });
                            }
                        });
                    },
                );
                ui.add_space(8.0);

                let cols = if inner_w >= 720.0 {
                    2usize
                } else {
                    1usize
                };
                let card_w = ((inner_w - ui_kit::COL_GAP * (cols.saturating_sub(1) as f32))
                    / cols as f32)
                    .max(180.0);

                let connected_indices: Vec<usize> = state
                    .sensors
                    .iter()
                    .enumerate()
                    .filter(|(_, s)| {
                        s.present
                            && (!s.is_3d_hall()
                                || s.mag_xyz_mt.is_some()
                                || s.scan_health_flags != registers::SCAN_FLAG_LIVE)
                    })
                    .map(|(i, _)| i)
                    .collect();

                if connected_indices.is_empty() {
                    ui.label(
                        RichText::new("No connected sensors detected yet — click Scan Bus.")
                            .size(12.0)
                            .color(text_muted),
                    );
                }

                let mut plane_req: Option<(usize, usize, u8)> = None;
                let mut range_req: Option<(usize, usize, u8)> = None;
                for chunk in connected_indices.chunks(cols) {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = ui_kit::COL_GAP;
                        for &idx in chunk {
                            let s = &state.sensors[idx];
                            let role_text = match s.role {
                                SensorRole::MotorBound { motor_slot } => {
                                    format!("Rotor · M{motor_slot}")
                                }
                                SensorRole::ExternalJoint => "Joint Output".to_string(),
                            };
                            let status_col = match s.health_status() {
                                SensorHealthStatus::Live => success,
                                SensorHealthStatus::ZeroFieldFault => warning,
                                SensorHealthStatus::Unresponsive => theme.error(),
                            };
                            Frame::new()
                                .fill(theme.base_100())
                                .stroke(Stroke::new(1.0, border))
                                .corner_radius(CornerRadius::same(7))
                                .inner_margin(Margin::same(10))
                                .show(ui, |ui| {
                                    let inner_card_w = (card_w - 22.0).max(150.0);
                                    ui.set_min_width(inner_card_w);
                                    ui.set_max_width(inner_card_w);
                                    ui.vertical(|ui| {
                                        ui.set_max_width(inner_card_w);
                                        ui.allocate_ui_with_layout(
                                            Vec2::new(inner_card_w, 0.0),
                                            egui::Layout::left_to_right(egui::Align::Center),
                                            |ui| {
                                                ui.label(
                                                    RichText::new(format!("S{}", s.slot))
                                                        .monospace()
                                                        .size(12.5)
                                                        .strong()
                                                        .color(status_col),
                                                );
                                                ui.label(
                                                    RichText::new(s.display_chip())
                                                        .size(12.5)
                                                        .strong()
                                                        .color(text_main),
                                                );
                                                let addr_label = if s.bus_addr_or_cs != 0 {
                                                    format!("0x{:02X}", s.bus_addr_or_cs)
                                                } else {
                                                    s.bus_tag.clone()
                                                };
                                                ui.label(
                                                    RichText::new(addr_label)
                                                        .monospace()
                                                        .size(10.5)
                                                        .color(text_muted),
                                                );
                                                ui.with_layout(
                                                    egui::Layout::right_to_left(
                                                        egui::Align::Center,
                                                    ),
                                                    |ui| {
                                                        ui.label(
                                                            RichText::new(role_text)
                                                                .size(10.0)
                                                                .strong()
                                                                .color(accent),
                                                        );
                                                        render_sensor_health_badge(ui, theme, s);
                                                    },
                                                );
                                            },
                                        );
                                        ui.add_space(4.0);
                                        ui.horizontal_wrapped(|ui| {
                                            if s.is_3d_hall() {
                                                let (x, y, z) = match s.mag_xyz_mt {
                                                    Some([x, y, z]) => (
                                                        format!("{x:+.1}"),
                                                        format!("{y:+.1}"),
                                                        format!("{z:+.1}"),
                                                    ),
                                                    None => (
                                                        "--".to_string(),
                                                        "--".to_string(),
                                                        "--".to_string(),
                                                    ),
                                                };
                                                ui.label(
                                                    RichText::new(format!(
                                                        "X {x}  Y {y}  Z {z} mT"
                                                    ))
                                                    .monospace()
                                                    .size(12.5)
                                                    .strong()
                                                    .color(text_main),
                                                );
                                                let mag_suffix = if !s.bus_detected {
                                                    "·  Not detected (unplugged)".to_string()
                                                } else if s.mag_field_mt > 0.1 {
                                                    let deg = s.angle_rad.to_degrees();
                                                    format!("·  |B| {:.1} mT  ·  {deg:+.1}°", s.mag_field_mt)
                                                } else {
                                                    "·  No magnet (0.0 mT)".to_string()
                                                };
                                                ui.label(
                                                    RichText::new(mag_suffix)
                                                    .monospace()
                                                    .size(10.5)
                                                    .color(if !s.bus_detected {
                                                        egui::Color32::from_rgb(235, 110, 110)
                                                    } else if s.mag_field_mt > 0.1 {
                                                        text_muted
                                                    } else {
                                                        egui::Color32::from_rgb(230, 175, 85)
                                                    }),
                                                );
                                                ui.add_space(6.0);
                                                ui.label(
                                                    RichText::new("Plane:")
                                                        .size(10.5)
                                                        .color(text_muted),
                                                );
                                                for (p_idx, p_lbl) in
                                                    [(0u8, "XY"), (1u8, "YZ"), (2u8, "XZ")]
                                                {
                                                    let active = s.angle_plane == p_idx;
                                                    if ui_kit::compact_button(
                                                        ui, theme, p_lbl, active,
                                                    )
                                                    .clicked()
                                                    {
                                                        plane_req = Some((idx, s.slot.min(3), p_idx));
                                                    }
                                                }
                                                ui.add_space(6.0);
                                                ui.label(
                                                    RichText::new("Range:")
                                                        .size(10.5)
                                                        .color(text_muted),
                                                );
                                                for (r_val, r_lbl) in
                                                    [(0x03u8, "High"), (0x00u8, "Low")]
                                                {
                                                    let active = (s.mag_range & 0x03) == r_val;
                                                    if ui_kit::compact_button(
                                                        ui, theme, r_lbl, active,
                                                    )
                                                    .on_hover_text(
                                                        "TMAG5273 magnetic range: High (±80 mT V1 / ±266 mT V2) vs Low (±40 mT V1 / ±133 mT V2)",
                                                    )
                                                    .clicked()
                                                    {
                                                        range_req = Some((idx, s.slot.min(3), r_val));
                                                    }
                                                }
                                            } else {
                                                let deg = s.angle_rad.to_degrees();
                                                ui.label(
                                                    RichText::new(format!("{deg:+.1}°"))
                                                        .monospace()
                                                        .size(14.0)
                                                        .strong()
                                                        .color(text_main),
                                                );
                                                ui.add_space(8.0);
                                                ui.label(
                                                    RichText::new(format!(
                                                        "{:.1} mT",
                                                        s.mag_field_mt
                                                    ))
                                                    .monospace()
                                                    .size(11.0)
                                                    .color(text_muted),
                                                );
                                            }
                                            if s.crc_errors > 0 {
                                                ui.label(
                                                    RichText::new(format!("CRC {}", s.crc_errors))
                                                        .monospace()
                                                        .size(10.5)
                                                        .color(warning),
                                                );
                                            }
                                        });
                                    });
                                });
                        }
                    });
                    ui.add_space(ui_kit::COL_GAP);
                }
                if let Some((idx, slot, p_idx)) = plane_req {
                    let node_id = state.active_node_id;
                    state.sensors[idx].angle_plane = p_idx;
                    let mut planes = [0u8; 4];
                    for ch in state.sensors.iter().take(4) {
                        planes[ch.slot.min(3)] = ch.angle_plane;
                    }
                    planes[slot] = p_idx;
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_SENSOR_ANGLE_PLANES,
                        data: planes.to_vec(),
                    });
                    state.dirty = true;
                }
                if let Some((idx, slot, r_val)) = range_req {
                    let node_id = state.active_node_id;
                    state.sensors[idx].mag_range = r_val & 0x03;
                    let mut ranges = [0x03u8; 4];
                    for ch in state.sensors.iter().take(4) {
                        ranges[ch.slot.min(3)] = ch.mag_range & 0x03;
                    }
                    ranges[slot] = r_val & 0x03;
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_SENSOR_MAG_RANGES,
                        data: ranges.to_vec(),
                    });
                    state.dirty = true;
                }

                // Show sensors physically detected by the board's live I2C scan
                // that are not yet assigned to any configured slot.
                let assigned_addrs: Vec<u8> = state
                    .sensors
                    .iter()
                    .filter(|s| s.bus_addr_or_cs != 0)
                    .map(|s| s.bus_addr_or_cs)
                    .collect();
                let unassigned: Vec<u8> = state
                    .scanned_bus_addrs
                    .iter()
                    .copied()
                    .filter(|a| (0x08..=0x7F).contains(a) && !assigned_addrs.contains(a))
                    .collect();
                if !unassigned.is_empty() {
                    ui.add_space(10.0);
                    ui.separator();
                    ui.add_space(6.0);
                    ui.label(
                        RichText::new("DETECTED ON BUS (UNASSIGNED)")
                            .size(10.0)
                            .strong()
                            .color(warning),
                    );
                    ui.add_space(4.0);
                    let mut assign_req: Option<(usize, u8)> = None;
                    for addr in unassigned {
                        let variant_name = match addr {
                            0x35 => "TMAG5273A",
                            0x22 => "TMAG5273B",
                            0x78 => "TMAG5273C",
                            0x44 => "TMAG5273D",
                            _ => "TMAG5273",
                        };
                        let first_empty = state
                            .sensors
                            .iter()
                            .position(|s| s.bus_addr_or_cs == 0);
                        Frame::new()
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, warning.gamma_multiply(0.5)))
                            .corner_radius(CornerRadius::same(6))
                            .inner_margin(Margin::same(8))
                            .show(ui, |ui| {
                                ui.horizontal_wrapped(|ui| {
                                    ui.spacing_mut().item_spacing = egui::vec2(6.0, 4.0);
                                    ui.label(
                                        RichText::new(format!("{variant_name}  0x{addr:02X}"))
                                            .monospace()
                                            .size(12.0)
                                            .strong()
                                            .color(text_main),
                                    );
                                    ui.add_space(8.0);
                                    for slot in 0..state.sensors.len().min(4) {
                                        let active = first_empty == Some(slot);
                                        if ui_kit::compact_button(
                                            ui,
                                            theme,
                                            &format!("Assign S{slot}"),
                                            active,
                                        )
                                        .clicked()
                                        {
                                            assign_req = Some((slot, addr));
                                        }
                                    }
                                });
                            });
                        ui.add_space(4.0);
                    }
                    if let Some((slot, addr)) = assign_req {
                        let node_id = state.active_node_id;
                        worker.send(WorkerCommand::WriteRegister {
                            node_id,
                            address: registers::MB_SENSOR0_TYPE + (slot as u16) * 4,
                            data: vec![2],
                        });
                        worker.send(WorkerCommand::WriteRegister {
                            node_id,
                            address: registers::MB_SENSOR0_BUS_ADDR + (slot as u16) * 4,
                            data: vec![addr],
                        });
                        if let Some(s) = state.sensors.get_mut(slot) {
                            s.sensor_type_id = 2;
                            s.bus_addr_or_cs = addr;
                            s.short_chip = "TMAG5273".to_string();
                            s.present = true;
                            s.bus_detected = true;
                        }
                        state.dirty = true;
                    }
                }
            });

            ui.add_space(14.0);

            render_external_sensors_section(
                state, ui, worker, theme, surface, border, text_main, text_muted, accent, success,
                warning, content_w,
            );

            ui.add_space(8.0);
        });

    action
}

/// Renders Stage 3: combined Hardware Setup (kept for compatibility).
#[allow(dead_code)]
pub fn render_hardware_setup(
    state: &mut CalibrationState,
    _vector_scope: &mut VectorScopeState,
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

    if state.motors.is_empty() {
        state.motors.push(MotorSlotConfig::default_for(0));
    }
    if state.sensors.is_empty() {
        state.sensors.push(LiveSensorChannel::default_for(0));
    }
    if state.selected_motor_slot >= state.motors.len() {
        state.selected_motor_slot = 0;
    }

    let outer_w = (ui.available_width() - 4.0).max(260.0);
    let enabled_count = state.motors.iter().filter(|m| m.enabled).count();
    let subtitle = format!(
        "{enabled_count}/{} driver slots active · {} sensors configured · Drivers, rotor sensors & external bus sensors.",
        state.motors.len(),
        state.sensors.len()
    );
    let save_label = if state.dirty {
        "Save to Board & Profile *"
    } else {
        "Save to Board & Profile"
    };
    let status_text = state.save_status.clone();
    let mut do_save = false;
    let mut do_continue = false;

    ui_kit::workspace_header(
        ui,
        theme,
        outer_w,
        "settings",
        "Hardware Setup",
        &subtitle,
        if status_text.is_empty() {
            None
        } else {
            Some((status_text.as_str(), success))
        },
        |_ui| {},
    );
    let _ = (save_label, &mut do_save, &mut do_continue, &mut action);
    if do_save {
        state.save_board_and_profile(worker);
    }
    if do_continue {
        state.stop_open_loop(worker);
        action = CalibrationAction::ContinueToDrive;
    }

    ui.add_space(10.0);

    egui::ScrollArea::vertical()
        .id_salt("hardware_setup_scroll")
        .auto_shrink([false, false])
        .show(ui, |ui| {
            let content_w = (ui.available_width() - 4.0).max(260.0);
            ui.set_max_width(content_w);

            ui_kit::section_card(ui, theme, content_w, |ui, _inner_w| {
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing = egui::vec2(6.0, 4.0);
                    ui.label(
                        RichText::new("CONNECTED SENSORS")
                            .size(10.5)
                            .strong()
                            .color(text_muted),
                    );
                    ui.add_space(8.0);
                    ui.label(RichText::new("Clock:").size(10.5).color(text_muted));
                    for (lbl, hz) in [("100k", 100_000u32), ("400k", 400_000), ("1M", 1_000_000)] {
                        if ui_kit::compact_button(ui, theme, lbl, state.sensor_bus_freq_hz == hz).clicked() {
                            state.sensor_bus_freq_hz = hz;
                            state.dirty = true;
                            worker.send(WorkerCommand::WriteRegister {
                                node_id: state.active_node_id,
                                address: registers::MB_SENSOR_BUS_FREQ_HZ,
                                data: hz.to_le_bytes().to_vec(),
                            });
                        }
                    }
                    if ui_kit::secondary_button(ui, theme, "Scan Bus", true).clicked() {
                        worker.send(WorkerCommand::ScanSensors {
                            node_id: state.active_node_id,
                        });
                    }
                });
                ui.add_space(8.0);

                let cols = if content_w >= 860.0 {
                    2usize
                } else {
                    1usize
                };
                let card_w = ((content_w - 32.0 - ui_kit::COL_GAP * (cols.saturating_sub(1) as f32))
                    / cols as f32)
                    .max(220.0);

                let connected_indices: Vec<usize> = state
                    .sensors
                    .iter()
                    .enumerate()
                    .filter(|(_, s)| {
                        s.present
                            && (!s.is_3d_hall()
                                || s.mag_xyz_mt.is_some()
                                || s.scan_health_flags != registers::SCAN_FLAG_LIVE)
                    })
                    .map(|(i, _)| i)
                    .collect();

                if connected_indices.is_empty() {
                    ui.label(
                        RichText::new("No connected sensors detected yet — click Scan Bus.")
                            .size(12.0)
                            .color(text_muted),
                    );
                }

                let mut plane_req: Option<(usize, usize, u8)> = None;
                let mut range_req: Option<(usize, usize, u8)> = None;
                for chunk in connected_indices.chunks(cols) {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = ui_kit::COL_GAP;
                        for &idx in chunk {
                            let s = &state.sensors[idx];
                            let role_text = match s.role {
                                SensorRole::MotorBound { motor_slot } => {
                                    format!("Rotor · M{motor_slot}")
                                }
                                SensorRole::ExternalJoint => "Joint Output".to_string(),
                            };
                            let status_col = match s.health_status() {
                                SensorHealthStatus::Live => success,
                                SensorHealthStatus::ZeroFieldFault => warning,
                                SensorHealthStatus::Unresponsive => theme.error(),
                            };
                            Frame::new()
                                .fill(theme.base_100())
                                .stroke(Stroke::new(1.0, border))
                                .corner_radius(CornerRadius::same(7))
                                .inner_margin(Margin::same(10))
                                .show(ui, |ui| {
                                    let inner_card_w = (card_w - 22.0).max(150.0);
                                    ui.set_min_width(inner_card_w);
                                    ui.set_max_width(inner_card_w);
                                    ui.vertical(|ui| {
                                        ui.set_max_width(inner_card_w);
                                        ui.allocate_ui_with_layout(
                                            Vec2::new(inner_card_w, 0.0),
                                            egui::Layout::left_to_right(egui::Align::Center),
                                            |ui| {
                                                ui.label(
                                                    RichText::new(format!("S{}", s.slot))
                                                        .monospace()
                                                        .size(12.5)
                                                        .strong()
                                                        .color(status_col),
                                                );
                                                ui.label(
                                                    RichText::new(s.display_chip())
                                                        .size(12.5)
                                                        .strong()
                                                        .color(text_main),
                                                );
                                                let addr_label = if s.bus_addr_or_cs != 0 {
                                                    format!("0x{:02X}", s.bus_addr_or_cs)
                                                } else {
                                                    s.bus_tag.clone()
                                                };
                                                ui.label(
                                                    RichText::new(addr_label)
                                                        .monospace()
                                                        .size(10.5)
                                                        .color(text_muted),
                                                );
                                                ui.with_layout(
                                                    egui::Layout::right_to_left(
                                                        egui::Align::Center,
                                                    ),
                                                    |ui| {
                                                        ui.label(
                                                            RichText::new(role_text)
                                                                .size(10.0)
                                                                .strong()
                                                                .color(accent),
                                                        );
                                                        render_sensor_health_badge(ui, theme, s);
                                                    },
                                                );
                                            },
                                        );
                                        ui.add_space(4.0);
                                        ui.horizontal_wrapped(|ui| {
                                            if s.is_3d_hall() {
                                                let (x, y, z) = match s.mag_xyz_mt {
                                                    Some([x, y, z]) => (
                                                        format!("{x:+.1}"),
                                                        format!("{y:+.1}"),
                                                        format!("{z:+.1}"),
                                                    ),
                                                    None => (
                                                        "--".to_string(),
                                                        "--".to_string(),
                                                        "--".to_string(),
                                                    ),
                                                };
                                                ui.label(
                                                    RichText::new(format!(
                                                        "X {x}  Y {y}  Z {z} mT"
                                                    ))
                                                    .monospace()
                                                    .size(12.5)
                                                    .strong()
                                                    .color(text_main),
                                                );
                                                let mag_suffix = if !s.bus_detected {
                                                    "·  Not detected (unplugged)".to_string()
                                                } else if s.mag_field_mt > 0.1 {
                                                    let deg = s.angle_rad.to_degrees();
                                                    format!("·  |B| {:.1} mT  ·  {deg:+.1}°", s.mag_field_mt)
                                                } else {
                                                    "·  No magnet (0.0 mT)".to_string()
                                                };
                                                ui.label(
                                                    RichText::new(mag_suffix)
                                                    .monospace()
                                                    .size(10.5)
                                                    .color(if !s.bus_detected {
                                                        egui::Color32::from_rgb(235, 110, 110)
                                                    } else if s.mag_field_mt > 0.1 {
                                                        text_muted
                                                    } else {
                                                        egui::Color32::from_rgb(230, 175, 85)
                                                    }),
                                                );
                                                ui.add_space(6.0);
                                                ui.label(
                                                    RichText::new("Plane:")
                                                        .size(10.5)
                                                        .color(text_muted),
                                                );
                                                for (p_idx, p_lbl) in
                                                    [(0u8, "XY"), (1u8, "YZ"), (2u8, "XZ")]
                                                {
                                                    let active = s.angle_plane == p_idx;
                                                    if ui_kit::compact_button(
                                                        ui, theme, p_lbl, active,
                                                    )
                                                    .clicked()
                                                    {
                                                        plane_req = Some((idx, s.slot.min(3), p_idx));
                                                    }
                                                }
                                                ui.add_space(6.0);
                                                ui.label(
                                                    RichText::new("Range:")
                                                        .size(10.5)
                                                        .color(text_muted),
                                                );
                                                for (r_val, r_lbl) in
                                                    [(0x03u8, "High"), (0x00u8, "Low")]
                                                {
                                                    let active = (s.mag_range & 0x03) == r_val;
                                                    if ui_kit::compact_button(
                                                        ui, theme, r_lbl, active,
                                                    )
                                                    .on_hover_text(
                                                        "TMAG5273 magnetic range: High (±80 mT V1 / ±266 mT V2) vs Low (±40 mT V1 / ±133 mT V2)",
                                                    )
                                                    .clicked()
                                                    {
                                                        range_req = Some((idx, s.slot.min(3), r_val));
                                                    }
                                                }
                                            } else {
                                                let deg = s.angle_rad.to_degrees();
                                                ui.label(
                                                    RichText::new(format!("{deg:+.1}°"))
                                                        .monospace()
                                                        .size(14.0)
                                                        .strong()
                                                        .color(text_main),
                                                );
                                                ui.add_space(8.0);
                                                ui.label(
                                                    RichText::new(format!(
                                                        "{:.1} mT",
                                                        s.mag_field_mt
                                                    ))
                                                    .monospace()
                                                    .size(11.0)
                                                    .color(text_muted),
                                                );
                                            }
                                            if s.crc_errors > 0 {
                                                ui.label(
                                                    RichText::new(format!("CRC {}", s.crc_errors))
                                                        .monospace()
                                                        .size(10.5)
                                                        .color(warning),
                                                );
                                            }
                                        });
                                    });
                                });
                        }
                    });
                    ui.add_space(ui_kit::COL_GAP);
                }
                if let Some((idx, slot, p_idx)) = plane_req {
                    let node_id = state.active_node_id;
                    state.sensors[idx].angle_plane = p_idx;
                    let mut planes = [0u8; 4];
                    for ch in state.sensors.iter().take(4) {
                        planes[ch.slot.min(3)] = ch.angle_plane;
                    }
                    planes[slot] = p_idx;
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_SENSOR_ANGLE_PLANES,
                        data: planes.to_vec(),
                    });
                    state.dirty = true;
                }
                if let Some((idx, slot, r_val)) = range_req {
                    let node_id = state.active_node_id;
                    state.sensors[idx].mag_range = r_val & 0x03;
                    let mut ranges = [0x03u8; 4];
                    for ch in state.sensors.iter().take(4) {
                        ranges[ch.slot.min(3)] = ch.mag_range & 0x03;
                    }
                    ranges[slot] = r_val & 0x03;
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_SENSOR_MAG_RANGES,
                        data: ranges.to_vec(),
                    });
                    state.dirty = true;
                }

                // Show sensors physically detected by the board's live I2C scan
                // that are not yet assigned to any configured slot.
                let assigned_addrs: Vec<u8> = state
                    .sensors
                    .iter()
                    .filter(|s| s.bus_addr_or_cs != 0)
                    .map(|s| s.bus_addr_or_cs)
                    .collect();
                let unassigned: Vec<u8> = state
                    .scanned_bus_addrs
                    .iter()
                    .copied()
                    .filter(|a| (0x08..=0x7F).contains(a) && !assigned_addrs.contains(a))
                    .collect();
                if !unassigned.is_empty() {
                    ui.add_space(10.0);
                    ui.separator();
                    ui.add_space(6.0);
                    ui.label(
                        RichText::new("DETECTED ON BUS (UNASSIGNED)")
                            .size(10.0)
                            .strong()
                            .color(warning),
                    );
                    ui.add_space(4.0);
                    let mut assign_req: Option<(usize, u8)> = None;
                    for addr in unassigned {
                        let variant_name = match addr {
                            0x35 => "TMAG5273A",
                            0x22 => "TMAG5273B",
                            0x78 => "TMAG5273C",
                            0x44 => "TMAG5273D",
                            _ => "TMAG5273",
                        };
                        let first_empty = state
                            .sensors
                            .iter()
                            .position(|s| s.bus_addr_or_cs == 0);
                        Frame::new()
                            .fill(theme.base_100())
                            .stroke(Stroke::new(1.0, warning.gamma_multiply(0.5)))
                            .corner_radius(CornerRadius::same(6))
                            .inner_margin(Margin::same(8))
                            .show(ui, |ui| {
                                ui.horizontal_wrapped(|ui| {
                                    ui.spacing_mut().item_spacing = egui::vec2(6.0, 4.0);
                                    ui.label(
                                        RichText::new(format!("{variant_name}  0x{addr:02X}"))
                                            .monospace()
                                            .size(12.0)
                                            .strong()
                                            .color(text_main),
                                    );
                                    ui.add_space(8.0);
                                    for slot in 0..state.sensors.len().min(4) {
                                        let active = first_empty == Some(slot);
                                        if ui_kit::compact_button(
                                            ui,
                                            theme,
                                            &format!("Assign S{slot}"),
                                            active,
                                        )
                                        .clicked()
                                        {
                                            assign_req = Some((slot, addr));
                                        }
                                    }
                                });
                            });
                        ui.add_space(4.0);
                    }
                    if let Some((slot, addr)) = assign_req {
                        let node_id = state.active_node_id;
                        worker.send(WorkerCommand::WriteRegister {
                            node_id,
                            address: registers::MB_SENSOR0_TYPE + (slot as u16) * 4,
                            data: vec![2],
                        });
                        worker.send(WorkerCommand::WriteRegister {
                            node_id,
                            address: registers::MB_SENSOR0_BUS_ADDR + (slot as u16) * 4,
                            data: vec![addr],
                        });
                        if let Some(s) = state.sensors.get_mut(slot) {
                            s.sensor_type_id = 2;
                            s.bus_addr_or_cs = addr;
                            s.short_chip = "TMAG5273".to_string();
                            s.present = true;
                            s.bus_detected = true;
                        }
                        state.dirty = true;
                    }
                }
            });

            ui.add_space(14.0);

            render_external_sensors_section(
                state, ui, worker, theme, surface, border, text_main, text_muted, accent, success,
                warning, content_w,
            );

            ui.add_space(8.0);
        });

    action
}

/// Renders `JOINTS & DRIVE -> Motors` (motor specs, open-loop spin, alignment & diagnostics).
pub fn render_motors_setup(
    state: &mut CalibrationState,
    vector_scope: &mut VectorScopeState,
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

    if state.motors.is_empty() {
        state.motors.push(MotorSlotConfig::default_for(0));
    }
    if state.sensors.is_empty() {
        state.sensors.push(LiveSensorChannel::default_for(0));
    }
    if state.selected_motor_slot >= state.motors.len() {
        state.selected_motor_slot = 0;
    }

    let outer_w = (ui.available_width() - 4.0).max(260.0);
    let (cal_count, enabled_count) = state.aligned_enabled_counts();
    let subtitle = format!(
        "{enabled_count}/{} slots used · {cal_count} aligned",
        state.motors.len()
    );
    let save_label = if state.dirty {
        "Save to Board & Profile *"
    } else {
        "Save to Board & Profile"
    };
    let status_text = state.save_status.clone();
    let mut do_save = false;
    let mut do_continue = false;

    ui_kit::workspace_header(
        ui,
        theme,
        outer_w,
        "bolt",
        "Motors",
        &subtitle,
        if status_text.is_empty() {
            None
        } else {
            Some((status_text.as_str(), success))
        },
        |_ui| {},
    );
    let _ = (save_label, &mut do_save, &mut do_continue, &mut action);
    if do_save {
        state.save_board_and_profile(worker);
    }
    if do_continue {
        state.stop_open_loop(worker);
        action = CalibrationAction::ContinueToDrive;
    }

    ui.add_space(10.0);

    egui::ScrollArea::vertical()
        .id_salt("motors_setup_scroll")
        .auto_shrink([false, false])
        .show(ui, |ui| {
            let content_w = (ui.available_width() - 4.0).max(260.0);
            ui.set_max_width(content_w);

            render_motor_channel_rail(
                state, ui, worker, theme, surface, border, text_main, text_muted, success, warning,
                content_w,
            );

            ui.add_space(ui_kit::COL_GAP);

            let inner_surface = theme.base_100();
            ui_kit::two_column_split_with(
                ui,
                content_w,
                0.55,
                state,
                |state, ui, left_w| {
                    ui_kit::section_card(ui, theme, left_w, |ui, _inner_w| {
                        render_motor_bringup_pane(
                            state, ui, worker, theme, border, text_main, text_muted, accent,
                            success, warning,
                        );
                    });
                },
                |state, ui, right_w| {
                    ui_kit::section_card(ui, theme, right_w, |ui, _inner_w| {
                        render_motor_diagnostics_pane(
                            state, vector_scope, ui, theme, inner_surface, border, text_main,
                            text_muted, accent, success, warning,
                        );
                    });
                },
            );

            ui.add_space(8.0);
        });

    action
}

/// Legacy combined view kept for callers that invoke `render_calibration` directly.
#[allow(dead_code)]
pub fn render_calibration(
    state: &mut CalibrationState,
    vector_scope: &mut VectorScopeState,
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

    if !state.motors.is_empty() && state.selected_motor_slot >= state.motors.len() {
        state.selected_motor_slot = state.motors.len() - 1;
    }

    let outer_w = (ui.available_width() - 4.0).max(260.0);
    let (ready_count, enabled_count) = state.aligned_enabled_counts();
    let any_non_bldc = state
        .motors
        .iter()
        .any(|m| m.motor_type != MotorType::Bldc && m.motor_type != MotorType::None);
    let ready_word = if any_non_bldc { "ready" } else { "aligned" };
    let base_subtitle = if state.motors.is_empty() {
        "No motors configured yet · Add motors using the buttons below.".to_string()
    } else {
        format!(
            "{enabled_count}/{} motors enabled · {ready_count} {ready_word} · Configure motors, shaft encoders & external sensors.",
            state.motors.len()
        )
    };
    let subtitle = if state.save_status.is_empty() {
        base_subtitle
    } else {
        format!("{base_subtitle} · {}", state.save_status)
    };
    let save_label = if state.dirty {
        "Save to Board & Profile *"
    } else {
        "Save to Board & Profile"
    };
    let mut do_save = false;
    let mut do_continue = false;

    // Keep header height fixed (2 lines) so status updates never cause layout jump.
    let _ = (save_label, &mut do_save, &mut do_continue, &mut action);
    ui_kit::workspace_header(
        ui,
        theme,
        outer_w,
        "settings",
        "Motors & Hardware",
        &subtitle,
        None,
        |_| {},
    );
    if do_save {
        state.save_board_and_profile(worker);
    }
    if do_continue {
        state.stop_open_loop(worker);
        action = CalibrationAction::ContinueToDrive;
    }

    ui.add_space(10.0);

    egui::ScrollArea::vertical()
        .id_salt("board_setup_stacked_scroll")
        .auto_shrink([false, false])
        .show(ui, |ui| {
            let content_w = (ui.available_width() - 4.0).max(260.0);
            ui.set_max_width(content_w);

            render_motor_channel_rail(
                state, ui, worker, theme, surface, border, text_main, text_muted, success, warning,
                content_w,
            );

            ui.add_space(ui_kit::COL_GAP);

            if state.motors.is_empty() {
                render_empty_motors_card(
                    state, ui, worker, theme, border, text_main, text_muted, accent, content_w,
                );
            } else {
                let inner_surface = theme.base_100();
                let mut remove_requested_slot: Option<usize> = None;
                let selected_slot = state.selected_motor_slot.min(state.motors.len() - 1);
                let selected_phys_slot = state.motors[selected_slot].slot;
                ui_kit::two_column_split_with(
                    ui,
                    content_w,
                    0.52,
                    state,
                    |state, ui, left_w| {
                        ui_kit::section_card(ui, theme, left_w, |ui, _inner_w| {
                            if render_motor_bringup_pane(
                                state, ui, worker, theme, border, text_main, text_muted, accent,
                                success, warning,
                            ) {
                                remove_requested_slot = Some(selected_phys_slot);
                            }
                        });
                    },
                    |state, ui, right_w| {
                        ui_kit::section_card(ui, theme, right_w, |ui, _inner_w| {
                            render_motor_right_header(
                                state, ui, theme, border, text_main, text_muted, accent,
                            );
                            ui.add_space(10.0);
                            match state.right_tab {
                                BoardSetupRightTab::RotorSensor => {
                                    render_motor_rotor_sensor_pane(
                                        state, ui, worker, theme, inner_surface, border, text_main,
                                        text_muted, accent, success, warning,
                                    );
                                }
                                BoardSetupRightTab::MotorDiagnostics => {
                                    render_motor_diagnostics_pane(
                                        state, vector_scope, ui, theme, inner_surface, border, text_main,
                                        text_muted, accent, success, warning,
                                    );
                                }
                            }
                        });
                    },
                );
                if let Some(rm_slot) = remove_requested_slot {
                    state.remove_motor(rm_slot, worker);
                }
            }

            ui.add_space(14.0);

            render_external_sensors_section(
                state, ui, worker, theme, surface, border, text_main, text_muted, accent, success, warning,
                content_w,
            );

            ui.add_space(14.0);

            // =================================================================
            // SECTION 2b: 1D SENSOR LINEARIZATION LUT (0x03C0..=0x03CF)
            // =================================================================
            render_sensor_lut_section(
                state, ui, worker, theme, surface, border, text_main, text_muted, accent, success,
                warning, content_w,
            );

            ui.add_space(14.0);

            // =================================================================
            // SECTION 3: 1-CLICK AUTO-CALIBRATE WIZARD
            // =================================================================
            render_auto_calibrate_section(
                state, ui, worker, surface, border, text_main, text_muted, accent, success, warning,
                theme.error(),
            );

            ui.add_space(14.0);

            // =================================================================
            // SECTION 4: HOST-SIDE KINEMATIC MODEL FITTER
            // =================================================================
            render_kinematics_fit_section(
                state, ui, worker, surface, border, text_main, text_muted, accent, success, warning,
            );

            ui.add_space(8.0);
        });

    action
}

#[allow(clippy::too_many_arguments)]
fn render_empty_motors_card(
    state: &mut CalibrationState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    theme: &ThemeMode,
    border: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    accent: egui::Color32,
    content_w: f32,
) {
    let supported = state.driver_pool.supported_motor_types();
    let capacity_summary = state.driver_pool.remaining_capacity_summary(&[]);
    let mut add_requested: Option<MotorType> = None;

    ui_kit::section_card(ui, theme, content_w, |ui, _inner_w| {
        ui.add_space(6.0);
        ui.label(
            RichText::new("No Motors Configured")
                .size(16.0)
                .strong()
                .color(text_main),
        );
        ui.add_space(4.0);
        ui.label(
            RichText::new(format!(
                "Add a motor to automatically claim an available wiring port on this board. {capacity_summary}."
            ))
            .size(12.5)
            .color(text_muted),
        );
        ui.add_space(12.0);
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 8.0;
            for ty in &supported {
                let lbl = format!("+ Add {} Motor", motor_type_short_name(*ty));
                let btn = egui::Button::new(
                    RichText::new(lbl)
                        .size(12.5)
                        .strong()
                        .color(theme.primary_content()),
                )
                .fill(theme.primary())
                .stroke(Stroke::new(1.0, theme.primary()))
                .corner_radius(CornerRadius::same(6))
                .min_size(Vec2::new(132.0, 34.0));
                if ui.add(btn).clicked() {
                    add_requested = Some(*ty);
                }
            }
            if supported.is_empty() {
                ui.label(
                    RichText::new("This board does not expose any motor outputs.")
                        .size(12.0)
                        .color(accent),
                );
            }
        });
        ui.add_space(6.0);
    });

    if let Some(ty) = add_requested {
        state.add_motor(ty, worker);
    }
    let _ = border;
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
    _warning: egui::Color32,
    avail_w: f32,
) {
    let total = state.motors.len();
    let existing = state.active_allocations();
    let supported = state.driver_pool.supported_motor_types();
    let capacity_summary = state.driver_pool.remaining_capacity_summary(&existing);
    let quick_add_items: Vec<(MotorType, bool, Option<String>)> = supported
        .iter()
        .map(|&ty| {
            let can_add = state.driver_pool.can_allocate(ty, &existing);
            let reason = state.driver_pool.allocation_block_reason(ty, &existing);
            (ty, can_add, reason)
        })
        .collect();
    let mut add_requested: Option<MotorType> = None;

    let rail_h = 44.0;
    let show_cap_text = avail_w >= 760.0;
    let btns_est_w: f32 = quick_add_items
        .iter()
        .map(|(ty, _, _)| match ty {
            MotorType::Stepper => 90.0,
            MotorType::Bldc => 74.0,
            MotorType::Dc => 62.0,
            MotorType::None => 64.0,
        })
        .sum::<f32>()
        + (quick_add_items.len().saturating_sub(1) as f32 * 6.0);
    let cap_est_w = if show_cap_text {
        (capacity_summary.len() as f32 * 7.2 + 24.0).clamp(150.0, 260.0)
    } else {
        0.0
    };
    let right_w = (btns_est_w + cap_est_w + 16.0).min((avail_w * 0.56).max(160.0));
    let left_w = (avail_w - right_w - 10.0).max(140.0);

    let (full_rect, _) = ui.allocate_exact_size(Vec2::new(avail_w, rail_h), egui::Sense::hover());
    let left_rect = Rect::from_min_size(full_rect.min, Vec2::new(left_w, rail_h));
    let right_rect = Rect::from_min_size(
        Pos2::new(left_rect.right() + 10.0, full_rect.top()),
        Vec2::new((avail_w - left_w - 10.0).max(100.0), rail_h),
    );

    ui.scope_builder(UiBuilder::new().max_rect(left_rect), |ui| {
        if total == 0 {
            ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
                ui.label(
                    RichText::new("No motors added yet")
                        .size(12.5)
                        .color(text_muted),
                );
            });
        } else {
            let slot_gap = 8.0;
            let tab_w = ((left_w - slot_gap * (total.saturating_sub(1) as f32) - 2.0) / (total as f32))
                .floor()
                .clamp(132.0, 200.0);
            egui::ScrollArea::horizontal()
                .id_salt("motor_channel_rail_hscroll")
                .auto_shrink([false, true])
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = slot_gap;
                        for slot in 0..total {
                            let m = &state.motors[slot];
                            let phys_slot = m.slot;
                            let selected = state.selected_motor_slot == slot;
                            let port_lbl = m.port_label();
                            let type_lbl = motor_type_short_name(m.motor_type);
                            let sub_line = if m.motor_type == MotorType::Bldc && m.align_complete {
                                format!("{type_lbl} · {port_lbl} · Aligned")
                            } else {
                                format!("{type_lbl} · {port_lbl}")
                            };

                            let (rect, resp) =
                                ui.allocate_exact_size(Vec2::new(tab_w, 42.0), egui::Sense::click());
                            let fill = if selected {
                                theme.primary()
                            } else if resp.hovered() {
                                theme.base_300()
                            } else {
                                surface
                            };
                            let stroke_col = if selected {
                                theme.primary()
                            } else if m.align_complete
                                || (m.motor_type != MotorType::Bldc && m.motor_type != MotorType::None)
                            {
                                success
                            } else {
                                border
                            };

                            let painter = ui.painter().with_clip_rect(rect);
                            painter.rect_filled(rect, CornerRadius::same(7), fill);
                            painter.rect_stroke(
                                rect,
                                CornerRadius::same(7),
                                Stroke::new(1.0, stroke_col),
                                egui::StrokeKind::Inside,
                            );

                            let title_col = if selected {
                                theme.primary_content()
                            } else {
                                text_main
                            };
                            let sub_col = if selected {
                                theme.primary_content()
                            } else if m.align_complete {
                                success
                            } else {
                                text_muted
                            };

                            painter.text(
                                Pos2::new(rect.left() + 10.0, rect.top() + 7.0),
                                egui::Align2::LEFT_TOP,
                                format!("M{phys_slot} · {}", m.name),
                                egui::FontId::proportional(12.5),
                                title_col,
                            );
                            painter.text(
                                Pos2::new(rect.left() + 10.0, rect.top() + 24.0),
                                egui::Align2::LEFT_TOP,
                                sub_line,
                                egui::FontId::monospace(10.5),
                                sub_col,
                            );

                            if resp.clicked() && state.selected_motor_slot != slot {
                                state.stop_open_loop(worker);
                                state.selected_motor_slot = slot;
                                state.assign_motor_slot = phys_slot;
                            }
                        }
                    });
                });
        }
    });

    // Right: pinned typed quick-add buttons flush right, with capacity summary to their left
    ui.scope_builder(UiBuilder::new().max_rect(right_rect), |ui| {
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            ui.spacing_mut().item_spacing.x = 6.0;
            for (ty, can_add, reason) in quick_add_items.iter().rev() {
                let lbl = format!("+ {}", motor_type_short_name(*ty));
                let btn = egui::Button::new(
                    RichText::new(lbl)
                        .size(12.0)
                        .strong()
                        .color(if *can_add { theme.primary() } else { text_muted }),
                )
                .fill(if *can_add { theme.base_100() } else { surface })
                .stroke(Stroke::new(1.0, if *can_add { theme.primary() } else { border }))
                .corner_radius(CornerRadius::same(6))
                .min_size(Vec2::new(56.0, 32.0));
                let resp = ui.add_enabled(*can_add, btn);
                if let Some(tip) = reason {
                    resp.on_disabled_hover_text(tip);
                } else if resp.clicked() {
                    add_requested = Some(*ty);
                }
            }
            if show_cap_text {
                ui.add_space(4.0);
                ui.label(
                    RichText::new(&capacity_summary)
                        .monospace()
                        .size(11.0)
                        .color(text_muted),
                );
            }
        });
    });

    if let Some(ty) = add_requested {
        state.add_motor(ty, worker);
    }
}

#[allow(clippy::too_many_arguments)]
fn render_motor_right_header(
    state: &mut CalibrationState,
    ui: &mut Ui,
    theme: &ThemeMode,
    border: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    accent: egui::Color32,
) {
    let slot = state.selected_motor_slot.min(state.motors.len().saturating_sub(1));
    let motor_type = state.motors[slot].motor_type;
    let (sensor_tab_lbl, diag_tab_lbl) = match motor_type {
        MotorType::Bldc => (
            format!("M{slot} Rotor Sensor"),
            format!("M{slot} FOC Diagnostics"),
        ),
        MotorType::Dc => (
            format!("M{slot} Shaft Encoder"),
            format!("M{slot} DC Diagnostics"),
        ),
        MotorType::Stepper => (
            format!("M{slot} Shaft Encoder"),
            format!("M{slot} Stepper Diagnostics"),
        ),
        MotorType::None => (
            format!("M{slot} Sensor Port"),
            format!("M{slot} Diagnostics"),
        ),
    };
    let pane_w = ui.available_width().max(200.0);
    let sp = ui.spacing().item_spacing.x;
    let btn_w = ((pane_w - sp - 2.0) / 2.0).floor().max(96.0);
    ui.horizontal(|ui| {
        for (tab, label) in [
            (BoardSetupRightTab::RotorSensor, sensor_tab_lbl),
            (BoardSetupRightTab::MotorDiagnostics, diag_tab_lbl),
        ] {
            let active = state.right_tab == tab;
            let btn = egui::Button::new(
                RichText::new(label)
                    .size(12.0)
                    .strong()
                    .color(if active { accent } else { text_muted }),
            )
            .fill(if active { theme.base_100() } else { egui::Color32::TRANSPARENT })
            .stroke(Stroke::new(1.0, if active { accent } else { border }))
            .corner_radius(CornerRadius::same(6));
            if ui.add_sized([btn_w, 30.0], btn).clicked() {
                state.right_tab = tab;
            }
        }
    });
    let _ = text_main;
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
) -> bool {
    let slot = state.selected_motor_slot.min(state.motors.len().saturating_sub(1));
    let phys_slot = state.motors[slot].slot;
    let active_node = state.active_node_id;
    let pane_w = ui.available_width().max(240.0);
    let has_encoder = state.motor_has_physical_encoder(slot);
    let port_label = state.motors[slot].port_label();
    let mut remove_requested = false;

    ui.horizontal(|ui| {
        ui.label(
            RichText::new(format!("M{phys_slot}"))
                .monospace()
                .size(14.5)
                .strong()
                .color(accent),
        );
        let name_edit = egui::TextEdit::singleline(&mut state.motors[slot].name)
            .desired_width((pane_w * 0.28).clamp(84.0, 148.0))
            .font(egui::FontId::proportional(14.5));
        if ui.add(name_edit).changed() {
            state.dirty = true;
        }
        ui.label(
            RichText::new(format!("· {port_label}"))
                .monospace()
                .size(11.5)
                .color(text_muted),
        );

        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let rm_btn = egui::Button::new(
                RichText::new("Remove").size(11.5).color(theme.error()),
            )
            .fill(theme.base_100())
            .stroke(Stroke::new(1.0, border))
            .corner_radius(CornerRadius::same(5));
            if ui
                .add_sized([66.0, 26.0], rm_btn)
                .on_hover_text("Remove this motor and free its wiring port")
                .clicked()
            {
                remove_requested = true;
            }
        });
    });

    ui.add_space(6.0);

    let current_ty = state.motors[slot].motor_type;
    let existing_allocs = state.active_allocations();
    let switchable_types: Vec<MotorType> = [MotorType::Bldc, MotorType::Dc, MotorType::Stepper]
        .into_iter()
        .filter(|&ty| ty == current_ty || state.driver_pool.can_change_type(slot, ty, &existing_allocs))
        .collect();
    let mut pending_type_change: Option<MotorType> = None;

    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new("Motor Type:").size(12.0).color(text_muted));
        if switchable_types.len() > 1 {
            let mut selected_ty = current_ty;
            egui::ComboBox::from_id_salt(format!("motor_type_cb_{slot}"))
                .selected_text(motor_type_short_name(current_ty))
                .width(124.0)
                .show_ui(ui, |ui| {
                    for &ty in &switchable_types {
                        if ui
                            .selectable_value(&mut selected_ty, ty, motor_type_short_name(ty))
                            .changed()
                        {
                            pending_type_change = Some(ty);
                        }
                    }
                });
        } else {
            ui.label(
                RichText::new(motor_type_short_name(current_ty))
                    .monospace()
                    .size(12.0)
                    .strong()
                    .color(text_main),
            );
        }

        ui.label(
            RichText::new(format!("· Wiring: {port_label}"))
                .monospace()
                .size(11.5)
                .color(text_muted),
        );
    });
    if let Some(next_ty) = pending_type_change {
        state.change_motor_type(slot, next_ty, worker);
    }

    ui.add_space(4.0);
    let sensor_field_lbl = if state.motors[slot].motor_type == MotorType::Bldc {
        "Rotor Sensor:"
    } else {
        "Shaft Encoder:"
    };
    ui.horizontal(|ui| {
        ui.label(RichText::new(sensor_field_lbl).size(11.5).color(text_muted));
        ui.label(
            RichText::new(&state.motors[slot].assigned_sensor_label)
                .monospace()
                .size(11.5)
                .color(if has_encoder { accent } else { text_muted }),
        );
    });
    ui.add_space(10.0);

    let active_motor_type = state.motors[slot].motor_type;

    // =========================================================================
    // MOTOR TYPE BRANCHING — STRICTLY HIDE IRRELEVANT BLDC FIELDS ON DC/STEPPER
    // =========================================================================
    match active_motor_type {
        MotorType::None => {
            Frame::new()
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::symmetric(12, 10))
                .show(ui, |ui| {
                    ui.label(
                        RichText::new("Slot Unassigned (MotorType::None)")
                            .size(12.5)
                            .strong()
                            .color(text_main),
                    );
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new(
                            "This half-bridge channel claims 0 half-bridges and is idle. Choose BLDC, DC, or Stepper in the Motor Type selector above to activate it.",
                        )
                        .size(11.5)
                        .color(text_muted),
                    );
                });
        }
        MotorType::Bldc => {
            if !state.motors[slot].has_per_phase_shunts {
                Frame::new()
                    .fill(theme.base_100())
                    .stroke(Stroke::new(1.0, warning))
                    .corner_radius(CornerRadius::same(6))
                    .inner_margin(Margin::symmetric(10, 6))
                    .show(ui, |ui| {
                        ui.label(
                            RichText::new(
                                "This output port runs BLDC in Voltage / Total-Current mode (no per-phase current shunts).",
                            )
                            .size(11.0)
                            .color(warning),
                        );
                    });
                ui.add_space(8.0);
            }

            let mut changed = false;
            ui.scope(|ui| {
                egui::Grid::new(format!("m_basic_grid_{slot}"))
                    .num_columns(2)
                    .spacing([14.0, 8.0])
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

                        ui.label(RichText::new("Alignment Voltage").size(12.5).color(text_muted));
                        ui.horizontal(|ui| {
                            ui.spacing_mut().slider_width = (pane_w - 190.0).clamp(110.0, 220.0);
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

                ui.add_space(6.0);
                let adv_lbl = if state.show_advanced_driver {
                    "Hide motor specs (R, L, KV)"
                } else {
                    "Show motor specs (R, L, KV)"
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
                        .spacing([10.0, 8.0])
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
                            ui.end_row();
                        });
                }
            });

            if changed {
                state.dirty = true;
                let m = &state.motors[slot];
                worker.send(WorkerCommand::WriteMotorSlotConfig {
                    node_id: active_node,
                    motor_slot: slot,
                    pole_pairs: m.pole_pairs,
                    phase_resistance: m.phase_resistance,
                    phase_inductance: m.phase_inductance_mh * 1e-3,
                    kv_rating: m.kv_rating,
                    voltage_align: m.voltage_align,
                    pwm_frequency_hz: m.pwm_frequency_hz,
                });
            }

            ui.add_space(12.0);
            ui.separator();
            ui.add_space(12.0);

            // OPEN-LOOP TEST SPIN (DEADMAN HOLD)
            let is_spinning = state.active_open_loop_motor == Some(slot);
            ui.label(
                RichText::new("Open-Loop Test Spin")
                    .size(14.5)
                    .strong()
                    .color(text_main),
            );
            let status = if is_spinning {
                if state.active_open_loop_dir < 0 {
                    "Spinning CCW — watch Rotor & External dials"
                } else {
                    "Spinning CW — watch Rotor & External dials"
                }
            } else {
                "Hold CCW / CW to spin & verify encoder response"
            };
            ui.label(
                RichText::new(status)
                    .size(11.5)
                    .color(if is_spinning { accent } else { text_muted }),
            );
            ui.add_space(8.0);

            let mut desired_dir: i8 = 0;
            ui.scope(|ui| {
                egui::Grid::new(format!("m_ol_sliders_{slot}"))
                    .num_columns(2)
                    .spacing([12.0, 8.0])
                    .show(ui, |ui| {
                        ui.label(RichText::new("Drive Voltage").size(12.5).color(text_muted));
                        ui.horizontal(|ui| {
                            ui.spacing_mut().slider_width = (pane_w - 195.0).clamp(96.0, 210.0);
                            ui.add(
                                egui::Slider::new(&mut state.open_loop_voltage, 0.5..=6.0)
                                    .step_by(0.1)
                                    .suffix(" V"),
                            );
                        });
                        ui.end_row();

                        ui.label(RichText::new("Test Speed").size(12.5).color(text_muted));
                        ui.horizontal(|ui| {
                            ui.spacing_mut().slider_width = (pane_w - 195.0).clamp(96.0, 210.0);
                            ui.add(
                                egui::Slider::new(&mut state.open_loop_speed, 0.5..=15.0)
                                    .step_by(0.5)
                                    .suffix(" rad/s"),
                            );
                        });
                        ui.end_row();
                    });

                ui.add_space(10.0);

                let sp = ui.spacing().item_spacing.x;
                let stop_w = 78.0;
                let dir_w = ((pane_w - stop_w - sp * 2.0 - 2.0) / 2.0).floor().max(72.0);
                ui.horizontal(|ui| {
                    let ccw_active = is_spinning && state.active_open_loop_dir == -1;
                    let ccw_btn = egui::Button::new(
                        RichText::new("Hold CCW")
                            .size(12.0)
                            .strong()
                            .color(if ccw_active { theme.primary_content() } else { text_main }),
                    )
                    .fill(if ccw_active { accent } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if ccw_active { accent } else { border }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([dir_w, 36.0], ccw_btn).is_pointer_button_down_on() {
                        desired_dir = -1;
                    }

                    let stop_btn = egui::Button::new(
                        RichText::new("STOP").size(12.0).strong().color(theme.error()),
                    )
                    .fill(theme.base_100())
                    .stroke(Stroke::new(1.0, theme.error()))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([stop_w, 36.0], stop_btn).clicked() {
                        desired_dir = 0;
                        state.stop_open_loop(worker);
                    }

                    let cw_active = is_spinning && state.active_open_loop_dir == 1;
                    let cw_btn = egui::Button::new(
                        RichText::new("Hold CW")
                            .size(12.0)
                            .strong()
                            .color(if cw_active { theme.primary_content() } else { text_main }),
                    )
                    .fill(if cw_active { accent } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if cw_active { accent } else { border }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([dir_w, 36.0], cw_btn).is_pointer_button_down_on() {
                        desired_dir = 1;
                    }
                });
            });

            if desired_dir != 0 {
                if state.active_open_loop_motor != Some(slot) || state.active_open_loop_dir != desired_dir {
                    state.active_open_loop_motor = Some(slot);
                    state.active_open_loop_dir = desired_dir;
                    state.jog_active = desired_dir;
                    worker.send(WorkerCommand::DriveOpenLoop {
                        node_id: active_node,
                        motor_slot: slot,
                        voltage: state.open_loop_voltage,
                        velocity_rad_s: state.open_loop_speed * (desired_dir as f32),
                    });
                }
            } else if state.active_open_loop_motor == Some(slot) && state.active_open_loop_dir != 0 {
                state.stop_open_loop(worker);
            }

            ui.add_space(12.0);
            ui.separator();
            ui.add_space(12.0);

            // ELECTRICAL AUTO-ALIGNMENT (BLDC ONLY)
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("Electrical Auto-Alignment")
                        .size(14.5)
                        .strong()
                        .color(text_main),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    let (badge, col) = if !has_encoder {
                        ("Skipped (Sensorless)", text_muted)
                    } else if state.motors[slot].align_complete {
                        ("Aligned", success)
                    } else if state.motors[slot].align_in_progress {
                        ("Aligning...", warning)
                    } else {
                        ("Not aligned", text_muted)
                    };
                    ui.label(RichText::new(badge).size(11.5).strong().color(col));
                });
            });
            ui.add_space(6.0);

            if !has_encoder {
                ui.label(
                    RichText::new(format!(
                        "No physical rotor encoder is configured for this motor. Select an encoder in the M{phys_slot} Rotor Sensor panel to enable electrical alignment, or continue in Open-Loop / Sensorless mode."
                    ))
                    .size(11.5)
                    .color(text_muted),
                );
            } else {
                ui.scope(|ui| {
                    ui.checkbox(
                        &mut state.safety_gate_confirmed,
                        RichText::new("Motor shaft is unobstructed and safe to spin freely")
                            .size(12.0)
                            .color(text_main),
                    );
                    ui.add_space(8.0);

                    ui.horizontal_wrapped(|ui| {
                        let align_enabled =
                            state.safety_gate_confirmed && !state.motors[slot].align_in_progress;
                        let align_label = if state.motors[slot].align_in_progress {
                            "Aligning..."
                        } else if state.motors[slot].align_complete {
                            "Re-Run Alignment"
                        } else {
                            "Run Auto-Alignment"
                        };
                        let align_btn = egui::Button::new(
                            RichText::new(align_label)
                                .size(12.5)
                                .strong()
                                .color(if align_enabled { theme.primary_content() } else { text_muted }),
                        )
                        .fill(if align_enabled { theme.primary() } else { theme.base_100() })
                        .stroke(Stroke::new(1.0, if align_enabled { theme.primary() } else { border }))
                        .corner_radius(CornerRadius::same(6));

                        if ui.add_enabled(align_enabled, align_btn).clicked() {
                            state.stop_open_loop(worker);
                            state.motors[slot].align_in_progress = true;
                            state.align_in_progress = true;
                            worker.send(WorkerCommand::TriggerSlotAlignment {
                                node_id: active_node,
                                motor_slot: slot,
                                expected_pole_pairs: state.motors[slot].pole_pairs,
                                align_voltage: state.motors[slot].voltage_align,
                            });
                        }

                        let m = &state.motors[slot];
                        if m.align_complete {
                            let dir_str = if m.direction >= 0 { "CW (+1)" } else { "CCW (-1)" };
                            ui.label(
                                RichText::new(format!(
                                    "Zero {:.1}° · {} · {} PP",
                                    m.zero_angle_rad.to_degrees(),
                                    dir_str,
                                    m.validated_pole_pairs
                                ))
                                .monospace()
                                .size(11.5)
                                .color(success),
                            );
                        }
                    });
                });
            }
        }
        MotorType::Dc => {
            // BRUSHED DC H-BRIDGE CONTROLS (NO Pole Pairs / Align Voltage / Auto-Alignment!)
            let mut changed = false;
            ui.scope(|ui| {
                egui::Grid::new(format!("m_dc_grid_{slot}"))
                    .num_columns(2)
                    .spacing([14.0, 8.0])
                    .show(ui, |ui| {
                        ui.label(RichText::new("Motor Direction").size(12.5).color(text_muted));
                        ui.horizontal(|ui| {
                            let inv = state.motors[slot].polarity_inverted;
                            if ui_kit::compact_button(ui, theme, "Forward (CW)", !inv).clicked() && inv {
                                state.motors[slot].polarity_inverted = false;
                                state.motors[slot].direction = 1;
                                changed = true;
                                worker.send(WorkerCommand::WriteRegister {
                                    node_id: active_node,
                                    address: registers::MB_SENSOR_DIRECTION,
                                    data: vec![1u8],
                                });
                            }
                            if ui_kit::compact_button(ui, theme, "Reverse (CCW)", inv).clicked() && !inv {
                                state.motors[slot].polarity_inverted = true;
                                state.motors[slot].direction = -1;
                                changed = true;
                                worker.send(WorkerCommand::WriteRegister {
                                    node_id: active_node,
                                    address: registers::MB_SENSOR_DIRECTION,
                                    data: vec![(-1i8) as u8],
                                });
                            }
                        });
                        ui.end_row();
                        ui.label(RichText::new("Disable Mode").size(12.5).color(text_muted));
                        ui.horizontal(|ui| {
                            let is_brake = state.motors[slot].disable_mode == 1;
                            if ui_kit::compact_button(ui, theme, "Coast (Hi-Z)", !is_brake)
                                .on_hover_text("High-impedance freewheeling when disabled (default). Safety fault disarms always Coast.")
                                .clicked()
                                && is_brake
                            {
                                state.motors[slot].disable_mode = 0;
                                changed = true;
                                worker.send(WorkerCommand::WriteRegister {
                                    node_id: active_node,
                                    address: registers::MB_DISABLE_MODES + slot as u16,
                                    data: vec![0u8],
                                });
                            }
                            if ui_kit::compact_button(ui, theme, "Brake (Short)", is_brake)
                                .on_hover_text("Slow-decay low-side short-brake when disabled (IN1=1, IN2=1 on DRV8411A). Safety fault disarms always Coast.")
                                .clicked()
                                && !is_brake
                            {
                                state.motors[slot].disable_mode = 1;
                                changed = true;
                                worker.send(WorkerCommand::WriteRegister {
                                    node_id: active_node,
                                    address: registers::MB_DISABLE_MODES + slot as u16,
                                    data: vec![1u8],
                                });
                            }
                        });
                        ui.end_row();
                    });

                ui.add_space(6.0);
                let adv_lbl = if state.show_advanced_driver {
                    "Hide motor specs (R, L)"
                } else {
                    "Show motor specs (R, L)"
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
                    egui::Grid::new(format!("m_dc_adv_{slot}"))
                        .num_columns(4)
                        .spacing([10.0, 8.0])
                        .show(ui, |ui| {
                            ui.label(RichText::new("Armature R").size(12.0).color(text_muted));
                            if ui
                                .add(
                                    egui::DragValue::new(&mut state.motors[slot].phase_resistance)
                                        .range(0.05..=100.0)
                                        .speed(0.05)
                                        .suffix(" Ohm"),
                                )
                                .changed()
                            {
                                changed = true;
                            }
                            ui.label(RichText::new("Armature L").size(12.0).color(text_muted));
                            if ui
                                .add(
                                    egui::DragValue::new(&mut state.motors[slot].phase_inductance_mh)
                                        .range(0.01..=50.0)
                                        .speed(0.02)
                                        .suffix(" mH"),
                                )
                                .changed()
                            {
                                changed = true;
                            }
                            ui.end_row();
                        });
                }
            });

            if changed {
                state.dirty = true;
                let m = &state.motors[slot];
                worker.send(WorkerCommand::WriteMotorSlotConfig {
                    node_id: active_node,
                    motor_slot: slot,
                    pole_pairs: 1,
                    phase_resistance: m.phase_resistance,
                    phase_inductance: m.phase_inductance_mh * 1e-3,
                    kv_rating: m.kv_rating,
                    voltage_align: 0.0,
                    pwm_frequency_hz: m.pwm_frequency_hz,
                });
            }

            ui.add_space(12.0);
            ui.separator();
            ui.add_space(12.0);

            // DC H-Bridge Voltage Test Spin
            let is_spinning = state.active_open_loop_motor == Some(slot);
            ui.label(
                RichText::new("DC H-Bridge Test Spin")
                    .size(14.5)
                    .strong()
                    .color(text_main),
            );
            ui.label(
                RichText::new(
                    "Hold Reverse / Forward to test H-bridge duty & polarity. Release to brake/coast.",
                )
                .size(11.5)
                .color(if is_spinning { accent } else { text_muted }),
            );
            ui.add_space(8.0);

            let mut desired_dir: i8 = 0;
            ui.scope(|ui| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Test Voltage").size(12.5).color(text_muted));
                    ui.spacing_mut().slider_width = (pane_w - 195.0).clamp(96.0, 220.0);
                    ui.add(
                        egui::Slider::new(&mut state.motors[slot].dc_test_voltage, 0.5..=12.0)
                            .step_by(0.1)
                            .suffix(" V"),
                    );
                });
                ui.add_space(10.0);

                let sp = ui.spacing().item_spacing.x;
                let stop_w = 78.0;
                let dir_w = ((pane_w - stop_w - sp * 2.0 - 2.0) / 2.0).floor().max(72.0);
                ui.horizontal(|ui| {
                    let rev_active = is_spinning && state.active_open_loop_dir == -1;
                    let rev_btn = egui::Button::new(
                        RichText::new("Hold Reverse")
                            .size(12.0)
                            .strong()
                            .color(if rev_active { theme.primary_content() } else { text_main }),
                    )
                    .fill(if rev_active { accent } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if rev_active { accent } else { border }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([dir_w, 36.0], rev_btn).is_pointer_button_down_on() {
                        desired_dir = -1;
                    }

                    let stop_btn = egui::Button::new(
                        RichText::new("STOP").size(12.0).strong().color(theme.error()),
                    )
                    .fill(theme.base_100())
                    .stroke(Stroke::new(1.0, theme.error()))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([stop_w, 36.0], stop_btn).clicked() {
                        desired_dir = 0;
                        state.stop_open_loop(worker);
                    }

                    let fwd_active = is_spinning && state.active_open_loop_dir == 1;
                    let fwd_btn = egui::Button::new(
                        RichText::new("Hold Forward")
                            .size(12.0)
                            .strong()
                            .color(if fwd_active { theme.primary_content() } else { text_main }),
                    )
                    .fill(if fwd_active { accent } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if fwd_active { accent } else { border }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([dir_w, 36.0], fwd_btn).is_pointer_button_down_on() {
                        desired_dir = 1;
                    }
                });
            });

            if desired_dir != 0 {
                if state.active_open_loop_motor != Some(slot) || state.active_open_loop_dir != desired_dir {
                    let pol = if state.motors[slot].polarity_inverted { -1.0 } else { 1.0 };
                    let v = state.motors[slot].dc_test_voltage;
                    state.active_open_loop_motor = Some(slot);
                    state.active_open_loop_dir = desired_dir;
                    state.jog_active = desired_dir;
                    worker.send(WorkerCommand::DriveOpenLoop {
                        node_id: active_node,
                        motor_slot: slot,
                        voltage: v,
                        velocity_rad_s: (v * 1.5) * (desired_dir as f32) * pol,
                    });
                }
            } else if state.active_open_loop_motor == Some(slot) && state.active_open_loop_dir != 0 {
                state.stop_open_loop(worker);
            }

            ui.add_space(12.0);
            Frame::new()
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::symmetric(10, 8))
                .show(ui, |ui| {
                    ui.label(
                        RichText::new(
                            "Brushed DC H-bridge drive requires no BLDC pole-pair alignment. Optionally bind a shaft encoder on the right for closed-loop velocity or position control.",
                        )
                        .size(11.0)
                        .color(text_muted),
                    );
                });
        }
        MotorType::Stepper => {
            // STEPPER CONTROLS (NO Pole Pairs / Align Voltage / BLDC Auto-Alignment!)
            let mut changed = false;
            ui.scope(|ui| {
                egui::Grid::new(format!("m_stepper_grid_{slot}"))
                    .num_columns(2)
                    .spacing([14.0, 8.0])
                    .show(ui, |ui| {
                        ui.label(RichText::new("Full Steps / Rev").size(12.5).color(text_muted));
                        ui.horizontal(|ui| {
                            if ui
                                .add(
                                    egui::DragValue::new(&mut state.motors[slot].full_steps_per_rev)
                                        .range(12..=1600)
                                        .speed(1.0),
                                )
                                .changed()
                            {
                                changed = true;
                            }
                            for (lbl, stp) in [("200 (1.8°)", 200u16), ("400 (0.9°)", 400)] {
                                let act = state.motors[slot].full_steps_per_rev == stp;
                                if ui_kit::compact_button(ui, theme, lbl, act).clicked() {
                                    state.motors[slot].full_steps_per_rev = stp;
                                    changed = true;
                                }
                            }
                        });
                        ui.end_row();

                        ui.label(RichText::new("Run Current").size(12.5).color(text_muted));
                        ui.horizontal(|ui| {
                            ui.spacing_mut().slider_width = (pane_w - 190.0).clamp(110.0, 220.0);
                            if ui
                                .add(
                                    egui::Slider::new(&mut state.motors[slot].stepper_run_current_a, 0.2..=4.0)
                                        .step_by(0.05)
                                        .suffix(" A"),
                                )
                                .changed()
                            {
                                changed = true;
                                worker.send(WorkerCommand::WriteRegister {
                                    node_id: active_node,
                                    address: registers::REG_CURRENT_LIMIT,
                                    data: state.motors[slot].stepper_run_current_a.to_le_bytes().to_vec(),
                                });
                            }
                        });
                        ui.end_row();
                    });

                ui.add_space(6.0);
                let adv_lbl = if state.show_advanced_driver {
                    "Hide coil specs (R, L)"
                } else {
                    "Show coil specs (R, L)"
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
                    egui::Grid::new(format!("m_stp_adv_{slot}"))
                        .num_columns(4)
                        .spacing([10.0, 8.0])
                        .show(ui, |ui| {
                            ui.label(RichText::new("Coil R").size(12.0).color(text_muted));
                            if ui
                                .add(
                                    egui::DragValue::new(&mut state.motors[slot].phase_resistance)
                                        .range(0.1..=50.0)
                                        .speed(0.05)
                                        .suffix(" Ohm"),
                                )
                                .changed()
                            {
                                changed = true;
                            }
                            ui.label(RichText::new("Coil L").size(12.0).color(text_muted));
                            if ui
                                .add(
                                    egui::DragValue::new(&mut state.motors[slot].phase_inductance_mh)
                                        .range(0.1..=50.0)
                                        .speed(0.05)
                                        .suffix(" mH"),
                                )
                                .changed()
                            {
                                changed = true;
                            }
                            ui.end_row();
                        });
                }
            });

            if changed {
                state.dirty = true;
                let m = &state.motors[slot];
                worker.send(WorkerCommand::WriteMotorSlotConfig {
                    node_id: active_node,
                    motor_slot: slot,
                    pole_pairs: (m.full_steps_per_rev / 4).max(1),
                    phase_resistance: m.phase_resistance,
                    phase_inductance: m.phase_inductance_mh * 1e-3,
                    kv_rating: m.kv_rating,
                    voltage_align: 0.0,
                    pwm_frequency_hz: m.pwm_frequency_hz,
                });
            }

            ui.add_space(12.0);
            ui.separator();
            ui.add_space(12.0);

            // Stepper Step Jog Test
            let is_spinning = state.active_open_loop_motor == Some(slot);
            ui.label(
                RichText::new("Stepper Step Jog")
                    .size(14.5)
                    .strong()
                    .color(text_main),
            );
            ui.label(
                RichText::new("Hold Step CCW / CW to microstep coils, or nudge by a fixed step count.")
                    .size(11.5)
                    .color(if is_spinning { accent } else { text_muted }),
            );
            ui.add_space(8.0);

            let mut desired_dir: i8 = 0;
            ui.scope(|ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new("Step Size:").size(12.0).color(text_muted));
                    for stp in [10i32, 50, 200] {
                        let act = state.motors[slot].stepper_jog_steps == stp;
                        if ui_kit::compact_button(ui, theme, &format!("{stp} stp"), act).clicked() {
                            state.motors[slot].stepper_jog_steps = stp;
                        }
                    }
                });
                ui.add_space(8.0);

                let sp = ui.spacing().item_spacing.x;
                let stop_w = 78.0;
                let dir_w = ((pane_w - stop_w - sp * 2.0 - 2.0) / 2.0).floor().max(72.0);
                ui.horizontal(|ui| {
                    let ccw_active = is_spinning && state.active_open_loop_dir == -1;
                    let ccw_btn = egui::Button::new(
                        RichText::new("Hold Step CCW")
                            .size(12.0)
                            .strong()
                            .color(if ccw_active { theme.primary_content() } else { text_main }),
                    )
                    .fill(if ccw_active { accent } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if ccw_active { accent } else { border }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([dir_w, 36.0], ccw_btn).is_pointer_button_down_on() {
                        desired_dir = -1;
                    }

                    let stop_btn = egui::Button::new(
                        RichText::new("STOP").size(12.0).strong().color(theme.error()),
                    )
                    .fill(theme.base_100())
                    .stroke(Stroke::new(1.0, theme.error()))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([stop_w, 36.0], stop_btn).clicked() {
                        desired_dir = 0;
                        state.stop_open_loop(worker);
                    }

                    let cw_active = is_spinning && state.active_open_loop_dir == 1;
                    let cw_btn = egui::Button::new(
                        RichText::new("Hold Step CW")
                            .size(12.0)
                            .strong()
                            .color(if cw_active { theme.primary_content() } else { text_main }),
                    )
                    .fill(if cw_active { accent } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if cw_active { accent } else { border }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([dir_w, 36.0], cw_btn).is_pointer_button_down_on() {
                        desired_dir = 1;
                    }
                });
            });

            if desired_dir != 0 {
                if state.active_open_loop_motor != Some(slot) || state.active_open_loop_dir != desired_dir {
                    let stp_per_rev = state.motors[slot].full_steps_per_rev.max(1) as f32;
                    let jog_rad_s = (state.motors[slot].stepper_jog_steps as f32 / stp_per_rev) * TAU;
                    state.active_open_loop_motor = Some(slot);
                    state.active_open_loop_dir = desired_dir;
                    state.jog_active = desired_dir;
                    worker.send(WorkerCommand::DriveOpenLoop {
                        node_id: active_node,
                        motor_slot: slot,
                        voltage: state.open_loop_voltage,
                        velocity_rad_s: jog_rad_s.clamp(1.0, 12.0) * (desired_dir as f32),
                    });
                }
            } else if state.active_open_loop_motor == Some(slot) && state.active_open_loop_dir != 0 {
                state.stop_open_loop(worker);
            }

            ui.add_space(12.0);
            Frame::new()
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::symmetric(10, 8))
                .show(ui, |ui| {
                    ui.label(
                        RichText::new(
                            "Stepper slots step via dual H-bridge coils or indexed STEP/DIR without BLDC pole-pair electrical alignment. Optionally attach a shaft encoder on the right for stall detection or closed-loop holding.",
                        )
                        .size(11.0)
                        .color(text_muted),
                    );
                });
        }
    }

    // =========================================================================
    // COLLAPSED BY DEFAULT: HARDWARE MAPPING (Driver IC, Half-Bridge Slice, Stage)
    // =========================================================================
    ui.add_space(12.0);
    ui.separator();
    ui.add_space(8.0);
    let hw_toggle_lbl = if state.show_hardware_mapping {
        "v Hardware Mapping (driver & port details)"
    } else {
        "> Hardware Mapping (driver & port details)"
    };
    if ui
        .add(
            egui::Button::new(RichText::new(hw_toggle_lbl).size(11.5).strong().color(text_muted))
                .fill(egui::Color32::TRANSPARENT)
                .stroke(Stroke::NONE),
        )
        .clicked()
    {
        state.show_hardware_mapping = !state.show_hardware_mapping;
    }

    if state.show_hardware_mapping {
        ui.add_space(6.0);
        let m = &state.motors[slot];
        let alloc = m.allocation.clone();
        let stage_info = alloc.as_ref().and_then(|a| state.driver_pool.stage_for(a));
        let port_lbl = m.port_label();
        let driver_ic_lbl = stage_info
            .map(|s| s.driver_ic.as_str())
            .unwrap_or(m.driver_ic.as_str())
            .to_string();
        let range_txt = alloc
            .as_ref()
            .map(|a| a.channel_range_summary())
            .unwrap_or_else(|| format!("{} half-bridges", m.half_bridge_count));
        let sense_txt = stage_info
            .map(|s| s.current_sense_summary())
            .unwrap_or(if m.has_per_phase_shunts {
                "Per-phase current shunts"
            } else {
                "Total-current / voltage mode"
            });
        let stage_cfg_name = stage_info.map(|s| s.cfg_name.clone());
        Frame::new()
            .fill(theme.base_100())
            .stroke(Stroke::new(1.0, border))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(12, 8))
            .show(ui, |ui| {
                egui::Grid::new(format!("m_hw_map_grid_{slot}"))
                    .num_columns(2)
                    .spacing([14.0, 5.0])
                    .show(ui, |ui| {
                        ui.label(RichText::new("Wiring Port").size(11.5).color(text_muted));
                        ui.label(RichText::new(&port_lbl).monospace().size(11.5).color(text_main));
                        ui.end_row();

                        ui.label(RichText::new("Driver IC").size(11.5).color(text_muted));
                        ui.label(
                            RichText::new(&driver_ic_lbl)
                                .monospace()
                                .size(11.5)
                                .color(text_main),
                        );
                        ui.end_row();

                        ui.label(RichText::new("Power Stage").size(11.5).color(text_muted));
                        ui.label(RichText::new(&range_txt).monospace().size(11.5).color(text_main));
                        ui.end_row();

                        ui.label(RichText::new("Current Sense").size(11.5).color(text_muted));
                        ui.label(RichText::new(sense_txt).size(11.5).color(text_muted));
                        ui.end_row();

                        ui.label(RichText::new("PWM Frequency").size(11.5).color(text_muted));
                        let mut pwm_changed = false;
                        ui.horizontal_wrapped(|ui| {
                            ui.spacing_mut().item_spacing.x = 6.0;
                            if ui
                                .add(
                                    egui::DragValue::new(&mut state.motors[slot].pwm_frequency_hz)
                                        .range(1_000..=100_000)
                                        .speed(500.0)
                                        .suffix(" Hz"),
                                )
                                .changed()
                            {
                                pwm_changed = true;
                            }
                            for (lbl, hz) in [("16k", 16_000u32), ("24k", 24_000), ("40k", 40_000)] {
                                let act = state.motors[slot].pwm_frequency_hz == hz;
                                if ui_kit::compact_button(ui, theme, lbl, act).clicked() {
                                    state.motors[slot].pwm_frequency_hz = hz;
                                    pwm_changed = true;
                                }
                            }
                        });
                        if pwm_changed {
                            state.dirty = true;
                            let mv = &state.motors[slot];
                            worker.send(WorkerCommand::WriteMotorSlotConfig {
                                node_id: state.active_node_id,
                                motor_slot: mv.slot,
                                pole_pairs: mv.pole_pairs,
                                phase_resistance: mv.phase_resistance,
                                phase_inductance: mv.phase_inductance_mh * 1e-3,
                                kv_rating: mv.kv_rating,
                                voltage_align: mv.voltage_align,
                                pwm_frequency_hz: mv.pwm_frequency_hz,
                            });
                        }
                        ui.end_row();

                        if let Some(cfg_name) = &stage_cfg_name {
                            ui.label(RichText::new("Board Stage").size(11.5).color(text_muted));
                            ui.label(
                                RichText::new(format!("[motor_driver {cfg_name}]"))
                                    .monospace()
                                    .size(11.5)
                                    .color(text_muted),
                            );
                            ui.end_row();
                        }
                    });
            });
    }

    remove_requested
}

/// Renders ONLY the selected motor's bound rotor commutation sensor inside `Motors & Hardware`.
/// Motor rotor sensors are configured exclusively here (never in Joints & Kinematics).
#[allow(clippy::too_many_arguments)]
fn render_motor_rotor_sensor_pane(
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
    let motor_slot = state.selected_motor_slot.min(state.motors.len().saturating_sub(1));
    let active_node = state.active_node_id;
    let motor_type = state.motors[motor_slot].motor_type;
    let Some(s_idx) = state.motor_sensor_index(motor_slot) else {
        ui.label(
            RichText::new("No rotor sensor slot bound to this motor.")
                .size(12.0)
                .color(text_muted),
        );
        return;
    };

    let sensor = state.sensors[s_idx].clone();
    let (supported_bits, mask_runtime_ok) = if s_idx < 4 {
        registers::decode_slot_supported_mask(state.slot_supported_masks[s_idx])
    } else {
        (0x7FFF, true)
    };
    let effectively_locked = sensor.cfg_locked || !mask_runtime_ok;
    let has_enc = sensor.has_physical_encoder();
    let is_moving = sensor.is_moving();
    let dial_border = if is_moving {
        accent
    } else if has_enc {
        success
    } else {
        border
    };

    ui.horizontal(|ui| {
        icons::render_icon(ui, "compass", 15.0, accent);
        ui.add_space(2.0);
        let title_prefix = if motor_type == MotorType::Bldc {
            format!("M{motor_slot} Commutation Sensor (S{s_idx} · {})", sensor.name)
        } else {
            format!("M{motor_slot} Shaft Encoder (S{s_idx} · {})", sensor.name)
        };
        ui.label(
            RichText::new(title_prefix)
                .size(13.5)
                .strong()
                .color(text_main),
        );
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let scan_lbl = if state.scan_in_progress { "Scanning..." } else { "Scan Bus" };
            let scan_btn = egui::Button::new(RichText::new(scan_lbl).size(11.0).color(text_main))
                .fill(surface)
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(5));
            if ui.add_enabled(!state.scan_in_progress, scan_btn).clicked() {
                state.scan_in_progress = true;
                state.scan_status = "Scanning I2C & SPI buses...".to_string();
                worker.send(WorkerCommand::ScanSensors { node_id: active_node });
            }
        });
    });

    ui.add_space(4.0);
    ui.label(
        RichText::new("Motor rotor sensors are configured here in Hardware Setup and shown read-only in Joints.")
            .size(11.0)
            .color(text_muted),
    );
    ui.add_space(12.0);

    // Live Rotor Dial + Readout Card
    Frame::new()
        .fill(surface)
        .stroke(Stroke::new(if is_moving { 1.5 } else { 1.0 }, dial_border))
        .corner_radius(CornerRadius::same(7))
        .inner_margin(Margin::same(14))
        .show(ui, |ui| {
            ui.set_min_width((ui.available_width() - 28.0).max(160.0));
            ui.horizontal(|ui| {
                let (dial_rect, _) = ui.allocate_exact_size(Vec2::splat(78.0), egui::Sense::hover());
                let painter = ui.painter();
                let c = dial_rect.center();
                let r = 34.0;
                painter.circle_filled(c, r, theme.base_100());
                painter.circle_stroke(c, r, Stroke::new(1.5, dial_border));

                for k in 0..8 {
                    let a = (k as f32) * (PI * 0.25);
                    let inner = if k % 2 == 0 { r - 6.0 } else { r - 3.0 };
                    let p0 = Pos2::new(c.x + inner * a.cos(), c.y + inner * a.sin());
                    let p1 = Pos2::new(c.x + r * a.cos(), c.y + r * a.sin());
                    painter.line_segment([p0, p1], Stroke::new(1.0, border));
                }

                if has_enc {
                    let tip = Pos2::new(
                        c.x + (r - 6.0) * sensor.angle_rad.cos(),
                        c.y + (r - 6.0) * sensor.angle_rad.sin(),
                    );
                    painter.line_segment([c, tip], Stroke::new(2.8, if is_moving { accent } else { theme.primary() }));
                    painter.circle_filled(c, 3.5, text_main);
                } else {
                    painter.text(
                        c,
                        egui::Align2::CENTER_CENTER,
                        "N/A",
                        egui::FontId::monospace(11.0),
                        text_muted,
                    );
                }

                ui.add_space(10.0);

                ui.vertical(|ui| {
                    if has_enc {
                        let deg = sensor.angle_rad.to_degrees().rem_euclid(360.0);
                        ui.label(
                            RichText::new(format!("{deg:5.1}°"))
                                .monospace()
                                .size(22.0)
                                .strong()
                                .color(text_main),
                        );
                        if is_moving {
                            ui.label(
                                RichText::new(format!("MOVING +{:.0}°", sensor.activity_delta_rad.to_degrees()))
                                    .monospace()
                                    .size(11.5)
                                    .strong()
                                    .color(accent),
                            );
                        } else {
                            let mag_ok = sensor.mag_field_mt >= 15.0;
                            ui.label(
                                RichText::new(format!(
                                    "Mag {:.1} mT  ·  CRC Errors: {}",
                                    sensor.mag_field_mt, sensor.crc_errors
                                ))
                                .monospace()
                                .size(11.0)
                                .color(if mag_ok && sensor.crc_errors == 0 {
                                    success
                                } else {
                                    warning
                                }),
                            );
                        }
                    } else {
                        ui.label(
                            RichText::new(&sensor.short_chip)
                                .monospace()
                                .size(15.5)
                                .strong()
                                .color(text_main),
                        );
                        ui.label(
                            RichText::new("No physical rotor encoder active")
                                .size(11.5)
                                .color(text_muted),
                        );
                    }

                    ui.add_space(4.0);
                    let lock_txt = if sensor.cfg_locked {
                        format!("{} · {} · CFG Locked", sensor.short_chip, sensor.bus_tag)
                    } else {
                        format!("{} · {} · Runtime Configurable", sensor.short_chip, sensor.bus_tag)
                    };
                    ui.label(
                        RichText::new(lock_txt)
                            .monospace()
                            .size(10.5)
                            .color(if sensor.cfg_locked { text_muted } else { accent }),
                    );
                });
            });
        });

    ui.add_space(12.0);

    // Sensor Hardware Configuration (CFG / Mask Locked vs Runtime IC Selector)
    if effectively_locked {
        Frame::new()
            .fill(surface)
            .stroke(Stroke::new(1.0, border))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(12, 9))
            .show(ui, |ui| {
                ui.set_min_width((ui.available_width() - 24.0).max(160.0));
                ui.label(
                    RichText::new(format!(
                        "Hardware-locked sensor slot ({} on {}).",
                        sensor.short_chip, sensor.bus_tag
                    ))
                    .size(11.5)
                    .color(text_muted),
                );
                ui.label(
                    RichText::new("To change this onboard sensor type, edit [sensor] in Config (.cfg) or reflash.")
                        .size(11.0)
                        .color(text_muted),
                );
            });
    } else {
        ui.label(
            RichText::new(if motor_type == MotorType::Bldc {
                "Configure Rotor Sensor IC"
            } else {
                "Configure Shaft Encoder IC"
            })
            .size(12.5)
            .strong()
            .color(text_main),
        );
        ui.add_space(6.0);

        let mut port_changed = false;
        let cur_ty = SensorType::try_from(state.sensors[s_idx].sensor_type_id).unwrap_or(SensorType::None);
        let avail_w = ui.available_width().max(200.0);

        ui.horizontal(|ui| {
            let combo_w = (avail_w - 92.0).clamp(130.0, 230.0);
            egui::ComboBox::from_id_salt(format!("motor_rotor_ic_cb_{motor_slot}_{s_idx}"))
                .selected_text(sensor_display_name(cur_ty))
                .width(combo_w)
                .show_ui(ui, |ui| {
                    for &(ty, name, bus) in RUNTIME_SENSOR_CHOICES {
                        // Filter by board/firmware slot capability bitmask (always allow None)
                        if ty != SensorType::None && (supported_bits & ty.bit()) == 0 {
                            continue;
                        }
                        // On DC/Stepper slots, hide BLDC-only sensorless observers
                        if motor_type != MotorType::Bldc
                            && matches!(
                                ty,
                                SensorType::SensorlessBemf
                                    | SensorType::SensorlessOrtega
                                    | SensorType::SensorlessHfi
                            )
                        {
                            continue;
                        }
                        let val = ty as u8;
                        if ui
                            .selectable_value(
                                &mut state.sensors[s_idx].sensor_type_id,
                                val,
                                format!("{name} ({bus})"),
                            )
                            .changed()
                        {
                            port_changed = true;
                        }
                    }
                });

            if is_physical_encoder_type(state.sensors[s_idx].sensor_type_id) {
                let mut addr_i = state.sensors[s_idx].bus_addr_or_cs as i32;
                if ui
                    .add(
                        egui::DragValue::new(&mut addr_i)
                            .range(0x00..=0x7F)
                            .hexadecimal(2, false, true)
                            .prefix("0x"),
                    )
                    .on_hover_text("7-bit I2C address or SPI CS index")
                    .changed()
                {
                    state.sensors[s_idx].bus_addr_or_cs = addr_i as u8;
                    port_changed = true;
                }
            }
        });

        if port_changed {
            state.sensors[s_idx].refresh_labels();
            if state.sensors[s_idx].has_physical_encoder() && state.sensors[s_idx].mag_field_mt <= 0.0 {
                state.sensors[s_idx].mag_field_mt = 41.5;
            }
            if !state.sensors[s_idx].has_physical_encoder() {
                state.motors[motor_slot].align_complete = false;
            }
            state.refresh_motor_sensor_labels();
            state.dirty = true;
            let s_ty = state.sensors[s_idx].sensor_type_id;
            let s_addr = state.sensors[s_idx].bus_addr_or_cs;
            worker.send(WorkerCommand::ConfigureSensorPort {
                node_id: active_node,
                sensor_slot: s_idx,
                sensor_type: s_ty,
                bus_addr_or_cs: s_addr,
            });
            worker.send(WorkerCommand::AssignSensorToMotor {
                node_id: active_node,
                motor_slot,
                sensor_type: s_ty,
                bus_addr_or_cs: s_addr,
                board_name: state.assign_board_name.clone(),
                profile_name: state.assign_profile_name.clone(),
                ini_path: None,
                save_to_flash: false,
            });
        }

        if !state.sensors[s_idx].has_physical_encoder() {
            ui.add_space(8.0);
            Frame::new()
                .fill(surface)
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::symmetric(10, 7))
                .show(ui, |ui| {
                    ui.label(
                        RichText::new(format!(
                            "Open-loop / sensorless motor: 1-DOF joints using M{motor_slot} (without an external joint sensor) will expose acceleration ramps, velocity/voltage limits, and open-loop drive."
                        ))
                        .size(11.0)
                        .color(text_muted),
                    );
                });
        }
    }
}

/// Section 2b: 1D Sensor Linearization LUT (`0x03C0..=0x03CF`).
/// Operates on the active motor selected via `MB_MOTOR_SELECT` (`0x0158`).
#[allow(clippy::too_many_arguments)]
fn render_sensor_lut_section(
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
    content_w: f32,
) {
    let node_id = state.active_node_id;
    let motor_slot = state.selected_motor_slot.min(3) as u8;

    Frame::new()
        .fill(surface)
        .stroke(Stroke::new(1.0, border))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::same(16))
        .show(ui, |ui| {
            let sec_inner_w = (content_w - 34.0).max(220.0);
            ui.set_width(sec_inner_w);
            ui.set_max_width(sec_inner_w);

            // Header row with title and status badges
            ui.horizontal_wrapped(|ui| {
                icons::render_icon(ui, "sliders", 15.0, accent);
                ui.add_space(4.0);
                ui.label(
                    RichText::new("1D Sensor Linearization LUT")
                        .size(14.5)
                        .strong()
                        .color(text_main),
                );
                ui.label(
                    RichText::new(format!("M{motor_slot} · 0x03C0..0x03CF"))
                        .monospace()
                        .size(10.5)
                        .color(text_muted),
                );

                ui.add_space(8.0);

                let badge = |ui: &mut Ui, text: &str, col: egui::Color32| {
                    Frame::new()
                        .fill(col.gamma_multiply(0.14))
                        .stroke(Stroke::new(1.0, col.gamma_multiply(0.5)))
                        .corner_radius(CornerRadius::same(10))
                        .inner_margin(Margin::symmetric(7, 2))
                        .show(ui, |ui| {
                            ui.label(RichText::new(text).size(10.5).strong().color(col));
                        });
                };
                let (en_txt, en_col) = if state.lut_enabled {
                    ("Enabled", success)
                } else {
                    ("Disabled", text_muted)
                };
                badge(ui, en_txt, en_col);
                badge(ui, &format!("{}/16 knots", state.lut_len), accent);
                badge(
                    ui,
                    if state.lut_wrap_2pi { "2π Wrap" } else { "Bounded" },
                    if state.lut_wrap_2pi { accent } else { warning },
                );
            });

            ui.add_space(8.0);

            // Live Raw vs Linearized Angle readout
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("Raw Angle:").size(11.5).color(text_muted));
                ui.label(
                    RichText::new(format!("{:.2}°", state.lut_live_raw_rad.to_degrees()))
                        .monospace()
                        .size(12.0)
                        .strong()
                        .color(text_main),
                );
                ui.add_space(12.0);
                ui.label(RichText::new("Linearized Angle:").size(11.5).color(text_muted));
                ui.label(
                    RichText::new(format!("{:.2}°", state.lut_live_lin_rad.to_degrees()))
                        .monospace()
                        .size(12.0)
                        .strong()
                        .color(accent),
                );
                ui.add_space(12.0);
                if ui_kit::compact_button(ui, theme, "Capture Raw", false)
                    .on_hover_text("Copy latest raw sensor angle (MB_RAW_ANGLE) into Raw (°)")
                    .clicked()
                {
                    worker.send(WorkerCommand::ReadRegister {
                        node_id,
                        address: registers::MB_RAW_ANGLE,
                        len: 4,
                    });
                    state.lut_raw_deg = state.lut_live_raw_rad.to_degrees();
                    state.lut_status = format!("Captured raw {:.2}°", state.lut_raw_deg);
                }
                if ui_kit::compact_button(ui, theme, "Read LUT", false)
                    .on_hover_text("Refresh flags, knot count, angles, and knots from device")
                    .clicked()
                {
                    state.request_lut_refresh(worker);
                }
            });

            ui.add_space(8.0);

            // Interactive knot editor + action controls
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = egui::vec2(6.0, 6.0);
                let mut idx_i = state.lut_index.min(15) as i32;
                ui.label(RichText::new("Index").size(11.5).color(text_muted));
                if ui
                    .add(egui::DragValue::new(&mut idx_i).range(0..=15).speed(0.2))
                    .changed()
                {
                    state.lut_index = idx_i.clamp(0, 15) as u8;
                    if state.lut_knot_valid[state.lut_index as usize] {
                        let (r, m) = state.lut_knots_deg[state.lut_index as usize];
                        state.lut_raw_deg = r;
                        state.lut_mech_deg = m;
                    }
                }

                ui.add_space(4.0);
                ui.label(RichText::new("Raw (°)").size(11.5).color(text_muted));
                ui.add(
                    egui::DragValue::new(&mut state.lut_raw_deg)
                        .range(-360.0..=720.0)
                        .speed(0.25)
                        .fixed_decimals(2),
                );

                ui.add_space(4.0);
                ui.label(RichText::new("Mech (°)").size(11.5).color(text_muted));
                ui.add(
                    egui::DragValue::new(&mut state.lut_mech_deg)
                        .range(-360.0..=720.0)
                        .speed(0.25)
                        .fixed_decimals(2),
                );

                if ui_kit::compact_button(ui, theme, "Commit Knot", true)
                    .on_hover_text("Write INDEX, RAW, MECH and trigger CTRL = 0x02")
                    .clicked()
                {
                    let idx = state.lut_index.min(15);
                    let raw_rad = state.lut_raw_deg.to_radians();
                    let mech_rad = state.lut_mech_deg.to_radians();
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_MOTOR_SELECT,
                        data: vec![motor_slot],
                    });
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_SENSOR_LUT_INDEX,
                        data: vec![idx],
                    });
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_SENSOR_LUT_RAW,
                        data: raw_rad.to_le_bytes().to_vec(),
                    });
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_SENSOR_LUT_MECH,
                        data: mech_rad.to_le_bytes().to_vec(),
                    });
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_SENSOR_LUT_CTRL,
                        data: vec![0x02],
                    });
                    state.lut_knots_deg[idx as usize] = (state.lut_raw_deg, state.lut_mech_deg);
                    state.lut_knot_valid[idx as usize] = true;
                    state.lut_len = state.lut_knot_valid.iter().filter(|&&v| v).count() as u8;
                    state.lut_status = format!(
                        "Committed knot {idx}: ({:.2}°, {:.2}°)",
                        state.lut_raw_deg, state.lut_mech_deg
                    );
                    state.dirty = true;
                    worker.send(WorkerCommand::ReadRegister {
                        node_id,
                        address: registers::MB_SENSOR_LUT_LEN,
                        len: 1,
                    });
                }

                let toggle_lbl = if state.lut_enabled { "Disable" } else { "Enable" };
                let toggle_cmd = if state.lut_enabled { 0x04u8 } else { 0x03u8 };
                if ui_kit::compact_button(ui, theme, toggle_lbl, state.lut_enabled).clicked() {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_MOTOR_SELECT,
                        data: vec![motor_slot],
                    });
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_SENSOR_LUT_CTRL,
                        data: vec![toggle_cmd],
                    });
                    state.lut_enabled = !state.lut_enabled;
                    state.lut_status = format!(
                        "LUT {} on M{motor_slot}.",
                        if state.lut_enabled { "enabled" } else { "disabled" }
                    );
                    state.dirty = true;
                    worker.send(WorkerCommand::ReadRegister {
                        node_id,
                        address: registers::MB_SENSOR_LUT_FLAGS,
                        len: 1,
                    });
                }

                let wrap_lbl = if state.lut_wrap_2pi { "Set Bounded" } else { "Set 2π Wrap" };
                let wrap_cmd = if state.lut_wrap_2pi { 0x06u8 } else { 0x05u8 };
                if ui_kit::compact_button(ui, theme, wrap_lbl, false).clicked() {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_MOTOR_SELECT,
                        data: vec![motor_slot],
                    });
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_SENSOR_LUT_CTRL,
                        data: vec![wrap_cmd],
                    });
                    state.lut_wrap_2pi = !state.lut_wrap_2pi;
                    state.dirty = true;
                    worker.send(WorkerCommand::ReadRegister {
                        node_id,
                        address: registers::MB_SENSOR_LUT_FLAGS,
                        len: 1,
                    });
                }

                if ui_kit::compact_button(ui, theme, "Clear LUT", false)
                    .on_hover_text("Clear all knots and disable LUT (CTRL = 0x01)")
                    .clicked()
                {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_MOTOR_SELECT,
                        data: vec![motor_slot],
                    });
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_SENSOR_LUT_CTRL,
                        data: vec![0x01],
                    });
                    state.lut_enabled = false;
                    state.lut_len = 0;
                    state.lut_knots_deg = [(0.0, 0.0); 16];
                    state.lut_knot_valid = [false; 16];
                    state.lut_status = format!("Cleared LUT on M{motor_slot}.");
                    state.dirty = true;
                }

                if ui_kit::compact_button(ui, theme, "Save NVM", false)
                    .on_hover_text("Persist LUT & config to Flash (MB_SAVE_CONFIG = 0x55)")
                    .clicked()
                {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_SAVE_CONFIG,
                        data: vec![0x55],
                    });
                    state.lut_status = "Sent MB_SAVE_CONFIG (0x55) to persist LUT in Flash.".to_string();
                }
            });

            ui.add_space(6.0);
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("Zero Position:").size(11.0).color(text_muted));
                if ui_kit::compact_button(ui, theme, "Set Zero Here", false)
                    .on_hover_text("Capture current linearized angle into zero_offset and shift valid soft limits (MB_SET_ZERO_CMD = 1)")
                    .clicked()
                {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_MOTOR_SELECT,
                        data: vec![motor_slot],
                    });
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_SET_ZERO_CMD,
                        data: vec![registers::CMD_SET_ZERO_MANUAL],
                    });
                    state.lut_status = format!("Sent Set Zero Here (manual) on M{motor_slot}.");
                    state.dirty = true;
                }
                if ui_kit::compact_button(ui, theme, "Center Between Limits", false)
                    .on_hover_text("Set zero_offset to midpoint of valid soft limits and re-center limits symmetrically (MB_SET_ZERO_CMD = 2)")
                    .clicked()
                {
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_MOTOR_SELECT,
                        data: vec![motor_slot],
                    });
                    worker.send(WorkerCommand::WriteRegister {
                        node_id,
                        address: registers::MB_SET_ZERO_CMD,
                        data: vec![registers::CMD_SET_ZERO_MIDPOINT],
                    });
                    state.lut_status = format!("Sent Center Between Limits (midpoint) on M{motor_slot}.");
                    state.dirty = true;
                }
            });

            ui.add_space(6.0);
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new("Host Calibration (Voltage):")
                        .size(11.0)
                        .color(text_muted),
                );
                ui.label(RichText::new("Probe V").size(10.5).color(text_muted));
                ui.add_enabled(
                    !state.host_calib_busy,
                    egui::DragValue::new(&mut state.host_calib_probe_v)
                        .range(0.5..=24.0)
                        .speed(0.1)
                        .suffix(" V"),
                );
                if ui
                    .add_enabled(
                        !state.host_calib_busy,
                        egui::Button::new(RichText::new("Auto 1-DOF Endpoints").size(11.0)),
                    )
                    .on_hover_text("Run host-driven voltage + angle-sensor 1-DOF sweep on active motor slot (applies soft limits & saves NVM)")
                    .clicked()
                {
                    state.host_calib_pending_1dof = true;
                    state.host_calib_status = format!(
                        "Starting 1-DOF voltage sweep on M{motor_slot} at {:.1} V…",
                        state.host_calib_probe_v
                    );
                }
                ui.label(RichText::new("M2").size(10.5).color(text_muted));
                ui.add_enabled(
                    !state.host_calib_busy,
                    egui::DragValue::new(&mut state.host_calib_motor_b)
                        .range(0..=3)
                        .speed(0.1),
                );
                ui.label(RichText::new("S").size(10.5).color(text_muted));
                ui.add_enabled(
                    !state.host_calib_busy,
                    egui::DragValue::new(&mut state.host_calib_sensor_slot)
                        .range(0..=3)
                        .speed(0.1),
                );
                if ui
                    .add_enabled(
                        !state.host_calib_busy,
                        egui::Button::new(RichText::new("Auto 2-DOF Sweep").size(11.0)),
                    )
                    .on_hover_text("Run host-driven 2-DOF compass envelope sweep using (active motor, M2) and 3D Hall sensor slot S")
                    .clicked()
                {
                    state.host_calib_pending_2dof = true;
                    state.host_calib_status = format!(
                        "Starting 2-DOF sweep on (M{motor_slot}, M{}) / S{} at {:.1} V…",
                        state.host_calib_motor_b,
                        state.host_calib_sensor_slot,
                        state.host_calib_probe_v
                    );
                }
            });
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new("1-DOF LUT Sweep:")
                        .size(11.0)
                        .color(text_muted),
                );
                ui.label(RichText::new("Min (°)").size(10.5).color(text_muted));
                ui.add_enabled(
                    !state.host_calib_busy,
                    egui::DragValue::new(&mut state.host_calib_lut_min_deg)
                        .range(-360.0..=360.0)
                        .speed(1.0)
                        .fixed_decimals(1),
                );
                ui.label(RichText::new("Max (°)").size(10.5).color(text_muted));
                ui.add_enabled(
                    !state.host_calib_busy,
                    egui::DragValue::new(&mut state.host_calib_lut_max_deg)
                        .range(-360.0..=360.0)
                        .speed(1.0)
                        .fixed_decimals(1),
                );
                ui.label(RichText::new("Knots").size(10.5).color(text_muted));
                ui.add_enabled(
                    !state.host_calib_busy,
                    egui::DragValue::new(&mut state.host_calib_lut_knots)
                        .range(5..=16)
                        .speed(0.2),
                );
                if ui
                    .add_enabled(
                        !state.host_calib_busy,
                        egui::Button::new(RichText::new("Auto 1-DOF LUT Sweep").size(11.0)),
                    )
                    .on_hover_text("Time-based constant-voltage forward/reverse sweep to fit, upload, and enable a 5..=16 knot SensorLut1D")
                    .clicked()
                {
                    state.host_calib_pending_1dof_lut = true;
                    state.host_calib_status = format!(
                        "Starting 1-DOF LUT sweep on M{motor_slot} [{:.1}°, {:.1}°], {} knots at {:.1} V…",
                        state.host_calib_lut_min_deg,
                        state.host_calib_lut_max_deg,
                        state.host_calib_lut_knots,
                        state.host_calib_probe_v
                    );
                }
            });
            ui.label(
                RichText::new(&state.host_calib_status)
                    .size(10.5)
                    .color(if state.host_calib_busy {
                        theme.warning()
                    } else {
                        text_muted
                    }),
            );

            ui.add_space(6.0);
            ui.label(RichText::new(&state.lut_status).size(10.5).color(text_muted));
            ui.add_space(8.0);

            // Compact 2D egui painter curve: (raw_deg, mech_deg) vs identity y = x
            let plot_h = 152.0;
            let (rect, _resp) =
                ui.allocate_exact_size(Vec2::new(sec_inner_w, plot_h), egui::Sense::hover());
            let painter = ui.painter_at(rect);
            painter.rect_filled(rect, CornerRadius::same(6), theme.base_100());
            painter.rect_stroke(rect, CornerRadius::same(6), Stroke::new(1.0, border), egui::StrokeKind::Inside);

            let mut pts: Vec<(usize, f32, f32)> = (0..16)
                .filter(|&i| state.lut_knot_valid[i])
                .map(|i| (i, state.lut_knots_deg[i].0, state.lut_knots_deg[i].1))
                .collect();
            pts.sort_by(|a, b| a.1.total_cmp(&b.1));

            if pts.len() < 2 {
                painter.text(
                    rect.center(),
                    egui::Align2::CENTER_CENTER,
                    "Commit ≥ 2 knots or click Read LUT to plot (Raw°, Mech°) vs y = x",
                    egui::FontId::proportional(11.5),
                    text_muted,
                );
            } else {
                let pad_l = 42.0;
                let pad_r = 16.0;
                let pad_t = 14.0;
                let pad_b = 24.0;
                let inner = Rect::from_min_max(
                    Pos2::new(rect.left() + pad_l, rect.top() + pad_t),
                    Pos2::new(rect.right() - pad_r, rect.bottom() - pad_b),
                );

                let (mut lo, mut hi) = if state.lut_wrap_2pi {
                    (0.0f32, 360.0f32)
                } else {
                    (f32::INFINITY, f32::NEG_INFINITY)
                };
                for &(_, rx, my) in &pts {
                    lo = lo.min(rx).min(my);
                    hi = hi.max(rx).max(my);
                }
                if !lo.is_finite() || !hi.is_finite() || (hi - lo) < 1e-3 {
                    lo = 0.0;
                    hi = 360.0;
                } else {
                    let margin = (hi - lo) * 0.05;
                    if !state.lut_wrap_2pi {
                        lo -= margin;
                        hi += margin;
                    }
                }
                let span = (hi - lo).max(1.0);
                let map_pt = |rx: f32, my: f32| -> Pos2 {
                    let tx = ((rx - lo) / span).clamp(0.0, 1.0);
                    let ty = ((my - lo) / span).clamp(0.0, 1.0);
                    Pos2::new(inner.left() + tx * inner.width(), inner.bottom() - ty * inner.height())
                };

                // Subtle 4-division grid
                let grid_col = border.gamma_multiply(0.45);
                for k in 0..=4 {
                    let frac = k as f32 / 4.0;
                    let v = lo + frac * span;
                    let gx = inner.left() + frac * inner.width();
                    let gy = inner.bottom() - frac * inner.height();
                    painter.line_segment(
                        [Pos2::new(gx, inner.top()), Pos2::new(gx, inner.bottom())],
                        Stroke::new(0.8, grid_col),
                    );
                    painter.line_segment(
                        [Pos2::new(inner.left(), gy), Pos2::new(inner.right(), gy)],
                        Stroke::new(0.8, grid_col),
                    );
                    if k == 0 || k == 2 || k == 4 {
                        painter.text(
                            Pos2::new(gx, inner.bottom() + 4.0),
                            egui::Align2::CENTER_TOP,
                            format!("{v:.0}°"),
                            egui::FontId::monospace(9.5),
                            text_muted,
                        );
                        painter.text(
                            Pos2::new(inner.left() - 4.0, gy),
                            egui::Align2::RIGHT_CENTER,
                            format!("{v:.0}°"),
                            egui::FontId::monospace(9.5),
                            text_muted,
                        );
                    }
                }

                // Identity reference line y = x
                painter.line_segment(
                    [map_pt(lo, lo), map_pt(hi, hi)],
                    Stroke::new(1.2, text_muted.gamma_multiply(0.65)),
                );

                // LUT polyline
                let screen_pts: Vec<Pos2> = pts.iter().map(|&(_, rx, my)| map_pt(rx, my)).collect();
                painter.add(egui::Shape::line(screen_pts.clone(), Stroke::new(2.0, accent)));

                // Knot markers
                for (&(orig_idx, _, _), &sp) in pts.iter().zip(screen_pts.iter()) {
                    let is_sel = orig_idx == state.lut_index as usize;
                    painter.circle_filled(sp, if is_sel { 4.5 } else { 3.0 }, if is_sel { warning } else { accent });
                }

                // Tiny legend
                painter.text(
                    Pos2::new(inner.left() + 6.0, inner.top() + 4.0),
                    egui::Align2::LEFT_TOP,
                    "LUT curve vs y=x reference",
                    egui::FontId::proportional(10.0),
                    text_muted,
                );
            }
        });
}

/// Section 2 (stacked directly below `Motors & Hardware`): External & Joint Sensors.
/// Houses all non-motor sensors (joint output encoders, auxiliary bus sensors, user-added external ICs).
#[allow(clippy::too_many_arguments)]
fn render_external_sensors_section(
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
    content_w: f32,
) {
    let ext_indices = state.external_sensor_indices();

    Frame::new()
        .fill(surface)
        .stroke(Stroke::new(1.0, border))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::same(16))
        .show(ui, |ui| {
            let sec_inner_w = (content_w - 34.0).max(220.0);
            ui.set_width(sec_inner_w);
            ui.set_max_width(sec_inner_w);

            // Responsive Header Row
            let render_actions = |state: &mut CalibrationState, ui: &mut Ui| {
                let add_btn = egui::Button::new(
                    RichText::new("+ Add External Sensor")
                        .size(12.0)
                        .strong()
                        .color(accent),
                )
                .fill(theme.base_100())
                .stroke(Stroke::new(1.0, accent))
                .corner_radius(CornerRadius::same(5));
                if ui.add_sized([152.0, 28.0], add_btn).clicked() {
                    state.add_external_sensor(worker);
                }

                let scan_lbl = if state.scan_in_progress { "Scanning..." } else { "Scan Buses" };
                let scan_btn = egui::Button::new(RichText::new(scan_lbl).size(12.0).color(text_main))
                    .fill(theme.base_100())
                    .stroke(Stroke::new(1.0, border))
                    .corner_radius(CornerRadius::same(5));
                if ui.add_enabled(!state.scan_in_progress, scan_btn).clicked() {
                    state.scan_in_progress = true;
                    state.scan_status = "Scanning I2C & SPI buses...".to_string();
                    worker.send(WorkerCommand::ScanSensors { node_id: state.active_node_id });
                }

                let bus_lbl = if state.show_sensor_bus_tuning {
                    "Hide Bus Tuning"
                } else {
                    "Bus & Filtering"
                };
                if ui_kit::compact_button(ui, theme, bus_lbl, state.show_sensor_bus_tuning).clicked() {
                    state.show_sensor_bus_tuning = !state.show_sensor_bus_tuning;
                }
            };

            if sec_inner_w >= 620.0 {
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "compass", 16.0, accent);
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new("External & Joint Sensors")
                            .size(15.5)
                            .strong()
                            .color(text_main),
                    );
                    ui.label(
                        RichText::new(format!("({} port{})", ext_indices.len(), if ext_indices.len() == 1 { "" } else { "s" }))
                            .monospace()
                            .size(11.5)
                            .color(text_muted),
                    );

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        render_actions(state, ui);
                    });
                });
            } else {
                ui.horizontal(|ui| {
                    icons::render_icon(ui, "compass", 16.0, accent);
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new("External & Joint Sensors")
                            .size(15.5)
                            .strong()
                            .color(text_main),
                    );
                    ui.label(
                        RichText::new(format!("({} port{})", ext_indices.len(), if ext_indices.len() == 1 { "" } else { "s" }))
                            .monospace()
                            .size(11.5)
                            .color(text_muted),
                    );
                });
                ui.add_space(6.0);
                ui.horizontal_wrapped(|ui| {
                    render_actions(state, ui);
                });
            }

            ui.add_space(3.0);
            ui.label(
                RichText::new(
                    "Joint output encoders and auxiliary external sensors (separate from motor commutation sensors above). Attach these to joints in Joints & Kinematics.",
                )
                .size(11.5)
                .color(text_muted),
            );

            // Collapsible Sensor Bus & Filtering Panel (REG_SENSOR_BUS_FREQ_HZ..REG_SENSOR_CRC_ENABLE)
            if state.show_sensor_bus_tuning {
                let active_node = state.active_node_id;
                ui.add_space(10.0);
                Frame::new()
                    .fill(theme.base_100())
                    .stroke(Stroke::new(1.0, border))
                    .corner_radius(CornerRadius::same(7))
                    .inner_margin(Margin::symmetric(12, 10))
                    .show(ui, |ui| {
                        let tuning_w = (sec_inner_w - 26.0).max(180.0);
                        ui.set_width(tuning_w);
                        ui.set_max_width(tuning_w);
                        ui.label(
                            RichText::new("Sensor Filtering")
                                .size(12.5)
                                .strong()
                                .color(text_main),
                        );
                        ui.add_space(6.0);
                        ui.horizontal_wrapped(|ui| {
                            ui.spacing_mut().item_spacing = egui::vec2(10.0, 6.0);

                            // Magnetic / Full-Scale Range
                            ui.label(RichText::new("Range:").size(11.5).color(text_muted));
                            let range_lbl = match state.sensor_range {
                                0 => "Default (40 mT)",
                                1 => "80 mT",
                                2 => "133 mT",
                                _ => "High Range",
                            };
                            let mut range_changed = false;
                            egui::ComboBox::from_id_salt("sensor_bus_range_cb")
                                .selected_text(range_lbl)
                                .width(118.0)
                                .show_ui(ui, |ui| {
                                    for (val, txt) in [
                                        (0u8, "Default (40 mT)"),
                                        (1, "80 mT"),
                                        (2, "133 mT"),
                                        (3, "High Range"),
                                    ] {
                                        if ui.selectable_value(&mut state.sensor_range, val, txt).changed() {
                                            range_changed = true;
                                        }
                                    }
                                });
                            if range_changed {
                                state.dirty = true;
                                worker.send(WorkerCommand::WriteRegister {
                                    node_id: active_node,
                                    address: registers::MB_SENSOR_RANGE,
                                    data: vec![state.sensor_range],
                                });
                            }

                            // Oversampling / Averaging
                            ui.label(RichText::new("Averaging:").size(11.5).color(text_muted));
                            let mut avg_changed = false;
                            egui::ComboBox::from_id_salt("sensor_bus_avg_cb")
                                .selected_text(format!("{}x", state.sensor_averaging))
                                .width(64.0)
                                .show_ui(ui, |ui| {
                                    for samples in [1u8, 2, 4, 8, 16, 32] {
                                        if ui
                                            .selectable_value(
                                                &mut state.sensor_averaging,
                                                samples,
                                                format!("{samples}x"),
                                            )
                                            .changed()
                                        {
                                            avg_changed = true;
                                        }
                                    }
                                });
                            if avg_changed {
                                state.dirty = true;
                                worker.send(WorkerCommand::WriteRegister {
                                    node_id: active_node,
                                    address: registers::MB_SENSOR_AVERAGING,
                                    data: vec![state.sensor_averaging],
                                });
                            }

                            // Hardware CRC Enable
                            if ui
                                .checkbox(
                                    &mut state.sensor_crc_enable,
                                    RichText::new("CRC Check").size(11.5).color(text_main),
                                )
                                .changed()
                            {
                                state.dirty = true;
                                worker.send(WorkerCommand::WriteRegister {
                                    node_id: active_node,
                                    address: registers::MB_SENSOR_CRC_ENABLE,
                                    data: vec![u8::from(state.sensor_crc_enable)],
                                });
                            }
                        });
                    });
            }
            ui.add_space(12.0);

            // Re-read indices in case "+ Add External Sensor" was clicked above
            let ext_indices = state.external_sensor_indices();

            if ext_indices.is_empty() {
                Frame::new()
                    .fill(theme.base_100())
                    .stroke(Stroke::new(1.0, border))
                    .corner_radius(CornerRadius::same(7))
                    .inner_margin(Margin::symmetric(16, 14))
                    .show(ui, |ui| {
                        let empty_w = (sec_inner_w - 34.0).max(180.0);
                        ui.set_width(empty_w);
                        ui.set_max_width(empty_w);
                        ui.label(
                            RichText::new(
                                "No external or joint output sensors configured yet. Add an I2C/SPI sensor (e.g. AS5600, MT6701, TMAG5273) to read live joint output telemetry.",
                            )
                            .size(12.0)
                            .color(text_muted),
                        );
                    });
                return;
            }

            // Adaptive 1-up / 2-col / 3-col grid of External Sensor live cards (zero double-spacing!)
            let tile_gap = 10.0;
            let cols = if ext_indices.len() >= 3 && sec_inner_w >= 860.0 {
                3
            } else if ext_indices.len() >= 2 && sec_inner_w >= 540.0 {
                2
            } else {
                1
            };
            let tile_w = ((sec_inner_w - tile_gap * ((cols - 1) as f32) - 2.0) / (cols as f32))
                .floor()
                .max(200.0);

            let mut remove_idx: Option<usize> = None;

            for chunk in ext_indices.chunks(cols) {
                ui.horizontal_top(|ui| {
                    ui.spacing_mut().item_spacing.x = tile_gap;
                    for &s_idx in chunk {
                        if render_external_sensor_card(
                            state, s_idx, tile_w, ui, worker, theme, surface, border, text_main, text_muted,
                            accent, success, warning,
                        ) {
                            remove_idx = Some(s_idx);
                        }
                    }
                });
                ui.add_space(tile_gap);
            }

            if let Some(rm) = remove_idx {
                state.remove_external_sensor(rm, worker);
            }
        });
}

/// Renders a live card for an External / Joint Sensor (`SensorRole::ExternalJoint`).
/// Returns `true` if the user clicked remove.
#[allow(clippy::too_many_arguments)]
fn render_external_sensor_card(
    state: &mut CalibrationState,
    idx: usize,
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
) -> bool {
    let mut remove_clicked = false;
    let sensor = state.sensors[idx].clone();
    let is_moving = sensor.is_moving();
    let tile_border = if is_moving { accent } else { border };
    let tile_h = if sensor.cfg_locked { 142.0 } else { 172.0 };

    let (outer_rect, _) = ui.allocate_exact_size(Vec2::new(tile_w, tile_h), egui::Sense::hover());
    ui.scope_builder(UiBuilder::new().max_rect(outer_rect), |ui| {
        Frame::new()
            .fill(theme.base_100())
            .stroke(Stroke::new(if is_moving { 1.5 } else { 1.0 }, tile_border))
            .corner_radius(CornerRadius::same(7))
            .inner_margin(Margin::same(12))
            .show(ui, |ui| {
                let inner_w = (tile_w - 24.0).max(120.0);
                ui.set_min_size(Vec2::new(inner_w, tile_h - 24.0));

                // Row 1: Port identity + Magnet mT / CRC + Remove
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!("S{idx} · {}", sensor.name))
                            .monospace()
                            .size(12.0)
                            .strong()
                            .color(if is_moving { accent } else { text_main }),
                    );
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if !sensor.cfg_locked {
                            if ui
                                .add(
                                    egui::Button::new(RichText::new("×").size(13.0).color(theme.error()))
                                        .fill(egui::Color32::TRANSPARENT)
                                        .stroke(Stroke::NONE),
                                )
                                .on_hover_text("Remove external sensor")
                                .clicked()
                            {
                                remove_clicked = true;
                            }
                        }
                        let mag_ok = sensor.mag_field_mt >= 15.0;
                        ui.label(
                            RichText::new(format!("{:.0}mT · CRC {}", sensor.mag_field_mt, sensor.crc_errors))
                                .monospace()
                                .size(10.0)
                                .color(if mag_ok && sensor.crc_errors == 0 {
                                    text_muted
                                } else {
                                    warning
                                }),
                        );
                    });
                });

                ui.add_space(6.0);

                // Row 2: Live 56px Dial + Angle + Role / Lock tag
                ui.horizontal(|ui| {
                    let (dial_rect, _) = ui.allocate_exact_size(Vec2::splat(56.0), egui::Sense::hover());
                    let painter = ui.painter();
                    let c = dial_rect.center();
                    let r = 24.0;
                    painter.circle_filled(c, r, surface);
                    painter.circle_stroke(c, r, Stroke::new(1.4, tile_border));

                    for k in 0..4 {
                        let a = (k as f32) * (PI * 0.5);
                        let p0 = Pos2::new(c.x + (r - 4.0) * a.cos(), c.y + (r - 4.0) * a.sin());
                        let p1 = Pos2::new(c.x + r * a.cos(), c.y + r * a.sin());
                        painter.line_segment([p0, p1], Stroke::new(1.0, border));
                    }

                    if sensor.has_physical_encoder() {
                        let tip = Pos2::new(
                            c.x + (r - 5.0) * sensor.angle_rad.cos(),
                            c.y + (r - 5.0) * sensor.angle_rad.sin(),
                        );
                        painter.line_segment(
                            [c, tip],
                            Stroke::new(2.4, if is_moving { accent } else { success }),
                        );
                        painter.circle_filled(c, 2.8, text_main);
                    }

                    ui.add_space(8.0);

                    ui.vertical(|ui| {
                        let deg = sensor.angle_rad.to_degrees().rem_euclid(360.0);
                        ui.label(
                            RichText::new(format!("{deg:5.1}°"))
                                .monospace()
                                .size(17.0)
                                .strong()
                                .color(text_main),
                        );
                        if is_moving {
                            ui.label(
                                RichText::new(format!("MOVING +{:.0}°", sensor.activity_delta_rad.to_degrees()))
                                    .monospace()
                                    .size(10.5)
                                    .strong()
                                    .color(accent),
                            );
                        } else if sensor.cfg_locked {
                            ui.label(
                                RichText::new(format!("{} · CFG Locked", sensor.short_chip))
                                    .monospace()
                                    .size(10.5)
                                    .color(text_muted),
                            );
                        } else {
                            ui.label(
                                RichText::new(format!("{} · External / Joint", sensor.bus_tag))
                                    .monospace()
                                    .size(10.5)
                                    .color(accent),
                            );
                        }
                    });
                });

                // Row 3: Runtime IC + Hex Addr/CS selector (or bus summary when CFG/Mask Locked)
                let (ext_supported_bits, ext_mask_runtime_ok) = if idx < 4 {
                    registers::decode_slot_supported_mask(state.slot_supported_masks[idx])
                } else {
                    (0x7FFF, true)
                };
                let ext_locked = sensor.cfg_locked || !ext_mask_runtime_ok;
                if !ext_locked {
                    ui.add_space(8.0);
                    let mut port_changed = false;
                    let cur_ty = SensorType::try_from(state.sensors[idx].sensor_type_id).unwrap_or(SensorType::None);
                    ui.horizontal(|ui| {
                        let combo_w = (inner_w - 76.0).clamp(90.0, 170.0);
                        egui::ComboBox::from_id_salt(format!("ext_sensor_ic_cb_{idx}"))
                            .selected_text(sensor_display_name(cur_ty))
                            .width(combo_w)
                            .show_ui(ui, |ui| {
                                for &(ty, name, bus) in EXTERNAL_SENSOR_CHOICES {
                                    if ty != SensorType::None && (ext_supported_bits & ty.bit()) == 0 {
                                        continue;
                                    }
                                    let val = ty as u8;
                                    if ui
                                        .selectable_value(
                                            &mut state.sensors[idx].sensor_type_id,
                                            val,
                                            format!("{name} ({bus})"),
                                        )
                                        .changed()
                                    {
                                        port_changed = true;
                                    }
                                }
                            });
                        let mut addr_i = state.sensors[idx].bus_addr_or_cs as i32;
                        if ui
                            .add(
                                egui::DragValue::new(&mut addr_i)
                                    .range(0x00..=0x7F)
                                    .hexadecimal(2, false, true)
                                    .prefix("0x"),
                            )
                            .on_hover_text("7-bit I2C address or SPI CS index")
                            .changed()
                        {
                            state.sensors[idx].bus_addr_or_cs = addr_i as u8;
                            port_changed = true;
                        }
                    });
                    if port_changed {
                        state.sensors[idx].refresh_labels();
                        state.dirty = true;
                        worker.send(WorkerCommand::ConfigureSensorPort {
                            node_id: state.active_node_id,
                            sensor_slot: idx,
                            sensor_type: state.sensors[idx].sensor_type_id,
                            bus_addr_or_cs: state.sensors[idx].bus_addr_or_cs,
                        });
                    }
                } else {
                    ui.add_space(6.0);
                    ui.label(
                        RichText::new(format!("Bus: {} · Joint / External Port", sensor.bus_tag))
                            .monospace()
                            .size(10.5)
                            .color(text_muted),
                    );
                }
            });
    });

    remove_clicked
}

/// Contextual Per-Motor Hardware Diagnostics integrated directly inside `Motors & Hardware`.
/// Adapts strictly to the slot's `MotorType` (FOC Vector Scope for BLDC, H-Bridge Diagnostics
/// for DC, Coil Diagnostics for Stepper).
#[allow(clippy::too_many_arguments)]
fn render_motor_diagnostics_pane(
    state: &CalibrationState,
    vector_scope: &mut VectorScopeState,
    ui: &mut Ui,
    theme: &ThemeMode,
    surface: egui::Color32,
    border: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    accent: egui::Color32,
    success: egui::Color32,
    warning: egui::Color32,
) {
    let slot = state.selected_motor_slot.min(state.motors.len().saturating_sub(1));
    let m = &state.motors[slot];
    let deg = m.live_pos_rad.to_degrees().rem_euclid(360.0);
    let rpm = (m.live_vel_rad_s * 60.0) / TAU;
    let diag_w = ui.available_width().max(200.0);

    let title = match m.motor_type {
        MotorType::Bldc => format!("M{slot} · {} Live FOC Diagnostics", m.name),
        MotorType::Dc => format!("M{slot} · {} Live DC H-Bridge Diagnostics", m.name),
        MotorType::Stepper => format!("M{slot} · {} Live Stepper Coil Diagnostics", m.name),
        MotorType::None => format!("M{slot} · {} Idle Slot", m.name),
    };

    ui.horizontal(|ui| {
        icons::render_icon(ui, "bolt", 15.0, accent);
        ui.add_space(2.0);
        ui.label(RichText::new(title).size(13.5).strong().color(text_main));
    });
    ui.add_space(6.0);

    if m.motor_type == MotorType::None {
        ui.label(
            RichText::new("Driver slot is unassigned. Select BLDC, DC, or Stepper on the left to inspect live diagnostics.")
                .size(12.0)
                .color(text_muted),
        );
        return;
    }

    let (m1_lbl, m2_lbl, m2_val) = match m.motor_type {
        MotorType::Bldc => (
            "Rotor",
            "Current Iq / Id",
            format!("{:+.2} / {:+.2} A", m.live_iq, m.live_id),
        ),
        MotorType::Dc => (
            "Shaft",
            "Armature Current",
            format!("{:+.2} A", m.live_iq),
        ),
        MotorType::Stepper => (
            "Position",
            "Coil Current",
            format!("{:+.2} A", m.live_iq.hypot(m.live_id)),
        ),
        MotorType::None => ("Shaft", "Current", "0.00 A".to_string()),
    };

    Frame::new()
        .fill(surface)
        .stroke(Stroke::new(1.0, border))
        .corner_radius(CornerRadius::same(7))
        .inner_margin(Margin::symmetric(12, 8))
        .show(ui, |ui| {
            let inner_w = (diag_w - 26.0).max(160.0);
            ui.set_width(inner_w);
            ui.set_max_width(inner_w);
            let temp_col = if state.last_temp_mosfet > 75.0 { warning } else { success };
            if inner_w >= 380.0 {
                egui::Grid::new(format!("m_diag_metrics_{slot}"))
                    .num_columns(4)
                    .spacing([10.0, 4.0])
                    .show(ui, |ui| {
                        ui.label(RichText::new(m1_lbl).size(10.5).color(text_muted));
                        ui.label(RichText::new(m2_lbl).size(10.5).color(text_muted));
                        ui.label(RichText::new("Bus Supply").size(10.5).color(text_muted));
                        ui.label(RichText::new("MOSFET Temp").size(10.5).color(text_muted));
                        ui.end_row();

                        ui.label(
                            RichText::new(format!("{deg:5.1}° · {rpm:.0} RPM"))
                                .monospace()
                                .size(11.0)
                                .strong()
                                .color(text_main),
                        );
                        ui.label(
                            RichText::new(&m2_val)
                                .monospace()
                                .size(11.0)
                                .strong()
                                .color(accent),
                        );
                        ui.label(
                            RichText::new(format!("{:.2} V · {:.2} A", state.last_bus_voltage, state.last_bus_current))
                                .monospace()
                                .size(11.0)
                                .color(text_main),
                        );
                        ui.label(
                            RichText::new(format!("{:.1} °C", state.last_temp_mosfet))
                                .monospace()
                                .size(11.0)
                                .strong()
                                .color(temp_col),
                        );
                        ui.end_row();
                    });
            } else {
                egui::Grid::new(format!("m_diag_metrics_compact_{slot}"))
                    .num_columns(2)
                    .spacing([12.0, 4.0])
                    .show(ui, |ui| {
                        ui.label(RichText::new(m1_lbl).size(10.5).color(text_muted));
                        ui.label(RichText::new(m2_lbl).size(10.5).color(text_muted));
                        ui.end_row();
                        ui.label(
                            RichText::new(format!("{deg:5.1}° · {rpm:.0} RPM"))
                                .monospace()
                                .size(11.0)
                                .strong()
                                .color(text_main),
                        );
                        ui.label(
                            RichText::new(&m2_val)
                                .monospace()
                                .size(11.0)
                                .strong()
                                .color(accent),
                        );
                        ui.end_row();
                        ui.label(RichText::new("Bus Supply").size(10.5).color(text_muted));
                        ui.label(RichText::new("MOSFET Temp").size(10.5).color(text_muted));
                        ui.end_row();
                        ui.label(
                            RichText::new(format!("{:.2} V · {:.2} A", state.last_bus_voltage, state.last_bus_current))
                                .monospace()
                                .size(11.0)
                                .color(text_main),
                        );
                        ui.label(
                            RichText::new(format!("{:.1} °C", state.last_temp_mosfet))
                                .monospace()
                                .size(11.0)
                                .strong()
                                .color(temp_col),
                        );
                        ui.end_row();
                    });
            }
        });

    ui.add_space(10.0);

    match m.motor_type {
        MotorType::Bldc => {
            ui.label(
                RichText::new(format!(
                    "Phase Modulation:  Vu {:+.2} V   ·   Vv {:+.2} V   ·   Vw {:+.2} V",
                    state.last_phase_u, state.last_phase_v, state.last_phase_w
                ))
                .monospace()
                .size(11.0)
                .color(text_muted),
            );
            ui.add_space(8.0);
            col3_vector_scope::render_vector_scopes_embedded(vector_scope, ui, theme, diag_w);
        }
        MotorType::Dc => {
            let v_out = state.last_phase_u - state.last_phase_v;
            let duty_pct = if state.last_bus_voltage > 0.5 {
                ((v_out / state.last_bus_voltage) * 100.0).clamp(-100.0, 100.0)
            } else {
                0.0
            };
            Frame::new()
                .fill(surface)
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(7))
                .inner_margin(Margin::same(12))
                .show(ui, |ui| {
                    let inner_w = (diag_w - 26.0).max(160.0);
                    ui.set_width(inner_w);
                    ui.label(
                        RichText::new("H-Bridge Output Stage")
                            .size(12.5)
                            .strong()
                            .color(text_main),
                    );
                    ui.add_space(6.0);
                    ui.label(
                        RichText::new(format!(
                            "V_out: {:+.2} V  ·  Duty: {:+.1}%  ·  PWM: {} Hz  ·  Direction: {}",
                            v_out,
                            duty_pct,
                            m.pwm_frequency_hz,
                            if m.polarity_inverted { "Reversed (-)" } else { "Normal (+)" }
                        ))
                        .monospace()
                        .size(11.5)
                        .color(accent),
                    );
                    ui.add_space(8.0);
                    let frac = ((duty_pct + 100.0) * 0.005).clamp(0.0, 1.0);
                    ui.add(
                        egui::ProgressBar::new(frac)
                            .text(format!("H-Bridge Duty {:+.0}%", duty_pct))
                            .fill(accent),
                    );
                });
        }
        MotorType::Stepper => {
            let est_steps = (m.live_pos_rad / TAU) * (m.full_steps_per_rev as f32);
            Frame::new()
                .fill(surface)
                .stroke(Stroke::new(1.0, border))
                .corner_radius(CornerRadius::same(7))
                .inner_margin(Margin::same(12))
                .show(ui, |ui| {
                    let inner_w = (diag_w - 26.0).max(160.0);
                    ui.set_width(inner_w);
                    ui.label(
                        RichText::new("Stepper Phase Coils")
                            .size(12.5)
                            .strong()
                            .color(text_main),
                    );
                    ui.add_space(6.0);
                    ui.label(
                        RichText::new(format!(
                            "Coil A: {:+.2} V  ·  Coil B: {:+.2} V  ·  Run Limit: {:.2} A",
                            state.last_phase_u, state.last_phase_v, m.stepper_run_current_a
                        ))
                        .monospace()
                        .size(11.5)
                        .color(accent),
                    );
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new(format!(
                            "Estimated Position: {:+.1} full steps ({} stp/rev)",
                            est_steps, m.full_steps_per_rev
                        ))
                        .monospace()
                        .size(11.0)
                        .color(text_muted),
                    );
                });
        }
        MotorType::None => {}
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn render_auto_calibrate_section(
    state: &mut CalibrationState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    surface: egui::Color32,
    border: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    accent: egui::Color32,
    success: egui::Color32,
    warning: egui::Color32,
    danger: egui::Color32,
) {
    let has_tmag5273 = state.sensors.iter().any(|s| {
        s.short_chip.to_ascii_lowercase().contains("tmag")
            || s.name.to_ascii_lowercase().contains("tmag")
    });
    let has_2dof_hardware = state.motors.len() >= 2;
    if !has_2dof_hardware {
        state.auto_calib_is_2dof = false;
    }
    if !has_tmag5273 {
        state.auto_calib_tmag_ellipse = false;
    }

    Frame::new()
        .fill(surface)
        .stroke(Stroke::new(1.0, border))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::same(14))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("2-DOF WORKSPACE & AUTO-CALIBRATION")
                        .size(12.0)
                        .strong()
                        .color(text_main),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    let abort_btn = ui.add_enabled(
                        state.calib_2d_running || state.auto_calib_running,
                        egui::Button::new(
                            RichText::new("Abort / E-Stop")
                                .size(11.0)
                                .color(egui::Color32::WHITE),
                        )
                        .fill(danger),
                    );
                    if abort_btn.clicked() {
                        if state.calib_2d_running {
                            worker.send(WorkerCommand::Abort2DWorkspaceCalib {
                                node_id: state.active_node_id,
                            });
                        }
                        if state.auto_calib_running {
                            worker.send(WorkerCommand::AbortAutoCalibrate {
                                node_id: state.active_node_id,
                            });
                        }
                    }
                    if ui
                        .add_enabled(
                            !state.calib_2d_running,
                            egui::Button::new(RichText::new("Read Boundary").size(11.0)),
                        )
                        .clicked()
                    {
                        worker.send(WorkerCommand::ReadBoundaryLut2D {
                            node_id: state.active_node_id,
                        });
                    }
                });
            });

            if !has_2dof_hardware {
                ui.add_space(6.0);
                ui.label(
                    RichText::new("Single-axis configuration detected. 2-DOF workspace calibration requires at least 2 motors.")
                        .size(11.0)
                        .color(text_muted),
                );
                ui.add_space(6.0);
                ui.horizontal_wrapped(|ui| {
                    ui.checkbox(&mut state.auto_calib_scan_sensors, "Scan Sensors");
                    if has_tmag5273 {
                        ui.checkbox(&mut state.auto_calib_tmag_ellipse, "TMAG5273 Ellipse");
                    }
                    ui.checkbox(&mut state.auto_calib_use_adrc, "ADRC Outer-Loop");
                    ui.checkbox(&mut state.auto_calib_commit_flash, "Commit Flash + .cfg");
                });
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled(
                            !state.auto_calib_running,
                            egui::Button::new(
                                RichText::new("Run 1-DOF Auto-Calibrate")
                                    .size(11.0)
                                    .color(egui::Color32::WHITE),
                            )
                            .fill(accent),
                        )
                        .clicked()
                    {
                        state.auto_calib_running = true;
                        state.auto_calib_progress = 0.0;
                        state.auto_calib_stage_label = "1. Pre-Flight".to_string();
                        state.auto_calib_status = "Starting auto-calibration...".to_string();
                        worker.send(WorkerCommand::StartAutoCalibrate {
                            options: bareconfig_core::engine::auto_calib::AutoCalibOptions {
                                node_id: state.active_node_id,
                                motor_slot: state.selected_motor_slot,
                                board_name: state.assign_board_name.clone(),
                                profile_name: state.assign_profile_name.clone(),
                                ini_path: None,
                                scan_sensors: state.auto_calib_scan_sensors,
                                tmag_ellipse_calib: state.auto_calib_tmag_ellipse,
                                is_2dof: false,
                                use_adrc: state.auto_calib_use_adrc,
                                commit_flash: state.auto_calib_commit_flash,
                            },
                        });
                    }
                    ui.label(RichText::new(&state.auto_calib_status).size(11.0).color(text_muted));
                });
                return;
            }

            // Step 1: Configure (Safety First)
            ui.add_space(8.0);
            ui.label(
                RichText::new("1. CONFIGURE (SAFETY FIRST)")
                    .size(10.5)
                    .strong()
                    .color(text_muted),
            );
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                ui.selectable_value(&mut state.calib_2d_freedrive_mode, false, "Auto Sweep (16-ray)");
                ui.selectable_value(&mut state.calib_2d_freedrive_mode, true, "Freedrive Trace");
                ui.separator();
                ui.checkbox(&mut state.auto_calib_scan_sensors, "Scan Sensors");
                if has_tmag5273 {
                    ui.checkbox(&mut state.auto_calib_tmag_ellipse, "TMAG5273 Ellipse");
                }
            });
            ui.add_space(4.0);
            egui::Grid::new("calib_2d_params_grid")
                .num_columns(4)
                .spacing([12.0, 6.0])
                .show(ui, |ui| {
                    ui.label(RichText::new("Probe Limit (A)").size(11.0).color(text_muted));
                    ui.add(
                        egui::DragValue::new(&mut state.calib_2d_probe_limit_a)
                            .speed(0.02)
                            .range(0.05..=5.0)
                            .fixed_decimals(2),
                    );
                    ui.label(RichText::new("Sweep Speed (rad/s)").size(11.0).color(text_muted));
                    ui.add(
                        egui::DragValue::new(&mut state.calib_2d_sweep_vel_rad_s)
                            .speed(0.05)
                            .range(0.1..=10.0)
                            .fixed_decimals(2),
                    );
                    ui.end_row();

                    ui.label(RichText::new("Stall Threshold").size(11.0).color(text_muted));
                    ui.add(
                        egui::DragValue::new(&mut state.calib_2d_stall_thresh)
                            .speed(0.01)
                            .range(0.005..=2.0)
                            .fixed_decimals(3),
                    );
                    ui.label(RichText::new("Safety Margin (°)").size(11.0).color(text_muted));
                    ui.add(
                        egui::DragValue::new(&mut state.calib_2d_margin_deg)
                            .speed(0.5)
                            .range(0.0..=30.0)
                            .fixed_decimals(1),
                    );
                    ui.end_row();
                });

            ui.add_space(6.0);
            ui.horizontal(|ui| {
                if !state.calib_2d_running {
                    let start_label = if state.calib_2d_freedrive_mode {
                        "Start Freedrive Trace"
                    } else {
                        "Start 16-Ray Sweep"
                    };
                    if ui
                        .add(
                            egui::Button::new(
                                RichText::new(start_label)
                                    .size(11.0)
                                    .color(egui::Color32::WHITE),
                            )
                            .fill(accent),
                        )
                        .clicked()
                    {
                        state.calib_2d_running = true;
                        state.calib_2d_progress = 0.0;
                        state.calib_2d_rays_done = 0;
                        state.calib_2d_trail_deg.clear();
                        state.calib_2d_radii_rad = [0.0; 16];
                        state.calib_2d_has_result = false;
                        state.calib_2d_status = if state.calib_2d_freedrive_mode {
                            "Freedrive active — move joint slowly to trace limits, then click Finish.".to_string()
                        } else {
                            "Starting 16-ray autonomous perimeter sweep...".to_string()
                        };
                        worker.send(WorkerCommand::Start2DWorkspaceCalib {
                            node_id: state.active_node_id,
                            freedrive: state.calib_2d_freedrive_mode,
                            probe_limit: state.calib_2d_probe_limit_a,
                            sweep_vel: state.calib_2d_sweep_vel_rad_s,
                            stall_thresh: state.calib_2d_stall_thresh,
                            margin_deg: state.calib_2d_margin_deg,
                        });
                    }
                } else if state.calib_2d_freedrive_mode {
                    if ui
                        .add(
                            egui::Button::new(
                                RichText::new("Finish Freedrive Trace")
                                    .size(11.0)
                                    .color(egui::Color32::WHITE),
                            )
                            .fill(success),
                        )
                        .clicked()
                    {
                        worker.send(WorkerCommand::Finish2DFreedrive {
                            node_id: state.active_node_id,
                        });
                    }
                }
                ui.label(
                    RichText::new(&state.calib_2d_status)
                        .size(11.0)
                        .color(if state.calib_2d_running {
                            warning
                        } else if state.calib_2d_has_result {
                            success
                        } else {
                            text_muted
                        }),
                );
            });

            // Step 2: Live Run & Polar Workspace Plot (degrees)
            ui.add_space(10.0);
            ui.label(
                RichText::new("2. LIVE RUN & POLAR WORKSPACE PLOT (DEG)")
                    .size(10.5)
                    .strong()
                    .color(text_muted),
            );
            ui.add_space(4.0);
            ui.add(
                egui::ProgressBar::new(state.calib_2d_progress.clamp(0.0, 1.0))
                    .show_percentage()
                    .text(format!(
                        "State {} · Ray {}/16",
                        state.calib_2d_state, state.calib_2d_rays_done
                    )),
            );
            ui.add_space(6.0);

            let cx_deg = state.calib_2d_center_rad[0].to_degrees() as f64;
            let cy_deg = state.calib_2d_center_rad[1].to_degrees() as f64;
            let margin_deg = state.calib_2d_margin_deg.max(0.0) as f64;
            let mut boundary_pts: Vec<[f64; 2]> = Vec::with_capacity(17);
            let mut safe_pts: Vec<[f64; 2]> = Vec::with_capacity(17);
            let mut min_r_deg = f64::INFINITY;
            let mut max_r_deg = 0.0f64;
            let mut zero_rays = 0usize;

            for i in 0..16usize {
                let r_deg = state.calib_2d_radii_rad[i].to_degrees().max(0.0) as f64;
                if r_deg <= 0.01 {
                    zero_rays += 1;
                } else {
                    if r_deg < min_r_deg {
                        min_r_deg = r_deg;
                    }
                    if r_deg > max_r_deg {
                        max_r_deg = r_deg;
                    }
                    let theta = (i as f64) * std::f64::consts::TAU / 16.0;
                    let (st, ct) = theta.sin_cos();
                    boundary_pts.push([cx_deg + r_deg * ct, cy_deg + r_deg * st]);
                    let sr = (r_deg - margin_deg).max(0.0);
                    safe_pts.push([cx_deg + sr * ct, cy_deg + sr * st]);
                }
            }
            let completed_rays = 16usize.saturating_sub(zero_rays);
            if completed_rays >= 2 {
                if let Some(&first) = boundary_pts.first() {
                    boundary_pts.push(first);
                }
                if let Some(&first) = safe_pts.first() {
                    safe_pts.push(first);
                }
            }
            let live_a_deg = state.calib_2d_live_alpha_rad.to_degrees() as f64;
            let live_b_deg = state.calib_2d_live_beta_rad.to_degrees() as f64;
            let show_live_cursor = state.calib_2d_running
                || state.calib_2d_live_alpha_rad.abs() > 1e-4
                || state.calib_2d_live_beta_rad.abs() > 1e-4;

            egui_plot::Plot::new("calib_2d_polar_plot")
                .height(220.0)
                .data_aspect(1.0)
                .x_axis_label("Alpha (°)")
                .y_axis_label("Beta (°)")
                .legend(egui_plot::Legend::default())
                .show(ui, |plot_ui| {
                    if !state.calib_2d_trail_deg.is_empty() {
                        plot_ui.line(
                            egui_plot::Line::new("Swept Trail (°)", state.calib_2d_trail_deg.clone())
                                .color(text_muted)
                                .width(1.5),
                        );
                    }
                    if completed_rays >= 2 && max_r_deg > 0.01 {
                        plot_ui.line(
                            egui_plot::Line::new("Boundary (°)", boundary_pts.clone())
                                .color(accent)
                                .width(2.0),
                        );
                        plot_ui.line(
                            egui_plot::Line::new("Safe Envelope (°)", safe_pts)
                                .color(success)
                                .style(egui_plot::LineStyle::Dashed { length: 6.0 }),
                        );
                    }
                    if completed_rays > 0 && max_r_deg > 0.01 {
                        plot_ui.points(
                            egui_plot::Points::new("Ray Hits", boundary_pts)
                                .color(accent)
                                .radius(3.0),
                        );
                    }
                    plot_ui.points(
                        egui_plot::Points::new("Center (α₀, β₀)", vec![[cx_deg, cy_deg]])
                            .color(warning)
                            .radius(4.5),
                    );
                    if show_live_cursor {
                        plot_ui.line(
                            egui_plot::Line::new(
                                "Cursor Spoke",
                                vec![[cx_deg, cy_deg], [live_a_deg, live_b_deg]],
                            )
                            .color(danger.linear_multiply(0.75))
                            .width(1.2),
                        );
                        plot_ui.points(
                            egui_plot::Points::new("Live (α, β)", vec![[live_a_deg, live_b_deg]])
                                .color(danger)
                                .radius(5.0),
                        );
                    }
                });

            // Step 3: Review & Commit (No Blind Flash Write)
            ui.add_space(10.0);
            ui.label(
                RichText::new("3. REVIEW & COMMIT")
                    .size(10.5)
                    .strong()
                    .color(text_muted),
            );
            ui.add_space(4.0);
            if state.calib_2d_has_result {
                let min_disp = if min_r_deg.is_finite() { min_r_deg } else { 0.0 };
                ui.horizontal_wrapped(|ui| {
                    ui.label(
                        RichText::new(format!("Center: ({cx_deg:.1}°, {cy_deg:.1}°)"))
                            .size(11.0)
                            .color(text_main),
                    );
                    ui.separator();
                    ui.label(
                        RichText::new(format!("Radius: {min_disp:.1}°–{max_r_deg:.1}°"))
                            .size(11.0)
                            .color(text_main),
                    );
                    ui.separator();
                    ui.label(
                        RichText::new(format!("Margin: {:.1}°", state.calib_2d_margin_deg))
                            .size(11.0)
                            .color(text_main),
                    );
                    if zero_rays > 0 {
                        ui.separator();
                        ui.label(
                            RichText::new(format!("{zero_rays} unvisited ray(s)"))
                                .size(11.0)
                                .color(warning),
                        );
                    }
                });
            } else {
                ui.label(
                    RichText::new("No BoundaryLut2D loaded yet. Run a sweep/freedrive or click Read Boundary.")
                        .size(11.0)
                        .color(text_muted),
                );
            }
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                ui.checkbox(&mut state.calib_2d_boundary_enabled, "Enable Boundary Guard");
                let can_commit = state.calib_2d_has_result && !state.calib_2d_running;
                if ui
                    .add_enabled(
                        can_commit,
                        egui::Button::new(RichText::new("Apply to RAM").size(11.0)),
                    )
                    .clicked()
                {
                    worker.send(WorkerCommand::ApplyBoundaryLut2D {
                        node_id: state.active_node_id,
                        enabled: state.calib_2d_boundary_enabled,
                        margin_deg: state.calib_2d_margin_deg,
                        save_to_flash: false,
                    });
                }
                if ui
                    .add_enabled(
                        can_commit,
                        egui::Button::new(
                            RichText::new("Save to Flash")
                                .size(11.0)
                                .color(egui::Color32::WHITE),
                        )
                        .fill(success),
                    )
                    .clicked()
                {
                    worker.send(WorkerCommand::ApplyBoundaryLut2D {
                        node_id: state.active_node_id,
                        enabled: state.calib_2d_boundary_enabled,
                        margin_deg: state.calib_2d_margin_deg,
                        save_to_flash: true,
                    });
                }
            });
        });
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn render_kinematics_fit_section(
    state: &mut CalibrationState,
    ui: &mut Ui,
    worker: &WorkerHandles,
    surface: egui::Color32,
    border: egui::Color32,
    text_main: egui::Color32,
    text_muted: egui::Color32,
    accent: egui::Color32,
    success: egui::Color32,
    warning: egui::Color32,
) {
    use bareconfig_core::engine::kinematics_fit::fit_kinematics_1d;

    Frame::new()
        .fill(surface)
        .stroke(Stroke::new(1.0, border))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::same(14))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("DETECT KINEMATICS (HOST-SIDE F64 FIT)")
                        .size(12.0)
                        .strong()
                        .color(text_main),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if ui
                        .add(
                            egui::Button::new(RichText::new("Detect Kinematics").size(11.0).color(egui::Color32::WHITE))
                                .fill(accent),
                        )
                        .clicked()
                    {
                        if state.kin_samples.len() < 8 {
                            state.kin_fit_status =
                                "Record at least 8 sweep samples first.".to_string();
                            state.kin_fit_report = None;
                        } else {
                            match fit_kinematics_1d(&state.kin_samples) {
                                Ok(report) => {
                                    let best_name = report
                                        .best()
                                        .map(|b| format!("{} (RMSE {:.3}°)", b.name, b.rmse_deg))
                                        .unwrap_or_default();
                                    state.kin_selected_candidate = report.best_index;
                                    state.kin_fit_status = if report.used_lut_fallback {
                                        format!("LUT fallback active · Best: {best_name}")
                                    } else {
                                        format!("Best fit: {best_name}")
                                    };
                                    state.kin_fit_report = Some(report);
                                }
                                Err(e) => {
                                    state.kin_fit_status = format!("Fit failed: {e}");
                                }
                            }
                        }
                    }
                    ui.checkbox(&mut state.kin_temp_sensor_enabled, "Temp Output Sensor");
                });
            });

            ui.add_space(4.0);
            ui.label(RichText::new(&state.kin_fit_status).size(11.0).color(text_muted));

            if let Some(report) = &state.kin_fit_report {
                ui.add_space(6.0);
                ui.horizontal_wrapped(|ui| {
                    for (idx, cand) in report.candidates.iter().enumerate() {
                        let selected = idx == state.kin_selected_candidate;
                        let badge_color = if selected {
                            success
                        } else if cand.name == "LutTransmission" && report.used_lut_fallback {
                            warning
                        } else {
                            text_muted
                        };
                        let label = format!("{}  {:.3}°  R²={:.4}", cand.name, cand.rmse_deg, cand.r_squared);
                        if ui
                            .selectable_label(selected, RichText::new(label).size(11.0).color(badge_color))
                            .clicked()
                        {
                            state.kin_selected_candidate = idx;
                        }
                    }
                });

                if let Some(sel) = report.candidates.get(state.kin_selected_candidate) {
                    ui.add_space(6.0);
                    let raw_pts: Vec<[f64; 2]> = state.kin_samples.iter().map(|&(x, y)| [x, y]).collect();
                    let fit_pts: Vec<[f64; 2]> = state
                        .kin_samples
                        .iter()
                        .zip(sel.predicted_rad.iter())
                        .filter(|(_, p)| p.is_finite())
                        .map(|(&(x, _), &p)| [x, p])
                        .collect();

                    egui_plot::Plot::new("kinematics_fit_overlay")
                        .height(140.0)
                        .show_axes(true)
                        .show(ui, |plot_ui| {
                            plot_ui.points(egui_plot::Points::new("Measured", raw_pts).radius(2.5));
                            plot_ui.line(egui_plot::Line::new("Fitted", fit_pts));
                        });

                    ui.add_space(6.0);
                    if ui.button("Apply & Save Fitted Model").clicked() {
                        let (coupling_mask, gear_ratio, diff_matrix, linkage_lengths) =
                            sel.model.to_control_table_params();
                        worker.send(WorkerCommand::ApplyJointKinematics {
                            node_id: state.active_node_id,
                            coupling_mask,
                            sensor_map: [0, 1, 2, 3],
                            gear_ratio,
                            diff_matrix,
                            linkage_lengths,
                            soft_min_rad: -3.14,
                            soft_max_rad: 3.14,
                            homing_offset: 0.0,
                        });
                        if state.kin_temp_sensor_enabled {
                            state.kin_temp_sensor_enabled = false;
                            state.kin_fit_status = format!(
                                "Applied {} to ControlTable and unbound temporary output sensor",
                                sel.name
                            );
                        } else {
                            state.kin_fit_status = format!("Applied {} to ControlTable", sel.name);
                        }
                    }
                }
            }
        });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dynamic_board_hydration_classifies_motor_bound_and_external_sensors() {
        let cfg = bareconfig_core::bsp::schema::parse_barefoc_cfg(crate::setup::cfg_editor::DEFAULT_MINIATA_SAMPLE)
            .expect("valid sample cfg");
        let mut cal = CalibrationState::default();
        cal.sync_from_board_config(&cfg);
        assert_eq!(cal.motors.len(), cfg.total_motor_channels());
        assert!(cal.motors[0].enabled);
        // Every motor must have a MotorBound rotor sensor
        for m in 0..cal.motors.len() {
            let s = cal.motor_sensor(m).expect("motor must have a bound rotor sensor");
            assert_eq!(s.role, SensorRole::MotorBound { motor_slot: m });
        }
        // Any remaining sensors are ExternalJoint
        for idx in cal.external_sensor_indices() {
            assert_eq!(cal.sensors[idx].role, SensorRole::ExternalJoint);
        }
    }

    #[test]
    fn physical_encoder_detection_separates_encoders_from_sensorless() {
        assert!(is_physical_encoder_type(SensorType::Mt6701 as u8));
        assert!(is_physical_encoder_type(SensorType::As5600 as u8));
        assert!(!is_physical_encoder_type(SensorType::None as u8));
        assert!(!is_physical_encoder_type(SensorType::SensorlessBemf as u8));
        assert!(!is_physical_encoder_type(SensorType::SensorlessOrtega as u8));
        assert!(!is_physical_encoder_type(SensorType::SensorlessHfi as u8));
    }

    #[test]
    fn canonical_sensor_type_resolution_covers_common_ics() {
        assert_eq!(sensor_type_from_cfg_str("mt6701_ssi"), SensorType::Mt6701);
        assert_eq!(sensor_type_from_cfg_str("as5600_i2c"), SensorType::As5600);
        assert_eq!(sensor_type_from_cfg_str("tmag5273"), SensorType::Tmag5273);
        assert_eq!(sensor_type_from_cfg_str("hall"), SensorType::Hall);
        assert_eq!(sensor_type_from_cfg_str("none"), SensorType::None);
    }

    #[test]
    fn remove_motor_preserves_physical_slots_and_add_reclaims_lowest_free_slot() {
        let (cmd_tx, cmd_rx) = std::sync::mpsc::channel();
        let worker = WorkerHandles::from_sender(cmd_tx);

        let mut cal = CalibrationState::default();
        cal.driver_pool = DriverResourcePool {
            stages: (0..3)
                .map(|i| bareconfig_core::bsp::driver_pool::DriverStageResource {
                    stage_idx: i,
                    cfg_name: format!("m{i}"),
                    driver_ic: "DRV8311".to_string(),
                    capable_motor_mask: 0x02,
                    total_half_bridges: 3,
                    is_indexed_stepper: false,
                    has_per_phase_shunts: false,
                    runtime_configurable: false,
                    pwm_frequency_hz: 24_000,
                    preferred_motor_type: MotorType::Bldc,
                })
                .collect(),
        };
        cal.motors = (0..3)
            .map(|slot| {
                let mut m = MotorSlotConfig::default_for(slot);
                m.name = format!("Motor {}", slot + 1);
                m.motor_type = MotorType::Bldc;
                m.allocation = Some(MotorHardwareAllocation {
                    stage_idx: slot,
                    hb_start: 0,
                    hb_count: 3,
                    port_label: format!("U{slot}/V{slot}/W{slot}"),
                    motor_type: MotorType::Bldc,
                });
                m
            })
            .collect();

        // Remove M0: M1 and M2 must keep physical slots 1 and 2.
        assert!(cal.remove_motor(0, &worker));
        let slots: Vec<usize> = cal.motors.iter().map(|m| m.slot).collect();
        assert_eq!(slots, vec![1, 2]);
        assert!(!cal.remove_motor(0, &worker));

        let cmds: Vec<WorkerCommand> = cmd_rx.try_iter().collect();
        assert!(
            !cmds.iter().any(|c| matches!(c, WorkerCommand::SetMotorEnabled { .. })),
            "remove_motor must not send unsupported SetMotorEnabled commands"
        );
        assert!(cmds.iter().any(|c| matches!(
            c,
            WorkerCommand::WriteRegister { address, data, .. }
                if *address == registers::REG_MOTOR0_TYPE && data == &[MotorType::None as u8]
        )));

        // Re-adding must reclaim freed physical slot 0.
        assert!(cal.add_motor(MotorType::Bldc, &worker));
        let slots: Vec<usize> = cal.motors.iter().map(|m| m.slot).collect();
        assert_eq!(slots, vec![0, 1, 2]);
        let add_cmds: Vec<WorkerCommand> = cmd_rx.try_iter().collect();
        assert!(
            !add_cmds.iter().any(|c| matches!(c, WorkerCommand::SetMotorEnabled { .. })),
            "add_motor must not send unsupported SetMotorEnabled commands"
        );
    }
}
