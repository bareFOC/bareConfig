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

use crate::bsp::schema::BarefocBoardConfig;
use crate::engine::registers::SensorType;
use crate::engine::worker::{DiscoveredSensorInfo, TelemetryData, WorkerCommand, WorkerHandles};
use crate::icons;
use crate::studio::col3_vector_scope::{self, VectorScopeState};
use crate::theme::ThemeMode;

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
    pub enabled: bool,
    pub cfg_defined: bool,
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
            name: format!("m{slot}"),
            driver_ic: "drv8311".to_string(),
            enabled: true,
            cfg_defined: true,
            pole_pairs: 7,
            phase_resistance: 0.42,
            phase_inductance_mh: 0.18,
            kv_rating: 320.0,
            voltage_align: 1.5,
            pwm_frequency_hz: 24_000,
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
    pub crc_errors: u16,
    pub present: bool,
}

impl LiveSensorChannel {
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
    pub selected_motor_slot: usize,
    pub right_tab: BoardSetupRightTab,
    pub motors: Vec<MotorSlotConfig>,
    pub sensors: Vec<LiveSensorChannel>,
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
}

impl Default for CalibrationState {
    fn default() -> Self {
        let mut s = Self {
            selected_motor_slot: 0,
            right_tab: BoardSetupRightTab::RotorSensor,
            motors: vec![MotorSlotConfig::default_for(0)],
            sensors: vec![LiveSensorChannel::default_for(0)],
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

        // 1. Hydrate Motor Drivers dynamically from `motor_driver_slots()` FIRST
        let mut motors: Vec<MotorSlotConfig> = Vec::new();
        let driver_slots = cfg.motor_driver_slots();
        let default_pp = cfg.defaults.pole_pairs.max(1);
        for (drv_name, md) in driver_slots {
            let ch_count = md.channel_count().max(1);
            for ch in 0..ch_count {
                let slot = motors.len();
                let display_name = if ch_count == 1 {
                    drv_name.to_string()
                } else {
                    format!("{drv_name}_ch{ch}")
                };
                let mut m = MotorSlotConfig::default_for(slot);
                m.name = display_name;
                m.driver_ic = md.driver_type.clone();
                m.enabled = true;
                m.cfg_defined = true;
                m.pole_pairs = default_pp as u16;
                m.pwm_frequency_hz = if md.pwm_frequency_hz > 0 {
                    md.pwm_frequency_hz
                } else {
                    24_000
                };
                m.assigned_sensor_slot = None;
                motors.push(m);
            }
        }
        if motors.is_empty() {
            let mut m = MotorSlotConfig::default_for(0);
            m.assigned_sensor_slot = None;
            motors.push(m);
        }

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
            node_id: 1,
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
            if s.has_physical_encoder() {
                if let Some(&mag) = data
                    .dyn_sensor_mag_fields
                    .get(i)
                    .or_else(|| data.sensor_mag_fields.get(i))
                {
                    if mag > 0.0 {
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
                if !s.cfg_locked {
                    s.sensor_type_id = info.sensor_type_id;
                    s.bus_addr_or_cs = info.bus_addr_or_cs;
                    s.refresh_labels();
                }
            } else {
                let new_slot = self.sensors.len();
                let mut ch = LiveSensorChannel::new_external(new_slot);
                ch.sensor_type_id = info.sensor_type_id;
                ch.bus_addr_or_cs = info.bus_addr_or_cs;
                ch.refresh_labels();
                self.sensors.push(ch);
            }
        }
        self.discovered_sensors = discovered;
        self.refresh_motor_sensor_labels();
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
        let aligned = self.motors.iter().filter(|m| m.enabled && m.align_complete).count();
        (aligned, enabled)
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
            worker.send(WorkerCommand::SetMotorEnabled {
                node_id: 1,
                motor_slot: slot,
                enabled: m.enabled,
            });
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
            if let Some(s) = self.motor_sensor(slot) {
                worker.send(WorkerCommand::AssignSensorToMotor {
                    node_id: 1,
                    motor_slot: slot,
                    sensor_type: s.sensor_type_id,
                    bus_addr_or_cs: s.bus_addr_or_cs,
                    board_name: self.assign_board_name.clone(),
                    profile_name: self.assign_profile_name.clone(),
                    ini_path: None,
                    save_to_flash: false,
                });
            }
        }
        for (slot, s) in self.sensors.iter().enumerate() {
            if !s.cfg_locked {
                worker.send(WorkerCommand::ConfigureSensorPort {
                    node_id: 1,
                    sensor_slot: slot,
                    sensor_type: s.sensor_type_id,
                    bus_addr_or_cs: s.bus_addr_or_cs,
                });
            }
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
            "Saved {} motor(s) & {} external sensor(s) to flash NVM & {}.{}.ini",
            self.motors.len(),
            self.external_sensor_indices().len(),
            self.assign_board_name,
            self.assign_profile_name
        );
        self.nvm_message = self.save_status.clone();
    }
}

/// Renders Stage 3: Board Setup with two clean stacked structural sections:
/// 1. `Motors & Hardware` (each motor owns its own rotor sensor + live FOC diagnostics)
/// 2. `External & Joint Sensors` (stacked directly below for all non-motor / joint output sensors)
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

    if state.motors.is_empty() {
        state.motors.push(MotorSlotConfig::default_for(0));
    }
    if state.sensors.is_empty() {
        state.sensors.push(LiveSensorChannel::default_for(0));
    }
    if state.selected_motor_slot >= state.motors.len() {
        state.selected_motor_slot = 0;
    }

    let total_rect = ui.available_rect_before_wrap();
    let footer_h = 52.0;
    let gap = 12.0;

    let footer_rect = Rect::from_min_size(
        Pos2::new(total_rect.left(), (total_rect.bottom() - footer_h).max(total_rect.top() + 200.0)),
        Vec2::new(total_rect.width(), footer_h),
    );
    let body_h = (footer_rect.top() - gap - total_rect.top()).max(200.0);
    let body_rect = Rect::from_min_size(total_rect.min, Vec2::new(total_rect.width(), body_h));

    ui.allocate_rect(total_rect, egui::Sense::hover());

    // -------------------------------------------------------------------------
    // SCROLLABLE TWO-SECTION WORKSPACE
    // -------------------------------------------------------------------------
    ui.scope_builder(UiBuilder::new().max_rect(body_rect), |ui| {
        egui::ScrollArea::vertical()
            .id_salt("board_setup_stacked_scroll")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                let content_w = (ui.available_width() - 4.0).max(260.0);
                ui.set_max_width(content_w);

                // =============================================================
                // SECTION 1: MOTORS & HARDWARE (Motor Driver + Bound Rotor Sensor + Diagnostics)
                // =============================================================
                Frame::new()
                    .fill(surface)
                    .stroke(Stroke::new(1.0, border))
                    .corner_radius(CornerRadius::same(8))
                    .inner_margin(Margin::same(16))
                    .show(ui, |ui| {
                        let sec_inner_w = (content_w - 34.0).max(220.0);
                        ui.set_width(sec_inner_w);
                        ui.set_max_width(sec_inner_w);

                        // Section header
                        ui.horizontal(|ui| {
                            icons::render_icon(ui, "cpu", 16.0, theme.primary());
                            ui.add_space(4.0);
                            ui.label(
                                RichText::new("Motors & Hardware")
                                    .size(15.5)
                                    .strong()
                                    .color(text_main),
                            );
                            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                                let (cal_count, enabled_count) = state.aligned_enabled_counts();
                                ui.label(
                                    RichText::new(format!(
                                        "{enabled_count}/{} enabled · {cal_count} aligned",
                                        state.motors.len()
                                    ))
                                    .monospace()
                                    .size(11.5)
                                    .color(if cal_count > 0 && cal_count == enabled_count {
                                        success
                                    } else {
                                        text_muted
                                    }),
                                );
                            });
                        });

                        ui.add_space(10.0);

                        // Dynamic 1..N Motor Rail
                        render_motor_channel_rail(
                            state, ui, worker, theme, surface, border, text_main, text_muted, success, warning,
                            sec_inner_w,
                        );

                        ui.add_space(14.0);

                        // 2-Pane Split inside Motors & Hardware:
                        // Left (52%): Driver Enable, Specs, Open-Loop Spin & Auto-Alignment
                        // Right (48%): Selected Motor's Rotor Sensor | Selected Motor's FOC Diagnostics
                        let two_pane = sec_inner_w >= 780.0;

                        if two_pane {
                            let col_gap = 12.0;
                            let left_w = ((sec_inner_w - col_gap - 2.0) * 0.52).floor();
                            let right_w = (sec_inner_w - col_gap - 2.0 - left_w).floor().max(240.0);
                            let left_inner_w = (left_w - 30.0).max(160.0);
                            let right_inner_w = (right_w - 30.0).max(160.0);

                            ui.horizontal_top(|ui| {
                                ui.spacing_mut().item_spacing.x = col_gap;
                                ui.allocate_ui_with_layout(
                                    Vec2::new(left_w, 0.0),
                                    Layout::top_down(Align::LEFT),
                                    |ui| {
                                        ui.set_max_width(left_w);
                                        Frame::new()
                                            .fill(theme.base_100())
                                            .stroke(Stroke::new(1.0, border))
                                            .corner_radius(CornerRadius::same(7))
                                            .inner_margin(Margin::same(14))
                                            .show(ui, |ui| {
                                                ui.set_width(left_inner_w);
                                                ui.set_max_width(left_inner_w);
                                                render_motor_bringup_pane(
                                                    state, ui, worker, theme, border, text_main, text_muted, accent,
                                                    success, warning,
                                                );
                                            });
                                    },
                                );
                                ui.allocate_ui_with_layout(
                                    Vec2::new(right_w, 0.0),
                                    Layout::top_down(Align::LEFT),
                                    |ui| {
                                        ui.set_max_width(right_w);
                                        Frame::new()
                                            .fill(theme.base_100())
                                            .stroke(Stroke::new(1.0, border))
                                            .corner_radius(CornerRadius::same(7))
                                            .inner_margin(Margin::same(14))
                                            .show(ui, |ui| {
                                                ui.set_width(right_inner_w);
                                                ui.set_max_width(right_inner_w);
                                                render_motor_right_header(
                                                    state, ui, theme, border, text_main, text_muted, accent,
                                                );
                                                ui.add_space(10.0);
                                                match state.right_tab {
                                                    BoardSetupRightTab::RotorSensor => {
                                                        render_motor_rotor_sensor_pane(
                                                            state, ui, worker, theme, surface, border, text_main,
                                                            text_muted, accent, success, warning,
                                                        );
                                                    }
                                                    BoardSetupRightTab::MotorDiagnostics => {
                                                        render_motor_diagnostics_pane(
                                                            state, vector_scope, ui, theme, surface, border, text_main,
                                                            text_muted, accent, success, warning,
                                                        );
                                                    }
                                                }
                                            });
                                    },
                                );
                            });
                        } else {
                            let pane_inner_w = (sec_inner_w - 30.0).max(160.0);
                            Frame::new()
                                .fill(theme.base_100())
                                .stroke(Stroke::new(1.0, border))
                                .corner_radius(CornerRadius::same(7))
                                .inner_margin(Margin::same(14))
                                .show(ui, |ui| {
                                    ui.set_width(pane_inner_w);
                                    ui.set_max_width(pane_inner_w);
                                    render_motor_bringup_pane(
                                        state, ui, worker, theme, border, text_main, text_muted, accent, success,
                                        warning,
                                    );
                                });
                            ui.add_space(10.0);
                            Frame::new()
                                .fill(theme.base_100())
                                .stroke(Stroke::new(1.0, border))
                                .corner_radius(CornerRadius::same(7))
                                .inner_margin(Margin::same(14))
                                .show(ui, |ui| {
                                    ui.set_width(pane_inner_w);
                                    ui.set_max_width(pane_inner_w);
                                    render_motor_right_header(
                                        state, ui, theme, border, text_main, text_muted, accent,
                                    );
                                    ui.add_space(10.0);
                                    match state.right_tab {
                                        BoardSetupRightTab::RotorSensor => {
                                            render_motor_rotor_sensor_pane(
                                                state, ui, worker, theme, surface, border, text_main, text_muted,
                                                accent, success, warning,
                                            );
                                        }
                                        BoardSetupRightTab::MotorDiagnostics => {
                                            render_motor_diagnostics_pane(
                                                state, vector_scope, ui, theme, surface, border, text_main,
                                                text_muted, accent, success, warning,
                                            );
                                        }
                                    }
                                });
                        }
                    });

                ui.add_space(14.0);

                // =============================================================
                // SECTION 2: EXTERNAL & JOINT SENSORS (Stacked Below Motors)
                // =============================================================
                render_external_sensors_section(
                    state, ui, worker, theme, surface, border, text_main, text_muted, accent, success, warning,
                    content_w,
                );

                ui.add_space(8.0);
            });
    });

    // -------------------------------------------------------------------------
    // PINNED BOTTOM ACTION BAR (Responsive — CTA buttons never clip)
    // -------------------------------------------------------------------------
    ui.scope_builder(UiBuilder::new().max_rect(footer_rect), |ui| {
        Frame::new()
            .fill(surface)
            .stroke(Stroke::new(1.0, border))
            .corner_radius(CornerRadius::same(8))
            .inner_margin(Margin::symmetric(12, 8))
            .show(ui, |ui| {
                let inner_w = (footer_rect.width() - 26.0).max(200.0);
                ui.set_width(inner_w);
                ui.set_max_width(inner_w);
                let save_w = if inner_w < 460.0 { 138.0 } else { 184.0 };
                let next_w = if inner_w < 460.0 { 150.0 } else { 186.0 };
                let mid_w = inner_w - save_w - next_w - 24.0;

                ui.horizontal(|ui| {
                    let save_label = if inner_w < 460.0 {
                        if state.dirty { "Save Board *" } else { "Save Board" }
                    } else if state.dirty {
                        "Save to Board & Profile *"
                    } else {
                        "Save to Board & Profile"
                    };
                    let save_btn = egui::Button::new(
                        RichText::new(save_label)
                            .size(12.0)
                            .strong()
                            .color(if state.dirty { theme.primary_content() } else { text_main }),
                    )
                    .fill(if state.dirty { theme.primary() } else { theme.base_100() })
                    .stroke(Stroke::new(1.0, if state.dirty { theme.primary() } else { border }))
                    .corner_radius(CornerRadius::same(6));
                    if ui.add_sized([save_w, 34.0], save_btn).clicked() {
                        state.save_board_and_profile(worker);
                    }

                    if mid_w >= 80.0 {
                        ui.allocate_ui_with_layout(
                            Vec2::new(mid_w, 34.0),
                            Layout::left_to_right(Align::Center),
                            |ui| {
                                ui.set_max_width(mid_w);
                                let (txt, col) = if !state.save_status.is_empty() {
                                    (state.save_status.as_str(), success)
                                } else {
                                    (
                                        "Writes motor drivers, rotor sensors, external sensors & alignment to flash + INI",
                                        text_muted,
                                    )
                                };
                                ui.add(egui::Label::new(RichText::new(txt).size(11.5).color(col)).truncate());
                            },
                        );
                    }

                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        let next_lbl = if inner_w < 460.0 {
                            "Joints & Drive ->"
                        } else {
                            "Continue to Joints & Drive"
                        };
                        let next_btn = egui::Button::new(
                            RichText::new(next_lbl)
                                .size(12.0)
                                .strong()
                                .color(theme.primary_content()),
                        )
                        .fill(theme.primary())
                        .stroke(Stroke::new(1.0, theme.primary()))
                        .corner_radius(CornerRadius::same(6));
                        if ui.add_sized([next_w, 34.0], next_btn).clicked() {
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
    warning: egui::Color32,
    avail_w: f32,
) {
    let total = state.motors.len();

    // 1-motor board: clean single-motor hardware strip (zero phantom M1/M2/M3 tabs)
    if total == 1 {
        let m = &state.motors[0];
        let sensor_summary = state
            .motor_sensor(0)
            .map(|s| s.short_chip.clone())
            .unwrap_or_else(|| "None".to_string());
        Frame::new()
            .fill(theme.base_100())
            .stroke(Stroke::new(1.0, border))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(12, 8))
            .show(ui, |ui| {
                let inner_w = (avail_w - 26.0).max(160.0);
                ui.set_width(inner_w);
                ui.set_max_width(inner_w);
                ui.horizontal_wrapped(|ui| {
                    ui.label(
                        RichText::new(format!("M0 · {}", m.name))
                            .size(13.5)
                            .strong()
                            .color(text_main),
                    );
                    ui.label(
                        RichText::new(format!("({})  ·  {} PP  ·  Rotor: {sensor_summary}", m.driver_ic, m.pole_pairs))
                            .monospace()
                            .size(11.5)
                            .color(text_muted),
                    );
                    let (badge, col) = if !m.enabled {
                        ("Driver Disabled", warning)
                    } else if !state.motor_has_physical_encoder(0) {
                        ("Enabled · Open-Loop / Sensorless", text_muted)
                    } else if m.align_complete {
                        ("Aligned & Ready", success)
                    } else {
                        ("Enabled · Needs Alignment", text_muted)
                    };
                    ui.label(RichText::new(format!("· {badge}")).monospace().size(11.5).strong().color(col));
                });
            });
        return;
    }

    // Multi-motor board (2..N motors): dynamic channel tabs with horizontal scroll fallback
    let slot_gap = 8.0;
    let tab_w = ((avail_w - slot_gap * (total.saturating_sub(1) as f32) - 2.0) / (total as f32))
        .floor()
        .clamp(112.0, 210.0);

    egui::ScrollArea::horizontal()
        .id_salt("motor_channel_rail_hscroll")
        .auto_shrink([false, true])
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = slot_gap;
                for slot in 0..total {
                    let m = &state.motors[slot];
                    let selected = state.selected_motor_slot == slot;
                    let has_enc = state.motor_has_physical_encoder(slot);
                    let rotor_short = state
                        .motor_sensor(slot)
                        .map(|s| s.short_chip.as_str())
                        .unwrap_or("None");
                    let status_txt = if !m.enabled {
                        "Disabled".to_string()
                    } else if !has_enc {
                        rotor_short.to_string()
                    } else if m.align_complete {
                        format!("{rotor_short} · Aligned")
                    } else {
                        rotor_short.to_string()
                    };

                    let (rect, resp) = ui.allocate_exact_size(Vec2::new(tab_w, 42.0), egui::Sense::click());
                    let fill = if selected {
                        theme.primary()
                    } else if resp.hovered() {
                        theme.base_300()
                    } else {
                        theme.base_100()
                    };
                    let stroke_col = if selected {
                        theme.primary()
                    } else if !m.enabled {
                        border
                    } else if m.align_complete {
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
                    } else if !m.enabled {
                        text_muted
                    } else {
                        text_main
                    };
                    let sub_col = if selected {
                        theme.primary_content()
                    } else if !m.enabled {
                        warning
                    } else if m.align_complete {
                        success
                    } else {
                        text_muted
                    };

                    painter.text(
                        Pos2::new(rect.left() + 10.0, rect.top() + 7.0),
                        egui::Align2::LEFT_TOP,
                        format!("M{slot} · {}", m.name),
                        egui::FontId::proportional(12.5),
                        title_col,
                    );
                    painter.text(
                        Pos2::new(rect.left() + 10.0, rect.top() + 24.0),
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
                }
            });
        });
    let _ = surface;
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
    let slot = state.selected_motor_slot;
    let pane_w = ui.available_width().max(200.0);
    let sp = ui.spacing().item_spacing.x;
    let btn_w = ((pane_w - sp - 2.0) / 2.0).floor().max(96.0);
    ui.horizontal(|ui| {
        for (tab, label) in [
            (BoardSetupRightTab::RotorSensor, format!("M{slot} Rotor Sensor")),
            (BoardSetupRightTab::MotorDiagnostics, format!("M{slot} FOC Diagnostics")),
        ] {
            let active = state.right_tab == tab;
            let btn = egui::Button::new(
                RichText::new(label)
                    .size(12.0)
                    .strong()
                    .color(if active { accent } else { text_muted }),
            )
            .fill(if active { theme.base_200() } else { egui::Color32::TRANSPARENT })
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
) {
    let slot = state.selected_motor_slot.min(state.motors.len().saturating_sub(1));
    let pane_w = ui.available_width().max(240.0);
    let has_encoder = state.motor_has_physical_encoder(slot);

    // -------------------------------------------------------------------------
    // DRIVER ENABLE & HARDWARE PARAMETERS
    // -------------------------------------------------------------------------
    ui.horizontal(|ui| {
        ui.label(
            RichText::new(format!("M{slot} · {}", state.motors[slot].name))
                .size(15.5)
                .strong()
                .color(text_main),
        );
        ui.label(
            RichText::new(&state.motors[slot].driver_ic)
                .monospace()
                .size(11.5)
                .color(text_muted),
        );

        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let enabled = state.motors[slot].enabled;
            let toggle_lbl = if enabled { "Driver Enabled" } else { "Driver Disabled" };
            let toggle_col = if enabled { success } else { warning };
            let toggle_btn = egui::Button::new(
                RichText::new(toggle_lbl).size(11.5).strong().color(toggle_col),
            )
            .fill(theme.base_200())
            .stroke(Stroke::new(1.0, toggle_col))
            .corner_radius(CornerRadius::same(5));
            if ui.add_sized([116.0, 26.0], toggle_btn).clicked() {
                let next_en = !enabled;
                state.motors[slot].enabled = next_en;
                state.dirty = true;
                if !next_en && state.active_open_loop_motor == Some(slot) {
                    state.stop_open_loop(worker);
                }
                worker.send(WorkerCommand::SetMotorEnabled {
                    node_id: 1,
                    motor_slot: slot,
                    enabled: next_en,
                });
            }
        });
    });

    ui.add_space(4.0);
    ui.horizontal(|ui| {
        ui.label(RichText::new("Rotor Sensor:").size(11.5).color(text_muted));
        ui.label(
            RichText::new(&state.motors[slot].assigned_sensor_label)
                .monospace()
                .size(11.5)
                .color(if has_encoder { accent } else { text_muted }),
        );
    });
    ui.add_space(10.0);

    let motor_enabled = state.motors[slot].enabled;
    if !motor_enabled {
        Frame::new()
            .fill(theme.base_200())
            .stroke(Stroke::new(1.0, warning))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(12, 8))
            .show(ui, |ui| {
                ui.label(
                    RichText::new(
                        "Motor driver is disabled. Enable the driver above to run open-loop tests, align, or assign this motor to a joint.",
                    )
                    .size(12.0)
                    .color(warning),
                );
            });
        ui.add_space(10.0);
    }

    let mut changed = false;
    ui.add_enabled_ui(motor_enabled, |ui| {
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
                        .fill(if active { theme.primary() } else { theme.base_200() })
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
    });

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

    ui.add_space(12.0);
    ui.separator();
    ui.add_space(12.0);

    // -------------------------------------------------------------------------
    // OPEN-LOOP TEST SPIN (DEADMAN HOLD)
    // -------------------------------------------------------------------------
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
    ui.add_enabled_ui(motor_enabled, |ui| {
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
            .fill(if ccw_active { accent } else { theme.base_200() })
            .stroke(Stroke::new(1.0, if ccw_active { accent } else { border }))
            .corner_radius(CornerRadius::same(6));
            if ui.add_sized([dir_w, 36.0], ccw_btn).is_pointer_button_down_on() {
                desired_dir = -1;
            }

            let stop_btn = egui::Button::new(
                RichText::new("STOP").size(12.0).strong().color(theme.error()),
            )
            .fill(theme.base_200())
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
            .fill(if cw_active { accent } else { theme.base_200() })
            .stroke(Stroke::new(1.0, if cw_active { accent } else { border }))
            .corner_radius(CornerRadius::same(6));
            if ui.add_sized([dir_w, 36.0], cw_btn).is_pointer_button_down_on() {
                desired_dir = 1;
            }
        });
    });

    if motor_enabled && desired_dir != 0 {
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

    ui.add_space(12.0);
    ui.separator();
    ui.add_space(12.0);

    // -------------------------------------------------------------------------
    // ELECTRICAL AUTO-ALIGNMENT (for encoder-equipped motors)
    // -------------------------------------------------------------------------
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
                "No physical rotor encoder is configured for this motor. Select an encoder in the M{slot} Rotor Sensor panel to enable electrical alignment, or continue in Open-Loop / Sensorless mode."
            ))
            .size(11.5)
            .color(text_muted),
        );
        return;
    }

    ui.add_enabled_ui(motor_enabled, |ui| {
        ui.checkbox(
            &mut state.safety_gate_confirmed,
            RichText::new("Motor shaft is unobstructed and safe to spin freely")
                .size(12.0)
                .color(text_main),
        );
        ui.add_space(8.0);

        ui.horizontal_wrapped(|ui| {
            let align_enabled =
                motor_enabled && state.safety_gate_confirmed && !state.motors[slot].align_in_progress;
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
            .fill(if align_enabled { theme.primary() } else { theme.base_200() })
            .stroke(Stroke::new(1.0, if align_enabled { theme.primary() } else { border }))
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
    let Some(s_idx) = state.motor_sensor_index(motor_slot) else {
        ui.label(
            RichText::new("No rotor sensor slot bound to this motor.")
                .size(12.0)
                .color(text_muted),
        );
        return;
    };

    let sensor = state.sensors[s_idx].clone();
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
        ui.label(
            RichText::new(format!("M{motor_slot} Commutation Sensor (S{s_idx} · {})", sensor.name))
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
                worker.send(WorkerCommand::ScanSensors { node_id: 1 });
            }
        });
    });

    ui.add_space(4.0);
    ui.label(
        RichText::new("Motor rotor sensors are configured here in Board Setup and shown read-only in Joints.")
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

    // Sensor Hardware Configuration (CFG Locked vs Runtime IC Selector)
    if sensor.cfg_locked {
        Frame::new()
            .fill(surface)
            .stroke(Stroke::new(1.0, border))
            .corner_radius(CornerRadius::same(6))
            .inner_margin(Margin::symmetric(12, 9))
            .show(ui, |ui| {
                ui.set_min_width((ui.available_width() - 24.0).max(160.0));
                ui.label(
                    RichText::new(format!(
                        "Compile-time motor sensor defined in board .cfg ({} on {}).",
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
            RichText::new("Configure Rotor Sensor IC")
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
                node_id: 1,
                sensor_slot: s_idx,
                sensor_type: s_ty,
                bus_addr_or_cs: s_addr,
            });
            worker.send(WorkerCommand::AssignSensorToMotor {
                node_id: 1,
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
                            "Open-loop / sensorless motor: 1-DOF joints using M{motor_slot} (without an external joint sensor) will expose acceleration ramps, velocity/voltage limits, and open-loop/sensorless drive."
                        ))
                        .size(11.0)
                        .color(text_muted),
                    );
                });
        }
    }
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
                    worker.send(WorkerCommand::ScanSensors { node_id: 1 });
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

                // Row 3: Runtime IC + Hex Addr/CS selector (or bus summary when CFG Locked)
                if !sensor.cfg_locked {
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
                            node_id: 1,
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

    ui.horizontal(|ui| {
        icons::render_icon(ui, "bolt", 15.0, accent);
        ui.add_space(2.0);
        ui.label(
            RichText::new(format!("M{slot} · {} Live FOC Diagnostics", m.name))
                .size(13.5)
                .strong()
                .color(text_main),
        );
    });
    ui.add_space(6.0);

    // Compact 4-metric readout row (responsive 2x2 when pane is narrow)
    let diag_w = ui.available_width().max(200.0);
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
                        ui.label(RichText::new("Rotor").size(10.5).color(text_muted));
                        ui.label(RichText::new("Current Iq / Id").size(10.5).color(text_muted));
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
                            RichText::new(format!("{:+.2} / {:+.2} A", m.live_iq, m.live_id))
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
                        ui.label(RichText::new("Rotor").size(10.5).color(text_muted));
                        ui.label(RichText::new("Current Iq / Id").size(10.5).color(text_muted));
                        ui.end_row();
                        ui.label(
                            RichText::new(format!("{deg:5.1}° · {rpm:.0} RPM"))
                                .monospace()
                                .size(11.0)
                                .strong()
                                .color(text_main),
                        );
                        ui.label(
                            RichText::new(format!("{:+.2} / {:+.2} A", m.live_iq, m.live_id))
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

    ui.add_space(8.0);

    // Phase voltage summary strip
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

    // Live FOC Vector Scope + SVPWM 6-Sector Hexagon
    col3_vector_scope::render_vector_scopes(vector_scope, ui, theme);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dynamic_board_hydration_classifies_motor_bound_and_external_sensors() {
        let cfg = crate::bsp::schema::parse_barefoc_cfg(crate::setup::cfg_editor::DEFAULT_MINIATA_SAMPLE)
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
}
